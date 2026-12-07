// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/HostFault.h"

#include <algorithm>
#include <csetjmp>
#include <csignal>
#include <cstdio>
#include <cstdlib>

#include <sys/auxv.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <unistd.h>

#include "Core/MachineContext.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/JitCommon/JitBase.h"

namespace PowerPC
{
namespace
{
struct Guard
{
  uintptr_t base;
  Guard* outer;
  uint32_t fault_address;
  std::jmp_buf fault_return;
};

// The library is dlopen'ed, and the default TLS model could call malloc from the signal handler.
__attribute__((tls_model("initial-exec"))) thread_local Guard* t_guard = nullptr;

// The alternate stack that EnsureSignalStack made for the thread, with a PROT_NONE page below it
struct SignalStack
{
  void* memory = nullptr;
  size_t size = 0;
  void* stack = nullptr;  // the usable part of `memory`

  ~SignalStack()
  {
    if (memory == nullptr)
      return;
    // A stack the host installed after ours stays
    stack_t current;
    if (sigaltstack(nullptr, &current) == 0 && current.ss_sp == stack)
    {
      stack_t disabled = {};
      disabled.ss_flags = SS_DISABLE;
      sigaltstack(&disabled, nullptr);
    }
    munmap(memory, size);
  }
};

thread_local SignalStack t_signal_stack;
thread_local bool t_signal_stack_checked = false;

[[noreturn]] void FailSignalStack(const char* what)
{
  std::perror(what);
  std::abort();
}
}  // namespace

void EnsureSignalStack()
{
  if (t_signal_stack_checked)
    return;
  stack_t current;
  if (sigaltstack(nullptr, &current) != 0)
    FailSignalStack("EnsureSignalStack: sigaltstack");
  if (current.ss_flags & SS_DISABLE)
  {
    const size_t page = static_cast<size_t>(sysconf(_SC_PAGESIZE));
    // The kernel's signal frame is larger with SVE or SME; AT_MINSIGSTKSZ says by how much
    const size_t min_size = std::max<size_t>(getauxval(AT_MINSIGSTKSZ), 4096);
    const size_t stack_size = (64 * 1024 + 2 * min_size + page - 1) / page * page;
    const size_t size = stack_size + page;
    void* const memory =
        mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (memory == MAP_FAILED)
      FailSignalStack("EnsureSignalStack: mmap");
    if (mprotect(memory, page, PROT_NONE) != 0)
      FailSignalStack("EnsureSignalStack: mprotect");
    stack_t stack = {};
    stack.ss_sp = static_cast<char*>(memory) + page;
    stack.ss_size = stack_size;
    if (sigaltstack(&stack, nullptr) != 0)
      FailSignalStack("EnsureSignalStack: sigaltstack");
    t_signal_stack.memory = memory;
    t_signal_stack.stack = stack.ss_sp;
    t_signal_stack.size = size;
  }
  t_signal_stack_checked = true;
}

bool RunGuarded(uintptr_t base, void (*access)(void*), void* arg, uint32_t* fault_address)
{
  Guard guard{base, t_guard, 0, {}};
  if (setjmp(guard.fault_return) != 0)
  {
    t_guard = guard.outer;
    if (fault_address != nullptr)
      *fault_address = guard.fault_address;
    return false;
  }
  t_guard = &guard;
  access(arg);
  t_guard = guard.outer;
  return true;
}

bool HandleHostFault(const void* fault_address, void* ucontext)
{
  const uintptr_t address = reinterpret_cast<uintptr_t>(fault_address);

  // 1. A fastmem site of this thread's JIT, backpatched and resumed through `ucontext`
  if (JitBase* const jit = Interpreter::RunningJit())
  {
#ifdef __linux__
    SContext* const context = &static_cast<ucontext_t*>(ucontext)->uc_mcontext;
#else
#error HandleHostFault has no way to reach the machine context on this host
#endif
    if (jit->HandleFault(address, context))
      return true;
  }

  // 2. An armed guard
  if (Guard* guard = t_guard)
  {
    if (address >= guard->base && address - guard->base <= UINT32_MAX)
    {
      guard->fault_address = static_cast<uint32_t>(address - guard->base);
      std::longjmp(guard->fault_return, 1);
    }
  }

  // 3. The interpreter's run
  return Interpreter::HandleHostFault(fault_address);
}
}  // namespace PowerPC

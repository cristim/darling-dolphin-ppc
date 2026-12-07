// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/HostFault.h"

#include <csetjmp>
#include <ucontext.h>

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
}  // namespace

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

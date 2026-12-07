// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/HostFault.h"

#include <csetjmp>

#include "Core/PowerPC/Interpreter/Interpreter.h"

namespace PowerPC
{
namespace
{
struct Guard
{
  uintptr_t base;
  Guard* outer;
  std::jmp_buf fault_return;
};

// The library is dlopen'ed, and the default TLS model could call malloc from the signal handler.
__attribute__((tls_model("initial-exec"))) thread_local Guard* t_guard = nullptr;
}  // namespace

bool RunGuarded(uintptr_t base, void (*access)(void*), void* arg)
{
  Guard guard{base, t_guard, {}};
  if (setjmp(guard.fault_return) != 0)
  {
    t_guard = guard.outer;
    return false;
  }
  t_guard = &guard;
  access(arg);
  t_guard = guard.outer;
  return true;
}

bool HandleHostFault(const void* fault_address, void* /*ucontext*/)
{
  // 1. The fastmem site of this thread's JIT, backpatched and resumed through `ucontext`: A4/X4.

  // 2. An armed guard
  if (Guard* guard = t_guard)
  {
    const uintptr_t address = reinterpret_cast<uintptr_t>(fault_address);
    if (address >= guard->base && address - guard->base <= UINT32_MAX)
      std::longjmp(guard->fault_return, 1);
  }

  // 3. The interpreter's run
  return Interpreter::HandleHostFault(fault_address);
}
}  // namespace PowerPC

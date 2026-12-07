// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <cstdint>
#include <type_traits>

namespace PowerPC
{
// Runs access(arg). Returns true if it completed, false if it touched the guest's memory (the 4 GiB
// at `base`) and the host faulted, which the host's SIGSEGV and SIGBUS handler has to report with
// HandleHostFault; `fault_address`, if given, then gets the guest address that faulted. The guard
// is thread-local and nests; it is not signal-safe to arm it from a handler.
bool RunGuarded(uintptr_t base, void (*access)(void*), void* arg, uint32_t* fault_address = nullptr);

template <typename F>
bool Guarded(uintptr_t base, F access, uint32_t* fault_address = nullptr)
{
  static_assert(std::is_invocable_v<F&>);
  return RunGuarded(
      base, [](void* arg) { (*static_cast<F*>(arg))(); }, &access, fault_address);
}

// The one entry point of the host's SIGSEGV and SIGBUS handler (installed with SA_NODEFER). It
// tries, in order, a fastmem site of this thread's JIT, an armed guard and the interpreter's run.
// The first two do not return when they take the fault. Returns false if the fault is the host's own.
bool HandleHostFault(const void* fault_address, void* ucontext);

// Gives the calling thread an alternate signal stack if it has none, so that the handler above runs
// on a stack that guest code cannot have broken (JIT code may run on a host stack that is not the
// thread's own, or with it nearly full). The handler must be installed with SA_ONSTACK. A stack the
// host set up is left alone; the one made here is freed when the thread ends. A thread that runs
// guest code has one: Interpreter::RunFrameLoop calls this.
void EnsureSignalStack();
}  // namespace PowerPC

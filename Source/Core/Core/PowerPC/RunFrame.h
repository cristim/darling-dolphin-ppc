// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <atomic>
#include <csetjmp>

#include "Common/CommonTypes.h"

class JitBase;

namespace PowerPC
{
class Host;

// Why a Run() returned
enum class RunEnd
{
  Stop,    // the host called Stop()
  Budget,  // the instruction budget ran out
};

// The control state of one Run(). Each Run() owns a frame on its own C++ stack and the core points
// at the innermost one, so a run nested in a host callback stops, faults and ends without touching
// the frame of the run it interrupted.
struct RunFrame
{
  Host* host = nullptr;
  // The block-based core that runs this frame, for the host fault handler; null for the interpreter
  JitBase* jit = nullptr;
  bool stop = false;
  bool end_block = false;

  // The run's instruction budget (Run's max_instructions) ran out. The interpreter counts
  // instructions in PowerPCState::downcount. A block-based core counts each op's num_cycles (at
  // least 1), so its budget is a lower bound: exact for blocks of cost-1 ops when no fault occurs,
  // since a fault charges 1 for the ops of the block that ran. It keeps the remaining budget here
  // and refills downcount with min(slice, remaining) at its dispatcher poll, since downcount also
  // triggers invalidation drains.
  bool budget_exhausted = false;
  bool has_budget = false;
  // Interpreter::RequestInterrupt: the host asked for a call of Host::Interrupt. Only the interpreter's
  // base frame (which lives as long as it) holds it, so a nested run sees a request made before it.
  std::atomic<bool> interrupt_requested{false};
  // What is left of the budget, as of the last refill, and what that refill put in downcount
  s64 budget_left = 0;
  int downcount_granted = 0;

  // The core is running the callbacks of a block. Guest code must not run then (plan section 3), so
  // a run entered, or the cache cleared, while this is set aborts.
  bool in_block = false;
  // Set around the interpreter's instruction fetch so RaiseHostFault distinguishes ISI from DSI
  // when a data access targets pc itself
  bool fetching_instruction = false;

  // Where Run() goes on after a guest access faulted on the host, and the guest address
  std::jmp_buf fault_return;
  u32 fault_address = 0;
};
}  // namespace PowerPC

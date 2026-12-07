// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <csetjmp>

#include "Common/CommonTypes.h"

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
  bool stop = false;
  bool end_block = false;

  // The run's instruction budget (Run's max_instructions) ran out. The interpreter counts
  // instructions in PowerPCState::downcount. A block-based core counts each op's num_cycles, so
  // its budget is a lower bound. It keeps the remaining budget here and refills downcount with
  // min(slice, remaining) at its dispatcher poll, since downcount also triggers invalidation drains.
  bool budget_exhausted = false;

  // Where Run() goes on after a guest access faulted on the host, and the guest address
  std::jmp_buf fault_return;
  u32 fault_address = 0;
};
}  // namespace PowerPC

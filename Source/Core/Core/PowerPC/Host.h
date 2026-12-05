// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include "Common/CommonTypes.h"

namespace PowerPC
{
struct PowerPCState;

// What the interpreter needs from the process it runs in. The PowerPC runs in user mode only
// (MSR[PR] is set): system calls, exceptions and the time base are the host's.
class Host
{
public:
  virtual ~Host() = default;

  // An sc instruction (`inst`, whose LEV field the host may look at). ppc_state.npc is the
  // instruction after it, where execution goes on; the host may change it, or the registers.
  virtual void SystemCall(PowerPCState& ppc_state, u32 inst) = 0;

  // A program, alignment, DSI or ISI exception, as flagged in ppc_state.Exceptions; the
  // instruction that raised it is at ppc_state.pc. SRR1 holds the cause of a program exception
  // (ProgramExceptionCause), DAR the address of an alignment or DSI exception. The host clears
  // ppc_state.Exceptions and sets ppc_state.npc to where execution goes on.
  virtual void Exception(PowerPCState& ppc_state) = 0;

  // SystemCall and Exception run in the host's floating-point mode, not the guest's.

  // The 64-bit time base (TBU:TBL). Called in the guest's floating-point mode.
  virtual u64 TimeBase() = 0;

  // icbi: the instructions of the cache block at `address` may have changed.
  virtual void InvalidateInstructionCache(u32 address) {}
};
}  // namespace PowerPC

// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitCommon/JitBase.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <span>
#include <utility>

#include "Common/Align.h"
#include "Common/CommonTypes.h"
#include "Common/Logging/Log.h"
#include "Common/MemoryUtil.h"
#include "Common/MsgHandler.h"
#include "Common/Thread.h"

#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/CodeProtection.h"
#include "Core/PowerPC/HostFault.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PPCAnalyst.h"
#include "Core/PowerPC/PowerPC.h"
#include "Core/PowerPC/RunFrame.h"

#ifdef _WIN32
#include <windows.h>
#include <processthreadsapi.h>
#else
#include <unistd.h>
#endif

// The BLR optimization is nice, but it means that JITted code can overflow the
// native stack by repeatedly running BL.  (The chance of this happening in any
// retail game is close to 0, but correctness is correctness...) Also, the
// overflow might not happen directly in the JITted code but in a C++ function
// called from it, so we can't just adjust RSP in the case of a fault.
// Instead, we have to have extra stack space preallocated under the fault
// point which allows the code to continue, after wiping the JIT cache so we
// can reset things at a safe point.  Once this condition trips, the
// optimization is permanently disabled, under the assumption this will never
// happen in practice.

// On Unix, we just mark an appropriate region of the stack as PROT_NONE and
// handle it the same way as fastmem faults.  It's safe to take a fault with a
// bad RSP, because on Linux we can use sigaltstack and on OS X we're already
// on a separate thread.

// Windows is... under-documented.
// It already puts guard pages so it can automatically grow the stack and it
// doesn't look like there is a way to hook into a guard page fault and implement
// our own logic.
// But when windows reaches the last guard page, it raises a "Stack Overflow"
// exception which we can hook into, however by default it leaves you with less
// than 4kb of stack. So we use SetThreadStackGuarantee to trigger the Stack
// Overflow early while we still have 256kb of stack remaining.
// After resetting the stack to the top, we call _resetstkoflw() to restore
// the guard page at the 256kb mark.

const u8* JitBase::Dispatch(JitBase& jit)
{
  return jit.GetBlockCache()->Dispatch();
}

void JitTrampoline(JitBase& jit, u32 em_address)
{
  if (!jit.RunCold(em_address))
    jit.Jit(em_address);
}

JitBase::JitBase(PowerPC::CPUContext& context)
    : analyzer(context.GetMMU()), m_context(context), m_ppc_state(context.GetPPCState()),
      m_mmu(context.GetMMU())
{
  // The JIT is responsible for calling RefreshConfig on Init and ClearCache
}

void JitBase::TrimCodeBuffer()
{
  constexpr std::size_t max_retained_code_buffer = 256;
  if (m_code_buffer.capacity() > max_retained_code_buffer)
    PPCAnalyst::CodeBuffer{}.swap(m_code_buffer);
  else
    m_code_buffer.clear();
}

JitBase::~JitBase() = default;

void JitBase::RefreshConfig()
{
  analyzer.SetBranchFollowingEnabled(m_enable_branch_following);
  analyzer.SetFloatExceptionsEnabled(m_enable_float_exceptions);
  analyzer.SetDivByZeroExceptionsEnabled(m_enable_div_by_zero_exceptions);

  jo.fastmem = m_fastmem_enabled && jo.fastmem_arena;
  // A guest access that faults must leave the block as a precise DSI (plan section 2).
  jo.memcheck = true;
  jo.fp_exceptions = m_enable_float_exceptions;
  jo.div_by_zero_exceptions = m_enable_div_by_zero_exceptions;
}

bool JitBase::RefillDowncount(PowerPC::RunFrame& frame)
{
  if (frame.has_budget)
  {
    // downcount is at or below 0 by the last block's overshoot
    frame.budget_left -= frame.downcount_granted - m_ppc_state.downcount;
    if (frame.budget_left <= 0)
    {
      frame.budget_exhausted = true;
      frame.stop = true;
      return false;
    }
  }
  frame.downcount_granted =
      frame.has_budget ? static_cast<int>(std::min<s64>(DOWNCOUNT_SLICE, frame.budget_left)) :
                         DOWNCOUNT_SLICE;
  m_ppc_state.downcount = frame.downcount_granted;
  return true;
}

void JitBase::AbortIfInBlock(const char* what) const
{
  if (m_context.GetInterpreter().GetFrame().in_block)
  {
    std::fprintf(stderr, "%s: %s from inside a block\n", GetName(), what);
    std::abort();
  }
}

void JitBase::InitFastmemArena()
{
  // The guest's memory is the one flat mapping at the MMU's base (PowerPCState::mem_ptr).
  jo.fastmem_arena = true;
}

void JitBase::InitBLROptimization()
{
  // Off until B1 measures it: the host stack as a return stack does not survive nested runs.
  m_enable_blr_optimization = false;
  m_cleanup_after_stackfault = false;
}

void JitBase::ProtectStack()
{
  if (!m_enable_blr_optimization)
    return;

#ifdef _WIN32
  ULONG reserveSize = SAFE_STACK_SIZE;
  if (!SetThreadStackGuarantee(&reserveSize))
  {
    PanicAlertFmt("Failed to set thread stack guarantee");
    m_enable_blr_optimization = false;
    return;
  }
#else
  auto [stack_addr, stack_size] = Common::GetCurrentThreadStack();

  const uintptr_t stack_base_addr = reinterpret_cast<uintptr_t>(stack_addr);
  const uintptr_t stack_middle_addr = reinterpret_cast<uintptr_t>(&stack_addr);
  if (stack_middle_addr < stack_base_addr || stack_middle_addr >= stack_base_addr + stack_size)
  {
    PanicAlertFmt("Failed to get correct stack base");
    m_enable_blr_optimization = false;
    return;
  }

  const long page_size = sysconf(_SC_PAGESIZE);
  if (page_size <= 0)
  {
    PanicAlertFmt("Failed to get page size");
    m_enable_blr_optimization = false;
    return;
  }

  const uintptr_t stack_guard_addr = Common::AlignUp(stack_base_addr + GUARD_OFFSET, page_size);
  if (stack_guard_addr >= stack_middle_addr ||
      stack_middle_addr - stack_guard_addr < GUARD_SIZE + MIN_UNSAFE_STACK_SIZE)
  {
    PanicAlertFmt("Stack is too small for BLR optimization (size {:x}, base {:x}, current stack "
                  "pointer {:x}, alignment {:x})",
                  stack_size, stack_base_addr, stack_middle_addr, page_size);
    m_enable_blr_optimization = false;
    return;
  }

  m_stack_guard = reinterpret_cast<u8*>(stack_guard_addr);
  if (!Common::ReadProtectMemory(m_stack_guard, GUARD_SIZE))
  {
    m_stack_guard = nullptr;
    m_enable_blr_optimization = false;
    return;
  }
#endif
}

void JitBase::UnprotectStack()
{
#ifndef _WIN32
  if (m_stack_guard)
  {
    Common::UnWriteProtectMemory(m_stack_guard, GUARD_SIZE);
    m_stack_guard = nullptr;
  }
#endif
}

bool JitBase::HandleStackFault()
{
  // It's possible the stack fault might have been caused by something other than
  // the BLR optimization. If the fault was triggered from another thread, or
  // when BLR optimization isn't enabled then there is nothing we can do about the fault.
  // Return false so the regular stack overflow handler can trigger (which crashes)
  if (!m_enable_blr_optimization || std::this_thread::get_id() != m_thread)
    return false;

  WARN_LOG_FMT(POWERPC, "BLR cache disabled due to excessive BL in the emulated program.");

  UnprotectStack();
  m_enable_blr_optimization = false;

  // We're going to need to clear the whole cache to get rid of the bad
  // CALLs, but we can't yet.  Fake the downcount so we're forced to the
  // dispatcher (no block linking), and clear the cache so we're sent to
  // Jit. In the case of Windows, we will also need to call _resetstkoflw()
  // to reset the guard page.
  // Yeah, it's kind of gross.
  GetBlockCache()->InvalidateICache(0, 0xffffffff);
  m_cleanup_after_stackfault = true;

  return true;
}

void JitBase::CleanUpAfterStackFault()
{
  if (m_cleanup_after_stackfault)
  {
    ClearCache();
    m_cleanup_after_stackfault = false;
#ifdef _WIN32
    // The stack is in an invalid state with no guard page, reset it.
    _resetstkoflw();
#endif
  }
}

bool JitBase::CanMergeNextInstructions(int count) const
{
  if (js.instructionsLeft < count)
    return false;
  return true;
}

bool JitBase::ShouldHandleFPExceptionForInstruction(const PPCAnalyst::CodeOp* op) const
{
  if (jo.fp_exceptions)
    return (op->opinfo->flags & FL_FLOAT_EXCEPTION) != 0;
  else if (jo.div_by_zero_exceptions)
    return (op->opinfo->flags & FL_FLOAT_DIV) != 0;
  else
    return false;
}

void JitBase::InvalidateCode(u32 address, u32 length)
{
  ForgetColdHits(address, length);
  GetBlockCache()->InvalidateICache(address, length);
  m_invalidations.QueueForOthers(address, length);
}

void JitBase::IcbiFromJIT(JitBase& jit, u32 inst)
{
  InvalidateICacheLineFromJIT(jit, Helper_Get_EA_X(jit.m_ppc_state, UGeckoInstruction{inst}));
  Interpreter::icbi(jit.m_context.GetInterpreter(), UGeckoInstruction{inst});
}

bool JitBase::SetInterpretedHits(u32 hits)
{
  if (hits > MAX_INTERPRETED_HITS)
    return false;
  m_interpreted_hits = hits;
  m_cold_hits.Clear();
  analyzer.SetBranchFollowFilter(
      hits == 0 ? std::function<bool(u32)>() :
                  [this](u32 target) { return m_cold_hits.Peek(target) >= m_interpreted_hits; });
  return true;
}

bool JitBase::RunCold(u32 em_address)
{
  // A start that cannot be read is the ISI that Jit raises
  const auto first = m_mmu.TryReadInstruction(em_address);
  if (m_interpreted_hits == 0 || !first.valid)
    return false;
  if (m_cold_hits.Hit(em_address) > m_interpreted_hits)
    return false;

  // A bound on what one entry runs, so that the dispatcher polls as it does after a block
  constexpr u32 MAX_INSTRUCTIONS = 32;
  Interpreter& interpreter = m_context.GetInterpreter();
  u32 address = em_address;
  UGeckoInstruction inst{first.hex};
  for (u32 count = 0;; address += 4)
  {
    const GekkoOPInfo* const opinfo = PPCTables::GetOpInfo(inst, address);
    // What FallBackToInterpreter sets, so that a fault or an exception reports this instruction
    m_ppc_state.pc = address;
    m_ppc_state.npc = address + 4;
    if (inst.OPCD == 31 && inst.SUBOP10 == 982)  // icbi
      IcbiFromJIT(*this, inst.hex);
    else
      Interpreter::RunInterpreterOp(interpreter, inst);
    m_ppc_state.downcount -= std::max(1u, opinfo->num_cycles);
    // pc stays at the instruction: the dispatcher hands the exception to the host there
    if (m_ppc_state.Exceptions != 0)
      return true;
    m_ppc_state.pc = m_ppc_state.npc;
    if ((opinfo->flags & FL_ENDBLOCK) || m_ppc_state.npc != address + 4 ||
        ++count == MAX_INSTRUCTIONS)
    {
      return true;
    }
    // Only a new page can be unreadable: the page of the last word was read a moment ago
    if (((address + 4) & 0xfff) == 0)
    {
      const auto next = m_mmu.TryReadInstruction(address + 4);
      if (!next.valid)
        return true;
      inst.hex = next.hex;
    }
    else
    {
      inst.hex = m_mmu.Read_Opcode(address + 4);
    }
  }
}

void JitBase::DrainInvalidations(JitBase& jit)
{
  for (const PowerPC::CodeRange& range : jit.m_invalidations.Take())
  {
    jit.ForgetColdHits(range.address, range.length);
    jit.GetBlockCache()->InvalidateICache(range.address, range.length);
  }
}

bool JitBase::RecordVerifiedWords(JitBlock& block)
{
  const std::span<const PPCAnalyst::CodeOp> ops(m_code_buffer.data(), code_block.m_num_instructions);
  const bool verified = std::ranges::any_of(
      ops, [](const PPCAnalyst::CodeOp& op) { return !PowerPC::IsCodeReadOnly(op.address); });
  if (verified)
  {
    for (const PPCAnalyst::CodeOp& op : ops)
      block.verified_words.push_back({op.address, op.inst.hex});
  }
  return verified;
}

void JitBase::CountTranslatedBlock(const JitBlock& block)
{
  m_translation_counts.blocks++;
  m_translation_counts.verified_blocks += !block.verified_words.empty();
}

bool JitBase::CodeUnchanged(const JitBlock& block) const
{
  // The page may have been unmapped since: reading it must not be the guest's DSI
  bool unchanged = true;
  const bool read = PowerPC::Guarded(m_mmu.GetBase(), [&] {
    for (const JitBlock::VerifiedWord& word : block.verified_words)
    {
      if (m_mmu.Read_Opcode(word.address) != word.hex)
      {
        unchanged = false;
        return;
      }
    }
  });
  return read && unchanged;
}

bool JitBase::VerifyBlock(JitBase& jit, JitBlock& block)
{
  if (jit.CodeUnchanged(block))
    return true;
  jit.EraseSingleBlock(block);
  jit.m_ppc_state.downcount -= 1;
  return false;
}

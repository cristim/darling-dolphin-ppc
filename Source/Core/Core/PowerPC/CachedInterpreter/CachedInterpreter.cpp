// Copyright 2014 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CachedInterpreter/CachedInterpreter.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "Common/CommonTypes.h"
#include "Common/Logging/Log.h"
#include "Core/PowerPC/Gekko.h"
#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/PPCAnalyst.h"
#include "Core/PowerPC/PowerPC.h"

namespace
{
// The cycles between two polls of the dispatcher, which is where the invalidations of other
// threads will be drained (plan section 3): the most a linked loop can delay them
constexpr int DOWNCOUNT_SLICE = 1000;

[[noreturn]] void AbortInBlock(const char* what)
{
  std::fprintf(stderr, "CachedInterpreter: %s from inside a block\n", what);
  std::abort();
}
}  // namespace

CachedInterpreter::CachedInterpreter(PowerPC::CPUContext& context, size_t code_size)
    : JitBase(context), m_code_size(code_size), m_block_cache(*this)
{
}

CachedInterpreter::~CachedInterpreter() = default;

bool CachedInterpreter::Init()
{
  RefreshConfig();

  AllocCodeSpace(m_code_size);
  ResetFreeMemoryRanges();

  jo.enableBlocklink = false;

  if (!m_block_cache.Init())
    return false;

  code_block.m_stats = &js.st;
  code_block.m_gpa = &js.gpa;
  code_block.m_fpa = &js.fpa;

  return true;
}

void CachedInterpreter::Shutdown()
{
  m_block_cache.Shutdown();
}

void CachedInterpreter::ExecuteOneBlock()
{
  // The dispatcher's poll for the other threads' invalidations (plan section 3). Every block ends
  // here, so isync (which ends its block) and the downcount refill are covered too.
  if (HasPendingInvalidations())
    DrainInvalidations(*this);
  const u8* normal_entry = m_block_cache.Dispatch();
  if (!normal_entry)
  {
    Jit(m_ppc_state.pc);
    normal_entry = m_block_cache.Dispatch();
    if (!normal_entry)  // an ISI at pc
    {
      m_ppc_state.downcount -= 1;  // so that a host that retries cannot outrun the budget
      return;
    }
  }

  auto& ppc_state = m_ppc_state;
  PowerPC::RunFrame& frame = m_context.GetInterpreter().GetFrame();
  frame.in_block = true;
  while (true)
  {
    const auto callback = *reinterpret_cast<const AnyCallback*>(normal_entry);
    const u8* payload = normal_entry + sizeof(callback);
    // Direct dispatch to the most commonly used callback for better performance
    s32 distance;
    if (callback == AnyCallbackCast(Interpret)) [[likely]]
      distance = Interpret(ppc_state, *reinterpret_cast<const InterpretOperands*>(payload));
    else
      distance = callback(ppc_state, payload);
    if (distance == 0)
      break;
    normal_entry += distance;
  }
  frame.in_block = false;
}

// SystemCall and Exception are called here, between blocks and never from a callback, so that
// guest code they run (a nested run) can compile blocks and clear the cache while no block of this
// run is executing. TimeBase and InvalidateInstructionCache are called from callbacks (mftb,
// icbi): the in_block flag makes a run or ClearCache from them abort.
void CachedInterpreter::SingleStep()
{
  if (m_context.GetInterpreter().GetFrame().in_block)
    AbortInBlock("SingleStep was called");
  ExecuteOneBlock();
  if (m_ppc_state.Exceptions != 0)
  {
    // A block that raised one left pc at the instruction; the host says where to go on
    m_context.GetInterpreter().CheckExceptions();
    m_ppc_state.pc = m_ppc_state.npc;
  }
}

// Takes the cycles the blocks since the last refill used off the budget, and hands out the next
// slice of it. Returns false if the budget is spent.
bool CachedInterpreter::RefillDowncount(PowerPC::RunFrame& frame)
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

void CachedInterpreter::RunBlocks(PowerPC::RunFrame& frame, bool after_fault)
{
  if (after_fault)
    m_ppc_state.downcount -= 1;  // the faulting instruction's block did not reach its cost
  else
    m_ppc_state.downcount = 0;
  while (!frame.stop)
  {
    if (m_ppc_state.downcount <= 0 && !RefillDowncount(frame))
      break;
    SingleStep();
  }
}

void CachedInterpreter::RunLoop(void* core, PowerPC::RunFrame& frame, bool after_fault)
{
  static_cast<CachedInterpreter*>(core)->RunBlocks(frame, after_fault);
}

void CachedInterpreter::Run()
{
  Run(m_context.GetHost());
}

PowerPC::RunEnd CachedInterpreter::Run(PowerPC::Host& host, int max_instructions)
{
  return m_context.GetInterpreter().RunFrameLoop(&host, max_instructions, RunLoop, this);
}

s32 CachedInterpreter::EndBlock(PowerPC::PowerPCState& ppc_state, const EndBlockOperands& operands)
{
  ppc_state.pc = ppc_state.npc;
  ppc_state.downcount -= operands.downcount;
  return 0;
}

s32 CachedInterpreter::Interpret(PowerPC::PowerPCState& ppc_state,
                                 const InterpretOperands& operands)
{
  // What the interpreter's SingleStep sets before an instruction. A fault or an exception in it
  // reports pc, so every op writes it, not only the last one of the block.
  ppc_state.pc = operands.current_pc;
  ppc_state.npc = operands.current_pc + 4;
  operands.func(operands.interpreter, operands.inst);
  if (ppc_state.Exceptions != 0) [[unlikely]]
  {
    // Leave the block with pc at this instruction. The run loop calls the host.
    ppc_state.downcount -= operands.downcount;
    return 0;
  }
  return sizeof(AnyCallback) + sizeof(operands);
}

s32 CachedInterpreter::Icbi(PowerPC::PowerPCState& ppc_state, const IcbiOperands& operands)
{
  InvalidateICacheLineFromJIT(operands.jit, Helper_Get_EA_X(ppc_state, operands.interpret.inst));
  if (Interpret(ppc_state, operands.interpret) == 0)
    return 0;
  return sizeof(AnyCallback) + sizeof(operands);
}

s32 CachedInterpreter::VerifyCode(PowerPC::PowerPCState& ppc_state, const VerifyOperands& operands)
{
  if (operands.jit.CodeUnchanged(operands.block))
    return sizeof(AnyCallback) + sizeof(operands);
  // pc is still the start of the block, so the loop translates it again from the words as they are
  // now. Like icbi, this erases the block that is running: its code space is reused only by the
  // next compile.
  operands.jit.EraseSingleBlock(operands.block);
  // A thread that keeps rewriting the words could make this repeat for ever, outside the budget
  ppc_state.downcount -= 1;
  return 0;
}

s32 CachedInterpreter::WriteBrokenBlockNPC(PowerPC::PowerPCState& ppc_state,
                                           const WriteBrokenBlockNPCOperands& operands)
{
  const auto& [current_pc] = operands;
  ppc_state.npc = current_pc;
  return sizeof(AnyCallback) + sizeof(operands);
}

void CachedInterpreter::WriteEndBlock()
{
  Write(EndBlock, {js.downcountAmount});
}

bool CachedInterpreter::SetEmitterStateToFreeCodeRegion()
{
  const auto free = m_free_ranges.by_size_begin();
  if (free == m_free_ranges.by_size_end())
  {
    WARN_LOG_FMT(DYNA_REC, "Failed to find free memory region in code region.");
    return false;
  }
  SetCodePtr(free.from(), free.to());
  return true;
}

void CachedInterpreter::FreeRanges()
{
  for (const auto& [from, to] : m_block_cache.GetRangesToFree())
    m_free_ranges.insert(from, to);
  m_block_cache.ClearRangesToFree();
}

void CachedInterpreter::ResetFreeMemoryRanges()
{
  m_free_ranges.clear();
  m_free_ranges.insert(region, region + region_size);
}

void CachedInterpreter::Jit(u32 em_address)
{
  Jit(em_address, true);
}

void CachedInterpreter::Jit(u32 em_address, bool clear_cache_and_retry_on_failure)
{
  if (IsAlmostFull() || bJITNoBlockCache)
  {
    ClearCache();
  }
  FreeRanges();

  const u32 nextPC =
      analyzer.Analyze(em_address, &code_block, &m_code_buffer, m_code_buffer.size());
  if (code_block.m_memory_exception)
  {
    // The first instruction cannot be read. The run loop takes the ISI, at pc.
    m_ppc_state.Exceptions |= EXCEPTION_ISI;
    return;
  }

  if (SetEmitterStateToFreeCodeRegion())
  {
    JitBlock* b = m_block_cache.AllocateBlock(em_address);
    b->normalEntry = b->near_begin = GetWritableCodePtr();

    if (DoJit(em_address, b, nextPC))
    {
      // Record what memory region was used so we know what to free if this block gets invalidated.
      b->near_end = GetWritableCodePtr();
      b->far_begin = b->far_end = nullptr;

      // Mark the memory region that this code block uses in the RangeSizeSet.
      if (b->near_begin != b->near_end)
        m_free_ranges.erase(b->near_begin, b->near_end);

      m_block_cache.FinalizeBlock(*b, jo.enableBlocklink, code_block);
      CountTranslatedBlock(*b);

      return;
    }
  }

  if (clear_cache_and_retry_on_failure)
  {
    WARN_LOG_FMT(DYNA_REC, "flushing code caches, please report if this happens a lot");
    ClearCache();
    Jit(em_address, false);
    return;
  }

  PanicAlertFmtT("JIT failed to find code space after a cache clear. This should never happen. "
                 "Please report this incident on the bug tracker. Dolphin will now exit.");
  std::exit(-1);
}

bool CachedInterpreter::DoJit(u32 em_address, JitBlock* b, u32 nextPC)
{
  js.blockStart = em_address;
  js.firstFPInstructionFound = false;
  js.fifoBytesSinceCheck = 0;
  js.downcountAmount = 0;
  js.numLoadStoreInst = 0;
  js.numFloatingPointInst = 0;
  js.curBlock = b;

  auto& interpreter = m_context.GetInterpreter();

  if (RecordVerifiedWords(*b))
    Write(VerifyCode, VerifyOperands{*this, *b});

  for (u32 i = 0; i < code_block.m_num_instructions; i++)
  {
    PPCAnalyst::CodeOp& op = m_code_buffer[i];
    js.op = &op;

    js.compilerPC = op.address;
    js.instructionsLeft = (code_block.m_num_instructions - 1) - i;
    // An illegal instruction costs 0 in PPCTables; every op costs at least the cycle that a
    // retrying host would otherwise get for free
    js.downcountAmount += std::max(1u, op.opinfo->num_cycles);
    if (op.opinfo->flags & FL_LOADSTORE)
      ++js.numLoadStoreInst;
    if (op.opinfo->flags & FL_USE_FPU)
      ++js.numFloatingPointInst;

    if (!op.skip)
    {
      const InterpretOperands operands = {interpreter, Interpreter::GetInterpreterOp(op.inst),
                                          js.compilerPC, op.inst, js.downcountAmount};
      if (op.inst.OPCD == 31 && op.inst.SUBOP10 == 982)  // icbi
        Write(CallbackCast(Icbi), IcbiOperands{*this, operands});
      else
        Write(CallbackCast(Interpret), operands);

      if (op.canEndBlock)
        WriteEndBlock();
    }
  }
  if (code_block.m_broken)
  {
    Write(WriteBrokenBlockNPC, {nextPC});
    WriteEndBlock();
  }

  if (HasWriteFailed())
  {
    WARN_LOG_FMT(DYNA_REC, "JIT ran out of space in code region during code generation.");
    return false;
  }
  return true;
}

void CachedInterpreter::EraseSingleBlock(const JitBlock& block)
{
  m_block_cache.EraseSingleBlock(block);
  FreeRanges();
}

std::vector<JitBase::MemoryStats> CachedInterpreter::GetMemoryStats() const
{
  return {{"free", m_free_ranges.get_stats()}};
}

void CachedInterpreter::ClearCache()
{
  if (m_context.GetInterpreter().GetFrame().in_block)
    AbortInBlock("ClearCache was called");
  CountCacheClear();
  m_block_cache.Clear();
  m_block_cache.ClearRangesToFree();
  ClearCodeSpace();
  ResetFreeMemoryRanges();
  RefreshConfig();
}

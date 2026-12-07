// Copyright 2014 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <cstddef>

#include "Common/CommonTypes.h"
#include "Common/RangeSizeSet.h"
#include "Core/PowerPC/CachedInterpreter/CachedInterpreterBlockCache.h"
#include "Core/PowerPC/CachedInterpreter/CachedInterpreterEmitter.h"
#include "Core/PowerPC/JitCommon/JitBase.h"
#include "Core/PowerPC/PPCAnalyst.h"
#include "Core/PowerPC/RunFrame.h"

namespace PowerPC
{
class CPUContext;
class Host;
}  // namespace PowerPC
class Interpreter;

class CachedInterpreter : public JitBase, public CachedInterpreterCodeBlock
{
public:
  CachedInterpreter(PowerPC::CPUContext& context, size_t code_size);
  CachedInterpreter(const CachedInterpreter&) = delete;
  CachedInterpreter(CachedInterpreter&&) = delete;
  CachedInterpreter& operator=(const CachedInterpreter&) = delete;
  CachedInterpreter& operator=(CachedInterpreter&&) = delete;
  ~CachedInterpreter() override;

  [[nodiscard]] bool Init() override;
  void Shutdown() override;

  bool HandleFault(uintptr_t access_address, SContext* ctx) override { return false; }
  void ClearCache() override;

  // Runs guest code until Stop() or, if max_instructions is above 0, until at least that many
  // cycles (the cycle counts of PPCTables) have run: blocks are not split, so it may run a block
  // more. The run is Interpreter::RunFrameLoop's: the same frame, fault guard and host calls.
  PowerPC::RunEnd Run(PowerPC::Host& host, int max_instructions = 0);
  void Run() override;
  // Runs one block, compiling it first if there is none yet
  void SingleStep() override;

  void Jit(u32 address) override;
  void Jit(u32 address, bool clear_cache_and_retry_on_failure);
  bool DoJit(u32 address, JitBlock* b, u32 nextPC);

  void EraseSingleBlock(const JitBlock& block) override;
  std::vector<MemoryStats> GetMemoryStats() const override;

  JitBaseBlockCache* GetBlockCache() override { return &m_block_cache; }
  const char* GetName() const override { return "Cached Interpreter"; }
  const CommonAsmRoutinesBase* GetAsmRoutines() override { return nullptr; }

private:
  static void RunLoop(void* core, PowerPC::RunFrame& frame, bool after_fault);
  void RunBlocks(PowerPC::RunFrame& frame, bool after_fault);
  bool RefillDowncount(PowerPC::RunFrame& frame);
  void ExecuteOneBlock();

  void WriteEndBlock();

  // Finds a free memory region and sets the code emitter to point at that region.
  // Returns false if no free memory region can be found.
  bool SetEmitterStateToFreeCodeRegion();

  void FreeRanges();
  void ResetFreeMemoryRanges();

  struct EndBlockOperands;
  struct InterpretOperands;
  struct IcbiOperands;
  struct VerifyOperands;
  struct WriteBrokenBlockNPCOperands;

  static s32 EndBlock(PowerPC::PowerPCState& ppc_state, const EndBlockOperands& operands);
  static s32 Interpret(PowerPC::PowerPCState& ppc_state, const InterpretOperands& operands);
  static s32 Icbi(PowerPC::PowerPCState& ppc_state, const IcbiOperands& operands);
  static s32 VerifyCode(PowerPC::PowerPCState& ppc_state, const VerifyOperands& operands);
  static s32 WriteBrokenBlockNPC(PowerPC::PowerPCState& ppc_state,
                                 const WriteBrokenBlockNPCOperands& operands);

  const size_t m_code_size;
  Common::RangeSizeSet<u8*> m_free_ranges;
  CachedInterpreterBlockCache m_block_cache;
};

struct CachedInterpreter::EndBlockOperands
{
  u32 downcount;
  u32 : 32;
};

struct CachedInterpreter::InterpretOperands
{
  Interpreter& interpreter;
  void (*func)(Interpreter&, UGeckoInstruction);  // Interpreter::Instruction
  u32 current_pc;
  UGeckoInstruction inst;
  // The cycles of the block up to and including this instruction, charged if it raises
  u32 downcount;
  u32 : 32;
};

// icbi drops its own cache line first, then runs the interpreter's op, which tells the host
struct CachedInterpreter::IcbiOperands
{
  CachedInterpreter& jit;
  InterpretOperands interpret;
};

// The start of a block translated from pages not known to be read-only
struct CachedInterpreter::VerifyOperands
{
  CachedInterpreter& jit;
  JitBlock& block;
};

struct CachedInterpreter::WriteBrokenBlockNPCOperands
{
  u32 current_pc;
  u32 : 32;
};

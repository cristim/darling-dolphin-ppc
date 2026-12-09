// Copyright 2014 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitArm64/Jit.h"

#include <bit>

#include "Common/Align.h"
#include "Common/Arm64Emitter.h"
#include "Common/BitSet.h"
#include "Common/CommonTypes.h"
#include "Common/ScopeGuard.h"

#include "Core/PowerPC/JitArm64/JitArm64_RegCache.h"
#include "Core/PowerPC/JitArm64/Jit_Util.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PPCTables.h"
#include "Core/PowerPC/PowerPC.h"

using namespace Arm64Gen;

void JitArm64::SafeLoadToReg(u32 dest, s32 addr, s32 offsetReg, u32 flags, s32 offset, bool update)
{
  // We want to make sure to not get LR as a temp register
  gpr.Lock(ARM64Reg::W1, ARM64Reg::W30);
  if (jo.memcheck || !jo.fastmem)
    gpr.Lock(ARM64Reg::W0);

  gpr.BindToRegister(dest, dest == (u32)addr || dest == (u32)offsetReg, false);
  ARM64Reg dest_reg = gpr.R(dest);
  ARM64Reg up_reg = ARM64Reg::INVALID_REG;
  ARM64Reg off_reg = ARM64Reg::INVALID_REG;

  if (addr != -1 && !gpr.IsImm(addr))
    up_reg = gpr.R(addr);

  if (offsetReg != -1 && !gpr.IsImm(offsetReg))
    off_reg = gpr.R(offsetReg);

  ARM64Reg addr_reg = ARM64Reg::W1;
  u32 imm_addr = 0;
  bool is_immediate = false;

  if (offsetReg == -1)
  {
    if (addr != -1)
    {
      if (gpr.IsImm(addr))
      {
        is_immediate = true;
        imm_addr = gpr.GetImm(addr) + offset;
      }
      else
      {
        ADDI2R(addr_reg, up_reg, offset, addr_reg);
      }
    }
    else
    {
      is_immediate = true;
      imm_addr = offset;
    }
  }
  else
  {
    if (addr != -1)
    {
      if (gpr.IsImm(addr) && gpr.IsImm(offsetReg))
      {
        is_immediate = true;
        imm_addr = gpr.GetImm(addr) + gpr.GetImm(offsetReg);
      }
      else if (gpr.IsImm(addr) && !gpr.IsImm(offsetReg))
      {
        u32 reg_offset = gpr.GetImm(addr);
        ADDI2R(addr_reg, off_reg, reg_offset, addr_reg);
      }
      else if (!gpr.IsImm(addr) && gpr.IsImm(offsetReg))
      {
        u32 reg_offset = gpr.GetImm(offsetReg);
        ADDI2R(addr_reg, up_reg, reg_offset, addr_reg);
      }
      else
      {
        ADD(addr_reg, up_reg, off_reg);
      }
    }
    else
    {
      if (gpr.IsImm(offsetReg))
      {
        is_immediate = true;
        imm_addr = gpr.GetImm(offsetReg);
      }
      else
      {
        MOV(addr_reg, off_reg);
      }
    }
  }

  ARM64Reg XA = EncodeRegTo64(addr_reg);

  bool addr_reg_set = !is_immediate;
  const auto set_addr_reg_if_needed = [&] {
    if (!addr_reg_set)
      MOVI2R(XA, imm_addr);
  };

  const bool early_update = !jo.memcheck && dest != static_cast<u32>(addr);
  if (update && early_update)
  {
    gpr.BindToRegister(addr, false);
    set_addr_reg_if_needed();
    MOV(gpr.R(addr), addr_reg);
  }

  BitSet32 regs_in_use = gpr.GetCallerSavedUsed();
  BitSet32 fprs_in_use = fpr.GetCallerSavedUsed();
  if (!update || early_update)
    regs_in_use[DecodeReg(ARM64Reg::W1)] = false;
  if (jo.memcheck || !jo.fastmem)
    regs_in_use[DecodeReg(ARM64Reg::W0)] = false;
  if (!jo.memcheck)
    regs_in_use[DecodeReg(dest_reg)] = false;

  {
    set_addr_reg_if_needed();
    EmitBackpatchRoutine(flags, MemAccessMode::Auto, dest_reg, XA, regs_in_use, fprs_in_use);
  }

  gpr.BindToRegister(dest, false, true);
  ASSERT(dest_reg == gpr.R(dest));

  if (update && !early_update)
  {
    gpr.BindToRegister(addr, false);
    set_addr_reg_if_needed();
    MOV(gpr.R(addr), addr_reg);
  }

  gpr.Unlock(ARM64Reg::W1, ARM64Reg::W30);
  if (jo.memcheck || !jo.fastmem)
    gpr.Unlock(ARM64Reg::W0);
}

void JitArm64::SafeStoreFromReg(s32 dest, u32 value, s32 regOffset, u32 flags, s32 offset,
                                bool update)
{
  // We want to make sure to not get LR as a temp register
  gpr.Lock(ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W30);
  if (!jo.fastmem)
    gpr.Lock(ARM64Reg::W0);

  // Don't materialize zero.
  ARM64Reg RS = gpr.IsImm(value, 0) ? ARM64Reg::WZR : gpr.R(value);

  ARM64Reg reg_dest = ARM64Reg::INVALID_REG;
  ARM64Reg reg_off = ARM64Reg::INVALID_REG;

  if (regOffset != -1 && !gpr.IsImm(regOffset))
    reg_off = gpr.R(regOffset);
  if (dest != -1 && !gpr.IsImm(dest))
    reg_dest = gpr.R(dest);

  ARM64Reg addr_reg = ARM64Reg::W2;

  u32 imm_addr = 0;
  bool is_immediate = false;

  if (regOffset == -1)
  {
    if (dest != -1)
    {
      if (gpr.IsImm(dest))
      {
        is_immediate = true;
        imm_addr = gpr.GetImm(dest) + offset;
      }
      else
      {
        ADDI2R(addr_reg, reg_dest, offset, addr_reg);
      }
    }
    else
    {
      is_immediate = true;
      imm_addr = offset;
    }
  }
  else
  {
    if (dest != -1)
    {
      if (gpr.IsImm(dest) && gpr.IsImm(regOffset))
      {
        is_immediate = true;
        imm_addr = gpr.GetImm(dest) + gpr.GetImm(regOffset);
      }
      else if (gpr.IsImm(dest) && !gpr.IsImm(regOffset))
      {
        u32 reg_offset = gpr.GetImm(dest);
        ADDI2R(addr_reg, reg_off, reg_offset, addr_reg);
      }
      else if (!gpr.IsImm(dest) && gpr.IsImm(regOffset))
      {
        u32 reg_offset = gpr.GetImm(regOffset);
        ADDI2R(addr_reg, reg_dest, reg_offset, addr_reg);
      }
      else
      {
        ADD(addr_reg, reg_dest, reg_off);
      }
    }
    else
    {
      if (gpr.IsImm(regOffset))
      {
        is_immediate = true;
        imm_addr = gpr.GetImm(regOffset);
      }
      else
      {
        MOV(addr_reg, reg_off);
      }
    }
  }

  ARM64Reg XA = EncodeRegTo64(addr_reg);

  bool addr_reg_set = !is_immediate;
  const auto set_addr_reg_if_needed = [&] {
    if (!addr_reg_set)
      MOVI2R(XA, imm_addr);
  };

  const bool early_update = !jo.memcheck && value != static_cast<u32>(dest);
  if (update && early_update)
  {
    gpr.BindToRegister(dest, false);
    set_addr_reg_if_needed();
    MOV(gpr.R(dest), addr_reg);
  }

  BitSet32 regs_in_use = gpr.GetCallerSavedUsed();
  BitSet32 fprs_in_use = fpr.GetCallerSavedUsed();
  regs_in_use[DecodeReg(ARM64Reg::W1)] = false;
  if (!update || early_update)
    regs_in_use[DecodeReg(ARM64Reg::W2)] = false;
  if (!jo.fastmem)
    regs_in_use[DecodeReg(ARM64Reg::W0)] = false;

  {
    set_addr_reg_if_needed();
    EmitBackpatchRoutine(flags, MemAccessMode::Auto, RS, XA, regs_in_use, fprs_in_use);
  }

  if (update && !early_update)
  {
    gpr.BindToRegister(dest, false);
    set_addr_reg_if_needed();
    MOV(gpr.R(dest), addr_reg);
  }

  gpr.Unlock(ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W30);
  if (!jo.fastmem)
    gpr.Unlock(ARM64Reg::W0);
}

void JitArm64::lXX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  u32 a = inst.RA, b = inst.RB, d = inst.RD;
  s32 offset = inst.SIMM_16;
  s32 offsetReg = -1;
  u32 flags = BackPatchInfo::FLAG_LOAD;
  bool update = false;

  switch (inst.OPCD)
  {
  case 31:
    offsetReg = b;
    switch (inst.SUBOP10)
    {
    case 55:  // lwzux
      update = true;
      [[fallthrough]];
    case 23:  // lwzx
      flags |= BackPatchInfo::FLAG_SIZE_32;
      break;
    case 119:  // lbzux
      update = true;
      [[fallthrough]];
    case 87:  // lbzx
      flags |= BackPatchInfo::FLAG_SIZE_8;
      break;
    case 311:  // lhzux
      update = true;
      [[fallthrough]];
    case 279:  // lhzx
      flags |= BackPatchInfo::FLAG_SIZE_16;
      break;
    case 375:  // lhaux
      update = true;
      [[fallthrough]];
    case 343:  // lhax
      flags |= BackPatchInfo::FLAG_EXTEND | BackPatchInfo::FLAG_SIZE_16;
      break;
    case 534:  // lwbrx
      flags |= BackPatchInfo::FLAG_REVERSE | BackPatchInfo::FLAG_SIZE_32;
      break;
    case 790:  // lhbrx
      flags |= BackPatchInfo::FLAG_REVERSE | BackPatchInfo::FLAG_SIZE_16;
      break;
    }
    break;
  case 33:  // lwzu
    update = true;
    [[fallthrough]];
  case 32:  // lwz
    flags |= BackPatchInfo::FLAG_SIZE_32;
    break;
  case 35:  // lbzu
    update = true;
    [[fallthrough]];
  case 34:  // lbz
    flags |= BackPatchInfo::FLAG_SIZE_8;
    break;
  case 41:  // lhzu
    update = true;
    [[fallthrough]];
  case 40:  // lhz
    flags |= BackPatchInfo::FLAG_SIZE_16;
    break;
  case 43:  // lhau
    update = true;
    [[fallthrough]];
  case 42:  // lha
    flags |= BackPatchInfo::FLAG_EXTEND | BackPatchInfo::FLAG_SIZE_16;
    break;
  }

  SafeLoadToReg(d, update ? a : (a ? a : -1), offsetReg, flags, offset, update);
}

void JitArm64::stX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  u32 a = inst.RA, b = inst.RB, s = inst.RS;
  s32 offset = inst.SIMM_16;
  s32 regOffset = -1;
  u32 flags = BackPatchInfo::FLAG_STORE;
  bool update = false;
  switch (inst.OPCD)
  {
  case 31:
    regOffset = b;
    switch (inst.SUBOP10)
    {
    case 183:  // stwux
      update = true;
      [[fallthrough]];
    case 151:  // stwx
      flags |= BackPatchInfo::FLAG_SIZE_32;
      break;
    case 247:  // stbux
      update = true;
      [[fallthrough]];
    case 215:  // stbx
      flags |= BackPatchInfo::FLAG_SIZE_8;
      break;
    case 439:  // sthux
      update = true;
      [[fallthrough]];
    case 407:  // sthx
      flags |= BackPatchInfo::FLAG_SIZE_16;
      break;
    case 662:  // stwbrx
      flags |= BackPatchInfo::FLAG_REVERSE | BackPatchInfo::FLAG_SIZE_32;
      break;
    case 918:  // sthbrx
      flags |= BackPatchInfo::FLAG_REVERSE | BackPatchInfo::FLAG_SIZE_16;
      break;
    }
    break;
  case 37:  // stwu
    update = true;
    [[fallthrough]];
  case 36:  // stw
    flags |= BackPatchInfo::FLAG_SIZE_32;
    break;
  case 39:  // stbu
    update = true;
    [[fallthrough]];
  case 38:  // stb
    flags |= BackPatchInfo::FLAG_SIZE_8;
    break;
  case 45:  // sthu
    update = true;
    [[fallthrough]];
  case 44:  // sth
    flags |= BackPatchInfo::FLAG_SIZE_16;
    break;
  }

  SafeStoreFromReg(update ? a : (a ? a : -1), s, regOffset, flags, offset, update);
}

// lmw and stmw raise an alignment exception, and move nothing, when the address in addr_reg is not a
// multiple of 4. The state is flushed in the far code that leaves the block, so the registers the
// instruction has not touched yet are in ppcState.
void JitArm64::ExitIfMisalignedMultiple(ARM64Reg addr_reg)
{
  TST(addr_reg, LogicalImm(3, GPRSize::B32));
  FixupBranch aligned = B(CC_EQ);
  FixupBranch handle_exception = B();
  SwitchToFarCode();
  SetJumpTarget(handle_exception);

  constexpr ARM64Reg temp_reg = ARM64Reg::W30;
  STR(IndexType::Unsigned, addr_reg, PPC_REG, PPCSTATE_OFF_SPR(SPR_DAR));
  LDR(IndexType::Unsigned, temp_reg, PPC_REG, PPCSTATE_OFF(Exceptions));
  ORR(temp_reg, temp_reg, LogicalImm(EXCEPTION_ALIGNMENT, GPRSize::B32));
  STR(IndexType::Unsigned, temp_reg, PPC_REG, PPCSTATE_OFF(Exceptions));
  gpr.Flush(FlushMode::MaintainState, temp_reg);
  fpr.Flush(FlushMode::MaintainState, ARM64Reg::INVALID_REG);
  WriteExceptionExit(js.compilerPC);

  SwitchToNearCode();
  SetJumpTarget(aligned);
}

void JitArm64::lmw(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  u32 a = inst.RA, d = inst.RD;
  s32 offset = inst.SIMM_16;

  gpr.Lock(ARM64Reg::W1, ARM64Reg::W30);
  if (jo.memcheck || !jo.fastmem)
    gpr.Lock(ARM64Reg::W0);

  // MMU games make use of a >= d despite this being invalid according to the PEM.
  // If a >= d occurs, we must make sure to not re-read rA after starting doing the loads.
  ARM64Reg addr_reg = ARM64Reg::W1;
  bool a_is_addr_base_reg = false;
  if (!a)
    MOVI2R(addr_reg, offset);
  else if (gpr.IsImm(a))
    MOVI2R(addr_reg, gpr.GetImm(a) + offset);
  else
    ADDI2R(addr_reg, gpr.R(a), offset, addr_reg);
  a_is_addr_base_reg = a && !gpr.IsImm(a) && a < d && offset + (31 - d) * 4 < 0x1000;
  ExitIfMisalignedMultiple(addr_reg);

  Arm64RegCache::ScopedARM64Reg addr_base_reg;
  if (!a_is_addr_base_reg)
  {
    addr_base_reg = gpr.GetScopedReg();
    MOV(addr_base_reg, addr_reg);
  }

  BitSet32 gprs_to_discard{};
  if (!jo.memcheck)
  {
    gprs_to_discard = js.op->gprDiscardable;
    if (gprs_to_discard[a])
    {
      if (a_is_addr_base_reg)
        gprs_to_discard[a] = false;
      else if (a < d)
        gpr.DiscardRegisters(BitSet32{int(a)});
    }
  }

  BitSet32 gprs_to_undirty = ~js.op->gprWillBeWritten & BitSet32(0xFFFFFFFFU << d);

  BitSet32 gprs_to_flush = ~(js.op->gprWillBeWritten | js.op->gprWillBeRead);
  if (a_is_addr_base_reg)
    gprs_to_flush[a] = false;

  // TODO: This doesn't handle rollback on DSI correctly
  constexpr u32 flags = BackPatchInfo::FLAG_LOAD | BackPatchInfo::FLAG_SIZE_32;
  for (u32 i = d; i < 32; i++)
  {
    gpr.BindToRegister(i, false, false);
    ARM64Reg dest_reg = gpr.R(i);

    if (a_is_addr_base_reg)
      ADDI2R(addr_reg, gpr.R(a), offset + (i - d) * 4);
    else if (i != d)
      ADDI2R(addr_reg, addr_base_reg, (i - d) * 4);

    BitSet32 regs_in_use = gpr.GetCallerSavedUsed();
    BitSet32 fprs_in_use = fpr.GetCallerSavedUsed();
    regs_in_use[DecodeReg(addr_reg)] = false;
    if (jo.memcheck || !jo.fastmem)
      regs_in_use[DecodeReg(ARM64Reg::W0)] = false;
    if (!jo.memcheck)
      regs_in_use[DecodeReg(dest_reg)] = false;

    EmitBackpatchRoutine(flags, MemAccessMode::Auto, dest_reg, EncodeRegTo64(addr_reg), regs_in_use,
                         fprs_in_use);

    gpr.BindToRegister(i, false, true);
    ASSERT(dest_reg == gpr.R(i));

    // To reduce register pressure and to avoid getting a pipeline-unfriendly long run of stores
    // after this instruction, flush registers that would be flushed after this instruction anyway.
    //
    // We try to store two registers at a time when possible to let the register cache use STP.
    if (gprs_to_discard[i])
    {
      gpr.DiscardRegisters(BitSet32{int(i)});
    }
    else if (gprs_to_undirty[i])
    {
      BitSet32 gprs_to_undirty_this_time{};
      if (i != 0 && gprs_to_undirty[i - 1])
        gprs_to_undirty_this_time = BitSet32{int(i - 1), int(i)};
      else if (i == 31 || !gprs_to_undirty[i + 1])
        gprs_to_undirty_this_time = BitSet32{int(i)};
      else
        continue;

      gpr.FlushRegisters(gprs_to_undirty_this_time, FlushMode::Undirty, ARM64Reg::INVALID_REG);
      gpr.FlushRegisters(gprs_to_undirty_this_time & gprs_to_flush, FlushMode::Full,
                         ARM64Reg::INVALID_REG);
      gprs_to_undirty &= ~gprs_to_undirty_this_time;
    }
  }

  gpr.Unlock(ARM64Reg::W1, ARM64Reg::W30);
  if (jo.memcheck || !jo.fastmem)
    gpr.Unlock(ARM64Reg::W0);
}

void JitArm64::stmw(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  u32 a = inst.RA, s = inst.RS;
  s32 offset = inst.SIMM_16;

  gpr.Lock(ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W30);
  if (!jo.fastmem)
    gpr.Lock(ARM64Reg::W0);

  ARM64Reg addr_reg = ARM64Reg::W2;
  bool a_is_addr_base_reg = false;
  if (!a)
    MOVI2R(addr_reg, offset);
  else if (gpr.IsImm(a))
    MOVI2R(addr_reg, gpr.GetImm(a) + offset);
  else
    ADDI2R(addr_reg, gpr.R(a), offset, addr_reg);
  a_is_addr_base_reg = a && !gpr.IsImm(a) && offset + (31 - s) * 4 < 0x1000;
  ExitIfMisalignedMultiple(addr_reg);

  Arm64GPRCache::ScopedARM64Reg addr_base_reg;
  if (!a_is_addr_base_reg)
  {
    addr_base_reg = gpr.GetScopedReg();
    MOV(addr_base_reg, addr_reg);
  }

  BitSet32 gprs_to_discard{};
  if (!jo.memcheck)
  {
    gprs_to_discard = js.op->gprDiscardable;
    if (gprs_to_discard[a])
    {
      if (a_is_addr_base_reg)
        gprs_to_discard[a] = false;
      else if (a < s)
        gpr.DiscardRegisters(BitSet32{int(a)});
    }
  }

  const BitSet32 gprs_to_flush = ~(js.op->gprWillBeRead | js.op->gprWillBeWritten);

  // TODO: This doesn't handle rollback on DSI correctly
  constexpr u32 flags = BackPatchInfo::FLAG_STORE | BackPatchInfo::FLAG_SIZE_32;
  for (u32 i = s; i < 32; i++)
  {
    ARM64Reg src_reg = gpr.R(i);

    if (a_is_addr_base_reg)
      ADDI2R(addr_reg, gpr.R(a), offset + (i - s) * 4);
    else if (i != s)
      ADDI2R(addr_reg, addr_base_reg, (i - s) * 4);

    BitSet32 regs_in_use = gpr.GetCallerSavedUsed();
    BitSet32 fprs_in_use = fpr.GetCallerSavedUsed();
    regs_in_use[DecodeReg(ARM64Reg::W1)] = false;
    regs_in_use[DecodeReg(addr_reg)] = false;
    if (!jo.fastmem)
      regs_in_use[DecodeReg(ARM64Reg::W0)] = false;

    EmitBackpatchRoutine(flags, MemAccessMode::Auto, src_reg, EncodeRegTo64(addr_reg), regs_in_use,
                         fprs_in_use);

    // To reduce register pressure, flush registers that would be flushed after this instruction
    // anyway.
    if (gprs_to_discard[i])
      gpr.DiscardRegisters(BitSet32{int(i)});
    else if (gprs_to_flush[i])
      gpr.FlushRegisters(BitSet32{int(i)}, FlushMode::Full, ARM64Reg::INVALID_REG);
  }

  gpr.Unlock(ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W30);
  if (!jo.fastmem)
    gpr.Unlock(ARM64Reg::W0);
}

void JitArm64::dcbz(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int a = inst.RA, b = inst.RB;

  gpr.Lock(ARM64Reg::W1, ARM64Reg::W30);
  if (!jo.fastmem)
    gpr.Lock(ARM64Reg::W0);

  Common::ScopeGuard register_guard([&] {
    gpr.Unlock(ARM64Reg::W1, ARM64Reg::W30);
    if (!jo.fastmem)
      gpr.Unlock(ARM64Reg::W0);
  });

  constexpr ARM64Reg addr_reg = ARM64Reg::W1;
  constexpr ARM64Reg temp_reg = ARM64Reg::W30;

  // HACK: Don't clear any memory in the [0x8000'0000, 0x8000'8000) region.
  FixupBranch end_dcbz_hack;
  bool using_dcbz_hack = false;
  const auto emit_low_dcbz_hack = [&](ARM64Reg reg) {
    if (m_low_dcbz_hack)
    {
      CMPI2R(reg, 0x8000'8000, temp_reg);
      end_dcbz_hack = B(CCFlags::CC_LT);
      using_dcbz_hack = true;
    }
  };

  if (a)
  {
    bool is_imm_a, is_imm_b;
    is_imm_a = gpr.IsImm(a);
    is_imm_b = gpr.IsImm(b);
    if (is_imm_a && is_imm_b)
    {
      // full imm_addr
      u32 imm_addr = gpr.GetImm(b) + gpr.GetImm(a);
      if (m_low_dcbz_hack && imm_addr >= 0x8000'0000 && imm_addr < 0x8000'8000)
        return;
      MOVI2R(addr_reg, imm_addr & ~31);
    }
    else if (is_imm_a || is_imm_b)
    {
      // Only one register is an immediate
      ARM64Reg base = is_imm_a ? gpr.R(b) : gpr.R(a);
      u32 imm_offset = is_imm_a ? gpr.GetImm(a) : gpr.GetImm(b);
      ADDI2R(addr_reg, base, imm_offset, addr_reg);
      emit_low_dcbz_hack(addr_reg);
      AND(addr_reg, addr_reg, LogicalImm(~31, GPRSize::B32));
    }
    else
    {
      // Both are registers
      ADD(addr_reg, gpr.R(a), gpr.R(b));
      emit_low_dcbz_hack(addr_reg);
      AND(addr_reg, addr_reg, LogicalImm(~31, GPRSize::B32));
    }
  }
  else
  {
    // RA isn't used, only RB
    if (gpr.IsImm(b))
    {
      u32 imm_addr = gpr.GetImm(b);
      if (m_low_dcbz_hack && imm_addr >= 0x8000'0000 && imm_addr < 0x8000'8000)
        return;
      MOVI2R(addr_reg, imm_addr & ~31);
    }
    else
    {
      emit_low_dcbz_hack(gpr.R(b));
      AND(addr_reg, gpr.R(b), LogicalImm(~31, GPRSize::B32));
    }
  }

  BitSet32 gprs_to_push = gpr.GetCallerSavedUsed();
  BitSet32 fprs_to_push = fpr.GetCallerSavedUsed();
  gprs_to_push[DecodeReg(ARM64Reg::W1)] = false;
  if (!jo.fastmem)
    gprs_to_push[DecodeReg(ARM64Reg::W0)] = false;

  EmitBackpatchRoutine(BackPatchInfo::FLAG_ZERO_256, MemAccessMode::Auto, ARM64Reg::W1,
                       EncodeRegTo64(addr_reg), gprs_to_push, fprs_to_push);

  if (using_dcbz_hack)
    SetJumpTarget(end_dcbz_hack);
}

// sync, lwsync and eieio are all the interpreter's full fence
void JitArm64::sync(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  DMB(BarrierType::ISH);
}

void JitArm64::ComputeIndexedAddress(ARM64Reg addr_reg, u32 a, u32 b)
{
  if (a == 0)
  {
    if (gpr.IsImm(b))
      MOVI2R(addr_reg, gpr.GetImm(b));
    else
      MOV(addr_reg, gpr.R(b));
  }
  else if (gpr.IsImm(a) && gpr.IsImm(b))
  {
    MOVI2R(addr_reg, gpr.GetImm(a) + gpr.GetImm(b));
  }
  else if (gpr.IsImm(a))
  {
    ADDI2R(addr_reg, gpr.R(b), gpr.GetImm(a), addr_reg);
  }
  else if (gpr.IsImm(b))
  {
    ADDI2R(addr_reg, gpr.R(a), gpr.GetImm(b), addr_reg);
  }
  else
  {
    ADD(addr_reg, gpr.R(a), gpr.R(b));
  }
}

void JitArm64::lwarx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  const u32 a = inst.RA, b = inst.RB, d = inst.RD;

  gpr.Lock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W30);

  ComputeIndexedAddress(ARM64Reg::W1, a, b);
  ExitIfMisalignedMultiple(ARM64Reg::W1);

  gpr.BindToRegister(d, false, false);
  const ARM64Reg dest_reg = gpr.R(d);

  BitSet32 regs_in_use = gpr.GetCallerSavedUsed();
  const BitSet32 fprs_in_use = fpr.GetCallerSavedUsed();
  // Keep W1 (EA) preserved across slow-path ReadFromJit; W0 is overwritten by the return value.
  regs_in_use[DecodeReg(ARM64Reg::W0)] = false;
  if (!jo.memcheck)
    regs_in_use[DecodeReg(dest_reg)] = false;

  EmitBackpatchRoutine(BackPatchInfo::FLAG_LOAD | BackPatchInfo::FLAG_SIZE_32, MemAccessMode::Auto,
                       dest_reg, ARM64Reg::X1, regs_in_use, fprs_in_use);

  gpr.BindToRegister(d, false, true);

  STR(IndexType::Unsigned, ARM64Reg::W1, PPC_REG, PPCSTATE_OFF(reserve_address));
  REV32(ARM64Reg::W0, dest_reg);
  STR(IndexType::Unsigned, ARM64Reg::W0, PPC_REG, PPCSTATE_OFF(reserve_value));
  MOVI2R(ARM64Reg::W0, 1);
  STRB(IndexType::Unsigned, ARM64Reg::W0, PPC_REG, PPCSTATE_OFF(reserve));

  gpr.Unlock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W30);
}

void JitArm64::stwcxd(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  const u32 a = inst.RA, b = inst.RB, s = inst.RS;

  gpr.Lock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W4, ARM64Reg::W30);

  ComputeIndexedAddress(ARM64Reg::W1, a, b);
  ExitIfMisalignedMultiple(ARM64Reg::W1);

  if (gpr.IsImm(s))
  {
    const u32 desired = std::byteswap(gpr.GetImm(s));
    if (desired == 0)
      MOV(ARM64Reg::W3, ARM64Reg::WZR);
    else
      MOVI2R(ARM64Reg::W3, desired);
  }
  else
  {
    REV32(ARM64Reg::W3, gpr.R(s));
  }

  LDRB(IndexType::Unsigned, ARM64Reg::W0, PPC_REG, PPCSTATE_OFF(reserve));
  FixupBranch no_reserve = CBZ(ARM64Reg::W0);
  LDR(IndexType::Unsigned, ARM64Reg::W2, PPC_REG, PPCSTATE_OFF(reserve_address));
  CMP(ARM64Reg::W1, ARM64Reg::W2);
  FixupBranch addr_mismatch = B(CC_NEQ);

  LDR(IndexType::Unsigned, ARM64Reg::W2, PPC_REG, PPCSTATE_OFF(reserve_value));

  BitSet32 regs_in_use = gpr.GetCallerSavedUsed();
  const BitSet32 fprs_in_use = fpr.GetCallerSavedUsed();
  regs_in_use[DecodeReg(ARM64Reg::W0)] = false;
  regs_in_use[DecodeReg(ARM64Reg::W1)] = false;
  regs_in_use[DecodeReg(ARM64Reg::W2)] = false;
  regs_in_use[DecodeReg(ARM64Reg::W3)] = false;
  regs_in_use[DecodeReg(ARM64Reg::W4)] = false;

  const auto emit_slow_cas = [&](bool is_subroutine) {
    const ARM64Reg temp_fpr = fprs_in_use[0] ? ARM64Reg::INVALID_REG : ARM64Reg::Q0;
    const BitSet32 early = is_subroutine ? BitSet32{30} : BitSet32{};
    BitSet32 rest = regs_in_use & ~early;
    if (!is_subroutine)
      rest[DecodeReg(ARM64Reg::W30)] = false;
    ABI_PushRegisters(early);
    ABI_PushRegisters(rest);
    m_float_emit.ABI_PushRegisters(fprs_in_use, ARM64Reg::X30);

    FlushPPCStateBeforeSlowAccess(ARM64Reg::W4, temp_fpr);
    ABI_CallFunction(&PowerPC::CompareAndSwapRaw32FromJit, &m_mmu, ARM64Reg::W1, ARM64Reg::W2,
                     ARM64Reg::W3);

    m_float_emit.ABI_PopRegisters(fprs_in_use, ARM64Reg::X30);
    ABI_PopRegisters(rest);
    if (jo.memcheck)
    {
      const u64 early_push_size = Common::AlignUp(early.Count(), 2) * 8;
      WriteConditionalExceptionExit(EXCEPTION_DSI, ARM64Reg::W1, temp_fpr, early_push_size);
    }
    ABI_PopRegisters(early);
    if (is_subroutine)
      RET(ARM64Reg::X30);
  };

  if (jo.fastmem && !m_accurate_cpu_cache_enabled)
  {
    u8* const fast_access_start = GetWritableCodePtr();
    ADD(ARM64Reg::X30, MEM_REG, ARM64Reg::X1);
    const u8* const cas_loop = GetCodePtr();
    // Upstream Arm64Emitter swaps Rn and Rt in EncodeLoadStoreExcInst while checking Is64Bit on
    // the first non-status arg; W30/X4 and W30/X3 encode 32-bit ldaxr w4,[x30] and stlxr w4,w3,[x30].
    LDAXR(ARM64Reg::W30, ARM64Reg::X4);
    CMP(ARM64Reg::W4, ARM64Reg::W2);
    FixupBranch neq = B(CC_NEQ);
    STLXR(ARM64Reg::W4, ARM64Reg::W30, ARM64Reg::X3);
    CBNZ(ARM64Reg::W4, cas_loop);
    MOVI2R(ARM64Reg::W0, 1);
    FixupBranch cas_done = B();
    SetJumpTarget(neq);
    CLREX();
    MOV(ARM64Reg::W0, ARM64Reg::WZR);
    SetJumpTarget(cas_done);
    u8* const fast_access_end = GetWritableCodePtr();

    SwitchToFarCode();
    m_fault_to_handler_temp.push_back({
        .fast_access_start = fast_access_start,
        .fast_access_end = fast_access_end,
        .slow_access_code = GetCodePtr(),
    });
    emit_slow_cas(true);
    SwitchToNearCode();
  }
  else
  {
    emit_slow_cas(false);
  }

  FixupBranch store_done = B();
  SetJumpTarget(no_reserve);
  SetJumpTarget(addr_mismatch);
  MOV(ARM64Reg::W0, ARM64Reg::WZR);
  SetJumpTarget(store_done);

  STRB(IndexType::Unsigned, ARM64Reg::WZR, PPC_REG, PPCSTATE_OFF(reserve));

  gpr.BindCRToRegister(0, false);
  const ARM64Reg cr0 = gpr.CR(0);
  MOVI2R(cr0, 0x8000'0001'0000'0000ULL);
  EOR(ARM64Reg::W0, ARM64Reg::W0, LogicalImm(1, GPRSize::B32));
  ORR(cr0, cr0, ARM64Reg::X0);
  LDRB(IndexType::Unsigned, ARM64Reg::W1, PPC_REG, PPCSTATE_OFF(xer_so_ov));
  UBFX(ARM64Reg::W1, ARM64Reg::W1, 1, 1);
  ORR(cr0, cr0, ARM64Reg::X1, ArithOption(ARM64Reg::X1, ShiftType::LSL, PowerPC::CR_EMU_SO_BIT));

  gpr.Unlock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W4, ARM64Reg::W30);
}

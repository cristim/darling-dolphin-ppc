// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

// TODO(ector): Tons of pshufb optimization of the loads/stores, for SSSE3+, possibly SSE4, only.
// Should give a very noticeable speed boost to paired single heavy code.

#include "Core/PowerPC/Jit64/Jit.h"

#include "Common/Assert.h"
#include "Common/BitSet.h"
#include "Common/CPUDetect.h"
#include "Common/CommonTypes.h"
#include "Common/MsgHandler.h"
#include "Common/x64ABI.h"
#include "Common/x64Emitter.h"

#include "Core/PowerPC/Jit64/RegCache/JitRegCache.h"
#include "Core/PowerPC/Jit64Common/Jit64PowerPCState.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PowerPC.h"

using namespace Gen;

void Jit64::lXXx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int a = inst.RA, b = inst.RB, d = inst.RD;

  // Skip disabled JIT instructions
  FALLBACK_IF(bJITLoadStorelbzxOff && (inst.OPCD == 31) && (inst.SUBOP10 == 87));
  FALLBACK_IF(bJITLoadStorelXzOff && ((inst.OPCD == 34) || (inst.OPCD == 40) || (inst.OPCD == 32)));
  FALLBACK_IF(bJITLoadStorelwzOff && (inst.OPCD == 32));

  // An update form with rA = 0 or rA = rD is invalid; the interpreter defines what it does, with
  // or without an offset
  const bool update_form = inst.OPCD == 31 ? (inst.SUBOP10 & 0x20) != 0 : (inst.OPCD & 1) != 0;
  FALLBACK_IF(update_form && (a == 0 || a == d));

  // Determine memory access size and sign extend
  int accessSize = 0;
  bool signExtend = false;
  bool byte_reversed = false;
  switch (inst.OPCD)
  {
  case 32:  // lwz
  case 33:  // lwzu
    accessSize = 32;
    signExtend = false;
    break;

  case 34:  // lbz
  case 35:  // lbzu
    accessSize = 8;
    signExtend = false;
    break;

  case 40:  // lhz
  case 41:  // lhzu
    accessSize = 16;
    signExtend = false;
    break;

  case 42:  // lha
  case 43:  // lhau
    accessSize = 16;
    signExtend = true;
    break;

  case 31:
    switch (inst.SUBOP10)
    {
    case 534:  // lwbrx
      byte_reversed = true;
      [[fallthrough]];
    case 23:  // lwzx
    case 55:  // lwzux
      accessSize = 32;
      signExtend = false;
      break;

    case 87:   // lbzx
    case 119:  // lbzux
      accessSize = 8;
      signExtend = false;
      break;
    case 790:  // lhbrx
      byte_reversed = true;
      [[fallthrough]];
    case 279:  // lhzx
    case 311:  // lhzux
      accessSize = 16;
      signExtend = false;
      break;

    case 343:  // lhax
    case 375:  // lhaux
      accessSize = 16;
      signExtend = true;
      break;

    default:
      PanicAlertFmt("Invalid instruction");
    }
    break;

  default:
    PanicAlertFmt("Invalid instruction");
  }

  // PowerPC has no 8-bit sign extended load, but x86 does, so merge extsb with the load if we find
  // it.
  if (CanMergeNextInstructions(1) && accessSize == 8 && js.op[1].inst.OPCD == 31 &&
      js.op[1].inst.SUBOP10 == 954 && js.op[1].inst.RS == inst.RD && js.op[1].inst.RA == inst.RD &&
      !js.op[1].inst.Rc)
  {
    js.downcountAmount++;
    js.skipInstructions = 1;
    signExtend = true;
  }

  // Determine whether this instruction updates inst.RA
  bool update;
  if (inst.OPCD == 31)
    update = ((inst.SUBOP10 & 0x20) != 0) && (!gpr.IsImm(b) || gpr.Imm32(b) != 0);
  else
    update = ((inst.OPCD & 1) != 0) && inst.SIMM_16 != 0;

  // Determine whether this instruction indexes with inst.RB
  const bool indexed = inst.OPCD == 31;

  bool storeAddress = false;
  s32 loadOffset = 0;

  // Prepare result
  RCX64Reg Rd = jo.memcheck ? gpr.RevertableBind(d, RCMode::Write) : gpr.Bind(d, RCMode::Write);

  // Prepare address operand
  RCOpArg opAddress;
  if (!update && !a)
  {
    if (indexed)
    {
      opAddress = gpr.BindOrImm(b, RCMode::Read);
    }
    else
    {
      opAddress = RCOpArg::Imm32((u32)(s32)inst.SIMM_16);
    }
  }
  else
  {
    if (!indexed && gpr.IsImm(a) && !jo.memcheck)
    {
      u32 val = gpr.Imm32(a) + inst.SIMM_16;
      opAddress = RCOpArg::Imm32(val);
      if (update)
        gpr.SetImmediate32(a, val);
    }
    else if (indexed && gpr.IsImm(a) && gpr.IsImm(b) && !jo.memcheck)
    {
      u32 val = gpr.Imm32(a) + gpr.Imm32(b);
      opAddress = RCOpArg::Imm32(val);
      if (update)
        gpr.SetImmediate32(a, val);
    }
    else
    {
      // If we're using reg+reg mode and b is an immediate, pretend we're using constant offset mode
      const bool use_constant_offset = !indexed || gpr.IsImm(b);

      s32 offset = 0;
      if (use_constant_offset)
        offset = indexed ? gpr.SImm32(b) : (s32)inst.SIMM_16;

      RCOpArg Rb = use_constant_offset ? RCOpArg{} : gpr.Use(b, RCMode::Read);

      // Depending on whether we have an immediate and/or update, find the optimum way to calculate
      // the load address.
      if ((update || use_constant_offset) && !jo.memcheck)
      {
        opAddress = gpr.Bind(a, update ? RCMode::ReadWrite : RCMode::Read);
        RegCache::Realize(opAddress, Rb);

        if (!use_constant_offset)
          ADD(32, opAddress, Rb);
        else if (update)
          ADD(32, opAddress, Imm32((u32)offset));
        else
          loadOffset = offset;
      }
      else
      {
        storeAddress = true;
        // In this case we need an extra temporary register.
        opAddress = RCOpArg::R(RSCRATCH2);
        RCOpArg Ra = gpr.Use(a, RCMode::Read);
        RegCache::Realize(opAddress, Ra, Rb);

        if (use_constant_offset)
          MOV_sum(32, RSCRATCH2, Ra, Imm32((u32)offset));
        else
          MOV_sum(32, RSCRATCH2, Ra, Rb);
      }
    }
  }

  RCX64Reg Ra = (update && storeAddress) ? gpr.Bind(a, RCMode::ReadWrite) : RCX64Reg{};
  RegCache::Realize(opAddress, Ra, Rd);

  BitSet32 registersInUse = CallerSavedRegistersInUse();
  // We need to save the (usually scratch) address register for the update.
  if (update && storeAddress)
    registersInUse[RSCRATCH2] = true;

  SafeLoadToReg(Rd, opAddress, accessSize, loadOffset, registersInUse, signExtend);

  if (update && storeAddress)
    MOV(32, Ra, opAddress);

  // TODO: support no-swap in SafeLoadToReg instead
  if (byte_reversed)
    BSWAP(accessSize, Rd);
}

// Zero cache line.
void Jit64::dcbz(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int a = inst.RA;
  int b = inst.RB;

  {
    RCOpArg Ra = a ? gpr.Use(a, RCMode::Read) : RCOpArg::Imm32(0);
    RCOpArg Rb = gpr.Use(b, RCMode::Read);
    RegCache::Realize(Ra, Rb);

    MOV_sum(32, RSCRATCH, Ra, Rb);
    AND(32, R(RSCRATCH), Imm32(~31));
  }

  // Zero out 32 bytes of memory. A host fault is backpatched to a call of ClearDCacheLineFromJit
  // (the line address is in RSCRATCH), which raises the DSI. The stores are unaligned: the base of
  // the guest's memory is the host's choice.
  u8* const backpatch_start = GetWritableCodePtr();
  XORPS(XMM0, R(XMM0));
  MOVUPS(MComplex(RMEM, RSCRATCH, SCALE_1, 0), XMM0);
  MOVUPS(MComplex(RMEM, RSCRATCH, SCALE_1, 16), XMM0);

  TrampolineInfo& info = m_back_patch_info_temp.emplace_back();
  info.start = backpatch_start;
  info.len = static_cast<u16>(GetCodePtr() - backpatch_start);
  info.clearDCacheLine = true;
  info.pc = js.compilerPC;
  info.registersInUse = CallerSavedRegistersInUse();
  info.nonAtomicSwapStoreSrc = INVALID_REG;
  js.fastmemLoadStore = true;
}

void Jit64::stX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int s = inst.RS;
  int a = inst.RA;
  s32 offset = (s32)(s16)inst.SIMM_16;
  bool update = (inst.OPCD & 1) && offset;

  // An update form with rA = 0 is invalid; the interpreter defines what it does
  FALLBACK_IF((inst.OPCD & 1) && !a);

  int accessSize;
  switch (inst.OPCD & ~1)
  {
  case 36:  // stw
    accessSize = 32;
    break;
  case 44:  // sth
    accessSize = 16;
    break;
  case 38:  // stb
    accessSize = 8;
    break;
  default:
    ASSERT_MSG(DYNA_REC, 0, "stX: Invalid access size.");
    return;
  }

  // If we already know the address of the write
  if (!a || gpr.IsImm(a))
  {
    const u32 addr = (a ? gpr.Imm32(a) : 0) + offset;
    const bool exception = [&] {
      RCOpArg Rs = gpr.Use(s, RCMode::Read);
      RegCache::Realize(Rs);
      return WriteToConstAddress(accessSize, Rs, addr, CallerSavedRegistersInUse());
    }();
    if (update)
    {
      if (!jo.memcheck || !exception)
      {
        gpr.SetImmediate32(a, addr);
      }
      else
      {
        RCOpArg Ra = gpr.RevertableBind(a, RCMode::Write);
        RegCache::Realize(Ra);
        MemoryExceptionCheck();
        MOV(32, Ra, Imm32(addr));
      }
    }
  }
  else
  {
    RCX64Reg Ra = gpr.Bind(a, update ? RCMode::ReadWrite : RCMode::Read);
    RCOpArg reg_value;
    if (WriteClobbersRegValue(accessSize, /* swap */ true))
    {
      if (gpr.IsImm(s))
      {
        reg_value = RCOpArg::Imm32(gpr.Imm32(s));
      }
      else
      {
        RCOpArg Rs = gpr.Use(s, RCMode::Read);
        RegCache::Realize(Rs);
        reg_value = RCOpArg::R(RSCRATCH2);
        MOV(32, reg_value, Rs);
      }
    }
    else
    {
      reg_value = gpr.BindOrImm(s, RCMode::Read);
    }
    RegCache::Realize(Ra, reg_value);
    SafeWriteRegToReg(reg_value, Ra, accessSize, offset, CallerSavedRegistersInUse(),
                      SAFE_LOADSTORE_CLOBBER_RSCRATCH_INSTEAD_OF_ADDR);

    if (update)
      ADD(32, Ra, Imm32((u32)offset));
  }
}

void Jit64::stXx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int a = inst.RA, b = inst.RB, s = inst.RS;
  bool update = !!(inst.SUBOP10 & 32);
  bool byte_reverse = !!(inst.SUBOP10 & 512);
  FALLBACK_IF(!a || (update && a == s) || (update && jo.memcheck && a == b));

  int accessSize;
  switch (inst.SUBOP10 & ~32)
  {
  case 151:
  case 662:
    accessSize = 32;
    break;
  case 407:
  case 918:
    accessSize = 16;
    break;
  case 215:
    accessSize = 8;
    break;
  default:
    PanicAlertFmt("stXx: invalid access size");
    accessSize = 0;
    break;
  }

  const bool does_clobber = WriteClobbersRegValue(accessSize, /* swap */ !byte_reverse);

  RCOpArg Ra = update ? gpr.Bind(a, RCMode::ReadWrite) : gpr.Use(a, RCMode::Read);
  RCOpArg Rb = gpr.Use(b, RCMode::Read);
  RCOpArg Rs = does_clobber ?
                   (gpr.IsImm(s) ? RCOpArg::Imm32(gpr.Imm32(s)) : gpr.Use(s, RCMode::Read)) :
                   gpr.BindOrImm(s, RCMode::Read);
  RegCache::Realize(Ra, Rb, Rs);

  MOV_sum(32, RSCRATCH2, Ra, Rb);

  if (!Rs.IsImm() && does_clobber)
  {
    MOV(32, R(RSCRATCH), Rs);
    Rs = RCOpArg::R(RSCRATCH);
  }
  BitSet32 registersInUse = CallerSavedRegistersInUse();
  if (update)
    registersInUse[RSCRATCH2] = true;
  SafeWriteRegToReg(Rs, RSCRATCH2, accessSize, 0, registersInUse,
                    byte_reverse ? SAFE_LOADSTORE_NO_SWAP : 0);

  if (update)
    MOV(32, Ra, R(RSCRATCH2));
}

// lmw and stmw raise an alignment exception, and move nothing, when addr_reg is not a multiple of
// 4. The state is flushed under a fork so the aligned path keeps its register cache.
void Jit64::ExitIfMisalignedMultiple(Gen::X64Reg addr_reg)
{
  TEST(32, R(addr_reg), Imm32(3));
  FixupBranch handle_exception = J_CC(CC_NZ, Jump::Near);
  SwitchToFarCode();
  SetJumpTarget(handle_exception);

  RCForkGuard gpr_guard = gpr.Fork();
  RCForkGuard fpr_guard = fpr.Fork();
  MOV(32, PPCSTATE_SPR(SPR_DAR), R(addr_reg));
  OR(32, PPCSTATE(Exceptions), Imm32(EXCEPTION_ALIGNMENT));
  gpr.Flush();
  fpr.Flush();
  MOV(32, PPCSTATE(pc), Imm32(js.compilerPC));
  WriteExceptionExit();

  SwitchToNearCode();
}

// A few games use these heavily in video codecs.
void Jit64::lmw(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int a = inst.RA, d = inst.RD;

  {
    RCOpArg Ra = a ? gpr.Use(a, RCMode::Read) : RCOpArg::Imm32(0);
    RegCache::Realize(Ra);
    MOV_sum(32, RSCRATCH2, Ra, Imm32((u32)(s32)inst.SIMM_16));
  }
  ExitIfMisalignedMultiple(RSCRATCH2);
  // Flush GPRs before the loop so a DSI on word k leaves r[k..31] in PPCSTATE untouched.
  gpr.Flush();
  for (int i = d; i < 32; i++)
  {
    SafeLoadToReg(RSCRATCH, R(RSCRATCH2), 32, (i - d) * 4,
                  CallerSavedRegistersInUse() | BitSet32{RSCRATCH2}, false);
    MOV(32, PPCSTATE_GPR(i), R(RSCRATCH));
    m_constant_propagation.ClearGPR(i);
  }
}

void Jit64::stmw(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  int a = inst.RA, d = inst.RD;

  {
    RCOpArg Ra = a ? gpr.Use(a, RCMode::Read) : RCOpArg::Imm32(0);
    RegCache::Realize(Ra);
    MOV_sum(32, RSCRATCH2, Ra, Imm32((u32)(s32)inst.SIMM_16));
  }
  ExitIfMisalignedMultiple(RSCRATCH2);
  for (int i = d; i < 32; i++)
  {
    {
      RCOpArg Ri = gpr.Use(i, RCMode::Read);
      RegCache::Realize(Ri);
      if (Ri.IsImm())
      {
        SafeWriteRegToReg(Ri, RSCRATCH2, 32, 0,
                          CallerSavedRegistersInUse() | BitSet32{RSCRATCH2});
      }
      else
      {
        MOV(32, R(RSCRATCH), Ri);
        SafeWriteRegToReg(R(RSCRATCH), RSCRATCH2, 32, 0,
                          CallerSavedRegistersInUse() | BitSet32{RSCRATCH2});
      }
    }
    if (i + 1 < 32)
      ADD(32, R(RSCRATCH2), Imm32(4));
  }
}

// sync, lwsync and eieio are all the interpreter's full fence
void Jit64::sync(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);

  MFENCE();
}

void Jit64::lwarx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);
  FlushCarry();

  const u32 a = inst.RA, b = inst.RB, d = inst.RD;
  {
    RCOpArg Ra = a ? gpr.Use(a, RCMode::Read) : RCOpArg::Imm32(0);
    RCOpArg Rb = gpr.Use(b, RCMode::Read);
    RegCache::Realize(Ra, Rb);
    MOV_sum(32, RSCRATCH2, Ra, Rb);
  }
  ExitIfMisalignedMultiple(RSCRATCH2);

  RCX64Reg Rd = jo.memcheck ? gpr.RevertableBind(d, RCMode::Write) : gpr.Bind(d, RCMode::Write);
  RegCache::Realize(Rd);
  SafeLoadToReg(Rd, R(RSCRATCH2), 32, 0, CallerSavedRegistersInUse() | BitSet32{RSCRATCH2}, false);

  MOV(32, PPCSTATE(reserve_address), R(RSCRATCH2));
  MOV(32, R(RSCRATCH), Rd);
  BSWAP(32, RSCRATCH);
  MOV(32, PPCSTATE(reserve_value), R(RSCRATCH));
  MOV(8, PPCSTATE(reserve), Imm8(1));
}

void Jit64::stwcxd(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreOff);
  FlushCarry();

  const u32 a = inst.RA, b = inst.RB, s = inst.RS;
  {
    RCOpArg Ra = a ? gpr.Use(a, RCMode::Read) : RCOpArg::Imm32(0);
    RCOpArg Rb = gpr.Use(b, RCMode::Read);
    RegCache::Realize(Ra, Rb);
    MOV_sum(32, RSCRATCH, Ra, Rb);
  }
  ExitIfMisalignedMultiple(RSCRATCH);

  {
    RCOpArg Rs = gpr.Use(s, RCMode::Read);
    RegCache::Realize(Rs);
    MOV(32, R(RSCRATCH2), Rs);
    BSWAP(32, RSCRATCH2);
  }

  CMP(8, PPCSTATE(reserve), Imm8(0));
  FixupBranch no_reserve = J_CC(CC_Z, Jump::Near);
  CMP(32, R(RSCRATCH), PPCSTATE(reserve_address));
  FixupBranch addr_mismatch = J_CC(CC_NE, Jump::Near);

  FlushPCBeforeSlowAccess();
  const BitSet32 regs = CallerSavedRegistersInUse();
  ABI_PushRegistersAndAdjustStack(regs, 0);
  MOV(32, R(ABI_PARAM4), R(RSCRATCH2));
  MOV(32, R(ABI_PARAM2), R(RSCRATCH));
  MOV(32, R(ABI_PARAM3), PPCSTATE(reserve_value));
  MOV(64, R(ABI_PARAM1), ImmPtr(&m_mmu));
  ABI_CallFunction(PowerPC::CompareAndSwapRaw32FromJit);
  ABI_PopRegistersAndAdjustStack(regs, 0);

  MemoryExceptionCheck();

  FixupBranch cas_done = J(Jump::Near);
  SetJumpTarget(no_reserve);
  SetJumpTarget(addr_mismatch);
  XOR(32, R(RSCRATCH), R(RSCRATCH));
  SetJumpTarget(cas_done);

  MOV(8, PPCSTATE(reserve), Imm8(0));
  MOVZX(32, 8, RSCRATCH2, PPCSTATE(xer_so_ov));
  SHR(32, R(RSCRATCH2), Imm8(1));
  AND(32, R(RSCRATCH2), Imm8(1));
  SHL(64, R(RSCRATCH2), Imm8(PowerPC::CR_EMU_SO_BIT));
  XOR(32, R(RSCRATCH), Imm8(1));
  OR(64, R(RSCRATCH2), R(RSCRATCH));
  MOV(64, R(RSCRATCH), Imm64(0x8000'0001'0000'0000ULL));
  OR(64, R(RSCRATCH2), R(RSCRATCH));
  MOV(64, PPCSTATE_CR(0), R(RSCRATCH2));
}

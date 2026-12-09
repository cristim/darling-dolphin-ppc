// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/Jit64/Jit.h"

#include "Common/BitSet.h"
#include "Common/CommonTypes.h"
#include "Common/x64Emitter.h"
#include "Core/PowerPC/Jit64/RegCache/JitRegCache.h"
#include "Core/PowerPC/Jit64Common/Jit64Constants.h"

using namespace Gen;

// TODO: Add peephole optimizations for multiple consecutive lfd/lfs/stfd/stfs since they are so
// common,
// and pshufb could help a lot.

void Jit64::EmitAlignedFPEA(int a, int b, s32 imm, bool indexed)
{
  {
    RCOpArg Ra = a ? gpr.Use(a, RCMode::Read) : RCOpArg::Imm32(0);
    if (indexed)
    {
      RCOpArg Rb = gpr.Use(b, RCMode::Read);
      RegCache::Realize(Ra, Rb);
      MOV_sum(32, RSCRATCH2, Ra, Rb);
    }
    else
    {
      RegCache::Realize(Ra);
      MOV_sum(32, RSCRATCH2, Ra, Imm32(static_cast<u32>(imm)));
    }
  }
  ExitIfMisalignedMultiple(RSCRATCH2);
}

void Jit64::lfXXX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreFloatingOff);
  bool indexed = inst.OPCD == 31;
  bool update_form = indexed ? !!(inst.SUBOP10 & 0x20) : !!(inst.OPCD & 1);
  bool update = update_form && (indexed || (inst.SIMM_16 != 0));
  bool single = indexed ? !(inst.SUBOP10 & 0x40) : !(inst.OPCD & 2);

  int d = inst.RD;
  int a = inst.RA;
  int b = inst.RB;

  FALLBACK_IF(update_form && !a);

  EmitAlignedFPEA(a, b, inst.SIMM_16, indexed);

  RCX64Reg Ra_update;
  if (update)
    Ra_update = jo.memcheck ? gpr.RevertableBind(a, RCMode::Write) : gpr.Bind(a, RCMode::Write);
  RCMode Rd_mode = !single ? RCMode::ReadWrite : RCMode::Write;
  RCX64Reg Rd = jo.memcheck && single ? fpr.RevertableBind(d, Rd_mode) : fpr.Bind(d, Rd_mode);
  RegCache::Realize(Ra_update, Rd);
  BitSet32 registersInUse = CallerSavedRegistersInUse();
  if (update)
    registersInUse[RSCRATCH2] = true;
  SafeLoadToReg(RSCRATCH, R(RSCRATCH2), single ? 32 : 64, 0, registersInUse, false);

  if (single)
  {
    ConvertSingleToDouble(Rd, RSCRATCH, true);
  }
  else
  {
    MOVQ_xmm(XMM0, R(RSCRATCH));
    MOVSD(Rd, R(XMM0));
  }
  if (update)
    MOV(32, Ra_update, R(RSCRATCH2));
}

void Jit64::stfXXX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreFloatingOff);
  bool indexed = inst.OPCD == 31;
  bool update_form = indexed ? !!(inst.SUBOP10 & 0x20) : !!(inst.OPCD & 1);
  bool update = update_form && (indexed || (inst.SIMM_16 != 0));
  bool single = indexed ? !(inst.SUBOP10 & 0x40) : !(inst.OPCD & 2);

  int s = inst.RS;
  int a = inst.RA;
  int b = inst.RB;
  s32 imm = (s16)inst.SIMM_16;
  int accessSize = single ? 32 : 64;

  FALLBACK_IF(update_form && !a);

  if (single)
  {
    RCX64Reg Rs = fpr.Bind(s, RCMode::Read);
    RegCache::Realize(Rs);
    MOVAPD(XMM0, Rs);
    CALL(asm_routines.cdts);
  }
  else
  {
    RCOpArg Rs = fpr.Use(s, RCMode::Read);
    RegCache::Realize(Rs);
    if (Rs.IsSimpleReg())
      MOVQ_xmm(R(RSCRATCH), Rs.GetSimpleReg());
    else
      MOV(64, R(RSCRATCH), Rs);
  }

  EmitAlignedFPEA(a, b, imm, indexed);

  RCX64Reg Ra_update;
  if (update)
  {
    Ra_update = jo.memcheck ? gpr.RevertableBind(a, RCMode::Write) : gpr.Bind(a, RCMode::Write);
    RegCache::Realize(Ra_update);
  }

  BitSet32 registersInUse = CallerSavedRegistersInUse();
  // We need to save the (usually scratch) address register for the update.
  if (update)
    registersInUse[RSCRATCH2] = true;

  SafeWriteRegToReg(RSCRATCH, RSCRATCH2, accessSize, 0, registersInUse);

  if (update)
    MOV(32, Ra_update, R(RSCRATCH2));
}

// This one is a little bit weird; it stores the low 32 bits of a double without converting it
void Jit64::stfiwx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITLoadStoreFloatingOff);

  int s = inst.RS;
  int a = inst.RA;
  int b = inst.RB;

  EmitAlignedFPEA(a, b, 0, true);

  {
    RCOpArg Rs = fpr.Use(s, RCMode::Read);
    RegCache::Realize(Rs);
    if (Rs.IsSimpleReg())
      MOVD_xmm(R(RSCRATCH), Rs.GetSimpleReg());
    else
      MOV(32, R(RSCRATCH), Rs);
  }
  SafeWriteRegToReg(RSCRATCH, RSCRATCH2, 32, 0, CallerSavedRegistersInUse());
}

// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/Jit64/Jit.h"

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>

#include "Common/Assert.h"
#include "Common/CPUDetect.h"
#include "Common/CommonTypes.h"
#include "Common/MsgHandler.h"
#include "Common/SmallVector.h"
#include "Common/x64Emitter.h"
#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/Jit64/RegCache/JitRegCache.h"
#include "Core/PowerPC/Jit64Common/Jit64PowerPCState.h"
#include "Core/PowerPC/PPCAnalyst.h"

using namespace Gen;

alignas(16) static const u64 psSignBits[2] = {0x8000000000000000ULL, 0x0000000000000000ULL};
alignas(16) static const u64 psSignBits2[2] = {0x8000000000000000ULL, 0x8000000000000000ULL};
alignas(16) static const u32 psSingleSignBit[4] = {0x80000000, 0, 0, 0};
alignas(16) static const u64 psAbsMask[2] = {0x7FFFFFFFFFFFFFFFULL, 0xFFFFFFFFFFFFFFFFULL};
alignas(16) static const u64 psAbsMask2[2] = {0x7FFFFFFFFFFFFFFFULL, 0x7FFFFFFFFFFFFFFFULL};
alignas(16) static const u64 psGeneratedQNaN[2] = {0x7FF8000000000000ULL, 0x7FF8000000000000ULL};

// We can avoid calculating FPRF if it's not needed; every float operation resets it, so
// if it's going to be clobbered in a future instruction before being read, we can just
// not calculate it.
void Jit64::SetFPRFIfNeeded(const OpArg& input, bool single)
{
  // As far as we know, the games that use this flag only need FPRF for fmul and fmadd, but
  // FPRF is fast enough in JIT that we might as well just enable it for every float instruction
  // if the FPRF flag is set.
  if (!m_fprf)
    return;

  std::optional<FixupBranch> skip;
  if (!js.op->wantsFPRF)
  {
    // A later FL_SET_FPRF op preserves FPRF when VE=1 or ZE=1 traps an exception.
    FlushCarry();
    TEST(32, PPCSTATE(fpscr), Imm32(FPSCR_VE | FPSCR_ZE));
    skip = J_CC(CC_Z, Jump::Near);
  }

  X64Reg xmm = XMM0;
  if (input.IsSimpleReg())
    xmm = input.GetSimpleReg();
  else
    MOVSD(xmm, input);

  SetFPRF(xmm, single);

  if (skip)
    SetJumpTarget(*skip);
}

void Jit64::FinalizeSingleResult(X64Reg output, const OpArg& input, bool packed, bool duplicate)
{
  // Most games don't need these. Zelda requires it though - some platforms get stuck without them.
  if (jo.accurateSinglePrecision)
  {
    if (packed)
    {
      CVTPD2PS(output, input);
      SetFPRFIfNeeded(R(output), true);
      CVTPS2PD(output, R(output));
    }
    else
    {
      CVTSD2SS(output, input);
      SetFPRFIfNeeded(R(output), true);
      CVTSS2SD(output, R(output));
      if (duplicate)
        MOVDDUP(output, R(output));
    }
  }
  else
  {
    if (!input.IsSimpleReg(output))
    {
      if (duplicate)
        MOVDDUP(output, input);
      else
        MOVAPD(output, input);
    }

    SetFPRFIfNeeded(input, false);
  }
}

void Jit64::FinalizeDoubleResult(X64Reg output, const OpArg& input)
{
  if (!input.IsSimpleReg(output))
    MOVSD(output, input);

  SetFPRFIfNeeded(input, false);
}

FixupBranch Jit64::HandleNaNs(UGeckoInstruction inst, X64Reg xmm, X64Reg clobber,
                              std::optional<OpArg> Ra, std::optional<OpArg> Rb,
                              std::optional<OpArg> Rc)
{
  //                      | PowerPC  | x86
  // ---------------------+----------+---------
  // input NaN precedence | 1*3 + 2  | 1*2 + 3
  // generated QNaN       | positive | negative
  //
  // Dragon Ball: Revenge of King Piccolo requires generated NaNs
  // to be positive, so we'll have to handle them manually.

  if (inst.OPCD != 4)
  {
    // not paired-single

    UCOMISD(xmm, R(xmm));
    FixupBranch handle_nan = J_CC(CC_P, Jump::Near);
    SwitchToFarCode();
    SetJumpTarget(handle_nan);

    // If any inputs are NaNs, pick the first NaN of them
    Common::SmallVector<FixupBranch, 3> fixups;
    const auto check_input = [&](const OpArg& Rx) {
      MOVDDUP(xmm, Rx);
      UCOMISD(xmm, R(xmm));
      fixups.push_back(J_CC(CC_P));
    };
    if (Ra)
      check_input(*Ra);
    if (Rb && Ra != Rb)
      check_input(*Rb);
    if (Rc && Ra != Rc && Rb != Rc)
      check_input(*Rc);

    // Otherwise, pick the PPC default NaN (will be finished below)
    XORPD(xmm, R(xmm));

    // Turn SNaNs into QNaNs (or finish writing the PPC default NaN)
    for (FixupBranch fixup : fixups)
      SetJumpTarget(fixup);
    ORPD(xmm, MConst(psGeneratedQNaN));

    FixupBranch done = J(Jump::Near);
    SwitchToNearCode();
    return done;
  }
  else
  {
    // paired-single

    ASSERT(xmm != clobber);

    if (cpu_info.bSSE4_1)
    {
      avx_op(&XEmitter::VCMPPD, &XEmitter::CMPPD, clobber, R(xmm), R(xmm), CMP_UNORD);
      PTEST(clobber, R(clobber));
      FixupBranch handle_nan = J_CC(CC_NZ, Jump::Near);
      SwitchToFarCode();
      SetJumpTarget(handle_nan);

      // Replace NaNs with PPC default NaN
      ASSERT_MSG(DYNA_REC, clobber == XMM0, "BLENDVPD implicitly uses XMM0");
      BLENDVPD(xmm, MConst(psGeneratedQNaN));

      // If any inputs are NaNs, use those instead
      const auto check_input = [&](const OpArg& Rx) {
        avx_op(&XEmitter::VCMPPD, &XEmitter::CMPPD, clobber, Rx, Rx, CMP_UNORD);
        BLENDVPD(xmm, Rx);
      };
      if (Rc)
        check_input(*Rc);
      if (Rb && Rb != Rc)
        check_input(*Rb);
      if (Ra && Ra != Rb && Ra != Rc)
        check_input(*Ra);
    }
    else
    {
      // SSE2 fallback

      RCX64Reg tmp = fpr.Scratch();
      RegCache::Realize(tmp);
      MOVAPD(clobber, R(xmm));
      CMPPD(clobber, R(clobber), CMP_UNORD);
      MOVMSKPD(RSCRATCH, R(clobber));
      TEST(32, R(RSCRATCH), R(RSCRATCH));
      FixupBranch handle_nan = J_CC(CC_NZ, Jump::Near);
      SwitchToFarCode();
      SetJumpTarget(handle_nan);

      // Replace NaNs with PPC default NaN
      MOVAPD(tmp, R(clobber));
      ANDNPD(clobber, R(xmm));
      ANDPD(tmp, MConst(psGeneratedQNaN));
      ORPD(tmp, R(clobber));
      MOVAPD(xmm, tmp);

      // If any inputs are NaNs, use those instead
      const auto check_input = [&](const OpArg& Rx) {
        MOVAPD(clobber, Rx);
        CMPPD(clobber, R(clobber), CMP_ORD);
        MOVAPD(tmp, R(clobber));
        ANDNPD(clobber, Rx);
        ANDPD(xmm, tmp);
        ORPD(xmm, R(clobber));
      };
      if (Rc)
        check_input(*Rc);
      if (Rb && Rb != Rc)
        check_input(*Rb);
      if (Ra && Ra != Rb && Ra != Rc)
        check_input(*Ra);
    }

    // Turn SNaNs into QNaNs
    avx_op(&XEmitter::VCMPPD, &XEmitter::CMPPD, clobber, R(xmm), R(xmm), CMP_UNORD);
    ANDPD(clobber, MConst(psGeneratedQNaN));
    ORPD(xmm, R(clobber));

    FixupBranch done = J(Jump::Near);
    SwitchToNearCode();
    return done;
  }
}

void Jit64::EmitDoubleFiniteGuard(const OpArg& rx, bool nonzero,
                                  Common::SmallVector<FixupBranch, 4>& cold_fixups,
                                  bool load_threshold)
{
  if (load_threshold)
    MOV(64, R(RSCRATCH2), Imm64(0xFFE0000000000000ULL));

  if (rx.IsSimpleReg())
    MOVQ_xmm(R(RSCRATCH), rx.GetSimpleReg());
  else
    MOV(64, R(RSCRATCH), rx);

  SHL(64, R(RSCRATCH), Imm8(1));
  CMP(64, R(RSCRATCH), R(RSCRATCH2));
  cold_fixups.push_back(J_CC(CC_AE, Jump::Near));
  if (nonzero)
  {
    // A zero or denormal exponent: under FPSCR.NI=1 the host (DAZ) reads a denormal as zero too
    SHR(64, R(RSCRATCH), Imm8(53));
    cold_fixups.push_back(J_CC(CC_Z, Jump::Near));
  }
}

const u8* Jit64::EmitDoubleColdFallback(UGeckoInstruction inst,
                                        std::span<const FixupBranch> cold_fixups)
{
  SwitchToFarCode();
  const u8* entry = GetCodePtr();
  for (const FixupBranch& fixup : cold_fixups)
    SetJumpTarget(fixup);

  RCForkGuard gpr_guard = gpr.Fork();
  RCForkGuard fpr_guard = fpr.Fork();

  gpr.Flush(BitSet32(0xFFFFFFFF), RegCache::FlushMode::Full,
            RegCache::IgnoreDiscardedRegisters::Yes);
  fpr.Flush(BitSet32(0xFFFFFFFF), RegCache::FlushMode::Full,
            RegCache::IgnoreDiscardedRegisters::Yes);

  MOV(32, PPCSTATE(pc), Imm32(js.compilerPC));
  MOV(32, PPCSTATE(npc), Imm32(js.compilerPC + 4));

  Interpreter::Instruction instr = Interpreter::GetInterpreterOp(inst);
  ABI_PushRegistersAndAdjustStack({}, 0);
  ABI_CallFunctionPC(instr, &m_context.GetInterpreter(), inst.hex);
  ABI_PopRegistersAndAdjustStack({}, 0);

  CMP(32, PPCSTATE(Exceptions), Imm32(0));
  FixupBranch no_exception = J_CC(CC_Z);
  MOV(32, PPCSTATE(pc), Imm32(js.compilerPC));
  WriteExceptionExit();

  SetJumpTarget(no_exception);
  WriteExit(js.compilerPC + 4);

  SwitchToNearCode();
  return entry;
}

// Non-negative finite inputs pass, and so does -0.0; everything else goes to the cold path.
void Jit64::EmitSqrtInputGuard(const OpArg& rb, Common::SmallVector<FixupBranch, 4>& cold_fixups)
{
  if (rb.IsSimpleReg())
    MOVQ_xmm(R(RSCRATCH), rb.GetSimpleReg());
  else
    MOV(64, R(RSCRATCH), rb);
  MOV(64, R(RSCRATCH2), Imm64(0x7FF0000000000000ULL));
  CMP(64, R(RSCRATCH), R(RSCRATCH2));
  FixupBranch non_neg_finite = J_CC(CC_B);
  SHL(64, R(RSCRATCH), Imm8(1));
  cold_fixups.push_back(J_CC(CC_NZ, Jump::Near));
  SetJumpTarget(non_neg_finite);
}

// Falls back (before any state changes) unless the double result in XMM0 has an exponent field in
// [2, 0x7FD]: field 1 can be a tiny result rounded up to the smallest normal, 0x7FE an overflow
// rounded toward zero. A zero result is native only when it is exact: when two operands cancel
// (add, sub; any other zero sum is an NI flush) or when one of the operands is zero (mul, div, fma).
void Jit64::EmitDoubleResultGuard(const u8* cold_entry, bool operands_cancel,
                                  std::span<const OpArg> zero_operands)
{
  MOVQ_xmm(R(RSCRATCH), XMM0);
  MOV(64, R(RSCRATCH2), R(RSCRATCH));
  SHR(64, R(RSCRATCH), Imm8(52));
  AND(32, R(RSCRATCH), Imm32(0x7FF));
  SUB(32, R(RSCRATCH), Imm8(2));
  CMP(32, R(RSCRATCH), Imm32(0x7FC));
  FixupBranch in_range = J_CC(CC_B, Jump::Near);
  SHL(64, R(RSCRATCH2), Imm8(1));
  FixupBranch zero = J_CC(CC_Z);
  JMP(cold_entry, true);
  SetJumpTarget(zero);
  Common::SmallVector<FixupBranch, 3> exact;
  const auto load_shifted = [&](X64Reg reg, const OpArg& operand) {
    if (operand.IsSimpleReg())
      MOVQ_xmm(R(reg), operand.GetSimpleReg());
    else
      MOV(64, R(reg), operand);
    SHL(64, R(reg), Imm8(1));
  };
  if (operands_cancel)
  {
    load_shifted(RSCRATCH, zero_operands[0]);
    load_shifted(RSCRATCH2, zero_operands[1]);
    CMP(64, R(RSCRATCH), R(RSCRATCH2));
    exact.push_back(J_CC(CC_E, Jump::Near));
  }
  else
  {
    for (const OpArg& operand : zero_operands)
    {
      load_shifted(RSCRATCH, operand);
      exact.push_back(J_CC(CC_Z, Jump::Near));
    }
  }
  JMP(cold_entry, true);
  for (const FixupBranch& fixup : exact)
    SetJumpTarget(fixup);
  SetJumpTarget(in_range);
}

// fadd, fsub, fmul and fdiv. The result is computed into XMM0 and range-checked before fD or FPSCR
// change, so an overflow or underflow runs the interpreter, which sets OX, UX and the rest.
void Jit64::fp_arith_double(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || (jo.div_by_zero_exceptions && inst.SUBOP5 == 18));

  const u32 op5 = inst.SUBOP5;
  const int a = inst.FA;
  const int d = inst.FD;
  const int arg2 = op5 == 25 ? inst.FC : inst.FB;

  FlushCarry();
  Common::SmallVector<FixupBranch, 4> cold_fixups;
  {
    RCOpArg Ra_guard = fpr.Use(a, RCMode::Read);
    RCOpArg Rarg2_guard = fpr.Use(arg2, RCMode::Read);
    RegCache::Realize(Ra_guard, Rarg2_guard);
    const bool is_div = op5 == 18;
    EmitDoubleFiniteGuard(Ra_guard, is_div && a == arg2, cold_fixups, true);
    if (a != arg2)
      EmitDoubleFiniteGuard(Rarg2_guard, is_div, cold_fixups, false);
  }
  const u8* cold_entry = EmitDoubleColdFallback(inst, cold_fixups);

  {
    RCOpArg Ra = fpr.Use(a, RCMode::Read);
    RCOpArg Rarg2 = fpr.Use(arg2, RCMode::Read);
    RegCache::Realize(Ra, Rarg2);

    if (Ra.IsSimpleReg())
      MOVAPD(XMM0, Ra);
    else
      MOVSD(XMM0, Ra);
    switch (op5)
    {
    case 18:
      DIVSD(XMM0, Rarg2);
      break;
    case 20:
      SUBSD(XMM0, Rarg2);
      break;
    case 21:
      ADDSD(XMM0, Rarg2);
      break;
    default:
      MULSD(XMM0, Rarg2);
      break;
    }

    const std::array<OpArg, 2> zero_operands{Ra, Rarg2};
    EmitDoubleResultGuard(cold_entry, op5 == 20 || op5 == 21,
                          std::span(zero_operands).first(op5 == 18 ? 1 : 2));
  }

  // Bind after the last jump to cold_entry: Bind can evict a dirty register, and the cold path
  // stores the FPR state forked before it.
  RCX64Reg Rd = fpr.Bind(d, RCMode::ReadWrite);
  RegCache::Realize(Rd);

  // Interpreter::fmulx clears FI and FR
  if (op5 == 25)
    AND(32, PPCSTATE(fpscr), Imm32(~0x00060000u));
  FinalizeDoubleResult(Rd, R(XMM0));
}

// fmadd, fmsub, fnmadd and fnmsub, checked as fp_arith_double does. A zero result is native only
// when frA or frC is zero (it can then only be frB).
void Jit64::fmadd_double(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);
  FALLBACK_IF(!cpu_info.bFMA);

  const int a = inst.FA;
  const int b = inst.FB;
  const int c = inst.FC;
  const int d = inst.FD;
  const bool subtract = inst.SUBOP5 == 28 || inst.SUBOP5 == 30;  // msub, nmsub
  const bool negate = inst.SUBOP5 == 30 || inst.SUBOP5 == 31;    // nmsub, nmadd

  FlushCarry();
  Common::SmallVector<FixupBranch, 4> cold_fixups;
  {
    RCOpArg Ra_guard = fpr.Use(a, RCMode::Read);
    RCOpArg Rb_guard = fpr.Use(b, RCMode::Read);
    RCOpArg Rc_guard = fpr.Use(c, RCMode::Read);
    RegCache::Realize(Ra_guard, Rb_guard, Rc_guard);
    EmitDoubleFiniteGuard(Ra_guard, false, cold_fixups, true);
    if (b != a)
      EmitDoubleFiniteGuard(Rb_guard, false, cold_fixups, false);
    if (c != a && c != b)
      EmitDoubleFiniteGuard(Rc_guard, false, cold_fixups, false);
  }
  const u8* cold_entry = EmitDoubleColdFallback(inst, cold_fixups);

  {
    RCOpArg Ra = fpr.Use(a, RCMode::Read);
    RCOpArg Rb = fpr.Use(b, RCMode::Read);
    RCOpArg Rc = fpr.Use(c, RCMode::Read);
    RegCache::Realize(Ra, Rb, Rc);

    if (Rc.IsSimpleReg())
      MOVAPD(XMM0, Rc);
    else
      MOVSD(XMM0, Rc);
    if (m_use_fma)
    {
      if (Ra.IsSimpleReg())
        MOVAPD(XMM1, Ra);
      else
        MOVSD(XMM1, Ra);
      if (subtract)
        VFMSUB213SD(XMM0, XMM1, Rb);
      else
        VFMADD213SD(XMM0, XMM1, Rb);
    }
    else
    {
      MULSD(XMM0, Ra);
      if (subtract)
        SUBSD(XMM0, Rb);
      else
        ADDSD(XMM0, Rb);
    }
    // The result is rounded before the negation, which cannot change its exponent
    if (negate)
      XORPD(XMM0, MConst(psSignBits));

    const std::array<OpArg, 2> zero_operands{Ra, Rc};
    EmitDoubleResultGuard(cold_entry, false, zero_operands);
  }

  // Bind after the last jump to cold_entry (see fp_arith_double)
  RCX64Reg Rd = fpr.Bind(d, RCMode::ReadWrite);
  RegCache::Realize(Rd);
  FinalizeDoubleResult(Rd, R(XMM0));
}

void Jit64::fp_arith(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || (jo.div_by_zero_exceptions && inst.SUBOP5 == 18));

  int a = inst.FA;
  int b = inst.FB;
  int c = inst.FC;
  int d = inst.FD;
  int arg2 = inst.SUBOP5 == 25 ? c : b;

  bool single = inst.OPCD == 4 || inst.OPCD == 59;
  // If both the inputs are known to have identical top and bottom halves, we can skip the MOVDDUP
  // at the end by using packed arithmetic instead.
  bool packed = inst.OPCD == 4 ||
                (inst.OPCD == 59 && js.op->fprIsDuplicated[a] && js.op->fprIsDuplicated[arg2]);
  // Packed divides are slower than scalar divides on basically all x86, so this optimization isn't
  // worth it in that case.
  // Atoms (and a few really old CPUs) are also slower on packed operations than scalar ones.
  if (inst.OPCD == 59 && (inst.SUBOP5 == 18 || cpu_info.bAtom))
    packed = false;

  void (XEmitter::*avxOp)(X64Reg, X64Reg, const OpArg&) = nullptr;
  void (XEmitter::*sseOp)(X64Reg, const OpArg&) = nullptr;
  bool reversible = false;
  bool round_rhs = false;
  bool preserve_inputs = false;
  switch (inst.SUBOP5)
  {
  case 18:
    preserve_inputs = m_accurate_nans;
    avxOp = packed ? &XEmitter::VDIVPD : &XEmitter::VDIVSD;
    sseOp = packed ? &XEmitter::DIVPD : &XEmitter::DIVSD;
    break;
  case 20:
    avxOp = packed ? &XEmitter::VSUBPD : &XEmitter::VSUBSD;
    sseOp = packed ? &XEmitter::SUBPD : &XEmitter::SUBSD;
    break;
  case 21:
    reversible = !m_accurate_nans;
    avxOp = packed ? &XEmitter::VADDPD : &XEmitter::VADDSD;
    sseOp = packed ? &XEmitter::ADDPD : &XEmitter::ADDSD;
    break;
  case 25:
    reversible = true;
    round_rhs = single && !js.op->fprIsSingle[c];
    preserve_inputs = m_accurate_nans;
    avxOp = packed ? &XEmitter::VMULPD : &XEmitter::VMULSD;
    sseOp = packed ? &XEmitter::MULPD : &XEmitter::MULSD;
    break;
  default:
    ASSERT_MSG(DYNA_REC, 0, "fp_arith WTF!!!");
  }

  RCX64Reg Rd = fpr.Bind(d, !single ? RCMode::ReadWrite : RCMode::Write);
  RCOpArg Ra = fpr.Use(a, RCMode::Read);
  RCOpArg Rarg2 = fpr.Use(arg2, RCMode::Read);
  RegCache::Realize(Rd, Ra, Rarg2);

  X64Reg dest = X64Reg(Rd);
  if (preserve_inputs && (a == d || arg2 == d))
    dest = XMM1;
  if (round_rhs)
  {
    if (a == d && !preserve_inputs)
    {
      Force25BitPrecision(XMM0, Rarg2, XMM1);
      (this->*sseOp)(Rd, R(XMM0));
    }
    else
    {
      Force25BitPrecision(dest, Rarg2, XMM0);
      (this->*sseOp)(dest, Ra);
    }
  }
  else
  {
    if (Ra.IsSimpleReg(dest))
    {
      (this->*sseOp)(dest, Rarg2);
    }
    else if (reversible && Rarg2.IsSimpleReg(dest))
    {
      (this->*sseOp)(dest, Ra);
    }
    else if (cpu_info.bAVX && Ra.IsSimpleReg())
    {
      if (!single)
        dest = XMM1;
      (this->*avxOp)(dest, Ra.GetSimpleReg(), Rarg2);
    }
    else if (cpu_info.bAVX && reversible && Rarg2.IsSimpleReg())
    {
      if (!single)
        dest = XMM1;
      (this->*avxOp)(dest, Rarg2.GetSimpleReg(), Ra);
    }
    else
    {
      if (!single || Rarg2.IsSimpleReg(dest))
        dest = XMM1;

      if (packed)
        MOVAPD(dest, Ra);
      else
        MOVSD(dest, Ra);
      (this->*sseOp)(dest, a == arg2 ? R(dest) : Rarg2);
    }
  }

  if (m_accurate_nans)
  {
    std::optional<FixupBranch> handled_nans;
    switch (inst.SUBOP5)
    {
    case 18:
      handled_nans = HandleNaNs(inst, dest, XMM0, Ra, Rarg2, std::nullopt);
      break;
    case 25:
      handled_nans = HandleNaNs(inst, dest, XMM0, Ra, std::nullopt, Rarg2);
      break;
    }

    if (handled_nans)
      SetJumpTarget(*handled_nans);
  }

  if (single)
    FinalizeSingleResult(Rd, R(dest), packed, true);
  else
    FinalizeDoubleResult(Rd, R(dest));
}

void Jit64::fsqrtx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  const int b = inst.FB;
  const int d = inst.FD;

  FlushCarry();
  Common::SmallVector<FixupBranch, 4> cold_fixups;
  {
    RCOpArg Rb_guard = fpr.Use(b, RCMode::Read);
    RegCache::Realize(Rb_guard);
    EmitSqrtInputGuard(Rb_guard, cold_fixups);
  }
  EmitDoubleColdFallback(inst, cold_fixups);

  RCX64Reg Rd = fpr.Bind(d, RCMode::ReadWrite);
  RCOpArg Rb = fpr.Use(b, RCMode::Read);
  RegCache::Realize(Rd, Rb);

  if (cpu_info.bAVX)
    VSQRTSD(Rd, Rd, Rb);
  else
    SQRTSD(Rd, Rb);
  FinalizeDoubleResult(Rd, Rd);
}

// Single-precision arithmetic computes in double and rounds once to single, as the interpreter
// does. The cold path takes inputs that are not finite, results that are not zero or comfortably
// inside the normal single range (overflow, underflow, NI flushing, NaN, hence also x/0 and 0/0),
// and fused results on a double-rounding tie, which the interpreter corrects with an
// error-free transformation.
void Jit64::fp_arith_single(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || (jo.div_by_zero_exceptions && inst.SUBOP5 == 18));

  const u32 op5 = inst.SUBOP5;
  const bool is_sqrt = op5 == 22;
  const bool use_a = !is_sqrt;
  const bool use_b = op5 != 25;
  const bool use_c = op5 >= 25;
  const bool fma = op5 >= 28;
  FALLBACK_IF(fma && !cpu_info.bFMA);

  const int a = inst.FA;
  const int b = inst.FB;
  const int c = inst.FC;
  const int d = inst.FD;

  FlushCarry();
  Common::SmallVector<FixupBranch, 4> cold_fixups;
  {
    RCOpArg Ra_guard = use_a ? fpr.Use(a, RCMode::Read) : RCOpArg();
    RCOpArg Rb_guard = use_b ? fpr.Use(b, RCMode::Read) : RCOpArg();
    RCOpArg Rc_guard = use_c ? fpr.Use(c, RCMode::Read) : RCOpArg();
    RegCache::Realize(Ra_guard, Rb_guard, Rc_guard);
    if (is_sqrt)
    {
      EmitSqrtInputGuard(Rb_guard, cold_fixups);
    }
    else
    {
      // A zero or denormal divisor (zero under NI=1) is for the interpreter
      EmitDoubleFiniteGuard(Ra_guard, op5 == 18 && a == b, cold_fixups, true);
      if (use_b && b != a)
        EmitDoubleFiniteGuard(Rb_guard, op5 == 18, cold_fixups, false);
      if (use_c && c != a && c != b)
        EmitDoubleFiniteGuard(Rc_guard, false, cold_fixups, false);
    }
    if (use_c)
    {
      // The interpreter rounds a denormal frC to 25 bits differently from the host sequence.
      if (Rc_guard.IsSimpleReg())
        MOVQ_xmm(R(RSCRATCH), Rc_guard.GetSimpleReg());
      else
        MOV(64, R(RSCRATCH), Rc_guard);
      SHL(64, R(RSCRATCH), Imm8(1));
      SUB(64, R(RSCRATCH), Imm8(1));
      MOV(64, R(RSCRATCH2), Imm64((u64{1} << 53) - 1));
      CMP(64, R(RSCRATCH), R(RSCRATCH2));
      cold_fixups.push_back(J_CC(CC_B, Jump::Near));
    }
  }
  const u8* cold_entry = EmitDoubleColdFallback(inst, cold_fixups);

  {
    RCOpArg Ra = use_a ? fpr.Use(a, RCMode::Read) : RCOpArg();
    RCOpArg Rb = use_b ? fpr.Use(b, RCMode::Read) : RCOpArg();
    RCOpArg Rc = use_c ? fpr.Use(c, RCMode::Read) : RCOpArg();
    RegCache::Realize(Ra, Rb, Rc);

    const auto load_xmm1_a = [&] {
      if (Ra.IsSimpleReg())
        MOVAPD(XMM1, Ra);
      else
        MOVSD(XMM1, Ra);
    };

    if (use_c)
    {
      Force25BitPrecision(XMM0, Rc, XMM1);
    }
    else if (!is_sqrt)
    {
      if (Ra.IsSimpleReg())
        MOVAPD(XMM0, Ra);
      else
        MOVSD(XMM0, Ra);
    }

    switch (op5)
    {
    case 18:
      DIVSD(XMM0, Rb);
      break;
    case 20:
      SUBSD(XMM0, Rb);
      break;
    case 21:
      ADDSD(XMM0, Rb);
      break;
    case 22:
      SQRTSD(XMM0, Rb);
      break;
    case 25:
      MULSD(XMM0, Ra);
      break;
    case 28:
    case 30:
      load_xmm1_a();
      VFMSUB213SD(XMM0, XMM1, Rb);
      break;
    default:
      load_xmm1_a();
      VFMADD213SD(XMM0, XMM1, Rb);
      break;
    }
  }

  MOVQ_xmm(R(RSCRATCH), XMM0);
  if (fma)
  {
    MOV(32, R(RSCRATCH2), R(RSCRATCH));
    AND(32, R(RSCRATCH2), Imm32(0x1FFFFFFF));
    CMP(32, R(RSCRATCH2), Imm32(0x10000000));
    J_CC(CC_E, cold_entry);
  }
  constexpr u64 min_exp = u64{1023 - 126} << 53;
  constexpr u64 max_exp = u64{1023 + 127} << 53;
  SHL(64, R(RSCRATCH), Imm8(1));
  FixupBranch zero = J_CC(CC_Z);
  MOV(64, R(RSCRATCH2), Imm64(min_exp));
  SUB(64, R(RSCRATCH), R(RSCRATCH2));
  MOV(64, R(RSCRATCH2), Imm64(max_exp - min_exp));
  CMP(64, R(RSCRATCH), R(RSCRATCH2));
  J_CC(CC_AE, cold_entry);
  SetJumpTarget(zero);

  // Bind after the last jump to cold_entry: Bind can evict a dirty register, and the cold path
  // stores the FPR state forked before it.
  RCX64Reg Rd = fpr.Bind(d, RCMode::Write);
  RegCache::Realize(Rd);

  // Interpreter::fmulsx clears FI and FR; fmaddsx also sets FI when rounding to single changed
  // the value.
  if (op5 == 25 || op5 == 29)
    AND(32, PPCSTATE(fpscr), Imm32(~0x00060000u));

  CVTSD2SS(Rd, R(XMM0));
  if (op5 == 29)
  {
    CVTSS2SD(XMM1, R(Rd));
    UCOMISD(XMM0, R(XMM1));
    FixupBranch exact = J_CC(CC_E);
    OR(32, PPCSTATE(fpscr), Imm32(0x00020000));
    SetJumpTarget(exact);
  }
  if (op5 >= 30)
    XORPS(Rd, MConst(psSingleSignBit));
  SetFPRFIfNeeded(R(Rd), true);
  CVTSS2SD(Rd, R(Rd));
  MOVDDUP(Rd, R(Rd));
}

void Jit64::fmaddXX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  // We would like to emulate FMA instructions accurately without rounding error if possible, but
  // unfortunately, emulating FMA in software is just too slow on CPUs that are too old to have FMA
  // instructions, so we have the Config::SESSION_USE_FMA setting to determine whether we should
  // emulate FMA instructions accurately or by a performing a multiply followed by a separate add.
  //
  // Why have a setting instead of just checking cpu_info.bFMA, you might wonder? Because for
  // netplay and TAS, it's important that everyone gets exactly the same results. The setting
  // is not user configurable - Dolphin automatically sets it based on what is supported by the
  // CPUs of everyone in the netplay room (or when not using netplay, simply the system's CPU).
  //
  // There is one circumstance where the software FMA path does get used: when an input recording
  // is created on a CPU that has FMA instructions and then gets played back on a CPU that doesn't.
  // (Or if the user just really wants to override the setting and knows how to do so.)
  const bool use_fma = m_use_fma;
  const bool software_fma = use_fma && !cpu_info.bFMA;

  const int a = inst.FA;
  const int b = inst.FB;
  const int c = inst.FC;
  const int d = inst.FD;

  const bool accurate_nans = m_accurate_nans;
  const bool subtract = inst.SUBOP5 == 28 || inst.SUBOP5 == 30;  // msub, nmsub
  const bool negate = inst.SUBOP5 == 30 || inst.SUBOP5 == 31;    // nmsub, nmadd
  const bool madds0 = inst.SUBOP5 == 14;
  const bool madds1 = inst.SUBOP5 == 15;
  const bool single = inst.OPCD == 4 || inst.OPCD == 59;
  const bool round_input = single && !js.op->fprIsSingle[c];

  const bool error_free_transformation = single && m_accurate_fmadds;
  const bool packed =
      inst.OPCD == 4 ||
      (!cpu_info.bAtom && !software_fma && !error_free_transformation && single &&
       js.op->fprIsDuplicated[a] && js.op->fprIsDuplicated[b] && js.op->fprIsDuplicated[c]);

  const bool want_rc_rounded =
      (error_free_transformation || (software_fma && packed)) && round_input;
  const bool error_free_transformation_wants_rc_duplicated =
      (error_free_transformation && !want_rc_rounded) && (madds0 || madds1);
  const bool accurate_nans_wants_rc_duplicated = accurate_nans && (madds0 || madds1);
  const bool want_rc_duplicated =
      error_free_transformation_wants_rc_duplicated || accurate_nans_wants_rc_duplicated;

  const bool preserve_d_due_to_a_or_b =
      (accurate_nans || error_free_transformation) && (a == d || b == d);
  const bool preserve_d_due_to_c =
      c == d && ((accurate_nans && (!want_rc_duplicated || software_fma)) ||
                 (error_free_transformation && !want_rc_rounded));
  const bool preserve_d = preserve_d_due_to_a_or_b || preserve_d_due_to_c;

  X64Reg scratch_xmm = XMM0;
  X64Reg result_xmm = XMM1;
  X64Reg Rc_duplicated = XMM2;
  X64Reg Rc_rounded = XMM3;

  BitSet32 scratch_registers{XMM0 + 16, XMM1 + 16};

  RCX64Reg xmm2_guard;
  RCX64Reg xmm3_guard;
  if (error_free_transformation)
  {
    xmm2_guard = fpr.Scratch(XMM2);
    xmm3_guard = fpr.Scratch(XMM3);
    RegCache::Realize(xmm2_guard, xmm3_guard);
    scratch_registers[XMM2 + 16] = true;
    scratch_registers[XMM3 + 16] = true;
  }
  else if (software_fma)
  {
    xmm2_guard = fpr.Scratch(XMM2);
    RegCache::Realize(xmm2_guard);
    scratch_registers[XMM2 + 16] = true;
  }

  RCOpArg Ra;
  RCOpArg Rb;
  RCOpArg Rc;
  RCX64Reg Rd;
  RCX64Reg result_xmm_guard;
  RCX64Reg Rc_duplicated_guard;
  if (software_fma)
  {
    Ra = packed || error_free_transformation ? fpr.Bind(a, RCMode::Read) : fpr.Use(a, RCMode::Read);
    Rb = packed || error_free_transformation ? fpr.Bind(b, RCMode::Read) : fpr.Use(b, RCMode::Read);
    Rc = packed || (error_free_transformation && !want_rc_rounded && !want_rc_duplicated) ?
             fpr.Bind(c, RCMode::Read) :
             fpr.Use(c, RCMode::Read);
    Rd = fpr.Bind(d, single ? RCMode::Write : RCMode::ReadWrite);
    if (preserve_d && packed)
    {
      result_xmm_guard = fpr.Scratch();
      RegCache::Realize(Ra, Rb, Rc, Rd, result_xmm_guard);
      result_xmm = Gen::X64Reg(result_xmm_guard);
      scratch_registers[result_xmm + 16] = true;
    }
    else
    {
      RegCache::Realize(Ra, Rb, Rc, Rd);
      result_xmm = packed ? Gen::X64Reg(Rd) : XMM0;
    }
  }
  else
  {
    // For use_fma == true:
    //   Statistics suggests b is a lot less likely to be unbound in practice, so
    //   if we have to pick one of a or b to bind, let's make it b.
    Ra = error_free_transformation ? fpr.Bind(a, RCMode::Read) : fpr.Use(a, RCMode::Read);
    Rb =
        use_fma || error_free_transformation ? fpr.Bind(b, RCMode::Read) : fpr.Use(b, RCMode::Read);
    Rc = error_free_transformation && !want_rc_rounded && !want_rc_duplicated ?
             fpr.Bind(c, RCMode::Read) :
             fpr.Use(c, RCMode::Read);
    Rd = fpr.Bind(d, single ? RCMode::Write : RCMode::ReadWrite);
    RegCache::Realize(Ra, Rb, Rc, Rd);
  }

  if (error_free_transformation_wants_rc_duplicated ||
      (accurate_nans_wants_rc_duplicated &&
       ((!software_fma && !error_free_transformation) || (error_free_transformation && packed))))
  {
    Rc_duplicated_guard = fpr.Scratch();
    RegCache::Realize(Rc_duplicated_guard);
    Rc_duplicated = Rc_duplicated_guard;
    scratch_registers[Rc_duplicated + 16] = true;
  }

  const auto registers_to_save = [&](BitSet32 scratch_registers_to_save) {
    const BitSet32 scratch_registers_not_to_save = scratch_registers & ~scratch_registers_to_save;
    return CallerSavedRegistersInUse(scratch_registers_to_save) & ~scratch_registers_not_to_save;
  };

  if (software_fma)
  {
    if (want_rc_rounded)
    {
      if (error_free_transformation && madds0)
      {
        MOVDDUP(Rc_rounded, Rc);
        Force25BitPrecision(Rc_rounded, R(Rc_rounded), XMM2);
      }
      else if (error_free_transformation && madds1)
      {
        avx_op(&XEmitter::VSHUFPD, &XEmitter::SHUFPD, Rc_rounded, Rc, Rc, 3);
        Force25BitPrecision(Rc_rounded, R(Rc_rounded), XMM2);
      }
      else
      {
        Force25BitPrecision(Rc_rounded, Rc, XMM2);
      }
    }

    for (size_t i = (packed ? 1 : 0); i != std::numeric_limits<size_t>::max(); --i)
    {
      if (madds0 || (i == 0 && !madds1) || (want_rc_rounded && error_free_transformation && madds1))
      {
        if (want_rc_rounded)
          MOVAPD(XMM1, R(Rc_rounded));
        else if (round_input)
          Force25BitPrecision(XMM1, Rc, XMM2);
        else if (Rc.IsSimpleReg())
          MOVAPD(XMM1, Rc);
        else
          MOVSD(XMM1, Rc);
      }
      else
      {
        MOVHLPS(XMM1, want_rc_rounded ? Rc_rounded : Rc.GetSimpleReg());
        if (round_input && !want_rc_rounded)
          Force25BitPrecision(XMM1, R(XMM1), XMM2);
      }

      // Write the result from the previous loop iteration into result_xmm so we don't lose it.
      // It's important that this is done after reading Rc above, in case we have madds1 and
      // !want_rc_rounded and result_xmm == Rd == Rc.
      if (packed && i == 0)
        MOVLHPS(result_xmm, XMM0);

      if (i == 0)
      {
        if (Ra.IsSimpleReg())
          MOVAPD(XMM0, Ra);
        else
          MOVSD(XMM0, Ra);

        if (Rb.IsSimpleReg())
          MOVAPD(XMM2, Rb);
        else
          MOVSD(XMM2, Rb);
      }
      else
      {
        MOVHLPS(XMM0, Ra.GetSimpleReg());
        MOVHLPS(XMM2, Rb.GetSimpleReg());
      }

      if (subtract)
        XORPS(XMM2, MConst(psSignBits));

      BitSet32 scratch_registers_to_save{};
      if (packed && i == 0)
        scratch_registers_to_save[result_xmm + 16] = true;
      if (want_rc_rounded && (error_free_transformation || i == 1))
        scratch_registers_to_save[Rc_rounded + 16] = true;

      const BitSet32 registers_in_use = registers_to_save(scratch_registers_to_save);
      ABI_PushRegistersAndAdjustStack(registers_in_use, 0);
      ABI_CallFunction(static_cast<double (*)(double, double, double)>(&std::fma));
      ABI_PopRegistersAndAdjustStack(registers_in_use, 0);
    }

    if (packed)
    {
      // result_xmm's upper lane has the result of the first loop iteration
      MOVSD(R(result_xmm), XMM0);
    }
    else
    {
      DEBUG_ASSERT(result_xmm == XMM0);
    }

    if (want_rc_duplicated)
    {
      if (madds0)
        MOVDDUP(Rc_duplicated, Rc);
      else if (madds1)
        avx_op(&XEmitter::VSHUFPD, &XEmitter::SHUFPD, Rc_duplicated, Rc, Rc, 3);
      else
        DEBUG_ASSERT(false);
    }
  }
  else
  {
    if (madds0)
    {
      MOVDDUP(result_xmm, Rc);
      if (want_rc_duplicated)
        MOVAPD(R(Rc_duplicated), result_xmm);
      if (round_input)
        Force25BitPrecision(result_xmm, R(result_xmm), scratch_xmm);
    }
    else if (madds1)
    {
      avx_op(&XEmitter::VSHUFPD, &XEmitter::SHUFPD, result_xmm, Rc, Rc, 3);
      if (want_rc_duplicated)
        MOVAPD(R(Rc_duplicated), result_xmm);
      if (round_input)
        Force25BitPrecision(result_xmm, R(result_xmm), scratch_xmm);
    }
    else
    {
      DEBUG_ASSERT(!want_rc_duplicated);
      if (round_input)
        Force25BitPrecision(result_xmm, Rc, scratch_xmm);
      else
        MOVAPD(result_xmm, Rc);
    }
    if (want_rc_rounded)
      MOVAPD(R(Rc_rounded), result_xmm);

    if (use_fma)
    {
      if (subtract)
      {
        if (packed)
          VFMSUB132PD(result_xmm, Rb.GetSimpleReg(), Ra);
        else
          VFMSUB132SD(result_xmm, Rb.GetSimpleReg(), Ra);
      }
      else
      {
        if (packed)
          VFMADD132PD(result_xmm, Rb.GetSimpleReg(), Ra);
        else
          VFMADD132SD(result_xmm, Rb.GetSimpleReg(), Ra);
      }
    }
    else
    {
      if (packed)
      {
        MULPD(result_xmm, Ra);
        if (subtract)
          SUBPD(result_xmm, Rb);
        else
          ADDPD(result_xmm, Rb);
      }
      else
      {
        MULSD(result_xmm, Ra);
        if (subtract)
          SUBSD(result_xmm, Rb);
        else
          ADDSD(result_xmm, Rb);
      }
    }
  }

  if (accurate_nans && result_xmm == XMM0)
  {
    // HandleNaNs needs to clobber XMM0
    result_xmm = error_free_transformation ? XMM1 : Rd;
    MOVAPD(result_xmm, R(XMM0));
    DEBUG_ASSERT(!preserve_d);
  }

  std::optional<FixupBranch> handled_nans;
  if (!packed && accurate_nans)
  {
    // The clobber register is unused when not packed.
    handled_nans =
        HandleNaNs(inst, result_xmm, XMM0, Ra, Rb, want_rc_duplicated ? R(Rc_duplicated) : Rc);
  }

  // Read the comment in the interpreter function NI_madd_msub to find out what's going on here.
  if (error_free_transformation)
  {
    if (result_xmm != XMM1)
    {
      MOVAPD(XMM1, R(result_xmm));
      result_xmm = XMM1;
    }

    X64Reg Rc_rounded_duplicated = Rc.GetSimpleReg();
    BitSet32 scratch_registers_to_save = {XMM1 + 16, XMM2 + 16};
    if (want_rc_rounded)
    {
      Rc_rounded_duplicated = Rc_rounded;
      scratch_registers_to_save[Rc_rounded] = true;
    }
    else if (want_rc_duplicated)
    {
      Rc_rounded_duplicated = Rc_duplicated;
      scratch_registers_to_save[want_rc_duplicated] = true;
    }

    // We've calculated s := a + b, with a = Ra * Rc_rounded_duplicated, b = subtract ? -Rb : Rb

    if (packed)
    {
      // a' := s - b
      if (subtract)
        avx_op(&XEmitter::VADDPD, &XEmitter::ADDPD, XMM0, R(XMM1), Rb);
      else
        avx_op(&XEmitter::VSUBPD, &XEmitter::SUBPD, XMM0, R(XMM1), Rb);

      // b' := s - a'
      avx_op(&XEmitter::VSUBPD, &XEmitter::SUBPD, XMM2, R(XMM1), R(XMM0));

      // da := a - a'
      if (software_fma)
      {
        scratch_registers_to_save[XMM0 + 16] = true;
        const BitSet32 registers_in_use_1 = registers_to_save(scratch_registers_to_save);
        ABI_PushRegistersAndAdjustStack(registers_in_use_1, 0);

        avx_op(&XEmitter::VXORPS, &XEmitter::XORPS, XMM2, R(XMM0), MConst(psSignBits));
        MOVAPD(XMM0, R(Rc_rounded_duplicated));
        MOVAPD(XMM1, Ra);

        ABI_CallFunction(static_cast<double (*)(double, double, double)>(&std::fma));

        // We will read from the upper lane of Rc_rounded_duplicated later,
        // so we need to make sure that that lane isn't overwritten.
        if (Rc_rounded_duplicated == XMM3)
          MOVSD(XMM3, R(XMM0));
        else
          MOVAPD(XMM3, R(XMM0));

        ABI_PopRegistersAndAdjustStack(registers_in_use_1, 0);

        scratch_registers_to_save[XMM0 + 16] = false;
        scratch_registers_to_save[XMM3 + 16] = true;
        const BitSet32 registers_in_use_2 = registers_to_save(scratch_registers_to_save);
        ABI_PushRegistersAndAdjustStack(registers_in_use_2, 0);

        MOVHLPS(XMM2, XMM0);
        XORPS(XMM2, MConst(psSignBits));
        MOVHLPS(XMM0, Rc_rounded_duplicated);
        MOVHLPS(XMM1, Ra.GetSimpleReg());

        ABI_CallFunction(static_cast<double (*)(double, double, double)>(&std::fma));

        ABI_PopRegistersAndAdjustStack(registers_in_use_2, 0);

        UNPCKLPD(XMM0, R(XMM3));
      }
      else if (use_fma)
      {
        VFMSUB231PD(XMM0, Rc_rounded_duplicated, Ra);
      }
      else
      {
        avx_op(&XEmitter::VMULPD, &XEmitter::MULPD, XMM3, R(Rc_rounded_duplicated), Ra);
        avx_op(&XEmitter::VSUBPD, &XEmitter::SUBPD, XMM0, R(XMM3), R(XMM0), true, false, XMM3);
      }

      // db := b - b'
      // (Transformed into -db := b' - b)
      if (subtract)
        avx_op(&XEmitter::VADDPD, &XEmitter::ADDPD, XMM2, R(XMM2), Rb);
      else
        avx_op(&XEmitter::VSUBPD, &XEmitter::SUBPD, XMM2, R(XMM2), Rb);

      ASSERT_MSG(DYNA_REC, false, "ps_madd_eft is not supported");
    }
    else
    {
      // a' := s - b
      if (subtract)
        avx_op(&XEmitter::VADDSD, &XEmitter::ADDSD, XMM0, R(XMM1), Rb, false);
      else
        avx_op(&XEmitter::VSUBSD, &XEmitter::SUBSD, XMM0, R(XMM1), Rb, false);

      // b' := s - a'
      avx_op(&XEmitter::VSUBSD, &XEmitter::SUBSD, XMM2, R(XMM1), R(XMM0), false);

      // da := a - a'
      if (software_fma)
      {
        const BitSet32 registers_in_use = registers_to_save(scratch_registers_to_save);
        ABI_PushRegistersAndAdjustStack(registers_in_use, 0);

        avx_op(&XEmitter::VXORPS, &XEmitter::XORPS, XMM2, R(XMM0), MConst(psSignBits));
        MOVAPD(XMM0, R(Rc_rounded_duplicated));
        MOVAPD(XMM1, Ra);

        ABI_CallFunction(static_cast<double (*)(double, double, double)>(&std::fma));

        ABI_PopRegistersAndAdjustStack(registers_in_use, 0);
      }
      else if (use_fma)
      {
        VFMSUB231SD(XMM0, Rc_rounded_duplicated, Ra);
      }
      else
      {
        avx_op(&XEmitter::VMULSD, &XEmitter::MULSD, XMM3, R(Rc_rounded_duplicated), Ra, false);
        avx_op(&XEmitter::VSUBSD, &XEmitter::SUBSD, XMM0, R(XMM3), R(XMM0), false, false, XMM3);
      }

      // db := b - b'
      // (Transformed into -db := b' - b)
      if (subtract)
        ADDSD(XMM2, Rb);
      else
        SUBSD(XMM2, Rb);

      CALL(GetAsmRoutines()->fmadds_eft);
    }
  }

  // Using x64's nmadd/nmsub would require us to swap the sign of the addend
  // (i.e. PPC nmadd maps to x64 nmsub), which can cause problems with signed zeroes.
  // Also, PowerPC's nmadd/nmsub round before the final negation unlike x64's nmadd/nmsub.
  // So, negate using a separate instruction instead of using x64's nmadd/nmsub.
  if (negate)
    XORPD(result_xmm, MConst(packed ? psSignBits2 : psSignBits));

  if (packed && accurate_nans)
  {
    // If packed, the clobber register must be XMM0.
    handled_nans =
        HandleNaNs(inst, result_xmm, XMM0, Ra, Rb, want_rc_duplicated ? R(Rc_duplicated) : Rc);
  }

  // If the handled_nans branch was taken in the non-packed case, that means the result is NaN,
  // so we can skip the XORPD and the error-free transformation. If the handled_nans branch was
  // taken in the packed case, we don't know if both of the results were NaN or only one, so we
  // can't skip anything.
  if (handled_nans)
    SetJumpTarget(*handled_nans);

  if (single)
    FinalizeSingleResult(Rd, R(result_xmm), packed, true);
  else
    FinalizeDoubleResult(Rd, R(result_xmm));
}

void Jit64::fsign(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);

  int d = inst.FD;
  int b = inst.FB;
  bool packed = inst.OPCD == 4;

  RCOpArg src = fpr.Use(b, RCMode::Read);
  RCX64Reg Rd = fpr.Bind(d, RCMode::Write);
  RegCache::Realize(src, Rd);

  switch (inst.SUBOP10)
  {
  case 40:  // neg
    avx_op(&XEmitter::VXORPD, &XEmitter::XORPD, Rd, src, MConst(packed ? psSignBits2 : psSignBits),
           packed);
    break;
  case 136:  // nabs
    avx_op(&XEmitter::VORPD, &XEmitter::ORPD, Rd, src, MConst(packed ? psSignBits2 : psSignBits),
           packed);
    break;
  case 264:  // abs
    avx_op(&XEmitter::VANDPD, &XEmitter::ANDPD, Rd, src, MConst(packed ? psAbsMask2 : psAbsMask),
           packed);
    break;
  default:
    PanicAlertFmt("fsign bleh");
    break;
  }
}

void Jit64::fselx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);

  int d = inst.FD;
  int a = inst.FA;
  int b = inst.FB;
  int c = inst.FC;

  bool packed = inst.OPCD == 4;  // ps_sel

  RCOpArg Ra = fpr.Use(a, RCMode::Read);
  RCOpArg Rb = fpr.Use(b, RCMode::Read);
  RCOpArg Rc = fpr.Use(c, RCMode::Read);
  RCX64Reg Rd = fpr.Bind(d, packed ? RCMode::Write : RCMode::ReadWrite);
  RegCache::Realize(Ra, Rb, Rc, Rd);

  XORPD(XMM0, R(XMM0));
  // This condition is very tricky; there's only one right way to handle both the case of
  // negative/positive zero and NaN properly.
  // (a >= -0.0 ? c : b) transforms into (0 > a ? b : c), hence the NLE.
  if (packed)
    CMPPD(XMM0, Ra, CMP_NLE);
  else
    CMPSD(XMM0, Ra, CMP_NLE);

  if (cpu_info.bAVX)
  {
    // Prefer BLENDVPD over VBLENDVPD if the latter doesn't save any
    // instructions.
    //
    // VBLENDVPD allows separate source and destination registers, which can
    // eliminate a MOVAPD/MOVSD. However, on Intel since Skylake, VBLENDVPD
    // takes additional uops to execute compared to BLENDVPD (according to
    // https://uops.info). On AMD and older Intel microarchitectures there is no
    // difference.
    if (d == c)
    {
      BLENDVPD(Rd, Rb);
      return;
    }

    X64Reg src1 = XMM1;
    if (Rc.IsSimpleReg())
    {
      src1 = Rc.GetSimpleReg();
    }
    else
    {
      MOVAPD(XMM1, Rc);
    }

    if (packed)
    {
      VBLENDVPD(Rd, src1, Rb, XMM0);
      return;
    }

    VBLENDVPD(XMM1, src1, Rb, XMM0);
  }
  else if (cpu_info.bSSE4_1)
  {
    if (d == c)
    {
      BLENDVPD(Rd, Rb);
      return;
    }

    MOVAPD(XMM1, Rc);
    BLENDVPD(XMM1, Rb);
  }
  else
  {
    MOVAPD(XMM1, R(XMM0));
    ANDPD(XMM0, Rb);
    ANDNPD(XMM1, Rc);
    ORPD(XMM1, R(XMM0));
  }

  if (packed)
    MOVAPD(Rd, R(XMM1));
  else
    MOVSD(Rd, R(XMM1));
}

void Jit64::fmrx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);

  int d = inst.FD;
  int b = inst.FB;

  if (d == b)
    return;

  RCOpArg Rd = fpr.Use(d, RCMode::Write);
  RegCache::Realize(Rd);
  if (Rd.IsSimpleReg())
  {
    RCOpArg Rb = fpr.Use(b, RCMode::Read);
    RegCache::Realize(Rb);
    // We have to use MOVLPD if b isn't loaded because "MOVSD reg, mem" sets the upper bits (64+)
    // to zero and we don't want that.
    if (!Rb.IsSimpleReg())
      MOVLPD(Rd.GetSimpleReg(), Rb);
    else
      MOVSD(Rd, Rb.GetSimpleReg());
  }
  else
  {
    RCOpArg Rb = fpr.Bind(b, RCMode::Read);
    RegCache::Realize(Rb);
    MOVSD(Rd, Rb.GetSimpleReg());
  }
}

// Guarded fast path for fcmpu and fcmpo: a NaN operand (which sets VXSNAN or VXVC in the
// interpreter) leaves through the interpreter before CR or FPSCR is touched. Without a NaN neither
// instruction raises anything, so the result is only the CR field and FPSCR.FPCC.
void Jit64::FloatCompare(UGeckoInstruction inst)
{
  int a = inst.FA;
  int b = inst.FB;
  u32 crf = inst.CRFD;
  int output[4] = {PowerPC::CR_SO, PowerPC::CR_EQ, PowerPC::CR_GT, PowerPC::CR_LT};

  // Merge neighboring fcmp and cror (the primary use of cror). The interpreter fallback then runs
  // only the fcmp and resumes at the cror.
  UGeckoInstruction next = js.op[1].inst;
  if (analyzer.HasOption(PPCAnalyst::PPCAnalyzer::OPTION_CROR_MERGE) &&
      CanMergeNextInstructions(1) && next.OPCD == 19 && next.SUBOP10 == 449 &&
      static_cast<u32>(next.CRBA >> 2) == crf && static_cast<u32>(next.CRBB >> 2) == crf &&
      static_cast<u32>(next.CRBD >> 2) == crf)
  {
    js.skipInstructions = 1;
    js.downcountAmount++;
    int dst = 3 - (next.CRBD & 3);
    output[3 - (next.CRBD & 3)] &= ~(1 << dst);
    output[3 - (next.CRBA & 3)] |= 1 << dst;
    output[3 - (next.CRBB & 3)] |= 1 << dst;
  }

  FlushCarry();

  Common::SmallVector<FixupBranch, 4> cold_fixups;
  FixupBranch pLesser, pGreater;
  {
    RCOpArg Ra = fpr.Use(a, RCMode::Read);
    RCX64Reg Rb = fpr.Bind(b, RCMode::Read);
    RegCache::Realize(Ra, Rb);

    UCOMISD(Rb, Ra);
    cold_fixups.push_back(J_CC(CC_P, Jump::Near));
    if (a != b)
    {
      // if B > A, goto Lesser's jump target
      pLesser = J_CC(CC_A);
      // if B < A, goto Greater's jump target
      pGreater = J_CC(CC_B);
    }
  }
  EmitDoubleColdFallback(inst, cold_fixups);

  const auto set_result = [&](int cr_bit, int cr_flag) {
    MOV(64, R(RSCRATCH),
        Imm64(PowerPC::ConditionRegister::PPCToInternal(output[cr_bit])));
    MOV(32, R(RSCRATCH2), Imm32(cr_flag << FPRF_SHIFT));
  };

  set_result(PowerPC::CR_EQ_BIT, PowerPC::CR_EQ);
  if (a != b)
  {
    FixupBranch continue1 = J();

    SetJumpTarget(pGreater);
    set_result(PowerPC::CR_GT_BIT, PowerPC::CR_GT);
    FixupBranch continue2 = J();

    SetJumpTarget(pLesser);
    set_result(PowerPC::CR_LT_BIT, PowerPC::CR_LT);

    SetJumpTarget(continue1);
    SetJumpTarget(continue2);
  }

  MOV(64, PPCSTATE_CR(crf), R(RSCRATCH));

  if (!m_fprf)
    return;

  std::optional<FixupBranch> skip_fprf;
  if (!js.op->wantsFPRF)
  {
    // A later FL_SET_FPRF op preserves FPRF when VE=1 or ZE=1 suppresses its write.
    TEST(32, PPCSTATE(fpscr), Imm32(FPSCR_VE | FPSCR_ZE));
    skip_fprf = J_CC(CC_Z, Jump::Near);
  }
  AND(32, PPCSTATE(fpscr), Imm32(~FPCC_MASK));
  OR(32, PPCSTATE(fpscr), R(RSCRATCH2));
  if (skip_fprf)
    SetJumpTarget(*skip_fprf);
}

void Jit64::fcmpX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(jo.fp_exceptions);

  FloatCompare(inst);
}

// Falls back, before any state changes, unless the double in rx is zero or has an exponent field of
// at least first_exponent and a magnitude (bits << 1) below exclusive_limit. NaN, Inf, denormal and
// out-of-range operands raise or flush things the native paths do not model.
void Jit64::EmitConversionGuard(const OpArg& rx, u64 first_exponent, u64 exclusive_limit,
                                Common::SmallVector<FixupBranch, 4>& cold_fixups)
{
  if (rx.IsSimpleReg())
    MOVQ_xmm(R(RSCRATCH), rx.GetSimpleReg());
  else
    MOV(64, R(RSCRATCH), rx);

  ADD(64, R(RSCRATCH), R(RSCRATCH));
  FixupBranch zero = J_CC(CC_Z);
  MOV(64, R(RSCRATCH2), Imm64(first_exponent << 53));
  SUB(64, R(RSCRATCH), R(RSCRATCH2));
  MOV(64, R(RSCRATCH2), Imm64(exclusive_limit - (first_exponent << 53)));
  CMP(64, R(RSCRATCH), R(RSCRATCH2));
  cold_fixups.push_back(J_CC(CC_AE, Jump::Near));
  SetJumpTarget(zero);
}

// Sets FPSCR.FI/FR for a conversion whose result's magnitude is x_result (bits << 1, sign dropped)
// against the input's x_in, as the interpreter does: clear both if exact, otherwise FI=1,
// FR=|result| > |input|, XX=1, FX=1 if XX was clear, and recompute VX and FEX. MSR.FE0/FE1 are
// never set in user mode, so no program exception can follow. Clobbers all three registers.
void Jit64::EmitUpdateFIFR(X64Reg x_result, X64Reg x_in, X64Reg fpscr)
{
  constexpr u32 fpscr_fi = 1U << 17;
  constexpr u32 fpscr_fr = 1U << 18;

  MOV(32, R(fpscr), PPCSTATE(fpscr));
  AND(32, R(fpscr), Imm32(~(fpscr_fi | fpscr_fr)));
  CMP(64, R(x_result), R(x_in));
  FixupBranch exact = J_CC(CC_E, Jump::Near);

  SETcc(CC_A, R(x_result));
  MOVZX(32, 8, x_result, R(x_result));
  SHL(32, R(x_result), Imm8(18));
  OR(32, R(fpscr), R(x_result));
  OR(32, R(fpscr), Imm32(fpscr_fi));
  BTS(32, R(fpscr), Imm8(31 - 6));
  FixupBranch xx_was_set = J_CC(CC_C, Jump::Near);
  OR(32, R(fpscr), Imm32(FPSCR_FX));
  SetJumpTarget(xx_was_set);
  UpdateFPExceptionSummary(fpscr, x_result, x_in);

  SetJumpTarget(exact);
  MOV(32, PPCSTATE(fpscr), R(fpscr));
}

// Guarded fast path for fctiw and fctiwz: zero and normal doubles of magnitude below 2^31 - 1, where
// the result is in range whatever the rounding mode. NaN, Inf, denormals and larger values fall back.
void Jit64::fctiwx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  int d = inst.FD;
  int b = inst.FB;

  FlushCarry();

  Common::SmallVector<FixupBranch, 4> cold_fixups;
  {
    RCOpArg Rb = fpr.Use(b, RCMode::Read);
    RegCache::Realize(Rb);
    EmitConversionGuard(Rb, 1, 0x41dfffffffc00000ULL << 1, cold_fixups);
  }
  EmitDoubleColdFallback(inst, cold_fixups);

  RCX64Reg scratch = gpr.Scratch();
  RCOpArg Rb = fpr.Use(b, RCMode::Read);
  RCX64Reg Rd = fpr.Bind(d, RCMode::ReadWrite);
  RegCache::Realize(scratch, Rb, Rd);
  const X64Reg value = scratch;

  // CVTSD2SI rounds in the host's mode, which tracks FPSCR.RN
  if (inst.SUBOP10 == 15)
    CVTTSD2SI(value, Rb);
  else
    CVTSD2SI(value, Rb);
  CVTSI2SD(XMM0, R(value));

  // The upper word is 0xfff80000, or 0xfff80001 when the integer is 0 and the input's sign is set
  if (Rb.IsSimpleReg())
    MOVQ_xmm(R(RSCRATCH), Rb.GetSimpleReg());
  else
    MOV(64, R(RSCRATCH), Rb);
  SHR(64, R(RSCRATCH), Imm8(63));
  XOR(32, R(RSCRATCH2), R(RSCRATCH2));
  TEST(32, R(value), R(value));
  SETcc(CC_Z, R(RSCRATCH2));
  AND(32, R(RSCRATCH2), R(RSCRATCH));
  SHL(64, R(RSCRATCH2), Imm8(32));
  OR(64, R(RSCRATCH2), R(value));
  MOV(64, R(RSCRATCH), Imm64(0xFFF8000000000000ULL));
  OR(64, R(RSCRATCH2), R(RSCRATCH));
  MOVQ_xmm(XMM1, R(RSCRATCH2));

  MOVQ_xmm(R(RSCRATCH), XMM0);
  ADD(64, R(RSCRATCH), R(RSCRATCH));
  if (Rb.IsSimpleReg())
    MOVQ_xmm(R(RSCRATCH2), Rb.GetSimpleReg());
  else
    MOV(64, R(RSCRATCH2), Rb);
  ADD(64, R(RSCRATCH2), R(RSCRATCH2));

  MOVSD(Rd, R(XMM1));
  EmitUpdateFIFR(RSCRATCH, RSCRATCH2, value);
}

// Guarded fast path for frsp: zero and finite doubles whose magnitude is from the smallest single
// normal up to below 2^127, so neither OX nor UX can be raised. A NaN, Inf, an operand below the
// smallest single normal (which NI=1 flushes, and which can raise UX) or one that can overflow
// (OX) falls back.
void Jit64::frspx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);
  int b = inst.FB;
  int d = inst.FD;

  FlushCarry();

  Common::SmallVector<FixupBranch, 4> cold_fixups;
  {
    RCOpArg Rb = fpr.Use(b, RCMode::Read);
    RegCache::Realize(Rb);
    EmitConversionGuard(Rb, 0x381, 0x47eULL << 53, cold_fixups);
  }
  EmitDoubleColdFallback(inst, cold_fixups);

  RCX64Reg scratch = gpr.Scratch();
  RCOpArg Rb = fpr.Use(b, RCMode::Read);
  RCX64Reg Rd = fpr.Bind(d, RCMode::Write);
  RegCache::Realize(scratch, Rb, Rd);

  CVTSD2SS(XMM0, Rb);
  CVTSS2SD(XMM1, R(XMM0));

  MOVQ_xmm(R(RSCRATCH), XMM1);
  ADD(64, R(RSCRATCH), R(RSCRATCH));
  if (Rb.IsSimpleReg())
    MOVQ_xmm(R(RSCRATCH2), Rb.GetSimpleReg());
  else
    MOV(64, R(RSCRATCH2), Rb);
  ADD(64, R(RSCRATCH2), R(RSCRATCH2));

  MOVDDUP(Rd, R(XMM1));
  EmitUpdateFIFR(RSCRATCH, RSCRATCH2, scratch);

  SetFPRFIfNeeded(R(XMM0), true);
}

void Jit64::frsqrtex(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || jo.div_by_zero_exceptions);
  int b = inst.FB;
  int d = inst.FD;

  RCX64Reg scratch_guard = gpr.Scratch(RSCRATCH_EXTRA);
  RCOpArg Rb = fpr.Use(b, RCMode::Read);
  RCX64Reg Rd = fpr.Bind(d, RCMode::Write);
  RegCache::Realize(scratch_guard, Rb, Rd);

  MOVAPD(XMM0, Rb);
  CALL(asm_routines.frsqrte);
  FinalizeDoubleResult(Rd, R(XMM0));
}

void Jit64::fresx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || jo.div_by_zero_exceptions);
  int b = inst.FB;
  int d = inst.FD;

  RCX64Reg scratch_guard = gpr.Scratch(RSCRATCH_EXTRA);
  RCOpArg Rb = fpr.Use(b, RCMode::Read);
  RCX64Reg Rd = fpr.Bind(d, RCMode::Write);
  RegCache::Realize(scratch_guard, Rb, Rd);

  MOVAPD(XMM0, Rb);
  CALL(asm_routines.fres);
  MOVDDUP(Rd, R(XMM0));
  SetFPRFIfNeeded(R(XMM0), true);
}

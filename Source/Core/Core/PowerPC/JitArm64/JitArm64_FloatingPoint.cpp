// Copyright 2015 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitArm64/Jit.h"

#include <optional>

#include "Common/Arm64Emitter.h"
#include "Common/CommonTypes.h"
#include "Common/FloatUtils.h"
#include "Common/SmallVector.h"
#include "Common/StringUtil.h"

#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/Gekko.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/JitArm64/JitArm64_RegCache.h"
#include "Core/PowerPC/PPCTables.h"
#include "Core/PowerPC/PowerPC.h"

using namespace Arm64Gen;

void JitArm64::SetFPRFIfNeeded(bool single, ARM64Reg reg)
{
  if (!m_fprf)
    return;

  gpr.Lock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W4, ARM64Reg::W30);

  std::optional<FixupBranch> skip_fprf;
  if (!js.op->wantsFPRF)
  {
    // A subsequent FL_SET_FPRF op preserves FPRF when VE=1 or ZE=1 suppresses its write.
    ASSERT(IsVector(reg) || (DecodeReg(reg) != 1 && DecodeReg(reg) != 2));
    LDR(IndexType::Unsigned, ARM64Reg::W1, PPC_REG, PPCSTATE_OFF(fpscr));
    MOVI2R(ARM64Reg::W2, FPSCR_VE | FPSCR_ZE);
    TST(ARM64Reg::W1, ARM64Reg::W2);
    skip_fprf = B(CCFlags::CC_EQ);
  }

  const ARM64Reg routine_input_reg = single ? ARM64Reg::W0 : ARM64Reg::X0;
  if (IsVector(reg))
  {
    m_float_emit.FMOV(routine_input_reg, single ? EncodeRegToSingle(reg) : EncodeRegToDouble(reg));
  }
  else if (reg != routine_input_reg)
  {
    MOV(routine_input_reg, reg);
  }

  BL(single ? GetAsmRoutines()->fprf_single : GetAsmRoutines()->fprf_double);

  if (skip_fprf)
    SetJumpTarget(*skip_fprf);

  gpr.Unlock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W4, ARM64Reg::W30);
}

// Emulate the odd truncation/rounding that the PowerPC does on the RHS operand before
// a single precision multiply. To be precise, it drops the low 28 bits of the mantissa,
// rounding to nearest as it does.
void JitArm64::Force25BitPrecision(ARM64Reg output, ARM64Reg input)
{
  if (IsQuad(input))
  {
    m_float_emit.URSHR(64, output, input, 28);
    m_float_emit.SHL(64, output, output, 28);
  }
  else
  {
    m_float_emit.URSHR(output, input, 28);
    m_float_emit.SHL(output, output, 28);
  }
}

// Runs the interpreter for this instruction from far code and leaves the block. The registers are
// flushed at the branch, so the guard must be taken before the instruction touches any state.
void JitArm64::EmitInterpreterFallback(UGeckoInstruction inst, FixupBranch& slow, ARM64Reg scratch)
{
  EmitInterpreterFallback(inst, std::span(&slow, 1), scratch);
}

void JitArm64::EmitInterpreterFallback(UGeckoInstruction inst, std::span<FixupBranch> slow,
                                       ARM64Reg scratch)
{
  SwitchToFarCode();
  for (FixupBranch& fixup : slow)
    SetJumpTarget(fixup);

  gpr.Flush(FlushMode::MaintainState, scratch, IgnoreDiscardedRegisters::Yes);
  fpr.Flush(FlushMode::MaintainState, ARM64Reg::INVALID_REG, IgnoreDiscardedRegisters::Yes);

  const ARM64Reg wscratch = EncodeRegTo32(scratch);
  MOVI2R(wscratch, js.compilerPC);
  STR(IndexType::Unsigned, wscratch, PPC_REG, PPCSTATE_OFF(pc));
  ADD(wscratch, wscratch, 4);
  STR(IndexType::Unsigned, wscratch, PPC_REG, PPCSTATE_OFF(npc));

  ABI_CallFunction(Interpreter::GetInterpreterOp(inst), &m_context.GetInterpreter(), inst.hex);

  LDR(IndexType::Unsigned, wscratch, PPC_REG, PPCSTATE_OFF(Exceptions));
  FixupBranch no_exception = CBZ(wscratch);
  WriteExceptionExit(js.compilerPC);
  SetJumpTarget(no_exception);

  WriteExit(js.compilerPC + 4);

  SwitchToNearCode();
}

void JitArm64::EmitFPArith(UGeckoInstruction inst)
{
  const bool single = inst.OPCD == 59;
  const u32 a = inst.FA;
  const u32 b = inst.FB;
  const u32 c = inst.FC;
  const u32 d = inst.FD;
  const u32 op5 = inst.SUBOP5;

  const bool is_fsqrt = op5 == 22;
  const bool is_fdiv = op5 == 18;
  const bool use_a = !is_fsqrt;
  const bool use_c = op5 >= 25;
  const bool use_b = op5 != 25;

  FlushCarry();

  const ARM64Reg VA =
      use_a ? EncodeRegToDouble(fpr.R(a, RegType::LowerPair)) : ARM64Reg::INVALID_REG;
  const ARM64Reg VB =
      use_b ? EncodeRegToDouble(fpr.R(b, RegType::LowerPair)) : ARM64Reg::INVALID_REG;
  const ARM64Reg VC =
      use_c ? EncodeRegToDouble(fpr.R(c, RegType::LowerPair)) : ARM64Reg::INVALID_REG;

  // Allocate scratch GPRs before branching so far-code flushing never evicts cached GPRs.
  auto WA = gpr.GetScopedReg();
  auto WB = gpr.GetScopedReg();
  const ARM64Reg XA = EncodeRegTo64(WA);
  const ARM64Reg XB = EncodeRegTo64(WB);

  Arm64GPRCache::ScopedARM64Reg WC;
  Arm64FPRCache::ScopedARM64Reg VT;
  Arm64FPRCache::ScopedARM64Reg VT2;
  if (single)
  {
    WC = gpr.GetScopedReg();
    VT = fpr.GetScopedReg();
    if (op5 == 29)
      VT2 = fpr.GetScopedReg();
  }
  const ARM64Reg XC = single ? EncodeRegTo64(WC) : ARM64Reg::INVALID_REG;
  const ARM64Reg DT = single ? EncodeRegToDouble(VT) : ARM64Reg::INVALID_REG;

  // Pre-operation guard: fall back before mutating fD or FPSCR on any non-finite input,
  // fdiv non-normal divisor (+-0.0 or denormal, which flushes to 0.0 under FPSCR.NI=1),
  // or fsqrt input < 0.0 (and -0.0, which has bit 63 set).
  if (is_fsqrt)
  {
    m_float_emit.FMOV(XA, VB);
    MOVI2R(XB, Common::DOUBLE_EXP);
    CMP(XA, XB);
  }
  else
  {
    constexpr u64 non_finite_shifted_limit = Common::DOUBLE_EXP << 1;
    MOVI2R(XB, non_finite_shifted_limit);

    const ARM64Reg in0 = use_a ? VA : VB;
    const ARM64Reg in1 = use_a ? (use_b ? VB : VC) : VC;

    m_float_emit.FMOV(XA, in0);
    LSL(XA, XA, 1);
    CMP(XA, XB);

    m_float_emit.FMOV(XA, in1);
    LSL(XA, XA, 1);

    if (is_fdiv)
    {
      // Map normal-finite b to [0, 0xffc0000000000000) so zero/denormal/Inf/NaN all fail CC_LO.
      ADD(XA, XA, XB);
      LSL(XB, XB, 1);
    }
    CCMP(XA, XB, 0b0010, CCFlags::CC_LO);

    if (use_a && use_b && use_c)
    {
      m_float_emit.FMOV(XA, VC);
      LSL(XA, XA, 1);
      CCMP(XA, XB, 0b0010, CCFlags::CC_LO);
    }
  }

  // Conditional branches cannot reach far code, so each guard hops over an unconditional branch.
  Common::SmallVector<FixupBranch, 4> slow;
  const auto slow_unless = [&](CCFlags pass) {
    FixupBranch skip = B(pass);
    slow.push_back(B());
    SetJumpTarget(skip);
  };
  slow_unless(CCFlags::CC_LO);

  if (single)
  {
    // Single-precision ops compute in double, as the interpreter does, then round once to single.
    // frC is rounded to 25 bits first (the interpreter rounds denormals differently, so those
    // fall back). Results that are not zero or comfortably inside the normal single range
    // (overflow, underflow, NI flushing) and fused results on a double-rounding tie fall back.
    if (use_c)
    {
      m_float_emit.FMOV(XA, VC);
      LSL(XA, XA, 1);
      SUB(XA, XA, 1);
      MOVI2R(XB, (u64{1} << 53) - 1);
      CMP(XA, XB);
      slow_unless(CCFlags::CC_HS);
    }

    switch (op5)
    {
    case 18:
      m_float_emit.FDIV(DT, VA, VB);
      break;
    case 20:
      m_float_emit.FSUB(DT, VA, VB);
      break;
    case 21:
      m_float_emit.FADD(DT, VA, VB);
      break;
    case 22:
      m_float_emit.FSQRT(DT, VB);
      break;
    case 25:
      Force25BitPrecision(DT, VC);
      m_float_emit.FMUL(DT, VA, DT);
      break;
    case 28:
    case 30:
      Force25BitPrecision(DT, VC);
      m_float_emit.FNMSUB(DT, VA, DT, VB);
      break;
    default:
      Force25BitPrecision(DT, VC);
      m_float_emit.FMADD(DT, VA, DT, VB);
      break;
    }

    m_float_emit.FMOV(XA, DT);
    if (use_b && use_c)
    {
      constexpr u64 d_mask = 0x1fffffff;
      constexpr u64 even_tie = 0x10000000;
      AND(XB, XA, LogicalImm(d_mask, GPRSize::B64));
      MOVI2R(XC, even_tie);
      CMP(XB, XC);
      slow_unless(CCFlags::CC_NEQ);
    }

    constexpr u64 min_exp = u64{1023 - 126} << 53;
    constexpr u64 max_exp = u64{1023 + 127} << 53;
    LSL(XA, XA, 1);
    MOVI2R(XB, min_exp);
    SUB(XB, XA, XB);
    MOVI2R(XC, max_exp - min_exp);
    CMP(XB, XC);
    CCMP(XA, ARM64Reg::ZR, 0b0100, CCFlags::CC_HS);
    slow_unless(CCFlags::CC_EQ);
  }

  EmitInterpreterFallback(inst, slow, WA);

  if (single)
  {
    const ARM64Reg VD = fpr.RW(d, RegType::DuplicatedSingle);
    const ARM64Reg SD = EncodeRegToSingle(VD);
    m_float_emit.FCVT(32, 64, SD, DT);

    constexpr u32 fpscr_fi_fr = (1U << 17) | (1U << 18);
    if (op5 == 25 || op5 == 29)
    {
      LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
      AND(WA, WA, LogicalImm(~fpscr_fi_fr, GPRSize::B32));
      if (op5 == 29)
      {
        // Interpreter::fmaddsx sets FI when rounding to single changed the value; FR stays 0.
        m_float_emit.FCVT(64, 32, EncodeRegToDouble(VT2), SD);
        m_float_emit.FCMP(DT, EncodeRegToDouble(VT2));
        CSET(WB, CCFlags::CC_NEQ);
        ORR(WA, WA, WB, ArithOption(WB, ShiftType::LSL, 17));
      }
      STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
    }
    if (op5 >= 30)
      m_float_emit.FNEG(SD, SD);

    WC.Unlock();
    WB.Unlock();
    WA.Unlock();
    SetFPRFIfNeeded(true, VD);
    return;
  }

  const ARM64Reg VD = EncodeRegToDouble(fpr.RW(d, RegType::LowerPair));

  switch (op5)
  {
  case 18:
    m_float_emit.FDIV(VD, VA, VB);
    break;
  case 20:
    m_float_emit.FSUB(VD, VA, VB);
    break;
  case 21:
    m_float_emit.FADD(VD, VA, VB);
    break;
  case 22:
    m_float_emit.FSQRT(VD, VB);
    break;
  case 25:
  {
    m_float_emit.FMUL(VD, VA, VC);
    // Interpreter::fmulx clears FPSCR.FI and FPSCR.FR unconditionally.
    constexpr u32 fpscr_fi_fr = (1U << 17) | (1U << 18);
    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
    AND(WA, WA, LogicalImm(~fpscr_fi_fr, GPRSize::B32));
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
    break;
  }
  case 28:  // fmsub: D = A*C - B
    m_float_emit.FNMSUB(VD, VA, VC, VB);
    break;
  case 29:  // fmadd: D = A*C + B
    m_float_emit.FMADD(VD, VA, VC, VB);
    break;
  case 30:  // fnmsub: D = -(A*C - B), rounded before negation
    m_float_emit.FNMSUB(VD, VA, VC, VB);
    m_float_emit.FNEG(VD, VD);
    break;
  case 31:  // fnmadd: D = -(A*C + B), rounded before negation
    m_float_emit.FMADD(VD, VA, VC, VB);
    m_float_emit.FNEG(VD, VD);
    break;
  default:
    ASSERT_MSG(DYNA_REC, 0, "EmitFPArith");
    break;
  }

  WB.Unlock();
  WA.Unlock();

  SetFPRFIfNeeded(false, VD);
}

void JitArm64::fp_arith(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || (jo.div_by_zero_exceptions && inst.SUBOP5 == 18));

  EmitFPArith(inst);
  return;

  const u32 a = inst.FA;
  const u32 b = inst.FB;
  const u32 c = inst.FC;
  const u32 d = inst.FD;
  const u32 op5 = inst.SUBOP5;

  const bool use_c = op5 >= 25;  // fmul and all kinds of fmaddXX
  const bool use_b = op5 != 25;  // fmul uses no B
  const bool fma = use_b && use_c;
  const bool negate_result = (op5 & ~0x1) == 30;
  const bool negate_b = op5 == 28 || op5 == 30;

  const bool output_is_single = inst.OPCD == 59;
  const bool nonfused_requested = fma && !m_use_fma;
  const bool error_free_transformation_requested = fma && m_accurate_fmadds;
  const bool round_c = use_c && output_is_single && !js.op->fprIsSingle[c];

  const auto inputs_are_singles_func = [&] {
    return fpr.IsSingle(a, true) && (!use_b || fpr.IsSingle(b, true)) &&
           (!use_c || fpr.IsSingle(c, true));
  };

  const bool single = inputs_are_singles_func() && output_is_single &&
                      (error_free_transformation_requested || !nonfused_requested);
  const RegType type = single ? RegType::LowerPairSingle : RegType::LowerPair;
  const RegType type_out = output_is_single ?
                               (single ? RegType::DuplicatedSingle : RegType::Duplicated) :
                               RegType::LowerPair;
  const auto reg_encoder = single ? EncodeRegToSingle : EncodeRegToDouble;

  const bool nonfused = nonfused_requested && !single;
  const bool error_free_transformation =
      error_free_transformation_requested && !single && output_is_single;

  if (error_free_transformation)
  {
    gpr.Lock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W30);
    fpr.Lock(ARM64Reg::Q0, ARM64Reg::Q1, ARM64Reg::Q2);
  }

  const ARM64Reg VA = reg_encoder(fpr.R(a, type));
  const ARM64Reg VB = use_b ? reg_encoder(fpr.R(b, type)) : ARM64Reg::INVALID_REG;
  const ARM64Reg VC = use_c ? reg_encoder(fpr.R(c, type)) : ARM64Reg::INVALID_REG;
  const ARM64Reg VD = reg_encoder(fpr.RW(d, type_out));

  {
    Arm64FPRCache::ScopedARM64Reg V0Q = ARM64Reg::INVALID_REG;

    ARM64Reg rounded_c_reg = VC;
    if (round_c)
    {
      V0Q = fpr.GetScopedReg();
      rounded_c_reg = reg_encoder(V0Q);
    }

    ARM64Reg result_reg = VD;
    ARM64Reg nonfused_reg = VD;
    if (error_free_transformation)
    {
      result_reg = reg_encoder(ARM64Reg::Q0);
      nonfused_reg = reg_encoder(ARM64Reg::Q0);

      if (nonfused && V0Q == ARM64Reg::INVALID_REG)
        V0Q = fpr.GetScopedReg();
    }
    else
    {
      const bool preserve_d =
          m_accurate_nans && (VD == VA || (use_b && VD == VB) || (use_c && VD == VC));
      if (preserve_d)
      {
        if (V0Q == ARM64Reg::INVALID_REG)
          V0Q = fpr.GetScopedReg();
        result_reg = reg_encoder(V0Q);
        nonfused_reg = reg_encoder(V0Q);
      }
      else if (fma && nonfused && VD == VB)
      {
        if (V0Q == ARM64Reg::INVALID_REG)
          V0Q = fpr.GetScopedReg();
        nonfused_reg = reg_encoder(V0Q);
      }
    }

    if (round_c)
    {
      ASSERT_MSG(DYNA_REC, !single, "Tried to apply 25-bit precision to single");
      Force25BitPrecision(rounded_c_reg, VC);
    }

    switch (op5)
    {
    case 18:
      m_float_emit.FDIV(result_reg, VA, VB);
      break;
    case 20:
      m_float_emit.FSUB(result_reg, VA, VB);
      break;
    case 21:
      m_float_emit.FADD(result_reg, VA, VB);
      break;
    case 25:
      m_float_emit.FMUL(result_reg, VA, rounded_c_reg);
      break;
    // While it may seem like PowerPC's nmadd/nmsub map to AArch64's nmadd/msub [sic],
    // the subtly different definitions affect how signed zeroes are handled.
    // Also, PowerPC's nmadd/nmsub perform rounding before the final negation.
    // So, we negate using a separate FNEG instruction instead of using AArch64's nmadd/msub.
    case 28:  // fmsub: "D = A*C - B" vs "Vd = (-Va) + Vn*Vm"
    case 30:  // fnmsub: "D = -(A*C - B)" vs "Vd = -((-Va) + Vn*Vm)"
      if (nonfused)
      {
        m_float_emit.FMUL(nonfused_reg, VA, rounded_c_reg);
        m_float_emit.FSUB(result_reg, nonfused_reg, VB);
      }
      else
      {
        m_float_emit.FNMSUB(result_reg, VA, rounded_c_reg, VB);
      }
      break;
    case 29:  // fmadd: "D = A*C + B" vs "Vd = Va + Vn*Vm"
    case 31:  // fnmadd: "D = -(A*C + B)" vs "Vd = -(Va + Vn*Vm)"
      if (nonfused)
      {
        m_float_emit.FMUL(nonfused_reg, VA, rounded_c_reg);
        m_float_emit.FADD(result_reg, nonfused_reg, VB);
      }
      else
      {
        m_float_emit.FMADD(result_reg, VA, rounded_c_reg, VB);
      }
      break;
    default:
      ASSERT_MSG(DYNA_REC, 0, "fp_arith");
      break;
    }

    Common::SmallVector<FixupBranch, 4> nan_fixups;
    std::optional<FixupBranch> nan_early_fixup;
    if (m_accurate_nans)
    {
      // Check if we need to handle NaNs
      m_float_emit.FCMP(result_reg);
      FixupBranch no_nan = B(CCFlags::CC_VC);
      FixupBranch nan = B();
      SetJumpTarget(no_nan);

      SwitchToFarCode();
      SetJumpTarget(nan);

      Common::SmallVector<ARM64Reg, 3> inputs;
      inputs.push_back(VA);
      if (use_b && VA != VB)
        inputs.push_back(VB);
      if (use_c && VA != VC && (!use_b || VB != VC))
        inputs.push_back(VC);

      // If any inputs are NaNs, pick the first NaN of them and set its quiet bit.
      // However, we can skip checking the last input, because if exactly one input is NaN, AArch64
      // arithmetic instructions automatically pick that NaN and make it quiet, just like we want.
      for (size_t i = 0; i < inputs.size() - 1; ++i)
      {
        const ARM64Reg input = inputs[i];

        m_float_emit.FCMP(input);
        FixupBranch skip = B(CCFlags::CC_VC);

        // Make the NaN quiet
        m_float_emit.FADD(VD, input, input);

        nan_fixups.push_back(B());

        SetJumpTarget(skip);
      }

      if (negate_result)
      {
        // If we have a NaN, we must not execute FNEG.
        if (result_reg != VD)
          m_float_emit.MOV(EncodeRegToDouble(VD), EncodeRegToDouble(result_reg));
        nan_fixups.push_back(B());
      }
      else
      {
        nan_early_fixup = B();
      }

      SwitchToNearCode();
    }

    // Read the comment in the interpreter function NI_madd_msub to find out what's going on here
    if (error_free_transformation)
    {
      // We've calculated s := a + b (with a = VA * rounded_c_reg, b = negate_b ? -VB : VB)

      // a' := s - b
      if (negate_b)
        m_float_emit.FADD(ARM64Reg::D1, result_reg, VB);
      else
        m_float_emit.FSUB(ARM64Reg::D1, result_reg, VB);

      // b' := s - a'
      m_float_emit.FSUB(ARM64Reg::D2, result_reg, ARM64Reg::D1);

      // da := a - a'
      if (nonfused)
      {
        m_float_emit.FMUL(EncodeRegToDouble(V0Q), VA, rounded_c_reg);
        m_float_emit.FSUB(ARM64Reg::D1, EncodeRegToDouble(V0Q), ARM64Reg::D1);
      }
      else
      {
        m_float_emit.FNMSUB(ARM64Reg::D1, VA, rounded_c_reg, ARM64Reg::D1);
      }

      // db := b - b'
      // (Transformed into -db := b' - b)
      if (negate_b)
        m_float_emit.FADD(ARM64Reg::D2, ARM64Reg::D2, VB);
      else
        m_float_emit.FSUB(ARM64Reg::D2, ARM64Reg::D2, VB);

      BL(GetAsmRoutines()->fmadds_eft);
    }

    if (nan_early_fixup)
      SetJumpTarget(*nan_early_fixup);

    // PowerPC's nmadd/nmsub perform rounding before the final negation, which is not the case
    // for any of AArch64's FMA instructions, so we negate using a separate instruction.
    if (negate_result)
      m_float_emit.FNEG(VD, result_reg);
    else if (result_reg != VD)
      m_float_emit.MOV(EncodeRegToDouble(VD), EncodeRegToDouble(result_reg));

    for (FixupBranch fixup : nan_fixups)
      SetJumpTarget(fixup);
  }

  if (output_is_single)
  {
    ASSERT_MSG(DYNA_REC, single == inputs_are_singles_func(),
               "Register allocation turned singles into doubles in the middle of fp_arith");

    fpr.FixSinglePrecision(d);
  }

  if (error_free_transformation)
    gpr.Unlock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W30);

  SetFPRFIfNeeded(output_is_single, VD);

  if (error_free_transformation)
    fpr.Unlock(ARM64Reg::Q0, ARM64Reg::Q1, ARM64Reg::Q2);
}

void JitArm64::fp_logic(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);

  const u32 b = inst.FB;
  const u32 d = inst.FD;
  const u32 op10 = inst.SUBOP10;

  // MR with source === dest => no-op
  if (op10 == 72 && b == d)
    return;

  const bool single = fpr.IsSingle(b, true);
  const u8 size = single ? 32 : 64;

  const RegType type = single ? RegType::LowerPairSingle : RegType::LowerPair;
  const auto reg_encoder = single ? EncodeRegToSingle : EncodeRegToDouble;

  const ARM64Reg VB = fpr.R(b, type);
  const ARM64Reg VD = fpr.RW(d, type);

  switch (op10)
  {
  case 40:
    m_float_emit.FNEG(reg_encoder(VD), reg_encoder(VB));
    break;
  case 72:
    m_float_emit.INS(size, VD, 0, VB, 0);
    break;
  case 136:
    m_float_emit.FABS(reg_encoder(VD), reg_encoder(VB));
    m_float_emit.FNEG(reg_encoder(VD), reg_encoder(VD));
    break;
  case 264:
    m_float_emit.FABS(reg_encoder(VD), reg_encoder(VB));
    break;
  default:
    ASSERT_MSG(DYNA_REC, 0, "fp_logic");
    break;
  }

  ASSERT_MSG(DYNA_REC, single == fpr.IsSingle(b, true),
             "Register allocation turned singles into doubles in the middle of fp_logic");
}

// FPSCR.NI sets FPCR.FZ, which would flush a denormal selector to zero in FCMPE, so NI=1 runs the
// interpreter (before any register is touched).
void JitArm64::fselx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);

  FlushCarry();
  {
    constexpr u32 fpscr_ni = 1U << 2;
    auto WA = gpr.GetScopedReg();
    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
    TST(WA, LogicalImm(fpscr_ni, GPRSize::B32));
    FixupBranch fast = B(CCFlags::CC_EQ);
    FixupBranch slow = B();
    EmitInterpreterFallback(inst, slow, WA);
    SetJumpTarget(fast);
  }

  const u32 a = inst.FA;
  const u32 b = inst.FB;
  const u32 c = inst.FC;
  const u32 d = inst.FD;

  const bool b_and_c_singles = fpr.IsSingle(b, true) && fpr.IsSingle(c, true);
  const RegType b_and_c_type = b_and_c_singles ? RegType::LowerPairSingle : RegType::LowerPair;
  const auto b_and_c_reg_encoder = b_and_c_singles ? EncodeRegToSingle : EncodeRegToDouble;

  const bool a_single = fpr.IsSingle(a, true) && (b_and_c_singles || (a != b && a != c));
  const RegType a_type = a_single ? RegType::LowerPairSingle : RegType::LowerPair;
  const auto a_reg_encoder = a_single ? EncodeRegToSingle : EncodeRegToDouble;

  const ARM64Reg VA = fpr.R(a, a_type);
  const ARM64Reg VB = fpr.R(b, b_and_c_type);
  const ARM64Reg VC = fpr.R(c, b_and_c_type);

  // If a == d, the RW call below may change the type of a to double. This is okay, because the
  // actual value in the register is not altered by RW. So let's just assert before calling RW.
  ASSERT_MSG(DYNA_REC, a_single == fpr.IsSingle(a, true),
             "Register allocation turned singles into doubles in the middle of fselx");

  const ARM64Reg VD = fpr.RW(d, b_and_c_type);

  m_float_emit.FCMPE(a_reg_encoder(VA));
  m_float_emit.FCSEL(b_and_c_reg_encoder(VD), b_and_c_reg_encoder(VC), b_and_c_reg_encoder(VB),
                     CC_GE);

  ASSERT_MSG(DYNA_REC, b_and_c_singles == (fpr.IsSingle(b, true) && fpr.IsSingle(c, true)),
             "Register allocation turned singles into doubles in the middle of fselx");
}

// Falls back, before any state changes, unless the double in x_in (bits << 1, sign dropped) is
// zero or has an exponent field of at least first_exponent and a magnitude below exclusive_limit.
// NaN, Inf, denormal and out-of-range operands raise or flush things the native paths do not model.
void JitArm64::EmitConversionGuard(UGeckoInstruction inst, ARM64Reg x_in, ARM64Reg x_tmp,
                                   ARM64Reg x_range, ARM64Reg w_scratch, u64 first_exponent,
                                   u64 exclusive_limit)
{
  MOVI2R(x_tmp, first_exponent << 53);
  SUB(x_tmp, x_in, x_tmp);
  MOVI2R(x_range, exclusive_limit - (first_exponent << 53));
  CMP(x_tmp, x_range);
  CCMP(x_in, 0, 0b0100, CCFlags::CC_HS);
  FixupBranch fast = B(CCFlags::CC_EQ);
  FixupBranch slow = B();
  EmitInterpreterFallback(inst, slow, w_scratch);
  SetJumpTarget(fast);
}

// Sets FPSCR.FI/FR for a conversion whose result's magnitude is x_result (bits << 1, sign dropped)
// against the input's x_in, as the interpreter does: clear both if exact, otherwise FI=1,
// FR=|result| > |input|, XX=1, FX=1 if XX was clear, and recompute VX and FEX. MSR.FE0/FE1 are
// never set in user mode, so no program exception can follow.
void JitArm64::EmitUpdateFIFR(ARM64Reg x_result, ARM64Reg x_in, ARM64Reg w_fpscr, ARM64Reg w_tmp)
{
  constexpr u32 fpscr_fi = 1U << 17;
  constexpr u32 fpscr_fr = 1U << 18;

  LDR(IndexType::Unsigned, w_fpscr, PPC_REG, PPCSTATE_OFF(fpscr));
  AND(w_fpscr, w_fpscr, LogicalImm(~(fpscr_fi | fpscr_fr), GPRSize::B32));
  CMP(x_result, x_in);
  FixupBranch exact = B(CCFlags::CC_EQ);

  CSET(w_tmp, CCFlags::CC_HI);
  ORR(w_fpscr, w_fpscr, w_tmp, ArithOption(w_tmp, ShiftType::LSL, 18));
  ORR(w_fpscr, w_fpscr, LogicalImm(fpscr_fi, GPRSize::B32));
  TST(w_fpscr, LogicalImm(FPSCR_XX, GPRSize::B32));
  ORR(w_tmp, w_fpscr, LogicalImm(FPSCR_FX, GPRSize::B32));
  CSEL(w_fpscr, w_fpscr, w_tmp, CCFlags::CC_NEQ);
  ORR(w_fpscr, w_fpscr, LogicalImm(FPSCR_XX, GPRSize::B32));
  UpdateFPExceptionSummary(w_fpscr);

  SetJumpTarget(exact);
  STR(IndexType::Unsigned, w_fpscr, PPC_REG, PPCSTATE_OFF(fpscr));
}

// Guarded fast path for frsp: zero and finite doubles whose magnitude is a normal single or larger
// (an overflow rounds to Inf or FLT_MAX in the host's mode, as the interpreter's cast does). A NaN,
// Inf or operand below the smallest single normal (which NI=1 flushes) falls back.
void JitArm64::frspx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  const u32 b = inst.FB;
  const u32 d = inst.FD;

  FlushCarry();

  const ARM64Reg VB = EncodeRegToDouble(fpr.R(b, RegType::LowerPair));

  auto WA = gpr.GetScopedReg();
  auto WB = gpr.GetScopedReg();
  auto WC = gpr.GetScopedReg();
  const ARM64Reg XA = EncodeRegTo64(WA);
  const ARM64Reg XB = EncodeRegTo64(WB);
  const ARM64Reg XC = EncodeRegTo64(WC);

  m_float_emit.FMOV(XA, VB);
  LSL(XB, XA, 1);
  EmitConversionGuard(inst, XB, XA, XC, WA, 0x381, 0x7ffULL << 53);

  const ARM64Reg VD = fpr.RW(d, RegType::DuplicatedSingle);
  m_float_emit.FCVT(32, 64, EncodeRegToDouble(VD), VB);

  {
    const auto V0 = fpr.GetScopedReg();
    m_float_emit.FCVT(64, 32, EncodeRegToDouble(V0), EncodeRegToSingle(VD));
    m_float_emit.FMOV(XA, EncodeRegToDouble(V0));
    LSL(XA, XA, 1);
  }
  EmitUpdateFIFR(XA, XB, WC, WA);

  WC.Unlock();
  WB.Unlock();
  WA.Unlock();

  SetFPRFIfNeeded(true, VD);
}

// Guarded fast path for fcmpu and fcmpo: a NaN operand (which sets VXSNAN or VXVC in the
// interpreter) leaves through EmitInterpreterFallback before CR or FPSCR is touched. Without a NaN
// neither instruction raises anything, so the result is only the CR field and FPSCR.FPCC. With NI=1
// FCMP flushes denormal doubles, as the interpreter's own compare does on this host.
void JitArm64::FloatCompare(UGeckoInstruction inst)
{
  const u32 a = inst.FA;
  const u32 b = inst.FB;
  const int crf = inst.CRFD;

  FlushCarry();

  const ARM64Reg VA = EncodeRegToDouble(fpr.R(a, RegType::LowerPair));
  const ARM64Reg VB = EncodeRegToDouble(fpr.R(b, RegType::LowerPair));

  // Allocate scratch GPRs before branching so far-code flushing never evicts cached GPRs.
  auto WA = gpr.GetScopedReg();
  auto WB = gpr.GetScopedReg();
  auto WC = gpr.GetScopedReg();
  gpr.BindCRToRegister(crf, false);
  const ARM64Reg XCR = gpr.CR(crf);

  m_float_emit.FCMP(VA, VB);

  FixupBranch fast = B(CCFlags::CC_VC);
  FixupBranch slow = B();
  EmitInterpreterFallback(inst, slow, WA);
  SetJumpTarget(fast);

  // FCMP leaves GT for a > b, MI for a < b and EQ otherwise (the unordered case has left).
  MOVI2R(EncodeRegTo64(WA), 1);
  MOVI2R(EncodeRegTo64(WB), ~(1ULL << PowerPC::CR_EMU_SO_BIT));
  CSEL(XCR, EncodeRegTo64(WA), ARM64Reg::ZR, CCFlags::CC_GT);
  CSEL(XCR, EncodeRegTo64(WB), XCR, CCFlags::CC_MI);

  if (!m_fprf)
    return;

  MOVI2R(WA, PowerPC::CR_GT << FPRF_SHIFT);
  MOVI2R(WB, PowerPC::CR_EQ << FPRF_SHIFT);
  CSEL(WA, WA, WB, CCFlags::CC_GT);
  MOVI2R(WB, PowerPC::CR_LT << FPRF_SHIFT);
  CSEL(WA, WB, WA, CCFlags::CC_MI);

  LDR(IndexType::Unsigned, WB, PPC_REG, PPCSTATE_OFF(fpscr));
  std::optional<FixupBranch> skip_fprf;
  if (!js.op->wantsFPRF)
  {
    // A later FL_SET_FPRF op preserves FPRF when VE=1 or ZE=1 suppresses its write.
    MOVI2R(WC, FPSCR_VE | FPSCR_ZE);
    TST(WB, WC);
    skip_fprf = B(CCFlags::CC_EQ);
  }

  AND(WB, WB, LogicalImm(~FPCC_MASK, GPRSize::B32));
  ORR(WB, WB, WA);
  STR(IndexType::Unsigned, WB, PPC_REG, PPCSTATE_OFF(fpscr));

  if (skip_fprf)
    SetJumpTarget(*skip_fprf);
}

void JitArm64::fcmpX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(jo.fp_exceptions);

  FloatCompare(inst);
}

// Guarded fast path for fctiw and fctiwz: zero and normal doubles of magnitude below 2^31 - 1, where
// the result is in range whatever the rounding mode. NaN, Inf, denormals and larger values fall back.
void JitArm64::fctiwx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  const u32 b = inst.FB;
  const u32 d = inst.FD;
  const bool is_fctiwzx = inst.SUBOP10 == 15;

  FlushCarry();

  const ARM64Reg VB = EncodeRegToDouble(fpr.R(b, RegType::LowerPair));

  auto WA = gpr.GetScopedReg();
  auto WB = gpr.GetScopedReg();
  auto WC = gpr.GetScopedReg();
  auto WD = gpr.GetScopedReg();
  const ARM64Reg XA = EncodeRegTo64(WA);
  const ARM64Reg XB = EncodeRegTo64(WB);
  const ARM64Reg XC = EncodeRegTo64(WC);
  const ARM64Reg XD = EncodeRegTo64(WD);

  m_float_emit.FMOV(XA, VB);
  LSL(XB, XA, 1);
  EmitConversionGuard(inst, XB, XC, XD, WC, 1, 0x41dfffffffc00000ULL << 1);

  const auto V0 = fpr.GetScopedReg();
  const ARM64Reg D0 = EncodeRegToDouble(V0);

  if (is_fctiwzx)
  {
    m_float_emit.FCVTS(WC, VB, RoundingMode::Z);
  }
  else
  {
    m_float_emit.FRINTI(D0, VB);
    m_float_emit.FCVTS(WC, D0, RoundingMode::Z);
  }

  m_float_emit.SCVTF(D0, WC);
  m_float_emit.FMOV(XD, D0);
  LSL(XD, XD, 1);

  // The upper word is 0xfff80000, or 0xfff80001 when the integer is 0 and the input's sign is set
  CMP(WC, 0);
  CCMP(XA, 0, 0b0000, CCFlags::CC_EQ);
  CSET(XA, CCFlags::CC_MI);
  ORR(XC, XC, LogicalImm(0xFFF8'0000'0000'0000ULL, GPRSize::B64));
  ORR(XC, XC, XA, ArithOption(XA, ShiftType::LSL, 32));

  const ARM64Reg VD = EncodeRegToDouble(fpr.RW(d, RegType::LowerPair));
  m_float_emit.FMOV(VD, XC);

  EmitUpdateFIFR(XD, XB, WA, WC);
}

void JitArm64::fresx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || jo.div_by_zero_exceptions);

  const u32 b = inst.FB;
  const u32 d = inst.FD;
  fpr.Lock(ARM64Reg::Q0);

  const ARM64Reg VB = fpr.R(b, RegType::LowerPair);
  const ARM64Reg VD = fpr.RW(d, RegType::Duplicated);

  gpr.Lock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W4, ARM64Reg::W30);

  m_float_emit.FMOV(ARM64Reg::X1, EncodeRegToDouble(VB));
  m_float_emit.FRECPE(ARM64Reg::D0, EncodeRegToDouble(VB));

  BL(GetAsmRoutines()->fres);

  m_float_emit.FMOV(EncodeRegToDouble(VD), ARM64Reg::X0);

  SetFPRFIfNeeded(false, ARM64Reg::X0);

  gpr.Unlock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W4, ARM64Reg::W30);
  fpr.Unlock(ARM64Reg::Q0);
}

void JitArm64::frsqrtex(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITFloatingPointOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions || jo.div_by_zero_exceptions);

  const u32 b = inst.FB;
  const u32 d = inst.FD;

  fpr.Lock(ARM64Reg::Q0);

  const ARM64Reg VB = fpr.R(b, RegType::LowerPair);
  const ARM64Reg VD = fpr.RW(d, RegType::LowerPair);

  gpr.Lock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W30);

  m_float_emit.FMOV(ARM64Reg::X1, EncodeRegToDouble(VB));
  m_float_emit.FRSQRTE(ARM64Reg::D0, EncodeRegToDouble(VB));

  BL(GetAsmRoutines()->frsqrte);

  m_float_emit.FMOV(EncodeRegToDouble(VD), ARM64Reg::X0);

  SetFPRFIfNeeded(false, ARM64Reg::X0);

  gpr.Unlock(ARM64Reg::W0, ARM64Reg::W1, ARM64Reg::W2, ARM64Reg::W3, ARM64Reg::W30);
  fpr.Unlock(ARM64Reg::Q0);
}

// Since the following float conversion functions are used in non-arithmetic PPC float
// instructions, they must convert floats bitexact and never flush denormals to zero or turn SNaNs
// into QNaNs. This means we can't just use FCVT/FCVTL/FCVTN.

void JitArm64::ConvertDoubleToSingleLower(ARM64Reg dest_reg, ARM64Reg src_reg)
{
  FlushCarry();

  const BitSet32 gpr_saved = gpr.GetCallerSavedUsed() & BitSet32{0, 1, 2, 3, 30};
  ABI_PushRegisters(gpr_saved);

  m_float_emit.FMOV(ARM64Reg::X0, EncodeRegToDouble(src_reg));
  BL(cdts);
  m_float_emit.FMOV(EncodeRegToSingle(dest_reg), ARM64Reg::W1);

  ABI_PopRegisters(gpr_saved);
}

void JitArm64::ConvertSingleToDoubleLower(size_t guest_reg, ARM64Reg dest_reg, ARM64Reg src_reg,
                                          ARM64Reg scratch_reg)
{
  ASSERT(scratch_reg != src_reg);

  if (js.fpr_is_store_safe[guest_reg])
  {
    m_float_emit.FCVT(64, 32, EncodeRegToDouble(dest_reg), EncodeRegToDouble(src_reg));
    return;
  }

  const bool switch_to_farcode = !IsInFarCode();

  FlushCarry();

  // Do we know that the input isn't NaN, and that the input isn't denormal or FPCR.FZ is not set?
  // (This check unfortunately also catches zeroes)

  FixupBranch fast;
  if (scratch_reg != ARM64Reg::INVALID_REG)
  {
    m_float_emit.FABS(EncodeRegToSingle(scratch_reg), EncodeRegToSingle(src_reg));
    m_float_emit.FCMP(EncodeRegToSingle(scratch_reg));
    fast = B(CCFlags::CC_GT);

    if (switch_to_farcode)
    {
      FixupBranch slow = B();

      SwitchToFarCode();
      SetJumpTarget(slow);
    }
  }

  // If no (or if we don't have a scratch register), call the bit-exact routine

  const BitSet32 gpr_saved = gpr.GetCallerSavedUsed() & BitSet32{0, 1, 2, 3, 4, 30};
  ABI_PushRegisters(gpr_saved);

  m_float_emit.FMOV(ARM64Reg::W0, EncodeRegToSingle(src_reg));
  BL(cstd);
  m_float_emit.FMOV(EncodeRegToDouble(dest_reg), ARM64Reg::X1);

  ABI_PopRegisters(gpr_saved);

  // If yes, do a fast conversion with FCVT

  if (scratch_reg != ARM64Reg::INVALID_REG)
  {
    FixupBranch continue1 = B();

    if (switch_to_farcode)
      SwitchToNearCode();

    SetJumpTarget(fast);

    m_float_emit.FCVT(64, 32, EncodeRegToDouble(dest_reg), EncodeRegToDouble(src_reg));

    SetJumpTarget(continue1);
  }
}

void JitArm64::ConvertSingleToDoublePair(size_t guest_reg, ARM64Reg dest_reg, ARM64Reg src_reg,
                                         ARM64Reg scratch_reg)
{
  ASSERT(scratch_reg != src_reg);

  if (js.fpr_is_store_safe[guest_reg])
  {
    m_float_emit.FCVTL(64, EncodeRegToDouble(dest_reg), EncodeRegToDouble(src_reg));
    return;
  }

  const bool switch_to_farcode = !IsInFarCode();

  FlushCarry();

  // Do we know that neither input is NaN, and that neither input is denormal or FPCR.FZ is not set?
  // (This check unfortunately also catches zeroes)

  FixupBranch fast;
  if (scratch_reg != ARM64Reg::INVALID_REG)
  {
    // Set each 32-bit element of scratch_reg to 0x0000'0000 or 0xFFFF'FFFF depending on whether
    // the absolute value of the corresponding element in src_reg compares greater than 0
    m_float_emit.MOVI(64, EncodeRegToDouble(scratch_reg), 0);
    m_float_emit.FACGT(32, EncodeRegToDouble(scratch_reg), EncodeRegToDouble(src_reg),
                       EncodeRegToDouble(scratch_reg));

    // 0x0000'0000'0000'0000 (zero)     -> 0x0000'0000'0000'0000 (zero)
    // 0x0000'0000'FFFF'FFFF (denormal) -> 0xFF00'0000'FFFF'FFFF (normal)
    // 0xFFFF'FFFF'0000'0000 (NaN)      -> 0x00FF'FFFF'0000'0000 (normal)
    // 0xFFFF'FFFF'FFFF'FFFF (NaN)      -> 0xFFFF'FFFF'FFFF'FFFF (NaN)
    m_float_emit.INS(8, EncodeRegToDouble(scratch_reg), 7, EncodeRegToDouble(scratch_reg), 0);

    // Is scratch_reg a NaN (0xFFFF'FFFF'FFFF'FFFF)?
    m_float_emit.FCMP(EncodeRegToDouble(scratch_reg));
    fast = B(CCFlags::CC_VS);

    if (switch_to_farcode)
    {
      FixupBranch slow = B();

      SwitchToFarCode();
      SetJumpTarget(slow);
    }
  }

  // If no (or if we don't have a scratch register), call the bit-exact routine

  const BitSet32 gpr_saved = gpr.GetCallerSavedUsed() & BitSet32{0, 1, 2, 3, 4, 30};
  ABI_PushRegisters(gpr_saved);

  m_float_emit.FMOV(ARM64Reg::W0, EncodeRegToSingle(src_reg));
  BL(cstd);
  m_float_emit.UMOV(32, ARM64Reg::W0, src_reg, 1);
  m_float_emit.FMOV(EncodeRegToDouble(dest_reg), ARM64Reg::X1);
  BL(cstd);
  m_float_emit.INS(64, dest_reg, 1, ARM64Reg::X1);

  ABI_PopRegisters(gpr_saved);

  // If yes, do a fast conversion with FCVTL

  if (scratch_reg != ARM64Reg::INVALID_REG)
  {
    FixupBranch continue1 = B();

    if (switch_to_farcode)
      SwitchToNearCode();

    SetJumpTarget(fast);
    m_float_emit.FCVTL(64, EncodeRegToDouble(dest_reg), EncodeRegToDouble(src_reg));

    SetJumpTarget(continue1);
  }
}

bool JitArm64::IsFPRStoreSafe(size_t guest_reg) const
{
  return js.fpr_is_store_safe[guest_reg];
}

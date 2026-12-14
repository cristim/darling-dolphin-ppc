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
#include "Core/PowerPC/JitCommon/FPArithWindow.h"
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

  // Double arithmetic computes straight into fD: its operands are range-checked beforehand (see
  // the input guard below). Singles compute into a scratch register, as they round afterwards.
  const bool range_guard = !single && !is_fsqrt;
  Arm64GPRCache::ScopedARM64Reg WC;
  Arm64FPRCache::ScopedARM64Reg VT;
  Arm64FPRCache::ScopedARM64Reg VT2;
  if (single || range_guard)
    WC = gpr.GetScopedReg();
  if (single)
  {
    VT = fpr.GetScopedReg();
    if (op5 == 29)
      VT2 = fpr.GetScopedReg();
  }
  const ARM64Reg XC = (single || range_guard) ? EncodeRegTo64(WC) : ARM64Reg::INVALID_REG;
  const ARM64Reg DT = single ? EncodeRegToDouble(VT) : ARM64Reg::INVALID_REG;

  // Conditional branches cannot reach far code, so each guard hops over an unconditional branch.
  Common::SmallVector<FixupBranch, 8> slow;
  const auto slow_unless = [&](CCFlags pass) {
    FixupBranch skip = B(pass);
    slow.push_back(B());
    SetJumpTarget(skip);
  };

  // Pre-operation guard: fall back before mutating fD or FPSCR on any non-finite input,
  // fdiv non-normal divisor (+-0.0 or denormal, which flushes to 0.0 under FPSCR.NI=1),
  // or fsqrt input < 0.0 (and -0.0, which has bit 63 set).
  if (is_fsqrt)
  {
    m_float_emit.FMOV(XA, VB);
    MOVI2R(XB, Common::DOUBLE_EXP);
    CMP(XA, XB);
    slow_unless(CCFlags::CC_LO);
  }
  else if (range_guard)
  {
    // Operands in the window of FPArithWindow.h cannot overflow or underflow the result, so the
    // interpreter's OX and UX are not needed. A zero operand is let through by the cold recheck.
    const JitCommon::FPArithWindow win = JitCommon::GetFPArithWindow(op5);
    struct Operand
    {
      ARM64Reg reg;
      bool zero_ok;  // not for a divisor
    };
    Common::SmallVector<Operand, 3> operands;
    operands.push_back({VA, true});
    if (op5 == 25)
      operands.push_back({VC, true});
    else
      operands.push_back({VB, !is_fdiv});
    if (use_a && use_b && use_c)
      operands.push_back({VC, true});

    // (bits << 1) + bias is below limit exactly when the exponent field is in the window: the
    // sign is shifted out, and zero lands on bias, which is not.
    const u64 limit = u64{win.hi - win.lo + 1} << 53;
    const u64 bias = u64{0} - (u64{win.lo} << 53);
    MOVI2R(XB, limit);
    MOVI2R(XC, bias);
    bool first = true;
    for (const Operand& op : operands)
    {
      m_float_emit.FMOV(XA, op.reg);
      ADD(XA, XC, XA, ArithOption(XA, ShiftType::LSL, 1));
      if (first)
        CMP(XA, XB);
      else
        CCMP(XA, XB, 0b0010, CCFlags::CC_LO);
      first = false;
    }
    FixupBranch in_window = B(CCFlags::CC_LO);
    FixupBranch recheck = B();
    SetJumpTarget(in_window);
    const u8* resume = GetCodePtr();

    // Cold recheck: a zero operand is exact, so it passes in place of the window.
    SwitchToFarCode();
    SetJumpTarget(recheck);
    for (const Operand& op : operands)
    {
      m_float_emit.FMOV(XA, op.reg);
      ADD(XA, XC, XA, ArithOption(XA, ShiftType::LSL, 1));
      CMP(XA, XB);
      if (op.zero_ok)
      {
        FixupBranch ok = B(CCFlags::CC_LO);
        CMP(XA, XC);
        slow.push_back(B(CCFlags::CC_NEQ));
        SetJumpTarget(ok);
      }
      else
      {
        slow.push_back(B(CCFlags::CC_HS));
      }
    }
    B(resume);
    SwitchToNearCode();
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
    slow_unless(CCFlags::CC_LO);
  }

  // Falls back unless a zero result is exact, in XA after the result was shifted left
  const auto check_zero_operands = [&] {
    m_float_emit.FMOV(XA, VA);
    LSL(XA, XA, 1);
    if (op5 == 18)
    {
      CMP(XA, ARM64Reg::ZR);
    }
    else if (op5 == 20 || op5 == 21)
    {
      m_float_emit.FMOV(XB, VB);
      LSL(XB, XB, 1);
      CMP(XA, XB);
    }
    else
    {
      m_float_emit.FMOV(XB, VC);
      LSL(XB, XB, 1);
      CMP(XA, ARM64Reg::ZR);
      CCMP(XB, 0, 0b0100, CCFlags::CC_NEQ);
    }
    slow_unless(CCFlags::CC_EQ);
  };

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

    // Native results are strictly between 2^-126 and 2^127: 2^-126 itself can be a tiny result
    // that rounded up (UX). A zero is native only when it is exact: for add and sub when the
    // operands cancel (any other zero sum is an NI flush), for mul, div and fma when an operand is
    // zero.
    constexpr u64 min_exp = u64{1023 - 126} << 53;
    constexpr u64 max_exp = u64{1023 + 127} << 53;
    LSL(XA, XA, 1);
    MOVI2R(XB, min_exp + 1);
    SUB(XB, XA, XB);
    MOVI2R(XC, max_exp - min_exp - 1);
    CMP(XB, XC);
    FixupBranch in_range = B(CCFlags::CC_LO);
    CMP(XA, ARM64Reg::ZR);
    slow_unless(CCFlags::CC_EQ);
    if (!is_fsqrt)
      check_zero_operands();
    SetJumpTarget(in_range);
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
    m_float_emit.FMUL(VD, VA, VC);
    break;
  case 28:  // fmsub: D = A*C - B
  case 30:  // fnmsub: D = -(A*C - B), rounded before negation
    m_float_emit.FNMSUB(VD, VA, VC, VB);
    break;
  default:  // fmadd, fnmadd
    m_float_emit.FMADD(VD, VA, VC, VB);
    break;
  }

  if (op5 == 25)
  {
    // Interpreter::fmulx clears FPSCR.FI and FPSCR.FR unconditionally.
    constexpr u32 fpscr_fi_fr = (1U << 17) | (1U << 18);
    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
    AND(WA, WA, LogicalImm(~fpscr_fi_fr, GPRSize::B32));
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  }
  else if (op5 >= 30)
  {
    m_float_emit.FNEG(VD, VD);
  }

  WC.Unlock();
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

// Guarded fast path for frsp: zero and finite doubles whose magnitude is from the smallest single
// normal up to below 2^127, so neither OX nor UX can be raised. A NaN, Inf, an operand below the
// smallest single normal (which NI=1 flushes, and which can raise UX) or one that can overflow
// (OX) falls back.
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
  EmitConversionGuard(inst, XB, XA, XC, WA, 0x381, 0x47eULL << 53);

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

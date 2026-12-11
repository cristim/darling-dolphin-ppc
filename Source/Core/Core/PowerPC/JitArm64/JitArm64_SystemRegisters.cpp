// Copyright 2014 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitArm64/Jit.h"

#include <array>

#include "Common/Arm64Emitter.h"
#include "Common/Assert.h"
#include "Common/CommonTypes.h"
#include "Common/MathUtil.h"
#include "Common/SmallVector.h"

#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/Host.h"
#include "Core/PowerPC/Interpreter/ExceptionUtils.h"
#include "Core/PowerPC/PPCTables.h"
#include "Core/PowerPC/PowerPC.h"

using namespace Arm64Gen;

void JitArm64::GetCRFieldBit(int field, int bit, ARM64Reg out)
{
  ARM64Reg CR = gpr.CR(field);
  ARM64Reg WCR = EncodeRegTo32(CR);

  switch (bit)
  {
  case PowerPC::CR_SO_BIT:  // check bit 59 set
    UBFX(out, CR, PowerPC::CR_EMU_SO_BIT, 1);
    break;

  case PowerPC::CR_EQ_BIT:  // check bits 31-0 == 0
    CMP(WCR, ARM64Reg::WZR);
    CSET(out, CC_EQ);
    break;

  case PowerPC::CR_GT_BIT:  // check val > 0
    CMP(CR, ARM64Reg::ZR);
    CSET(out, CC_GT);
    break;

  case PowerPC::CR_LT_BIT:  // check bit 62 set
    UBFX(out, CR, PowerPC::CR_EMU_LT_BIT, 1);
    break;

  default:
    ASSERT_MSG(DYNA_REC, false, "Invalid CR bit");
  }
}

void JitArm64::SetCRFieldBit(int field, int bit, ARM64Reg in, bool negate,
                             bool bits_1_to_31_are_set)
{
  gpr.BindCRToRegister(field, true);
  ARM64Reg CR = gpr.CR(field);

  if (bit != PowerPC::CR_GT_BIT)
    FixGTBeforeSettingCRFieldBit(CR);

  switch (bit)
  {
  case PowerPC::CR_SO_BIT:  // set bit 59 to input
    BFI(CR, in, PowerPC::CR_EMU_SO_BIT, 1);
    if (negate)
      EOR(CR, CR, LogicalImm(1ULL << PowerPC::CR_EMU_SO_BIT, GPRSize::B64));
    break;

  case PowerPC::CR_EQ_BIT:  // clear low 32 bits, set bit 0 to !input
    AND(CR, CR, LogicalImm(0xFFFF'FFFF'0000'0000, GPRSize::B64));
    ORR(CR, CR, in);
    if (!negate)
      EOR(CR, CR, LogicalImm(bits_1_to_31_are_set ? 0xFFFF'FFFFULL : 1ULL, GPRSize::B64));
    else if (bits_1_to_31_are_set)
      AND(CR, CR, LogicalImm(0xFFFF'FFFF'0000'0001ULL, GPRSize::B64));
    break;

  case PowerPC::CR_GT_BIT:  // set bit 63 to !input
    BFI(CR, in, 63, 1);
    if (!negate)
      EOR(CR, CR, LogicalImm(1ULL << 63, GPRSize::B64));
    break;

  case PowerPC::CR_LT_BIT:  // set bit 62 to input
    BFI(CR, in, PowerPC::CR_EMU_LT_BIT, 1);
    if (negate)
      EOR(CR, CR, LogicalImm(1ULL << PowerPC::CR_EMU_LT_BIT, GPRSize::B64));
    break;
  }

  ORR(CR, CR, LogicalImm(1ULL << 32, GPRSize::B64));
}

void JitArm64::ClearCRFieldBit(int field, int bit)
{
  gpr.BindCRToRegister(field, true);
  ARM64Reg XA = gpr.CR(field);

  switch (bit)
  {
  case PowerPC::CR_SO_BIT:
    AND(XA, XA, LogicalImm(~(u64(1) << PowerPC::CR_EMU_SO_BIT), GPRSize::B64));
    break;

  case PowerPC::CR_EQ_BIT:
    FixGTBeforeSettingCRFieldBit(XA);
    ORR(XA, XA, LogicalImm(1, GPRSize::B64));
    break;

  case PowerPC::CR_GT_BIT:
    ORR(XA, XA, LogicalImm(u64(1) << 63, GPRSize::B64));
    break;

  case PowerPC::CR_LT_BIT:
    AND(XA, XA, LogicalImm(~(u64(1) << PowerPC::CR_EMU_LT_BIT), GPRSize::B64));
    break;
  }
}

void JitArm64::SetCRFieldBit(int field, int bit)
{
  gpr.BindCRToRegister(field, true);
  ARM64Reg XA = gpr.CR(field);

  if (bit != PowerPC::CR_GT_BIT)
    FixGTBeforeSettingCRFieldBit(XA);

  switch (bit)
  {
  case PowerPC::CR_SO_BIT:
    ORR(XA, XA, LogicalImm(u64(1) << PowerPC::CR_EMU_SO_BIT, GPRSize::B64));
    break;

  case PowerPC::CR_EQ_BIT:
    AND(XA, XA, LogicalImm(0xFFFF'FFFF'0000'0000, GPRSize::B64));
    break;

  case PowerPC::CR_GT_BIT:
    AND(XA, XA, LogicalImm(~(u64(1) << 63), GPRSize::B64));
    break;

  case PowerPC::CR_LT_BIT:
    ORR(XA, XA, LogicalImm(u64(1) << PowerPC::CR_EMU_LT_BIT, GPRSize::B64));
    break;
  }

  ORR(XA, XA, LogicalImm(u64(1) << 32, GPRSize::B64));
}

void JitArm64::FixGTBeforeSettingCRFieldBit(ARM64Reg reg)
{
  // GT is considered unset if the internal representation is <= 0, or in other words,
  // if the internal representation either has bit 63 set or has all bits set to zero.
  // If all bits are zero and we set some bit that's unrelated to GT, we need to set bit 63 so GT
  // doesn't accidentally become considered set. Gross but necessary; this can break actual games.
  auto WA = gpr.GetScopedReg();
  ARM64Reg XA = EncodeRegTo64(WA);
  MOVI2R(XA, 1ULL << 63);
  CMP(reg, ARM64Reg::ZR);
  CSEL(reg, reg, XA, CC_NEQ);
}

FixupBranch JitArm64::JumpIfCRFieldBit(int field, int bit, bool jump_if_set)
{
  ARM64Reg XA = gpr.CR(field);
  ARM64Reg WA = EncodeRegTo32(XA);

  switch (bit)
  {
  case PowerPC::CR_SO_BIT:  // check bit 59 set
    return jump_if_set ? TBNZ(XA, PowerPC::CR_EMU_SO_BIT) : TBZ(XA, PowerPC::CR_EMU_SO_BIT);
  case PowerPC::CR_EQ_BIT:  // check bits 31-0 == 0
    return jump_if_set ? CBZ(WA) : CBNZ(WA);
  case PowerPC::CR_GT_BIT:  // check val > 0
    CMP(XA, 0);
    return B(jump_if_set ? CC_GT : CC_LE);
  case PowerPC::CR_LT_BIT:  // check bit 62 set
    return jump_if_set ? TBNZ(XA, PowerPC::CR_EMU_LT_BIT) : TBZ(XA, PowerPC::CR_EMU_LT_BIT);
  default:
    ASSERT_MSG(DYNA_REC, false, "Invalid CR bit");
    return {};
  }
}

void JitArm64::UpdateFPExceptionSummary(ARM64Reg fpscr)
{
  auto WA = gpr.GetScopedReg();

  // fpscr.VX = (fpscr & FPSCR_VX_ANY) != 0
  MOVI2R(WA, FPSCR_VX_ANY);
  TST(WA, fpscr);
  CSET(WA, CCFlags::CC_NEQ);
  BFI(fpscr, WA, MathUtil::IntLog2(FPSCR_VX), 1);

  // fpscr.FEX = ((fpscr >> 22) & (fpscr & FPSCR_ANY_E)) != 0
  AND(WA, fpscr, LogicalImm(FPSCR_ANY_E, GPRSize::B32));
  TST(WA, fpscr, ArithOption(fpscr, ShiftType::LSR, 22));
  CSET(WA, CCFlags::CC_NEQ);
  BFI(fpscr, WA, MathUtil::IntLog2(FPSCR_FEX), 1);
}

void JitArm64::UpdateRoundingMode()
{
  const BitSet32 gprs_to_save = gpr.GetCallerSavedUsed();
  const BitSet32 fprs_to_save = fpr.GetCallerSavedUsed();

  ABI_PushRegisters(gprs_to_save);
  m_float_emit.ABI_PushRegisters(fprs_to_save, ARM64Reg::X8);
  ABI_CallFunction(&PowerPC::RoundingModeUpdated, &m_ppc_state);
  m_float_emit.ABI_PopRegisters(fprs_to_save, ARM64Reg::X8);
  ABI_PopRegisters(gprs_to_save);
}

void JitArm64::mfmsr(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  gpr.BindToRegister(inst.RD, false);
  LDR(IndexType::Unsigned, gpr.R(inst.RD), PPC_REG, PPCSTATE_OFF(msr));
}

void JitArm64::mcrf(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  if (inst.CRFS != inst.CRFD)
  {
    gpr.BindCRToRegister(inst.CRFD, false);
    MOV(gpr.CR(inst.CRFD), gpr.CR(inst.CRFS));
  }
}

void JitArm64::mcrxr(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  gpr.BindCRToRegister(inst.CRFD, false);
  auto WA = gpr.GetScopedReg();
  ARM64Reg XA = EncodeRegTo64(WA);
  ARM64Reg XB = gpr.CR(inst.CRFD);
  ARM64Reg WB = EncodeRegTo32(XB);

  // Copy XER[0-3] into CR[inst.CRFD]
  LDRB(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(xer_ca));
  LDRB(IndexType::Unsigned, WB, PPC_REG, PPCSTATE_OFF(xer_so_ov));

  // [0 SO OV CA]
  BFI(WA, WB, 1, 2);
  // [SO OV CA 0] << 3
  LSL(WA, WA, 4);

  MOVP2R(XB, PowerPC::ConditionRegister::s_crTable.data());
  LDR(XB, XB, XA);

  // Clear XER[0-3]
  static_assert(PPCSTATE_OFF(xer_ca) + 1 == PPCSTATE_OFF(xer_so_ov));
  STRH(IndexType::Unsigned, ARM64Reg::WZR, PPC_REG, PPCSTATE_OFF(xer_ca));
}

constexpr u32 SPR_VRSAVE = 256;
constexpr u32 SPR_USPRG3 = 259;

static u32 SPRIndex(UGeckoInstruction inst)
{
  return (inst.SPRU << 5) | (inst.SPRL & 0x1F);
}

static u64 ReadTimeBase(PowerPC::CPUContext* context)
{
  return context->GetHost().TimeBase();
}

void JitArm64::EmitReadTimeBase(u32 rd, u32 index)
{
  gpr.BindToRegister(rd, false);
  ARM64Reg RD = gpr.R(rd);
  BitSet32 gprs_to_save = gpr.GetCallerSavedUsed();
  gprs_to_save[DecodeReg(RD)] = false;
  const BitSet32 fprs_to_save = fpr.GetCallerSavedUsed();

  ABI_PushRegisters(gprs_to_save);
  m_float_emit.ABI_PushRegisters(fprs_to_save, ARM64Reg::X8);
  ABI_CallFunction(&ReadTimeBase, &m_context);
  m_float_emit.ABI_PopRegisters(fprs_to_save, ARM64Reg::X8);
  if (index == SPR_TU)
    LSR(EncodeRegTo64(RD), ARM64Reg::X0, 32);
  else
    MOV(RD, ARM64Reg::W0);
  ABI_PopRegisters(gprs_to_save);
}

void JitArm64::mftb(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  const u32 index = SPRIndex(inst);
  FALLBACK_IF(index != SPR_TL && index != SPR_TU);
  EmitReadTimeBase(inst.RD, index);
}

void JitArm64::mfspr(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  const u32 index = SPRIndex(inst);

  switch (index)
  {
  case SPR_XER:
  {
    gpr.BindToRegister(inst.RD, false);
    ARM64Reg RD = gpr.R(inst.RD);
    auto WA = gpr.GetScopedReg();
    LDRH(IndexType::Unsigned, RD, PPC_REG, PPCSTATE_OFF(xer_stringctrl));
    LDRB(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(xer_ca));
    BFI(RD, WA, XER_CA_SHIFT, 1);
    LDRB(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(xer_so_ov));
    BFI(RD, WA, XER_OV_SHIFT, 2);
    break;
  }
  case SPR_LR:
  case SPR_CTR:
  case SPR_VRSAVE:
    gpr.BindToRegister(inst.RD, false);
    LDR(IndexType::Unsigned, gpr.R(inst.RD), PPC_REG, PPCSTATE_OFF_SPR(index));
    break;
  case SPR_USPRG3:
    gpr.BindToRegister(inst.RD, false);
    LDR(IndexType::Unsigned, gpr.R(inst.RD), PPC_REG, PPCSTATE_OFF_SPR(SPR_SPRG3));
    break;
  case SPR_TL:
  case SPR_TU:
    EmitReadTimeBase(inst.RD, index);
    break;
  default:
    FALLBACK_IF(true);
  }
}

void JitArm64::mtspr(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  const u32 index = SPRIndex(inst);

  switch (index)
  {
  case SPR_LR:
  case SPR_CTR:
  case SPR_VRSAVE:
  {
    ARM64Reg RD = gpr.IsImm(inst.RD, 0) ? ARM64Reg::WZR : gpr.R(inst.RD);
    STR(IndexType::Unsigned, RD, PPC_REG, PPCSTATE_OFF_SPR(index));
    break;
  }
  case SPR_XER:
  {
    ARM64Reg RD = gpr.R(inst.RD);
    auto WA = gpr.GetScopedReg();
    AND(WA, RD, LogicalImm(0xFFFFFF7F, GPRSize::B32));
    STRH(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(xer_stringctrl));
    UBFX(WA, RD, XER_CA_SHIFT, 1);
    STRB(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(xer_ca));
    UBFM(WA, RD, XER_OV_SHIFT, 31);  // Same as WA = RD >> XER_OV_SHIFT
    STRB(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(xer_so_ov));
    break;
  }
  default:
    FALLBACK_IF(true);
  }
}

void JitArm64::twx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  if (inst.OPCD == 3)  // twi
  {
    ARM64Reg RA = gpr.R(inst.RA);
    auto WB = gpr.GetScopedReg();
    MOVI2R(WB, u32(s32{inst.SIMM_16}));
    CMP(RA, WB);
  }
  else  // tw
  {
    ARM64Reg RA = gpr.R(inst.RA);
    ARM64Reg RB = gpr.R(inst.RB);
    CMP(RA, RB);
  }

  constexpr std::array<CCFlags, 5> conditions{{CC_HI, CC_LO, CC_EQ, CC_GT, CC_LT}};
  Common::SmallVector<FixupBranch, conditions.size()> fixups;

  for (size_t i = 0; i < conditions.size(); i++)
  {
    if (inst.TO & (1U << i))
      fixups.push_back(B(conditions[i]));
  }

  if (!fixups.empty())
  {
    // Allocate scratch before branching so far code never triggers register eviction.
    auto WA = gpr.GetScopedReg();

    // Conditional B.cond only reaches +/-1 MiB, whereas far code is several MiB away.
    FixupBranch no_trap = B();
    for (const FixupBranch& fixup : fixups)
      SetJumpTarget(fixup);
    FixupBranch to_far = B();

    SwitchToFarCode();
    SetJumpTarget(to_far);

    gpr.Flush(FlushMode::MaintainState, WA);
    fpr.Flush(FlushMode::MaintainState, ARM64Reg::INVALID_REG);

    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(Exceptions));
    ORR(WA, WA, LogicalImm(EXCEPTION_PROGRAM, GPRSize::B32));
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(Exceptions));
    MOVI2R(WA, static_cast<u32>(ProgramExceptionCause::Trap));
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF_SPR(SPR_SRR1));

    WriteExceptionExit(js.compilerPC);
    SwitchToNearCode();
    SetJumpTarget(no_trap);
  }

  if (!analyzer.HasOption(PPCAnalyst::PPCAnalyzer::OPTION_CONDITIONAL_CONTINUE))
  {
    gpr.Flush(FlushMode::Full, ARM64Reg::INVALID_REG);
    fpr.Flush(FlushMode::Full, ARM64Reg::INVALID_REG);
    WriteExit(js.compilerPC + 4);
  }
}

void JitArm64::crXXX(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  if (inst.CRBA == inst.CRBB)
  {
    switch (inst.SUBOP10)
    {
    // crclr
    case 129:  // crandc: A && ~B => 0
    case 193:  // crxor:  A ^ B   => 0
    {
      ClearCRFieldBit(inst.CRBD >> 2, 3 - (inst.CRBD & 3));
      return;
    }
    // crset
    case 289:  // creqv: ~(A ^ B) => 1
    case 417:  // crorc: A || ~B  => 1
    {
      SetCRFieldBit(inst.CRBD >> 2, 3 - (inst.CRBD & 3));
      return;
    }
    case 257:  // crand: A && B => A
    case 449:  // cror:  A || B => A
    {
      auto WA = gpr.GetScopedReg();
      ARM64Reg XA = EncodeRegTo64(WA);
      GetCRFieldBit(inst.CRBA >> 2, 3 - (inst.CRBA & 3), XA);
      SetCRFieldBit(inst.CRBD >> 2, 3 - (inst.CRBD & 3), XA, false);
      return;
    }
    case 33:   // crnor:  ~(A || B) => ~A
    case 225:  // crnand: ~(A && B) => ~A
    {
      auto WA = gpr.GetScopedReg();
      ARM64Reg XA = EncodeRegTo64(WA);
      GetCRFieldBit(inst.CRBA >> 2, 3 - (inst.CRBA & 3), XA);
      SetCRFieldBit(inst.CRBD >> 2, 3 - (inst.CRBD & 3), XA, true);
      return;
    }
    }
  }

  const u32 crbd_bit = 3 - (inst.CRBD & 3);
  // crnor, crnand and sometimes creqv
  const bool negate_result =
      inst.SUBOP10 == 33 || inst.SUBOP10 == 225 ||
      (inst.SUBOP10 == 289 && (crbd_bit == PowerPC::CR_EQ_BIT || crbd_bit == PowerPC::CR_GT_BIT));
  bool bits_1_to_31_are_set = false;

  auto WA = gpr.GetScopedReg();
  ARM64Reg XA = EncodeRegTo64(WA);
  {
    auto WB = gpr.GetScopedReg();
    ARM64Reg XB = EncodeRegTo64(WB);

    GetCRFieldBit(inst.CRBA >> 2, 3 - (inst.CRBA & 3), XA);
    GetCRFieldBit(inst.CRBB >> 2, 3 - (inst.CRBB & 3), XB);

    // Compute combined bit
    switch (inst.SUBOP10)
    {
    case 225:  // crnand: ~(A && B)
    case 257:  // crand:  A && B
      AND(XA, XA, XB);
      break;

    case 129:  // crandc: A && ~B
      BIC(XA, XA, XB);
      break;

    case 193:  // crxor: A ^ B
      EOR(XA, XA, XB);
      break;

    case 289:  // creqv: ~(A ^ B) = A ^ ~B
      // Both of these two implementations are equally correct, but which one is more efficient
      // depends on which bit we're going to set in CRBD
      if (negate_result)
      {
        EOR(XA, XA, XB);
      }
      else
      {
        EON(WA, WA, WB);
        bits_1_to_31_are_set = true;
      }
      break;

    case 33:   // crnor: ~(A || B)
    case 449:  // cror:  A || B
      ORR(XA, XA, XB);
      break;

    case 417:  // crorc: A || ~B
      ORN(WA, WA, WB);
      bits_1_to_31_are_set = true;
      break;
    }
  }

  // Store result bit in CRBD
  SetCRFieldBit(inst.CRBD >> 2, 3 - (inst.CRBD & 3), XA, negate_result, bits_1_to_31_are_set);
}

void JitArm64::mfcr(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  gpr.BindToRegister(inst.RD, false);
  ARM64Reg WA = gpr.R(inst.RD);
  auto WB = gpr.GetScopedReg();
  auto WC = gpr.GetScopedReg();
  ARM64Reg XA = EncodeRegTo64(WA);
  ARM64Reg XB = EncodeRegTo64(WB);
  ARM64Reg XC = EncodeRegTo64(WC);

  for (int i = 0; i < 8; i++)
  {
    ARM64Reg CR = gpr.CR(i);
    ARM64Reg WCR = EncodeRegTo32(CR);

    // SO and LT
    static_assert(PowerPC::CR_SO_BIT == 0);
    static_assert(PowerPC::CR_LT_BIT == 3);
    static_assert(PowerPC::CR_EMU_LT_BIT - PowerPC::CR_EMU_SO_BIT == 3);
    if (i == 0)
    {
      MOVI2R(XB, PowerPC::CR_SO | PowerPC::CR_LT);
      AND(XA, XB, CR, ArithOption(CR, ShiftType::LSR, PowerPC::CR_EMU_SO_BIT));
    }
    else
    {
      AND(XC, XB, CR, ArithOption(CR, ShiftType::LSR, PowerPC::CR_EMU_SO_BIT));
      ORR(XA, XC, XA, ArithOption(XA, ShiftType::LSL, 4));
    }

    // EQ
    ORR(WC, WA, LogicalImm(1 << PowerPC::CR_EQ_BIT, GPRSize::B32));
    CMP(WCR, ARM64Reg::WZR);
    CSEL(WA, WC, WA, CC_EQ);

    // GT
    ORR(WC, WA, LogicalImm(1 << PowerPC::CR_GT_BIT, GPRSize::B32));
    CMP(CR, ARM64Reg::ZR);
    CSEL(WA, WC, WA, CC_GT);

    // To reduce register pressure, flush registers that would be flushed after this instruction
    // anyway.
    if (js.op->crDiscardable[i])
      gpr.DiscardCRRegisters(BitSet8{i});
    else if (!(js.op->crWillBeRead | js.op->crWillBeWritten)[i])
      gpr.FlushCRRegisters(BitSet8{i}, FlushMode::Full, WC);
  }
}

void JitArm64::mtcrf(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  u32 crm = inst.CRM;
  if (crm != 0)
  {
    ARM64Reg RS = gpr.R(inst.RS);
    auto WB = gpr.GetScopedReg();
    ARM64Reg XB = EncodeRegTo64(WB);
    MOVP2R(XB, PowerPC::ConditionRegister::s_crTable.data());
    for (int i = 0; i < 8; ++i)
    {
      if ((crm & (0x80 >> i)) != 0)
      {
        gpr.BindCRToRegister(i, false);
        ARM64Reg CR = gpr.CR(i);
        ARM64Reg WCR = EncodeRegTo32(CR);

        if (i != 7)
          LSR(WCR, RS, 28 - i * 4);
        if (i != 0)
        {
          if (i != 7)
            UBFX(WCR, WCR, 0, 4);
          else
            UBFX(WCR, RS, 0, 4);
        }

        LDR(CR, XB, ArithOption(CR, true));
      }
    }
  }
}

void JitArm64::mcrfs(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);

  u8 shift = 4 * (7 - inst.CRFS);
  u32 mask = 0xF << shift;
  u32 field = inst.CRFD;

  // Only clear exception bits (but not FEX/VX).
  mask &= FPSCR_FX | FPSCR_ANY_X;

  gpr.BindCRToRegister(field, false);
  ARM64Reg CR = gpr.CR(field);
  auto WA = gpr.GetScopedReg();
  ARM64Reg WCR = EncodeRegTo32(CR);
  ARM64Reg XA = EncodeRegTo64(WA);

  LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  UBFX(WCR, WA, shift, 4);

  if (mask != 0)
  {
    // The bits of a field are not always a logical immediate (FX and OX, for one)
    if (const LogicalImm inverted = LogicalImm(~mask, GPRSize::B32))
    {
      AND(WA, WA, inverted);
    }
    else
    {
      auto WB = gpr.GetScopedReg();
      MOVI2R(WB, mask);
      BIC(WA, WA, WB);
    }
  }

  // The interpreter recomputes VX and FEX even when no bit was cleared
  UpdateFPExceptionSummary(WA);
  STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));

  MOVP2R(XA, PowerPC::ConditionRegister::s_crTable.data());
  LDR(CR, XA, ArithOption(CR, true));
}

void JitArm64::mffsx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);
  FALLBACK_IF(inst.Rc);

  auto WA = gpr.GetScopedReg();
  ARM64Reg XA = EncodeRegTo64(WA);

  LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));

  ARM64Reg VD = fpr.RW(inst.FD, RegType::LowerPair);

  ORR(XA, XA, LogicalImm(0xFFF8'0000'0000'0000, GPRSize::B64));
  m_float_emit.FMOV(EncodeRegToDouble(VD), XA);
}

void JitArm64::mtfsb0x(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);
  FALLBACK_IF(inst.Rc);

  const u32 mask = 0x80000000 >> inst.CRBD;
  const u32 inverted_mask = ~mask;

  {
    auto WA = gpr.GetScopedReg();

    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));

    // VX and FEX are recomputed below
    if (mask != FPSCR_FEX && mask != FPSCR_VX)
      AND(WA, WA, LogicalImm(inverted_mask, GPRSize::B32));

    UpdateFPExceptionSummary(WA);
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  }

  if (inst.CRBD >= 29)
    UpdateRoundingMode();
}

void JitArm64::mtfsb1x(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  const u32 mask = 0x80000000 >> inst.CRBD;

  {
    auto WA = gpr.GetScopedReg();

    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));

    // VX and FEX are recomputed below, and the reserved bit cannot be set
    if (mask != FPSCR_FEX && mask != FPSCR_VX && (mask & UReg_FPSCR::mask) != 0)
    {
      if ((mask & FPSCR_ANY_X) != 0)
      {
        auto WB = gpr.GetScopedReg();
        TST(WA, LogicalImm(mask, GPRSize::B32));
        ORR(WB, WA, LogicalImm(FPSCR_FX, GPRSize::B32));
        CSEL(WA, WA, WB, CCFlags::CC_NEQ);
      }
      ORR(WA, WA, LogicalImm(mask, GPRSize::B32));
    }

    UpdateFPExceptionSummary(WA);
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  }

  if (inst.CRBD >= 29)
    UpdateRoundingMode();
}

void JitArm64::mtfsfix(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  u8 imm = (inst.hex >> (31 - 19)) & 0xF;
  u8 shift = 28 - 4 * inst.CRFD;
  u32 mask = 0xF << shift;
  u32 or_mask = (imm << shift) & UReg_FPSCR::mask;

  {
    auto WA = gpr.GetScopedReg();

    LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));

    AND(WA, WA, LogicalImm(~mask, GPRSize::B32));
    if (or_mask != 0)
    {
      if (const LogicalImm imm_or = LogicalImm(or_mask, GPRSize::B32))
      {
        ORR(WA, WA, imm_or);
      }
      else
      {
        auto WB = gpr.GetScopedReg();
        MOVI2R(WB, or_mask);
        ORR(WA, WA, WB);
      }
    }

    UpdateFPExceptionSummary(WA);
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  }

  // Field 7 contains NI and RN.
  if (inst.CRFD == 7)
    UpdateRoundingMode();
}

void JitArm64::mtfsfx(UGeckoInstruction inst)
{
  INSTRUCTION_START
  JITDISABLE(bJITSystemRegistersOff);
  FALLBACK_IF(inst.Rc);
  FALLBACK_IF(jo.fp_exceptions);

  u32 mask = 0;
  for (int i = 0; i < 8; i++)
  {
    if (inst.FM & (1 << i))
      mask |= 0xFU << (4 * i);
  }
  mask &= UReg_FPSCR::mask;

  if (mask == UReg_FPSCR::mask)
  {
    ARM64Reg VB = fpr.R(inst.FB, RegType::LowerPair);
    auto WA = gpr.GetScopedReg();

    m_float_emit.FMOV(WA, EncodeRegToSingle(VB));
    AND(WA, WA, LogicalImm(mask, GPRSize::B32));

    UpdateFPExceptionSummary(WA);
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  }
  else
  {
    ARM64Reg VB = fpr.R(inst.FB, RegType::LowerPair);
    auto WA = gpr.GetScopedReg();
    {
      auto WB = gpr.GetScopedReg();

      LDR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
      m_float_emit.FMOV(WB, EncodeRegToSingle(VB));

      if (mask != 0)
      {
        if (LogicalImm imm = LogicalImm(mask, GPRSize::B32))
        {
          const u32 inverted_mask = ~mask;
          AND(WA, WA, LogicalImm(inverted_mask, GPRSize::B32));
          AND(WB, WB, imm);
        }
        else
        {
          auto WC = gpr.GetScopedReg();

          MOVI2R(WC, mask);
          BIC(WA, WA, WC);
          AND(WB, WB, WC);
        }
        ORR(WA, WA, WB);
      }
    }

    UpdateFPExceptionSummary(WA);
    STR(IndexType::Unsigned, WA, PPC_REG, PPCSTATE_OFF(fpscr));
  }

  if (inst.FM & 1)
    UpdateRoundingMode();
}

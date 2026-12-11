// Copyright 2014 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitArm64/Jit.h"

#include <array>

#include "Common/Assert.h"
#include "Core/PowerPC/Gekko.h"
#include "Core/PowerPC/PPCTables.h"

namespace
{
struct JitArm64OpTemplate
{
  u32 opcode;
  JitArm64::Instruction fn;
};

constexpr std::array<JitArm64OpTemplate, 49> s_primary_table{{
    {3, &JitArm64::twx},             // twi
    {19, &JitArm64::DynaRunTable19},  // RunTable19
    {31, &JitArm64::DynaRunTable31},  // RunTable31
    {59, &JitArm64::DynaRunTable59},  // RunTable59
    {63, &JitArm64::DynaRunTable63},  // RunTable63
    {16, &JitArm64::bcx},  // bcx
    {18, &JitArm64::bx},   // bx
    {17, &JitArm64::sc},  // sc

    {7, &JitArm64::mulli},   // mulli
    {8, &JitArm64::subfic},  // subfic
    {10, &JitArm64::cmpli},  // cmpli
    {11, &JitArm64::cmpi},   // cmpi
    {12, &JitArm64::addic},  // addic
    {13, &JitArm64::addic},  // addic_rc
    {14, &JitArm64::addix},  // addi
    {15, &JitArm64::addix},  // addis

    {20, &JitArm64::rlwimix},  // rlwimix
    {21, &JitArm64::rlwinmx},  // rlwinmx
    {23, &JitArm64::rlwnmx},   // rlwnmx

    {24, &JitArm64::arith_imm},  // ori
    {25, &JitArm64::arith_imm},  // oris
    {26, &JitArm64::arith_imm},  // xori
    {27, &JitArm64::arith_imm},  // xoris
    {28, &JitArm64::arith_imm},  // andi_rc
    {29, &JitArm64::arith_imm},  // andis_rc

    {32, &JitArm64::lXX},  // lwz
    {33, &JitArm64::lXX},  // lwzu
    {34, &JitArm64::lXX},  // lbz
    {35, &JitArm64::lXX},  // lbzu
    {40, &JitArm64::lXX},  // lhz
    {41, &JitArm64::lXX},  // lhzu
    {42, &JitArm64::lXX},  // lha
    {43, &JitArm64::lXX},  // lhau

    {44, &JitArm64::stX},  // sth
    {45, &JitArm64::stX},  // sthu
    {36, &JitArm64::stX},  // stw
    {37, &JitArm64::stX},  // stwu
    {38, &JitArm64::stX},  // stb
    {39, &JitArm64::stX},  // stbu

    {46, &JitArm64::lmw},   // lmw
    {47, &JitArm64::stmw},  // stmw

    {48, &JitArm64::lfXX},   // lfs
    {49, &JitArm64::lfXX},   // lfsu
    {50, &JitArm64::lfXX},   // lfd
    {51, &JitArm64::lfXX},   // lfdu
    {52, &JitArm64::stfXX},  // stfs
    {53, &JitArm64::stfXX},  // stfsu
    {54, &JitArm64::stfXX},  // stfd
    {55, &JitArm64::stfXX},  // stfdu
}};

constexpr std::array<JitArm64OpTemplate, 12> s_table19{{
    {528, &JitArm64::bcctrx},  // bcctrx
    {16, &JitArm64::bclrx},    // bclrx
    {257, &JitArm64::crXXX},  // crand
    {129, &JitArm64::crXXX},  // crandc
    {289, &JitArm64::crXXX},  // creqv
    {225, &JitArm64::crXXX},  // crnand
    {33, &JitArm64::crXXX},   // crnor
    {449, &JitArm64::crXXX},  // cror
    {417, &JitArm64::crXXX},  // crorc
    {193, &JitArm64::crXXX},  // crxor

    {0, &JitArm64::mcrf},  // mcrf

    {150, &JitArm64::isync},  // isync
}};

constexpr std::array<JitArm64OpTemplate, 92> s_table31{{
    {4, &JitArm64::twx},       // tw
    {266, &JitArm64::addx},     // addx
    {778, &JitArm64::addx},     // addox
    {10, &JitArm64::addcx},     // addcx
    {522, &JitArm64::addcx},    // addcox
    {138, &JitArm64::addex},    // addex
    {650, &JitArm64::addex},    // addeox
    {234, &JitArm64::addex},    // addmex
    {746, &JitArm64::addex},    // addmeox
    {202, &JitArm64::addzex},   // addzex
    {714, &JitArm64::addzex},   // addzeox
    {491, &JitArm64::divwx},    // divwx
    {1003, &JitArm64::divwx},   // divwox
    {459, &JitArm64::divwux},   // divwux
    {971, &JitArm64::divwux},   // divwuox
    {75, &JitArm64::mulhwx},    // mulhwx
    {11, &JitArm64::mulhwux},   // mulhwux
    {235, &JitArm64::mullwx},   // mullwx
    {747, &JitArm64::mullwx},   // mullwox
    {104, &JitArm64::negx},     // negx
    {616, &JitArm64::negx},     // negox
    {40, &JitArm64::subfx},     // subfx
    {552, &JitArm64::subfx},    // subfox
    {8, &JitArm64::subfx},      // subfcx
    {520, &JitArm64::subfx},    // subfcox
    {136, &JitArm64::subfex},   // subfex
    {648, &JitArm64::subfex},   // subfeox
    {232, &JitArm64::subfex},   // subfmex
    {744, &JitArm64::subfex},   // subfmeox
    {200, &JitArm64::subfzex},  // subfzex
    {712, &JitArm64::subfzex},  // subfzeox

    {28, &JitArm64::boolX},    // andx
    {60, &JitArm64::boolX},    // andcx
    {444, &JitArm64::boolX},   // orx
    {124, &JitArm64::boolX},   // norx
    {316, &JitArm64::boolX},   // xorx
    {412, &JitArm64::boolX},   // orcx
    {476, &JitArm64::boolX},   // nandx
    {284, &JitArm64::boolX},   // eqvx
    {0, &JitArm64::cmp},       // cmp
    {32, &JitArm64::cmpl},     // cmpl
    {26, &JitArm64::cntlzwx},  // cntlzwx
    {922, &JitArm64::extsXx},  // extshx
    {954, &JitArm64::extsXx},  // extsbx
    {536, &JitArm64::srwx},    // srwx
    {792, &JitArm64::srawx},   // srawx
    {824, &JitArm64::srawix},  // srawix
    {24, &JitArm64::slwx},     // slwx

    {19, &JitArm64::mfcr},    // mfcr
    {144, &JitArm64::mtcrf},  // mtcrf
    {339, &JitArm64::mfspr},  // mfspr
    {371, &JitArm64::mftb},   // mftb
    {467, &JitArm64::mtspr},  // mtspr
    {512, &JitArm64::mcrxr},  // mcrxr

    {23, &JitArm64::lXX},   // lwzx
    {55, &JitArm64::lXX},   // lwzux
    {279, &JitArm64::lXX},  // lhzx
    {311, &JitArm64::lXX},  // lhzux
    {343, &JitArm64::lXX},  // lhax
    {375, &JitArm64::lXX},  // lhaux
    {87, &JitArm64::lXX},   // lbzx
    {119, &JitArm64::lXX},  // lbzux
    {534, &JitArm64::lXX},  // lwbrx
    {790, &JitArm64::lXX},  // lhbrx

    {151, &JitArm64::stX},  // stwx
    {183, &JitArm64::stX},  // stwux
    {407, &JitArm64::stX},  // sthx
    {439, &JitArm64::stX},  // sthux
    {215, &JitArm64::stX},  // stbx
    {247, &JitArm64::stX},  // stbux
    {662, &JitArm64::stX},  // stwbrx
    {918, &JitArm64::stX},  // sthbrx

    {1014, &JitArm64::dcbz},      // dcbz
    {54, &JitArm64::DoNothing},   // dcbst
    {86, &JitArm64::DoNothing},   // dcbf
    {246, &JitArm64::DoNothing},  // dcbtst
    {278, &JitArm64::DoNothing},  // dcbt
    {758, &JitArm64::DoNothing},  // dcba

    {598, &JitArm64::sync},   // sync
    {854, &JitArm64::sync},   // eieio
    {982, &JitArm64::icbi},   // icbi
    {20, &JitArm64::lwarx},   // lwarx
    {150, &JitArm64::stwcxd}, // stwcxd

    {535, &JitArm64::lfXX},   // lfsx
    {567, &JitArm64::lfXX},   // lfsux
    {599, &JitArm64::lfXX},   // lfdx
    {631, &JitArm64::lfXX},   // lfdux
    {663, &JitArm64::stfXX},  // stfsx
    {695, &JitArm64::stfXX},  // stfsux
    {727, &JitArm64::stfXX},  // stfdx
    {759, &JitArm64::stfXX},  // stfdux
    {983, &JitArm64::stfXX},  // stfiwx
}};

// fdivs, fsubs, fadds, fsqrts, fmuls, fmsubs, fmadds, fnmsubs, and fnmadds (Rc=0) run via the same
// guarded native fast path as their double-precision forms, with interpreter fallback for results
// outside the normal single range and fused-multiply-add rounding ties. fres stays on fallback:
// exact FPSCR and Rc=1 parity require interpreter semantics.
constexpr std::array<JitArm64OpTemplate, 9> s_table59{{
    {18, &JitArm64::fp_arith},  // fdivs
    {20, &JitArm64::fp_arith},  // fsubs
    {21, &JitArm64::fp_arith},  // fadds
    {22, &JitArm64::fp_arith},  // fsqrts
    {25, &JitArm64::fp_arith},  // fmuls
    {28, &JitArm64::fp_arith},  // fmsubs
    {29, &JitArm64::fp_arith},  // fmadds
    {30, &JitArm64::fp_arith},  // fnmsubs
    {31, &JitArm64::fp_arith},  // fnmadds
}};

// fcmpu/fcmpo run natively unless an operand is a NaN (VXSNAN/VXVC). frsp runs natively for zero
// and finite operands that are not below the smallest single normal (an overflow rounds natively
// and sets no OX, as in the interpreter, which never sets OX/UX for frsp), and fctiw/fctiwz for
// zero and normal operands of magnitude below 2^31 - 1. Every other operand falls back before any
// state changes (VXSNAN/VXCVI, NI flushing). The FPSCR instructions recompute VX and FEX and keep
// the reserved bit clear exactly as the interpreter does.
constexpr std::array<JitArm64OpTemplate, 15> s_table63{{
    {0, &JitArm64::fcmpX},      // fcmpu
    {12, &JitArm64::frspx},     // frsp
    {14, &JitArm64::fctiwx},    // fctiw
    {15, &JitArm64::fctiwx},    // fctiwz
    {32, &JitArm64::fcmpX},     // fcmpo
    {38, &JitArm64::mtfsb1x},   // mtfsb1
    {40, &JitArm64::fp_logic},  // fneg
    {64, &JitArm64::mcrfs},     // mcrfs
    {70, &JitArm64::mtfsb0x},   // mtfsb0
    {72, &JitArm64::fp_logic},  // fmr
    {134, &JitArm64::mtfsfix},  // mtfsfi
    {136, &JitArm64::fp_logic}, // fnabs
    {264, &JitArm64::fp_logic}, // fabs
    {583, &JitArm64::mffsx},    // mffs
    {711, &JitArm64::mtfsfx},   // mtfsf
}};

// fdiv, fsub, fadd, fsqrt, fmul, fmsub, fmadd, fnmsub, and fnmadd (Rc=0) run via a guarded
// native fast path with interpreter fallback for non-finite inputs, fdiv by +-0.0, fsqrt < 0.0,
// and Rc=1. fsel runs natively when FPSCR.NI=0 (FPCR.FZ would flush a denormal selector).
// frsqrte stays on fallback: exact FPSCR requires interpreter semantics.
constexpr std::array<JitArm64OpTemplate, 10> s_table63_2{{
    {18, &JitArm64::fp_arith},  // fdiv
    {20, &JitArm64::fp_arith},  // fsub
    {21, &JitArm64::fp_arith},  // fadd
    {22, &JitArm64::fp_arith},  // fsqrt
    {23, &JitArm64::fselx},     // fsel
    {25, &JitArm64::fp_arith},  // fmul
    {28, &JitArm64::fp_arith},  // fmsub
    {29, &JitArm64::fp_arith},  // fmadd
    {30, &JitArm64::fp_arith},  // fnmsub
    {31, &JitArm64::fp_arith},  // fnmadd
}};

constexpr std::array<JitArm64::Instruction, 64> s_dyna_op_table = []() consteval {
  std::array<JitArm64::Instruction, 64> table{};
  table.fill(&JitArm64::FallBackToInterpreter);

  for (auto& tpl : s_primary_table)
  {
    ASSERT(table[tpl.opcode] == &JitArm64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<JitArm64::Instruction, 1024> s_dyna_op_table19 = []() consteval {
  std::array<JitArm64::Instruction, 1024> table{};
  table.fill(&JitArm64::FallBackToInterpreter);

  for (const auto& tpl : s_table19)
  {
    ASSERT(table[tpl.opcode] == &JitArm64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<JitArm64::Instruction, 1024> s_dyna_op_table31 = []() consteval {
  std::array<JitArm64::Instruction, 1024> table{};
  table.fill(&JitArm64::FallBackToInterpreter);

  for (const auto& tpl : s_table31)
  {
    ASSERT(table[tpl.opcode] == &JitArm64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<JitArm64::Instruction, 32> s_dyna_op_table59 = []() consteval {
  std::array<JitArm64::Instruction, 32> table{};
  table.fill(&JitArm64::FallBackToInterpreter);

  for (const auto& tpl : s_table59)
  {
    ASSERT(table[tpl.opcode] == &JitArm64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<JitArm64::Instruction, 1024> s_dyna_op_table63 = []() consteval {
  std::array<JitArm64::Instruction, 1024> table{};
  table.fill(&JitArm64::FallBackToInterpreter);

  for (const auto& tpl : s_table63)
  {
    ASSERT(table[tpl.opcode] == &JitArm64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  for (u32 i = 0; i < 32; i++)
  {
    const u32 fill = i << 5;
    for (const auto& tpl : s_table63_2)
    {
      const u32 op = fill + tpl.opcode;
      ASSERT(table[op] == &JitArm64::FallBackToInterpreter);
      table[op] = tpl.fn;
    }
  }

  return table;
}();

}  // Anonymous namespace

void JitArm64::DynaRunTable19(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table19[inst.SUBOP10])(inst);
}

void JitArm64::DynaRunTable31(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table31[inst.SUBOP10])(inst);
}

void JitArm64::DynaRunTable59(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table59[inst.SUBOP5])(inst);
}

void JitArm64::DynaRunTable63(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table63[inst.SUBOP10])(inst);
}

void JitArm64::CompileInstruction(PPCAnalyst::CodeOp& op)
{
  m_fell_back = false;
  (this->*s_dyna_op_table[op.inst.OPCD])(op.inst);

  // The interpreter raises the privileged-instruction exception (plan section 3); sc raises its own
  ASSERT_MSG(DYNA_REC, !(op.opinfo->flags & FL_PRIVILEGED) || m_fell_back,
             "A privileged instruction must run in the interpreter");
  ASSERT_MSG(DYNA_REC, op.inst.OPCD != 17 || !m_fell_back, "sc must not run in the interpreter");
  // The analyzer ends the block at such an op and the closing exit is written only for a broken
  // block, so a native row has to write its own exit (sc and isync do). A branch writes its exits
  // too, or the analyzer carried the block on past it (a followed or a conditional branch).
  ASSERT_MSG(DYNA_REC,
             !(op.opinfo->flags & FL_ENDBLOCK) || m_fell_back || op.inst.OPCD == 17 ||
                 op.inst.OPCD == 3 || (op.inst.OPCD == 31 && op.inst.SUBOP10 == 4) ||
                 op.opinfo->type == ::OpType::Branch ||
                 op.opinfo->type == ::OpType::InstructionCache,
             "A native op that ends the block must write its own exit");

  PPCTables::CountInstructionCompile(op.opinfo, js.compilerPC);
}

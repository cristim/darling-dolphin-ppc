// Copyright 2009 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/Jit64/Jit.h"

#include <array>

#include "Common/Assert.h"
#include "Core/PowerPC/Gekko.h"
#include "Core/PowerPC/PPCTables.h"

namespace
{
struct Jit64OpTemplate
{
  u32 opcode;
  Jit64::Instruction fn;
};

constexpr std::array<Jit64OpTemplate, 8> s_primary_table{{
    {19, &Jit64::DynaRunTable19},  // RunTable19
    {31, &Jit64::DynaRunTable31},  // RunTable31
    {59, &Jit64::DynaRunTable59},  // RunTable59
    {63, &Jit64::DynaRunTable63},  // RunTable63
    {17, &Jit64::sc},  // sc

    {32, &Jit64::lXXx},  // lwz
    {33, &Jit64::lXXx},  // lwzu
    {36, &Jit64::stX},   // stw
}};

constexpr std::array<Jit64OpTemplate, 0> s_table19{};

constexpr std::array<Jit64OpTemplate, 2> s_table31{{
    {982, &Jit64::icbi},  // icbi
    {1014, &Jit64::dcbz},  // dcbz
}};

constexpr std::array<Jit64OpTemplate, 0> s_table59{};

constexpr std::array<Jit64OpTemplate, 0> s_table63{};

constexpr std::array<Jit64OpTemplate, 0> s_table63_2{};

constexpr std::array<Jit64::Instruction, 64> s_dyna_op_table = []() consteval {
  std::array<Jit64::Instruction, 64> table{};
  table.fill(&Jit64::FallBackToInterpreter);

  for (auto& tpl : s_primary_table)
  {
    ASSERT(table[tpl.opcode] == &Jit64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<Jit64::Instruction, 1024> s_dyna_op_table19 = []() consteval {
  std::array<Jit64::Instruction, 1024> table{};
  table.fill(&Jit64::FallBackToInterpreter);

  for (const auto& tpl : s_table19)
  {
    ASSERT(table[tpl.opcode] == &Jit64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<Jit64::Instruction, 1024> s_dyna_op_table31 = []() consteval {
  std::array<Jit64::Instruction, 1024> table{};
  table.fill(&Jit64::FallBackToInterpreter);

  for (const auto& tpl : s_table31)
  {
    ASSERT(table[tpl.opcode] == &Jit64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<Jit64::Instruction, 32> s_dyna_op_table59 = []() consteval {
  std::array<Jit64::Instruction, 32> table{};
  table.fill(&Jit64::FallBackToInterpreter);

  for (const auto& tpl : s_table59)
  {
    ASSERT(table[tpl.opcode] == &Jit64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  return table;
}();

constexpr std::array<Jit64::Instruction, 1024> s_dyna_op_table63 = []() consteval {
  std::array<Jit64::Instruction, 1024> table{};
  table.fill(&Jit64::FallBackToInterpreter);

  for (const auto& tpl : s_table63)
  {
    ASSERT(table[tpl.opcode] == &Jit64::FallBackToInterpreter);
    table[tpl.opcode] = tpl.fn;
  }

  for (u32 i = 0; i < 32; i++)
  {
    const u32 fill = i << 5;
    for (const auto& tpl : s_table63_2)
    {
      const u32 op = fill + tpl.opcode;
      ASSERT(table[op] == &Jit64::FallBackToInterpreter);
      table[op] = tpl.fn;
    }
  }

  return table;
}();

}  // Anonymous namespace

void Jit64::DynaRunTable19(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table19[inst.SUBOP10])(inst);
}

void Jit64::DynaRunTable31(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table31[inst.SUBOP10])(inst);
}

void Jit64::DynaRunTable59(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table59[inst.SUBOP5])(inst);
}

void Jit64::DynaRunTable63(UGeckoInstruction inst)
{
  (this->*s_dyna_op_table63[inst.SUBOP10])(inst);
}

void Jit64::CompileInstruction(PPCAnalyst::CodeOp& op)
{
  m_fell_back = false;
  (this->*s_dyna_op_table[op.inst.OPCD])(op.inst);

  // The interpreter raises the privileged-instruction exception (plan section 3); sc raises its own
  ASSERT_MSG(DYNA_REC, !(op.opinfo->flags & FL_PRIVILEGED) || m_fell_back,
             "A privileged instruction must run in the interpreter");
  ASSERT_MSG(DYNA_REC, op.inst.OPCD != 17 || !m_fell_back, "sc must not run in the interpreter");
  // The analyzer ends the block at such an op and the closing exit is written only for a broken
  // block, so a native row has to write its own exit (sc does)
  ASSERT_MSG(DYNA_REC, !(op.opinfo->flags & FL_ENDBLOCK) || m_fell_back || op.inst.OPCD == 17,
             "A native op that ends the block must write its own exit");

  PPCTables::CountInstructionCompile(op.opinfo, js.compilerPC);
}

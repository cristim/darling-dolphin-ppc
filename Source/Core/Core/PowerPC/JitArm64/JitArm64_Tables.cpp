// Copyright 2014 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitArm64/Jit.h"

#include <array>

#include "Common/Assert.h"
#include "Core/PowerPC/Gekko.h"

namespace
{
struct JitArm64OpTemplate
{
  u32 opcode;
  JitArm64::Instruction fn;
};

constexpr std::array<JitArm64OpTemplate, 54> s_primary_table{{
    {19, &JitArm64::DynaRunTable19},  // RunTable19
    {31, &JitArm64::DynaRunTable31},  // RunTable31
    {59, &JitArm64::DynaRunTable59},  // RunTable59
    {63, &JitArm64::DynaRunTable63},  // RunTable63
    {17, &JitArm64::sc},  // sc
}};

constexpr std::array<JitArm64OpTemplate, 13> s_table19{{
}};

constexpr std::array<JitArm64OpTemplate, 107> s_table31{{
}};

constexpr std::array<JitArm64OpTemplate, 9> s_table59{{
}};

constexpr std::array<JitArm64OpTemplate, 15> s_table63{{
}};

constexpr std::array<JitArm64OpTemplate, 10> s_table63_2{{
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
  (this->*s_dyna_op_table[op.inst.OPCD])(op.inst);

  PPCTables::CountInstructionCompile(op.opinfo, js.compilerPC);
}

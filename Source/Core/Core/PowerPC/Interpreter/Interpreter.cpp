// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/Interpreter/Interpreter.h"

#include "Common/CommonTypes.h"
#include "Common/FPURoundMode.h"
#include "Core/PowerPC/Host.h"
#include "Core/PowerPC/Interpreter/ExceptionUtils.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PowerPC.h"

void Interpreter::UpdatePC()
{
  m_last_pc = m_ppc_state.pc;
  m_ppc_state.pc = m_ppc_state.npc;
}

Interpreter::Interpreter(PowerPC::PowerPCState& ppc_state, PowerPC::MMU& mmu,
                         PowerPC::Host& host)
    : m_ppc_state(ppc_state), m_mmu(mmu), m_host(host)
{
}

Interpreter::~Interpreter() = default;

void Interpreter::SingleStep()
{
  m_ppc_state.npc = m_ppc_state.pc + sizeof(UGeckoInstruction);
  m_prev_inst.hex = m_mmu.Read_Opcode(m_ppc_state.pc);

  if (m_prev_inst.hex != 0)
  {
    // MSR[FP] is always set in user mode: the floating-point unit is never unavailable.
    RunInterpreterOp(*this, m_prev_inst);
    if (m_ppc_state.Exceptions != 0)
    {
      CheckExceptions();
    }
  }
  else
  {
    // 0 is not an instruction
    GenerateProgramException(m_ppc_state, ProgramExceptionCause::IllegalInstruction);
    CheckExceptions();
  }

  UpdatePC();
}

// The guest's floating-point mode (FPSCR[RN] and FPSCR[NI]) is the host thread's while the guest
// runs, and the host's own while the host handles a system call or an exception.
template <typename F>
void Interpreter::CallHost(F&& f)
{
  Common::FPU::LoadDefaultSIMDState();
  f();
  PowerPC::RoundingModeUpdated(m_ppc_state);
}

void Interpreter::Run()
{
  PowerPC::RoundingModeUpdated(m_ppc_state);
  while (!m_stop)
  {
    m_end_block = false;
    while (!m_end_block)
      SingleStep();
  }
  Common::FPU::LoadDefaultSIMDState();
}

void Interpreter::Stop()
{
  m_stop = true;
  m_end_block = true;
}

void Interpreter::SystemCall(UGeckoInstruction inst)
{
  CallHost([this, inst] { m_host.SystemCall(m_ppc_state, inst.hex); });
  m_end_block = true;
}

void Interpreter::unknown_instruction(Interpreter& interpreter, UGeckoInstruction inst)
{
  GenerateProgramException(interpreter.m_ppc_state, ProgramExceptionCause::IllegalInstruction);
}

void Interpreter::CheckExceptions()
{
  // The host takes the exception and says where execution goes on (npc).
  m_ppc_state.npc = m_ppc_state.pc;
  CallHost([this] { m_host.Exception(m_ppc_state); });
  m_end_block = true;
}

// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <cstdint>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PowerPC.h"

namespace PowerPC
{
class Host;

// One guest thread's CPU: its registers, its view of the guest's memory and the core that runs
// them. The parts point at each other, so a context never moves or copies. It is not a singleton: a
// process has one for each guest thread, and tests make as many as they need.
class CPUContext
{
public:
  // `mmu_base` is the host address of guest address 0. The state starts in user mode, with the
  // floating-point unit available.
  explicit CPUContext(uintptr_t mmu_base);
  CPUContext(const CPUContext&) = delete;
  CPUContext& operator=(const CPUContext&) = delete;
  ~CPUContext();

  PowerPCState& GetPPCState() { return m_ppc_state; }
  MMU& GetMMU() { return m_mmu; }
  Interpreter& GetInterpreter() { return m_interpreter; }

  // The host that system calls and exceptions go to; a nested run may use another (see
  // Interpreter::Run).
  void SetHost(Host* host) { m_interpreter.SetHost(host); }
  Host& GetHost() const { return m_interpreter.GetHost(); }

private:
  PowerPCState m_ppc_state;
  MMU m_mmu;
  Interpreter m_interpreter;
};
}  // namespace PowerPC

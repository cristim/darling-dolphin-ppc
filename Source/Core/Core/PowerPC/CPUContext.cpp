// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CPUContext.h"

#include <mutex>

#include "Common/MsgHandler.h"

namespace PowerPC
{
CPUContext::CPUContext(uintptr_t mmu_base) : m_mmu(mmu_base), m_interpreter(m_ppc_state, m_mmu)
{
  // A panic alert means the core's own invariants broke (for example, no executable memory), and
  // guest code must not go on running after it. Contexts are made on many threads.
  static std::once_flag abort_on_panic;
  std::call_once(abort_on_panic, [] { Common::SetAbortOnPanicAlert(true); });
  m_ppc_state.msr.PR = 1;
  m_ppc_state.msr.FP = 1;
  m_ppc_state.mem_ptr = m_mmu.HostAddress(0);
}

CPUContext::~CPUContext() = default;
}  // namespace PowerPC

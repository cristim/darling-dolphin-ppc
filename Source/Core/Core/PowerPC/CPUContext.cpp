// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CPUContext.h"

namespace PowerPC
{
CPUContext::CPUContext(uintptr_t mmu_base) : m_mmu(mmu_base), m_interpreter(m_ppc_state, m_mmu)
{
  m_ppc_state.msr.PR = 1;
  m_ppc_state.msr.FP = 1;
  m_ppc_state.mem_ptr = m_mmu.HostAddress(0);
}

CPUContext::~CPUContext() = default;
}  // namespace PowerPC

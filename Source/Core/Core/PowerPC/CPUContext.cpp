// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CPUContext.h"

#include <cstdio>
#include <cstdlib>
#include <mutex>

#include "Common/MsgHandler.h"
#include "Core/PowerPC/CachedInterpreter/CachedInterpreter.h"

namespace PowerPC
{
CPUContext::CPUContext(uintptr_t mmu_base, CoreType core, size_t code_size)
    : m_mmu(mmu_base), m_interpreter(m_ppc_state, m_mmu), m_core(core)
{
  // A panic alert means the core's own invariants broke (for example, no executable memory), and
  // guest code must not go on running after it. Contexts are made on many threads.
  static std::once_flag abort_on_panic;
  std::call_once(abort_on_panic, [] { Common::SetAbortOnPanicAlert(true); });
  m_ppc_state.msr.PR = 1;
  m_ppc_state.msr.FP = 1;
  m_ppc_state.mem_ptr = m_mmu.HostAddress(0);

  switch (core)
  {
  case CoreType::Interpreter:
    break;
  case CoreType::CachedInterpreter:
    m_cached = std::make_unique<CachedInterpreter>(*this, code_size);
    if (!m_cached->Init())
    {
      std::fprintf(stderr, "CPUContext: the cached interpreter failed to start\n");
      std::abort();
    }
    break;
  case CoreType::JIT:
    std::fprintf(stderr, "CPUContext: there is no JIT core yet\n");
    std::abort();
  }
}

CPUContext::~CPUContext()
{
  if (m_cached)
    m_cached->Shutdown();
}

RunEnd CPUContext::Run(Host& host, int max_instructions)
{
  if (m_cached)
    return m_cached->Run(host, max_instructions);
  return m_interpreter.Run(host, max_instructions);
}

void CPUContext::SingleStep()
{
  if (m_cached)
    m_cached->SingleStep();
  else
    m_interpreter.SingleStep();
}

void CPUContext::InvalidateCode(u32 address, u32 length)
{
  if (m_cached)
    m_cached->InvalidateCode(address, length);
}

TranslationCounts CPUContext::GetTranslationCounts() const
{
  return m_cached ? m_cached->GetTranslationCounts() : TranslationCounts{};
}

void CPUContext::ClearCache()
{
  if (m_cached)
    m_cached->ClearCache();
}
}  // namespace PowerPC

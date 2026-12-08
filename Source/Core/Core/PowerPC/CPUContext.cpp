// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CPUContext.h"

#include <cstdio>
#include <cstdlib>
#include <mutex>

#include "Common/MsgHandler.h"
#include "Core/PowerPC/CachedInterpreter/CachedInterpreter.h"
#ifdef _M_ARM_64
#include "Core/PowerPC/JitArm64/Jit.h"
#elif defined(_M_X86_64)
#include "Core/PowerPC/Jit64/Jit.h"
#endif

namespace PowerPC
{
CPUContext::CPUContext(uintptr_t mmu_base, CoreType core, size_t code_size)
    : m_mmu(mmu_base, m_ppc_state), m_interpreter(m_ppc_state, m_mmu), m_core(core)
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
    m_jit_core = std::make_unique<CachedInterpreter>(*this, code_size);
    if (!m_jit_core->Init())
    {
      std::fprintf(stderr, "CPUContext: the cached interpreter failed to start\n");
      std::abort();
    }
    break;
  case CoreType::JIT:
#if defined(_M_ARM_64) || defined(_M_X86_64)
#ifdef _M_ARM_64
    m_jit_core = std::make_unique<JitArm64>(*this, code_size);
#else
    m_jit_core = std::make_unique<Jit64>(*this, code_size);
#endif
    if (!m_jit_core->Init())
    {
      std::fprintf(stderr, "CPUContext: the JIT failed to start\n");
      std::abort();
    }
    break;
#else
    std::fprintf(stderr, "CPUContext: there is no JIT core for this host yet\n");
    std::abort();
#endif
  }
}

CPUContext::~CPUContext()
{
  if (m_jit_core)
    m_jit_core->Shutdown();
}

RunEnd CPUContext::Run(Host& host, int max_instructions)
{
  if (m_jit_core)
    return m_jit_core->Run(host, max_instructions);
  return m_interpreter.Run(host, max_instructions);
}

void CPUContext::SingleStep()
{
  if (m_jit_core)
    m_jit_core->SingleStep();
  else
    m_interpreter.SingleStep();
}

void CPUContext::InvalidateCode(u32 address, u32 length)
{
  if (m_jit_core)
    m_jit_core->InvalidateCode(address, length);
}

size_t CPUContext::GetBlockCount() const
{
  return m_jit_core ? m_jit_core->GetBlockCache()->GetBlockCount() : 0;
}

TranslationCounts CPUContext::GetTranslationCounts() const
{
  return m_jit_core ? m_jit_core->GetTranslationCounts() : TranslationCounts{};
}

void CPUContext::ClearCache()
{
  if (m_jit_core)
    m_jit_core->ClearCache();
}
}  // namespace PowerPC

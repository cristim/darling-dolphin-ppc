// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

namespace PowerPC
{
enum class CoreType
{
  Interpreter,
  CachedInterpreter,
  JIT,
};

// The core named by the environment variable DARLING_PPC_CORE (interpreter, cached or jit), or
// DEFAULT_CORE if it is not set. Any other value prints a message to stderr and aborts.
CoreType SelectCore();

// Default to the JIT on hosts that have one, matching the JIT guard in CPUContext.cpp.
#if defined(_M_ARM_64) || defined(_M_X86_64)
constexpr CoreType DEFAULT_CORE = CoreType::JIT;
#else
constexpr CoreType DEFAULT_CORE = CoreType::Interpreter;
#endif
}  // namespace PowerPC

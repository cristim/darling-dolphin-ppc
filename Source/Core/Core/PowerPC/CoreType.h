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

// C4b and the JIT change this to the fastest core a host has.
constexpr CoreType DEFAULT_CORE = CoreType::Interpreter;
}  // namespace PowerPC

// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CoreType.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace PowerPC
{
CoreType SelectCore()
{
  const char* const name = std::getenv("DARLING_PPC_CORE");
  if (name == nullptr)
    return DEFAULT_CORE;
  if (std::strcmp(name, "interpreter") == 0)
    return CoreType::Interpreter;
  if (std::strcmp(name, "cached") == 0)
    return CoreType::CachedInterpreter;
  if (std::strcmp(name, "jit") == 0)
    return CoreType::JIT;
  std::fprintf(stderr,
               "DARLING_PPC_CORE=\"%s\" is not a core: use interpreter, cached or jit\n", name);
  std::abort();
}
}  // namespace PowerPC

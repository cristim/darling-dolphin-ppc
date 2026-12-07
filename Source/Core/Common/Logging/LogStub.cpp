// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// The log backend of the imported Common files. Dolphin's own is in LogManager.cpp, which is not
// imported; this one prints notices, warnings and errors to stderr and drops the rest.

#include <cstdio>

#include "Common/Logging/Log.h"

namespace Common::Log
{
void GenericLogFmtImpl(LogLevel level, LogType, const char* file, int line, fmt::string_view format,
                       const fmt::format_args& args)
{
  if (level > LogLevel::LWARNING)
    return;

  fmt::print(stderr, "{} {}:{} {}\n", LOG_LEVEL_TO_CHAR[static_cast<int>(level)], file, line,
             fmt::vformat(format, args));
}
}  // namespace Common::Log

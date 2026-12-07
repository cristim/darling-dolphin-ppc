// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// What DiffTest.cpp needs from an instruction group: a random stream generator and, optionally, a
// fixed list of targeted cases.

#pragma once

#include <random>
#include <string>
#include <utility>
#include <vector>

#include "Common/CommonTypes.h"

// Where DiffTest puts the first instruction of a stream
constexpr u32 CODE_ADDRESS = 0x10001000;

struct GenOptions
{
  u32 reuse_percent = 50;  // chance that a register operand is one written a moment ago
};

// A stream with its initial state: the harness randomises everything, then applies the presets
struct Case
{
  std::string name;  // for the report; empty for a random stream
  std::vector<u32> stream;
  std::vector<std::pair<u32, u32>> gprs;  // register number, value
  bool preset_xer = false;
  u32 xer_ca = 0;
  u32 xer_so_ov = 0;
};

using Generator = std::vector<u32> (*)(std::mt19937_64& rng, u32 length, const GenOptions& options);
using EdgeCases = std::vector<Case> (*)();

struct Group
{
  const char* name;
  Generator generate;
  EdgeCases edge_cases;  // null if the group has none
  bool reaches_sc;       // every stream runs straight to its sc: no exception, no loop
};

extern const Group INT_GROUP;  // G1: integer ALU, compare, XER, rotate and shift
extern const Group BRANCH_GROUP;  // G2: branches, CR logical operations, mfcr, mtcrf, mcrf, mcrxr

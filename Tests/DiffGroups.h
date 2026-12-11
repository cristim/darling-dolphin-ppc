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

// Guest memory: a 64 KiB window at a fixed low address, the code of a stream at its second page and
// the data a stream may use from its fifth. Anything outside the window faults.
constexpr u32 WINDOW_ADDRESS = 0x10000000;
constexpr u32 WINDOW_SIZE = 0x10000;
constexpr u32 CODE_ADDRESS = WINDOW_ADDRESS + 0x1000;
constexpr u32 DATA_ADDRESS = WINDOW_ADDRESS + 0x4000;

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
  std::vector<std::pair<u32, u64>> fprs;  // register number, raw IEEE-754 bits
  bool preset_xer = false;
  u32 xer_ca = 0;
  u32 xer_so_ov = 0;
  bool preset_fpscr = false;
  u32 fpscr = 0;
};

using Generator = std::vector<u32> (*)(std::mt19937_64& rng, u32 length, const GenOptions& options);
using EdgeCases = std::vector<Case> (*)();
// Raw FPR bits a random stream starts with, replacing the harness's generic values
using FprPreset = std::vector<std::pair<u32, u64>> (*)(std::mt19937_64& rng);

struct Group
{
  const char* name;
  Generator generate;
  EdgeCases edge_cases;  // null if the group has none
  bool reaches_sc;       // every stream runs straight to its sc: no exception, no loop
  FprPreset preset_fprs = nullptr;  // null: keep the harness's values
  bool compare_ps1 = false;  // also compare the second paired-single lane of every FPR
};

extern const Group INT_GROUP;  // G1: integer ALU, compare, XER, rotate and shift
extern const Group BRANCH_GROUP;  // G2: branches, CR logical operations, mfcr, mtcrf, mcrf, mcrxr
extern const Group LOAD_STORE_GROUP;  // G3: loads, stores, lmw, stmw, dcbz and the fences
extern const Group SYSREG_GROUP;  // G4: system registers, trap instructions and privileged ops
extern const Group FP_GROUP;  // G5: scalar FP loads/stores, moves, compares, conversions, FPSCR
extern const Group FP_ARITH_GROUP;  // G6: scalar FP arithmetic, FMA, fdiv, fsqrt, fres, frsqrte
extern const Group FP_CONV_GROUP;  // G7: fcmpu/fcmpo, frsp, fctiw/fctiwz and fsel on edge values
extern const Group FP_SCR_GROUP;  // G8: mtfsb0/1, mtfsfi, mtfsf, mcrfs and mffs on unreachable FPSCRs

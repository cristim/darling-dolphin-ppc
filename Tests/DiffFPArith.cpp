// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G6 of the differential test: scalar FP arithmetic (single and double), FMA, fdiv/fsqrt,
// fres/frsqrte, with Rc=0/1, NaN/SNaN/Inf/denormal/signed-zero/overflow/underflow/inexact,
// rounding modes RN=0..3, NI=0/1, and FPSCR exception-enable bits.

#include "DiffGroups.h"

#include <array>
#include <iterator>
#include <vector>

namespace
{
enum class ArgKind : u8
{
  AB,
  AC,
  B,
  ABC,
};

struct Op
{
  const char* name;
  u8 opcd;
  u8 xo;
  ArgKind args;
};

constexpr Op OPS[] = {
    {"fdivs", 59, 18, ArgKind::AB},
    {"fsubs", 59, 20, ArgKind::AB},
    {"fadds", 59, 21, ArgKind::AB},
    {"fsqrts", 59, 22, ArgKind::B},
    {"fres", 59, 24, ArgKind::B},
    {"fmuls", 59, 25, ArgKind::AC},
    {"fmsubs", 59, 28, ArgKind::ABC},
    {"fmadds", 59, 29, ArgKind::ABC},
    {"fnmsubs", 59, 30, ArgKind::ABC},
    {"fnmadds", 59, 31, ArgKind::ABC},
    {"fdiv", 63, 18, ArgKind::AB},
    {"fsub", 63, 20, ArgKind::AB},
    {"fadd", 63, 21, ArgKind::AB},
    {"fsqrt", 63, 22, ArgKind::B},
    {"fmul", 63, 25, ArgKind::AC},
    {"frsqrte", 63, 26, ArgKind::B},
    {"fmsub", 63, 28, ArgKind::ABC},
    {"fmadd", 63, 29, ArgKind::ABC},
    {"fnmsub", 63, 30, ArgKind::ABC},
    {"fnmadd", 63, 31, ArgKind::ABC},
};

constexpr u32 A(u32 opcd, u32 fd, u32 fa, u32 fb, u32 fc, u32 xo, u32 rc = 0)
{
  return (opcd << 26) | (fd << 21) | (fa << 16) | (fb << 11) | (fc << 6) | (xo << 1) | rc;
}

constexpr u32 Mtfsfi(u32 crfd, u32 imm, u32 rc = 0)
{
  return (63u << 26) | (crfd << 23) | ((imm & 0xf) << 12) | (134u << 1) | rc;
}

std::vector<u32> GenerateFPArith(std::mt19937_64& rng, u32 length, const GenOptions& options)
{
  std::vector<u32> words;
  words.reserve(length);
  std::vector<u32> recent;

  auto pick_fpr = [&]() -> u32 {
    if (!recent.empty() && rng() % 100 < options.reuse_percent)
      return recent[rng() % recent.size()];
    return u32(rng() % 32);
  };
  auto record_fpr = [&](u32 fr) {
    recent.push_back(fr);
    if (recent.size() > 8)
      recent.erase(recent.begin());
  };

  for (u32 i = 0; i < length; i++)
  {
    if (rng() % 20 == 0)
    {
      // Exercise mid-block rounding mode / NI changes
      words.push_back(Mtfsfi(7, u32(rng() % 16), rng() % 4 == 0 ? 1 : 0));
      continue;
    }

    const Op& op = OPS[rng() % std::size(OPS)];
    const u32 rc = rng() % 4 == 0 ? 1 : 0;
    const u32 fd = u32(rng() % 32);
    u32 fa = 0, fb = 0, fc = 0;

    switch (op.args)
    {
    case ArgKind::AB:
      fa = pick_fpr();
      fb = pick_fpr();
      break;
    case ArgKind::AC:
      fa = pick_fpr();
      fc = pick_fpr();
      break;
    case ArgKind::B:
      fb = pick_fpr();
      break;
    case ArgKind::ABC:
      fa = pick_fpr();
      fb = pick_fpr();
      fc = pick_fpr();
      break;
    }

    words.push_back(A(op.opcd, fd, fa, fb, fc, op.xo, rc));
    record_fpr(fd);
  }
  return words;
}

Case MakeCase(std::string name, std::vector<u32> stream,
              std::vector<std::pair<u32, u64>> fprs, u32 fpscr)
{
  Case c;
  c.name = std::move(name);
  c.stream = std::move(stream);
  c.fprs = std::move(fprs);
  c.preset_fpscr = true;
  c.fpscr = fpscr;
  return c;
}

std::vector<Case> FPArithEdgeCases()
{
  std::vector<Case> cases;

  // Special values loaded into f1..f11 for edge-case testing
  const std::vector<std::pair<u32, u64>> specials = {
      {1, 0x0000000000000000ull},   // +0.0
      {2, 0x8000000000000000ull},   // -0.0
      {3, 0x3ff0000000000000ull},   // 1.0
      {4, 0xbff0000000000000ull},   // -1.0
      {5, 0x7ff0000000000000ull},   // +Inf
      {6, 0xfff0000000000000ull},   // -Inf
      {7, 0x7ff8000000000001ull},   // QNaN (payload 1)
      {8, 0x7ff0000000000001ull},   // SNaN (payload 1)
      {9, 0x0000000000000001ull},   // +double denormal
      {10, 0x8000000000000001ull},  // -double denormal
      {11, 0x7fefffffffffffffull},  // +DBL_MAX
      {12, 0x47effffff0000000ull},  // +FLT_MAX
      {13, 0x3810000000000000ull},  // +FLT_MIN
      {14, 0x3800000000000000ull},  // +single denormal (2^-127)
      {15, 0x3ff0000000000001ull},  // 1.0 + eps (inexact in single and double)
      {16, 0x4000000000000000ull},  // 2.0
      {17, 0x4008000000000000ull},  // 3.0
  };

  // All 20 ops across RN=0..3 and NI=0/1 on IEEE-754 specials, Rc=0 and Rc=1
  for (u32 ni : {0u, 4u})
  {
    for (u32 rm = 0; rm < 4; rm++)
    {
      std::vector<u32> stream;
      u32 fd = 20;
      for (const Op& op : OPS)
      {
        for (u32 rc : {0u, 1u})
        {
          // Normal/inexact inputs + special inputs
          stream.push_back(A(op.opcd, fd, 15, 17, 16, op.xo, rc));
          fd = 20 + ((fd - 20 + 1) % 12);
          stream.push_back(A(op.opcd, fd, 5, 6, 1, op.xo, rc));  // +Inf, -Inf, +0.0
          fd = 20 + ((fd - 20 + 1) % 12);
          stream.push_back(A(op.opcd, fd, 9, 10, 14, op.xo, rc));  // denormals
          fd = 20 + ((fd - 20 + 1) % 12);
        }
      }
      cases.push_back(MakeCase("fparith-rm" + std::to_string(rm) + "-ni" + std::to_string(ni >> 2),
                               std::move(stream), specials, ni | rm));
    }
  }

  // Overflow, underflow, divide-by-zero, invalid ops, and FMA cancellation/EFT cases
  cases.push_back(MakeCase(
      "fparith-exceptions-and-fma",
      {
          A(63, 20, 11, 11, 0, 21, 1),   // fadd. f20, DBL_MAX, DBL_MAX (OX, XX, FI)
          A(59, 21, 12, 12, 0, 21, 1),   // fadds. f21, FLT_MAX, FLT_MAX (OX, XX, FI)
          A(63, 22, 9, 16, 0, 18, 1),    // fdiv. f22, denorm, 2.0 (UX, XX)
          A(59, 23, 14, 16, 0, 18, 1),   // fdivs. f23, single-denorm, 2.0 (UX, XX)
          A(63, 24, 3, 1, 0, 18, 1),     // fdiv. f24, 1.0, +0.0 (ZX)
          A(59, 25, 4, 2, 0, 18, 1),     // fdivs. f25, -1.0, -0.0 (ZX)
          A(63, 26, 0, 4, 0, 22, 1),     // fsqrt. f26, -1.0 (VXSQRT)
          A(59, 27, 0, 4, 0, 22, 1),     // fsqrts. f27, -1.0 (VXSQRT)
          A(59, 28, 0, 1, 0, 24, 1),     // fres. f28, +0.0 (ZX)
          A(63, 29, 0, 2, 0, 26, 1),     // frsqrte. f29, -0.0 (ZX)
          A(63, 30, 0, 4, 0, 26, 1),     // frsqrte. f30, -1.0 (VXSQRT)
          // FMA cancellation: 1.0 * 1.0 + (-1.0) and (1.0 + 2^-52) * (1.0 + 2^-52) - 1.0
          A(63, 20, 15, 4, 15, 29, 1),   // fmadd. f20, 1+eps, -1.0, 1+eps
          A(59, 21, 15, 4, 15, 29, 1),   // fmadds. f21, 1+eps, -1.0, 1+eps
          A(63, 22, 11, 13, 11, 28, 1),  // fmsub. f22, DBL_MAX, FLT_MIN, DBL_MAX
          A(63, 23, 11, 11, 6, 29, 1),   // fmadd. f23, DBL_MAX, -Inf, DBL_MAX (overflow + Inf)
          A(63, 24, 3, 7, 1, 31, 1),     // fnmadd. f24, 1.0, QNaN, +0.0
          A(63, 25, 1, 3, 5, 30, 1),     // fnmsub. f25, +0.0, 1.0, +Inf (0 * Inf -> VXIMZ)
      },
      specials, 0));

  // SNaN / VE=1 preservation (fD untouched when VE=1 and SNaN/invalid occurs)
  for (u32 ve : {0u, 0x80u})
  {
    std::vector<u32> stream;
    for (const Op& op : OPS)
    {
      // Distinct fD (20) vs SNaN input (8)
      stream.push_back(A(op.opcd, 20, 8, 8, 8, op.xo, 1));
      // Aliased fD == fA/fB/fC (8)
      stream.push_back(A(op.opcd, 21, 7, 8, 3, op.xo, 0));
    }
    auto fprs = specials;
    fprs.push_back({20, 0x400921fb54442d18ull});  // sentinel pi in f20
    fprs.push_back({21, 0x4005bf0a8b145769ull});  // sentinel e in f21
    cases.push_back(MakeCase("fparith-snan-ve" + std::to_string(ve != 0 ? 1 : 0), std::move(stream),
                             std::move(fprs), ve));
  }

  return cases;
}
}  // namespace

const Group FP_ARITH_GROUP = {"fparith", GenerateFPArith, FPArithEdgeCases, true};

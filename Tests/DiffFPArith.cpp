// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G6 of the differential test: scalar FP arithmetic (single and double), FMA, fdiv/fsqrt,
// fres/frsqrte, with Rc=0/1, NaN/SNaN/Inf/denormal/signed-zero/overflow/underflow/inexact,
// rounding modes RN=0..3, NI=0/1, and FPSCR exception-enable bits.

#include "DiffGroups.h"

#include <iterator>
#include <string>
#include <utility>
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

constexpr u32 EmitOp(const Op& op, u32 fd, u32 fa, u32 fb, u32 fc, u32 rc)
{
  switch (op.args)
  {
  case ArgKind::AB: return A(op.opcd, fd, fa, fb, 0, op.xo, rc);
  case ArgKind::AC: return A(op.opcd, fd, fa, 0, fc, op.xo, rc);
  case ArgKind::B: return A(op.opcd, fd, 0, fb, 0, op.xo, rc);
  case ArgKind::ABC: return A(op.opcd, fd, fa, fb, fc, op.xo, rc);
  }
  return 0;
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

  // r31 addresses the data window, so lfs can load single-typed operands
  words.push_back((15u << 26) | (31u << 21) | (WINDOW_ADDRESS >> 16));

  for (u32 i = 0; i < length; i++)
  {
    if (rng() % 6 == 0)
    {
      const u32 fd = u32(rng() % 32);
      const u32 offset = DATA_ADDRESS - WINDOW_ADDRESS + u32(rng() % 0x1000) * 4;
      words.push_back((48u << 26) | (fd << 21) | (31u << 16) | offset);
      record_fpr(fd);
      continue;
    }
    if (rng() % 20 == 0)
    {
      // Exercise mid-block rounding mode / NI changes
      words.push_back(Mtfsfi(7, u32(rng() % 16), rng() % 4 == 0 ? 1 : 0));
      continue;
    }

    const Op& op = OPS[rng() % std::size(OPS)];
    const u32 rc = rng() % 4 == 0 ? 1 : 0;
    const u32 fd = u32(rng() % 32);
    words.push_back(EmitOp(op, fd, pick_fpr(), pick_fpr(), pick_fpr(), rc));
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
      {15, 0x3ff0000000000001ull},  // 1.0 + eps
      {16, 0x4000000000000000ull},  // 2.0
      {17, 0x4008000000000000ull},  // 3.0
      {18, 0x7ff8000000000002ull},  // QNaN (payload 2)
      {19, 0x7ff8000000000003ull},  // QNaN (payload 3)
      {23, 0x3fe0000000000000ull},  // 0.5
      {24, 0x47efffffe0000000ull},  // +FLT_MAX
      {25, 0x3ff0000010000000ull},  // 1.0 + 2^-24 (a single rounding tie)
      {26, 0x3e70000000000000ull},  // 2^-24
      {27, 0x3810000000000001ull},  // FLT_MIN + double ulp
      {28, 0x37f0000000000000ull},  // 2^-129
      {29, 0xc00a000000000000ull},  // -3.25
  };

  auto add_single = [&](std::string name, u32 inst, u32 fpscr,
                        std::vector<std::pair<u32, u64>> extra = {}) {
    auto fprs = specials;
    fprs.insert(fprs.end(), extra.begin(), extra.end());
    cases.push_back(MakeCase(std::move(name), {inst}, std::move(fprs), fpscr));
  };

  // All 20 ops across RN=0..3, NI=0/1, Rc=0/1 on normal/inexact, Inf, and denormal tuples (isolated)
  struct Tuple
  {
    const char* tag;
    u32 fa, fb, fc;
  };
  constexpr Tuple tuples[] = {
      {"inexact", 15, 17, 16},
      {"inf", 5, 6, 1},
      {"denorm", 9, 10, 14},
      {"third", 3, 17, 16},
      {"tie", 25, 26, 3},
      {"fltmin-half", 13, 23, 23},
      {"fltmin-ulp", 27, 4, 3},
      {"tiny", 28, 28, 16},
      {"fltmax", 24, 24, 16},
      {"signs", 29, 17, 29},
      {"cdenorm", 3, 4, 9},
      {"cdenorm-big", 16, 3, 10},
      {"dblmax", 1, 4, 11},
      {"dblmax-one", 3, 4, 11},
  };
  for (const Op& op : OPS)
  {
    for (u32 ni : {0u, 4u})
    {
      for (u32 rm = 0; rm < 4; rm++)
      {
        for (const Tuple& t : tuples)
        {
          for (u32 rc : {0u, 1u})
          {
            add_single(std::string(op.name) + "-" + t.tag + "-rm" + std::to_string(rm) + "-ni" +
                           std::to_string(ni >> 2) + "-rc" + std::to_string(rc),
                       EmitOp(op, 20, t.fa, t.fb, t.fc, rc), ni | rm);
          }
        }
      }
    }
  }

  // A result just below FLT_MIN that rounds up to it, read back from f31 (0x380FFFFFFFFFFFFF)
  for (const Op& op : OPS)
  {
    if (op.opcd != 59 || op.xo == 24)
      continue;
    for (u32 ni : {0u, 4u})
    {
      for (u32 rm = 0; rm < 4; rm++)
      {
        add_single(std::string(op.name) + "-below-fltmin-rm" + std::to_string(rm) + "-ni" +
                       std::to_string(ni >> 2),
                   EmitOp(op, 20, 31, op.xo == 18 ? 3 : 1, 3, 0), ni | rm,
                   {{31, 0x380fffffffffffffull}});
      }
    }
  }

  // A native single result that goes cold while many dirty FPRs are cached: Jit64 must not bind
  // the target (and evict a dirty register) after the cold path's register state was forked. The
  // trailing fneg keeps the registers live and dirty.
  for (const Op& op : OPS)
  {
    if (op.opcd != 59 || op.xo == 24)
      continue;
    for (u32 fd : {30u, 31u})
    {
      std::vector<u32> stream;
      for (u32 r = 0; r < 14; r++)
        stream.push_back(A(63, r, 0, r, 0, 40));
      stream.push_back(EmitOp(op, fd, 30, 31, 31, 0));
      for (u32 r = 0; r < 14; r++)
        stream.push_back(A(63, r, 0, r, 0, 40));
      cases.push_back(MakeCase(std::string(op.name) + "-cold-evict-f" + std::to_string(fd), stream,
                               specials, 0));
      cases.back().fprs.push_back({30, 0x47e0000000000000ull});
      cases.back().fprs.push_back({31, 0x47e0000000000000ull});
    }
  }

  // Every op with the sticky FI and FR preset, to see them cleared, left alone or set
  for (const Op& op : OPS)
  {
    for (u32 rm = 0; rm < 4; rm++)
    {
      for (const Tuple& t : tuples)
      {
        add_single(std::string(op.name) + "-" + t.tag + "-fifr-rm" + std::to_string(rm),
                   EmitOp(op, 20, t.fa, t.fb, t.fc, 0), 0x00064000u | rm);
      }
    }
  }

  // A native result is followed by a read of its target in the same block
  for (const Op& op : OPS)
  {
    if (op.opcd != 59)
      continue;
    add_single(std::string(op.name) + "-chain", 0, 0);
    cases.back().stream = {EmitOp(op, 20, 3, 17, 16, 0), A(63, 21, 20, 29, 0, 21, 0),
                           EmitOp(op, 22, 20, 21, 17, 0)};
  }

  // Isolated overflow, underflow, divide-by-zero, invalid ops, and ClearFIFR (FI=1, FR=1 = 0x60000)
  add_single("fadd-ox", A(63, 20, 11, 11, 0, 21, 1), 0);          // DBL_MAX + DBL_MAX
  add_single("fadds-ox", A(59, 20, 12, 12, 0, 21, 1), 0);         // FLT_MAX + FLT_MAX
  add_single("fdiv-ux", A(63, 20, 9, 16, 0, 18, 1), 0);           // +denorm / 2.0
  add_single("fdivs-ux", A(59, 20, 14, 16, 0, 18, 1), 0);         // +single_denorm / 2.0
  add_single("fdiv-zx-pos0", A(63, 20, 3, 1, 0, 18, 1), 0);       // 1.0 / +0.0
  add_single("fdivs-zx-neg0", A(59, 20, 4, 2, 0, 18, 1), 0);      // -1.0 / -0.0
  add_single("fdiv-vxzdz", A(63, 20, 1, 1, 0, 18, 1), 0);         // +0.0 / +0.0
  add_single("fdivs-vxzdz", A(59, 20, 2, 1, 0, 18, 1), 0);        // -0.0 / +0.0
  add_single("fdiv-vxidi", A(63, 20, 5, 6, 0, 18, 1), 0);         // +Inf / -Inf
  add_single("fsub-vxisi-pos", A(63, 20, 5, 5, 0, 20, 1), 0);     // +Inf - +Inf
  add_single("fsubs-vxisi-neg", A(59, 20, 6, 6, 0, 20, 1), 0);    // -Inf - -Inf
  add_single("fsqrt-vxsqrt", A(63, 20, 0, 4, 0, 22, 1), 0);       // sqrt(-1.0)
  add_single("fsqrts-vxsqrt", A(59, 20, 0, 4, 0, 22, 1), 0);      // sqrts(-1.0)
  add_single("fres-zx-pos0", A(59, 20, 0, 1, 0, 24, 1), 0);       // fres(+0.0)
  add_single("fres-zx-neg0", A(59, 20, 0, 2, 0, 24, 1), 0);       // fres(-0.0)
  add_single("fres-inf", A(59, 20, 0, 5, 0, 24, 1), 0);           // fres(+Inf)
  add_single("fres-dblmax", A(59, 20, 0, 11, 0, 24, 1), 0);       // fres(DBL_MAX) -> 0.0
  add_single("fres-qnan", A(59, 20, 0, 7, 0, 24, 1), 0);          // fres(QNaN)
  add_single("frsqrte-zx-pos0", A(63, 20, 0, 1, 0, 26, 1), 0);    // frsqrte(+0.0)
  add_single("frsqrte-zx-neg0", A(63, 20, 0, 2, 0, 26, 1), 0);    // frsqrte(-0.0)
  add_single("frsqrte-vxsqrt", A(63, 20, 0, 4, 0, 26, 1), 0);     // frsqrte(-1.0)
  add_single("frsqrte-denorm", A(63, 20, 0, 9, 0, 26, 1), 0);     // frsqrte(+denorm)
  add_single("frsqrte-inf", A(63, 20, 0, 5, 0, 26, 1), 0);        // frsqrte(+Inf)
  add_single("frsqrte-qnan", A(63, 20, 0, 7, 0, 26, 1), 0);       // frsqrte(QNaN)
  add_single("fsqrt-pos0", A(63, 20, 0, 1, 0, 22, 1), 0);         // fsqrt(+0.0)
  add_single("fsqrt-neg0", A(63, 20, 0, 2, 0, 22, 1), 0);         // fsqrt(-0.0)
  add_single("fsqrt-inf", A(63, 20, 0, 5, 0, 22, 1), 0);          // fsqrt(+Inf)
  add_single("fsqrt-denorm", A(63, 20, 0, 9, 0, 22, 1), 0);       // fsqrt(+denorm)
  add_single("fsqrt-qnan", A(63, 20, 0, 7, 0, 22, 1), 0);         // fsqrt(QNaN)
  add_single("fsqrts-neg0", A(59, 20, 0, 2, 0, 22, 1), 0);        // fsqrts(-0.0)
  add_single("fsqrts-denorm", A(59, 20, 0, 14, 0, 22, 1), 0);     // fsqrts(+single_denorm)

  // FMA cancellation, overflow+Inf, VXIMZ, EFT double-rounding tie, and Force25Bit
  add_single("fmadd-cancel-exact", A(63, 20, 3, 4, 3, 29, 1), 0);       // 1.0 * 1.0 + (-1.0)
  add_single("fmadd-cancel-eps", A(63, 20, 15, 4, 15, 29, 1), 0);       // (1+2^-52)*(1+2^-52)-1.0
  add_single("fmsub-dblmax-fltmin", A(63, 20, 11, 13, 11, 28, 1), 0);   // DBL_MAX * FLT_MIN - DBL_MAX
  add_single("fmadd-ovf-neginf", A(63, 20, 11, 6, 11, 29, 1), 0);       // DBL_MAX * DBL_MAX + (-Inf)
  add_single("fnmadd-qnan", A(63, 20, 3, 1, 7, 31, 1), 0);              // -(1.0 * QNaN + 0.0)
  add_single("fnmsub-vximz", A(63, 20, 1, 3, 5, 30, 1), 0);             // -(0.0 * +Inf - 1.0)
  // fmadds EFT double-rounding tie: (1+2^-23)*1.0 + (2^-24 - 2^-77)
  add_single("fmadds-eft-tie", A(59, 20, 21, 22, 3, 29, 1), 0,
             {{21, 0x3ff0000020000000ull}, {22, 0x3e6fffffffffffffull}});
  // The same ties on the native path (Rc=0), both rounding directions and both b signs
  for (u32 xo : {28u, 29u, 30u, 31u})
  {
    add_single("fma-s-tie-down-" + std::to_string(xo), A(59, 20, 21, 22, 3, xo, 0), 0,
               {{21, 0x3ff0000020000000ull}, {22, 0x3e6fffffffffffffull}});
    add_single("fma-s-tie-up-" + std::to_string(xo), A(59, 20, 3, 30, 3, xo, 0), 0,
               {{30, 0x3e70000000000001ull}});
    add_single("fma-s-tie-neg-" + std::to_string(xo), A(59, 20, 21, 22, 3, xo, 0), 0,
               {{21, 0x3ff0000020000000ull}, {22, 0xbe6fffffffffffffull}});
  }
  // Single denormal results where the double fma lands on a single tie: the JIT hands these to
  // the interpreter, so this pins that fallback path, in every rounding mode and with NI
  struct DenormTie
  {
    const char* tag;
    u64 a, c, b;
  };
  constexpr DenormTie denorm_ties[] = {
      {"e130", 0x3b40000020000000ull, 0x3b3fffffc0000000ull, 0x37d0000200000000ull},
      {"e127", 0x3b40000020000000ull, 0x3b3fffffc0000000ull, 0x3800000040000000ull},
      {"e150", 0x39b0000000000000ull, 0x3910000000000000ull, 0x3690000000000000ull},
  };
  for (const DenormTie& t : denorm_ties)
    for (u32 xo : {28u, 29u, 30u, 31u})
      for (u32 fpscr : {0u, 1u, 2u, 3u, 4u})
        add_single(std::string("fma-s-denorm-tie-") + t.tag + "-" + std::to_string(xo) + "-" +
                       std::to_string(fpscr),
                   A(59, 20, 21, 22, 30, xo, 0), fpscr, {{21, t.a}, {22, t.b}, {30, t.c}});
  // Force25Bit rounding-up (bit 27 == 1) and double-subnormal Force25Bit
  add_single("fmuls-force25-roundup-rc0", A(59, 20, 3, 0, 21, 25, 0), 0,
             {{21, 0x3ff0000008000000ull}});
  add_single("fmuls-force25-subnorm-rc0", A(59, 20, 3, 0, 21, 25, 0), 0,
             {{21, 0x0000000008000001ull}});
  add_single("fmadds-force25-subnorm-rc0", A(59, 20, 16, 3, 21, 29, 0), 0,
             {{21, 0x0000000008000001ull}});
  add_single("fmuls-force25-roundup", A(59, 20, 3, 0, 21, 25, 1), 0, {{21, 0x3ff0000008000000ull}});
  add_single("fmuls-force25-subnorm", A(59, 20, 3, 0, 21, 25, 1), 0, {{21, 0x0000000008000001ull}});
  // Distinct-payload NaN precedence: fA vs fB vs fC
  add_single("fmadd-nan-order-abc", A(63, 20, 7, 18, 19, 29, 1), 0);
  add_single("fmadd-nan-order-bc", A(63, 20, 3, 18, 19, 29, 1), 0);

  // Overflow and underflow boundaries with FPSCR[OE] or FPSCR[UE] set alone (the random streams
  // reach the boundary operands only by chance), for RN=0..3 and NI=0/1. Every op reads f21 (a),
  // f22 (b) and f30 (c) so one vector probes each op that can reach the boundary. Rc=0, as the JITs
  // interpret Rc=1.
  struct Boundary
  {
    const char* tag;
    u64 a, b, c;
  };
  constexpr Boundary boundaries[] = {
      {"dblmax-2", 0x7fefffffffffffffull, 0x7fefffffffffffffull, 0x4000000000000000ull},
      {"dblmax-half", 0x7fefffffffffffffull, 0x3fe0000000000000ull, 0x4000000000000000ull},
      {"dblmax-tie", 0x7fefffffffffffffull, 0x7c90000000000000ull, 0x3ff0000000000000ull},
      {"dblmax-cancel", 0x7fefffffffffffffull, 0xffefffffffffffffull, 0x4000000000000000ull},
      {"fltmax-2", 0x47efffffe0000000ull, 0x47efffffe0000000ull, 0x4000000000000000ull},
      {"fltmax-half", 0x47efffffe0000000ull, 0x3fe0000000000000ull, 0x4000000000000000ull},
      {"fltmax-tie", 0x47efffffe0000000ull, 0x4660000000000000ull, 0x3ff0000000000000ull},
      {"dblmin-below", 0x0010000000000000ull, 0x8000000000000001ull, 0x3ff0000000000000ull},
      {"dblmin-half", 0x0010000000000000ull, 0x4000000000000000ull, 0x3fe0000000000000ull},
      {"dblmin-roundup", 0x000fffffffffffffull, 0x3fefffffffffffffull, 0x3ff0000000000001ull},
      {"fltmin-exact", 0x3810000000000000ull, 0x3800000000000000ull, 0x3fe0000000000000ull},
      {"fltmin-below", 0x380fffffe0000000ull, 0x36a0000000000000ull, 0x3ff0000000000000ull},
      {"fltmin-roundup", 0x380fffffffffffffull, 0x0000000000000000ull, 0x3ff0000000000000ull},
      {"fltmin-roundup-one", 0x380fffffffffffffull, 0x3ff0000000000000ull, 0x3ff0000000000000ull},
      {"fltmin-roundup-tiny", 0x3810000000000000ull, 0xb370000000000000ull, 0x3ff0000000000000ull},
      // Operand exponents just inside and just outside the JIT arithmetic windows
      // (FPArithWindow.h); the "out" vectors overflow or underflow if the window is widened by 1.
      {"add-hi-in", 0x7fdfffffffffffffull, 0x7fdfffffffffffffull, 0x3ff0000000000000ull},
      {"add-hi-out", 0x7fe0000000000000ull, 0x7fe0000000000000ull, 0x3ff0000000000000ull},
      {"add-lo-in", 0x0350000000000001ull, 0x8350000000000000ull, 0x3ff0000000000000ull},
      {"add-lo-out", 0x0340000000000001ull, 0x8340000000000000ull, 0x3ff0000000000000ull},
      {"sub-lo-in", 0x0350000000000001ull, 0x0350000000000000ull, 0x3ff0000000000000ull},
      {"sub-lo-out", 0x0340000000000001ull, 0x0340000000000000ull, 0x3ff0000000000000ull},
      {"mul-hi-in", 0x5fefffffffffffffull, 0x3ff0000000000000ull, 0x5fefffffffffffffull},
      {"mul-hi-out", 0x5fffffffffffffffull, 0x3ff0000000000000ull, 0x5fffffffffffffffull},
      {"mul-lo-in", 0x2000000000000000ull, 0x3ff0000000000000ull, 0x2000000000000000ull},
      {"mul-lo-out", 0x1fffffffffffffffull, 0x3ff0000000000000ull, 0x2000000000000000ull},
      {"div-in", 0x2000000000000000ull, 0x5fdfffffffffffffull, 0x3ff0000000000000ull},
      {"div-dividend-lo-out", 0x1ff0000000000000ull, 0x5fdfffffffffffffull, 0x3ff0000000000000ull},
      {"div-divisor-hi-out", 0x2000000000000000ull, 0x5fefffffffffffffull, 0x3ff0000000000000ull},
      {"div-dividend-hi-in", 0x5fdfffffffffffffull, 0x2000000000000000ull, 0x3ff0000000000000ull},
      // Scaled OE and UE results (Book I 4.4.3-4.4.5): a sticky addend, an fma sum rounded only by
      // a distant addend, an inexact product pair at the unbounded exponent, a denormal divisor
      // and an exact tiny result
      {"max-plus-tiny", 0x7fefffffffffffffull, 0x0170000000000000ull, 0x3ff0000000000000ull},
      {"fma-sticky", 0x7e70000000000000ull, 0x8170000000000000ull, 0x4170000000000000ull},
      {"mul-ue-pair", 0x1a70000000000001ull, 0x3ff0000000000000ull, 0x1a70000000000001ull},
      {"div-denormal-ovf", 0x7e70000000000000ull, 0x0000000000000001ull, 0x3ff0000000000000ull},
      {"div-denormal-ue", 0x0000000000000001ull, 0x3ff0000000000000ull, 0x3ff0000000000000ull},
  };
  for (const Op& op : OPS)
  {
    for (const Boundary& bd : boundaries)
    {
      for (u32 ni : {0u, 4u})
      {
        for (u32 rm = 0; rm < 4; rm++)
        {
          for (const auto& [enable, enable_tag] :
               {std::pair<u32, const char*>{0x40u, "oe"}, {0x20u, "ue"}})
          {
            add_single(std::string(op.name) + "-" + bd.tag + "-" + enable_tag + "-rm" +
                           std::to_string(rm) + "-ni" + std::to_string(ni >> 2),
                       EmitOp(op, 20, 21, 22, 30, 0), enable | ni | rm,
                       {{21, bd.a}, {22, bd.b}, {30, bd.c}});
          }
        }
      }
    }
  }

  // Exception-enable preservation: VE=1 (0x80), ZE=1 (0x10), OE=1 (0x40), UE=1 (0x20), XE=1 (0x08),
  // plus preset FI=1, FR=1 (0x60000) and non-zero FPRF (0x4000) to verify ClearFIFR and FPRF preservation.
  const u32 clear_fif_base = 0x00064000u;
  add_single("fdiv-ze1", A(63, 20, 3, 1, 0, 18, 1), clear_fif_base | 0x10u, {{20, 0x400921fb54442d18ull}});
  add_single("fdivs-ze1", A(59, 20, 4, 2, 0, 18, 1), clear_fif_base | 0x10u, {{20, 0x400921fb54442d18ull}});
  add_single("fres-ze1", A(59, 20, 0, 1, 0, 24, 1), clear_fif_base | 0x10u, {{20, 0x400921fb54442d18ull}});
  add_single("frsqrte-ze1", A(63, 20, 0, 2, 0, 26, 1), clear_fif_base | 0x10u, {{20, 0x400921fb54442d18ull}});
  add_single("fadd-oe1", A(63, 20, 11, 11, 0, 21, 1), 0x40u);
  add_single("fdiv-ue1", A(63, 20, 9, 16, 0, 18, 1), 0x20u);
  add_single("fadd-xe1", A(63, 20, 15, 3, 0, 21, 1), 0x08u);

  for (const Op& op : OPS)
  {
    for (u32 ve : {0u, 0x80u})
    {
      const u32 fpscr = clear_fif_base | ve;
      // Distinct fD (f20 = sentinel pi) with SNaN on active operand(s)
      const u32 fa = (op.args == ArgKind::B) ? 0 : 8;
      const u32 fb = (op.args == ArgKind::AC) ? 0 : 8;
      const u32 fc = (op.args == ArgKind::AC || op.args == ArgKind::ABC) ? 8 : 0;
      add_single(std::string(op.name) + "-snan-distinct-ve" + std::to_string(ve != 0),
                 EmitOp(op, 20, fa, fb, fc, 1), fpscr, {{20, 0x400921fb54442d18ull}});
      // Aliased fD == f8 (SNaN)
      add_single(std::string(op.name) + "-snan-alias-ve" + std::to_string(ve != 0),
                 EmitOp(op, 8, (op.args == ArgKind::B) ? 0 : 8, (op.args == ArgKind::AC) ? 0 : 8,
                        (op.args == ArgKind::AC || op.args == ArgKind::ABC) ? 3 : 0, 0),
                 fpscr);
      if (op.args == ArgKind::AC)
      {
        add_single(std::string(op.name) + "-snan-fc-alias-ve" + std::to_string(ve != 0),
                   EmitOp(op, 8, 3, 0, 8, 0), fpscr);
      }
    }
  }

  return cases;
}
}  // namespace

const Group FP_ARITH_GROUP = {"fparith", GenerateFPArith, FPArithEdgeCases, true, nullptr, true};

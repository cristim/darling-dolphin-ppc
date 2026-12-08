// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G5 of the differential test: scalar FP loads/stores, moves/signs/select, compares,
// conversions, and FPSCR manipulation, including NaN/Inf/denormal/signed-zero/rounding-mode/NI=1
// edge cases and faulting/page-crossing EAs.

#include "DiffGroups.h"

#include <array>
#include <iterator>
#include <vector>

namespace
{
constexpr u32 FIRST_BASE = 20, NUM_BASES = 4;
constexpr u32 FIRST_INDEX = 24, NUM_INDEXES = 4;
constexpr u32 TOP_OF_DATA = WINDOW_ADDRESS + WINDOW_SIZE;
constexpr u32 LOW_BASE = DATA_ADDRESS + 0x4100;

enum class Kind : u8
{
  LoadStoreD,
  LoadStoreX,
  Unary63,
  Fsel,
  Fcmp,
  Mffs,
  Mtfsf,
  Mtfsfi,
  Mtfsb,
  Mcrfs,
};

struct Op
{
  const char* name;
  Kind kind;
  u8 opcd;
  u16 xo;
  bool load = false;
  bool update = false;
  u8 size = 0;
};

constexpr Op OPS[] = {
    {"lfs", Kind::LoadStoreD, 48, 0, true, false, 4},
    {"lfsu", Kind::LoadStoreD, 49, 0, true, true, 4},
    {"lfd", Kind::LoadStoreD, 50, 0, true, false, 8},
    {"lfdu", Kind::LoadStoreD, 51, 0, true, true, 8},
    {"stfs", Kind::LoadStoreD, 52, 0, false, false, 4},
    {"stfsu", Kind::LoadStoreD, 53, 0, false, true, 4},
    {"stfd", Kind::LoadStoreD, 54, 0, false, false, 8},
    {"stfdu", Kind::LoadStoreD, 55, 0, false, true, 8},
    {"lfsx", Kind::LoadStoreX, 31, 535, true, false, 4},
    {"lfsux", Kind::LoadStoreX, 31, 567, true, true, 4},
    {"lfdx", Kind::LoadStoreX, 31, 599, true, false, 8},
    {"lfdux", Kind::LoadStoreX, 31, 631, true, true, 8},
    {"stfsx", Kind::LoadStoreX, 31, 663, false, false, 4},
    {"stfsux", Kind::LoadStoreX, 31, 695, false, true, 4},
    {"stfdx", Kind::LoadStoreX, 31, 727, false, false, 8},
    {"stfdux", Kind::LoadStoreX, 31, 759, false, true, 8},
    {"stfiwx", Kind::LoadStoreX, 31, 983, false, false, 4},
    {"fmr", Kind::Unary63, 63, 72},
    {"fneg", Kind::Unary63, 63, 40},
    {"fabs", Kind::Unary63, 63, 264},
    {"fnabs", Kind::Unary63, 63, 136},
    {"frsp", Kind::Unary63, 63, 12},
    {"fctiw", Kind::Unary63, 63, 14},
    {"fctiwz", Kind::Unary63, 63, 15},
    {"fsel", Kind::Fsel, 63, 23},
    {"fcmpu", Kind::Fcmp, 63, 0},
    {"fcmpo", Kind::Fcmp, 63, 32},
    {"mffs", Kind::Mffs, 63, 583},
    {"mtfsf", Kind::Mtfsf, 63, 711},
    {"mtfsfi", Kind::Mtfsfi, 63, 134},
    {"mtfsb0", Kind::Mtfsb, 63, 70},
    {"mtfsb1", Kind::Mtfsb, 63, 38},
    {"mcrfs", Kind::Mcrfs, 63, 64},
};

constexpr u32 D(u32 opcd, u32 fr, u32 ra, s32 imm)
{
  return (opcd << 26) | (fr << 21) | (ra << 16) | (u32(imm) & 0xffff);
}
constexpr u32 X(u32 opcd, u32 rd, u32 ra, u32 rb, u32 xo, u32 rc = 0)
{
  return (opcd << 26) | (rd << 21) | (ra << 16) | (rb << 11) | (xo << 1) | rc;
}
constexpr u32 A(u32 opcd, u32 fd, u32 fa, u32 fb, u32 fc, u32 xo, u32 rc = 0)
{
  return (opcd << 26) | (fd << 21) | (fa << 16) | (fb << 11) | (fc << 6) | (xo << 1) | rc;
}
constexpr u32 Mtfsf(u32 fm, u32 fb, u32 rc = 0)
{
  return (63u << 26) | ((fm & 0xff) << 17) | (fb << 11) | (711u << 1) | rc;
}
constexpr u32 Mtfsfi(u32 crfd, u32 imm, u32 rc = 0)
{
  return (63u << 26) | (crfd << 23) | ((imm & 0xf) << 12) | (134u << 1) | rc;
}
constexpr u32 Lis(u32 rd, u32 imm) { return D(15, rd, 0, s32(imm & 0xffff)); }
constexpr u32 Ori(u32 ra, u32 rs, u32 imm) { return D(24, rs, ra, s32(imm & 0xffff)); }
constexpr u32 Oris(u32 ra, u32 rs, u32 imm) { return D(25, rs, ra, s32(imm & 0xffff)); }
constexpr u32 MaskLow(u32 ra, u32 rs, u32 mb)
{
  return (21u << 26) | (rs << 21) | (ra << 16) | (mb << 6) | (31u << 1);
}

class FPStream
{
public:
  FPStream(std::mt19937_64& rng, u32 reuse_percent)
      : m_rng(rng), m_reuse_percent(reuse_percent), m_clean(rng() % 100 < 55)
  {
  }

  std::vector<u32> words;

  void SetupAddresses()
  {
    for (u32 r = FIRST_BASE; r < FIRST_BASE + NUM_BASES; r++)
      SetAddress(r, false);
    for (u32 r = FIRST_INDEX; r < FIRST_INDEX + NUM_INDEXES; r++)
      SetAddress(r, true);
  }

  void EmitOne()
  {
    const Op& op = OPS[m_rng() % std::size(OPS)];
    const u32 rc = m_rng() % 5 == 0 ? 1 : 0;
    switch (op.kind)
    {
    case Kind::LoadStoreD:
    case Kind::LoadStoreX: EmitLoadStore(op); break;
    case Kind::Unary63:
    {
      const u32 fd = PickFPR();
      const u32 fb = PickFPR();
      words.push_back(X(63, fd, 0, fb, op.xo, rc));
      RecordFPR(fd);
      break;
    }
    case Kind::Fsel:
    {
      const u32 fd = PickFPR();
      words.push_back(A(63, fd, PickFPR(), PickFPR(), PickFPR(), op.xo, rc));
      RecordFPR(fd);
      break;
    }
    case Kind::Fcmp:
      words.push_back(X(63, u32(m_rng() % 8) << 2, PickFPR(), PickFPR(), op.xo));
      break;
    case Kind::Mffs:
    {
      const u32 fd = PickFPR();
      words.push_back(X(63, fd, 0, 0, op.xo, rc));
      RecordFPR(fd);
      break;
    }
    case Kind::Mtfsf:
      words.push_back(Mtfsf(u32(m_rng()) & 0xff, PickFPR(), rc));
      break;
    case Kind::Mtfsfi:
      words.push_back(Mtfsfi(u32(m_rng() % 8), u32(m_rng() & 0xf), rc));
      break;
    case Kind::Mtfsb:
      words.push_back(X(63, u32(m_rng() % 32), 0, 0, op.xo, rc));
      break;
    case Kind::Mcrfs:
      words.push_back(X(63, u32(m_rng() % 8) << 2, u32(m_rng() % 8) << 2, 0, op.xo));
      break;
    }
  }

private:
  std::mt19937_64& m_rng;
  u32 m_reuse_percent;
  bool m_clean;
  std::array<u32, 8> m_recent_fprs{};
  u32 m_recent_count = 0;

  void RecordFPR(u32 fd)
  {
    m_recent_fprs[m_recent_count % m_recent_fprs.size()] = fd;
    m_recent_count++;
  }

  u32 PickFPR()
  {
    if (m_recent_count > 0 && (m_rng() % 100) < m_reuse_percent)
    {
      const u32 span = std::min<u32>(m_recent_count, m_recent_fprs.size());
      return m_recent_fprs[m_rng() % span];
    }
    return u32(m_rng() % 32);
  }

  void LoadU32(u32 rd, u32 value)
  {
    words.push_back(Lis(rd, value >> 16));
    if ((value & 0xffff) != 0)
      words.push_back(Ori(rd, rd, value & 0xffff));
  }

  void SetAddress(u32 reg, bool is_index)
  {
    if (m_clean)
    {
      if (is_index)
      {
        const s32 off = s32(m_rng() % 0x80) - 0x40;
        words.push_back(D(14, reg, 0, off));
      }
      else
      {
        const u32 addr = LOW_BASE + u32(m_rng() % (TOP_OF_DATA - 0x40 - LOW_BASE));
        LoadU32(reg, addr);
      }
      return;
    }

    if (is_index)
    {
      switch (m_rng() % 3)
      {
      case 0: words.push_back(D(14, reg, 0, s32(m_rng() % 0x100) - 0x80)); break;
      case 1: words.push_back(MaskLow(reg, reg, 22)); break;
      default: break;
      }
      return;
    }

    static constexpr u32 PAGE_EDGES[] = {
        WINDOW_ADDRESS + 0xff8, DATA_ADDRESS - 4,     DATA_ADDRESS,       DATA_ADDRESS + 0xff8,
        DATA_ADDRESS + 0x1000,  TOP_OF_DATA - 8,      TOP_OF_DATA - 4,    TOP_OF_DATA,
        CODE_ADDRESS + 0x100,   WINDOW_ADDRESS - 4,   0,                  0xfffffff0u,
    };
    switch (m_rng() % 4)
    {
    case 0: LoadU32(reg, DATA_ADDRESS + u32(m_rng() % (TOP_OF_DATA - DATA_ADDRESS))); break;
    case 1: LoadU32(reg, PAGE_EDGES[m_rng() % std::size(PAGE_EDGES)]); break;
    case 2:
      words.push_back(MaskLow(reg, u32(m_rng() % 32), 18));
      words.push_back(Oris(reg, reg, DATA_ADDRESS >> 16));
      break;
    default: break;
    }
  }

  void EmitLoadStore(const Op& op)
  {
    const u32 fr = PickFPR();
    u32 ra = FIRST_BASE + u32(m_rng() % NUM_BASES);
    if (!m_clean && m_rng() % 10 == 0)
      ra = 0;  // exercises rA == 0 including invalid update forms

    if (op.kind == Kind::LoadStoreD)
    {
      s32 disp = m_clean ? s32(m_rng() % 0x41) - 0x20 : s32(s16(m_rng()));
      if (!m_clean && m_rng() % 4 == 0)
        disp = s32(m_rng() % 17) - 8;
      words.push_back(D(op.opcd, fr, ra, disp));
    }
    else
    {
      const u32 rb = FIRST_INDEX + u32(m_rng() % NUM_INDEXES);
      words.push_back(X(31, fr, ra, rb, op.xo));
    }
    if (op.load)
      RecordFPR(fr);
  }
};

std::vector<u32> GenerateFP(std::mt19937_64& rng, u32 length, const GenOptions& options)
{
  FPStream stream(rng, options.reuse_percent);
  stream.SetupAddresses();
  const u32 prefix = u32(stream.words.size());
  for (u32 i = prefix; i < length; i++)
    stream.EmitOne();
  if (stream.words.size() > length)
    stream.words.resize(length);
  return stream.words;
}

Case MakeCase(std::string name, std::vector<u32> stream, std::vector<std::pair<u32, u32>> gprs,
              std::vector<std::pair<u32, u64>> fprs, bool preset_fpscr = false, u32 fpscr = 0)
{
  Case c;
  c.name = std::move(name);
  c.stream = std::move(stream);
  c.gprs = std::move(gprs);
  c.fprs = std::move(fprs);
  c.preset_fpscr = preset_fpscr;
  c.fpscr = fpscr;
  return c;
}

std::vector<Case> FPEdgeCases()
{
  std::vector<Case> cases;

  // Single-precision load/store bit-exactness: denormal, QNaN, SNaN, Inf, -0.0
  {
    const u32 f32_patterns[] = {0x80000000u, 0x00000001u, 0x807fffffu, 0x7f800000u, 0x7fc00001u,
                                0x7f800001u};
    for (u32 bits : f32_patterns)
    {
      cases.push_back(MakeCase(
          "lfs-stfs-bitexact",
          {
              Lis(3, bits >> 16),
              Ori(3, 3, bits & 0xffff),
              D(36, 3, 4, 0),   // stw r3, 0(r4)
              D(48, 1, 4, 0),   // lfs f1, 0(r4)
              D(52, 1, 4, 8),   // stfs f1, 8(r4)
              X(63, 2, 0, 1, 72),  // fmr f2, f1
              D(52, 2, 4, 16),     // stfs f2, 16(r4)
          },
          {{4, DATA_ADDRESS + 0x100}}, {}, true, 0));
    }
  }

  // Invalid update form rA == 0 and valid update form + page-crossing + DSI
  cases.push_back(MakeCase(
      "fp-update-ra0-and-page-cross",
      {
          D(49, 1, 0, 0x100),        // lfsu f1, 0x100(0) (fallback)
          D(53, 2, 0, 0x100),        // stfsu f2, 0x100(0) (fallback)
          X(31, 3, 0, 5, 567),       // lfsux f3, 0, r5 (fallback)
          X(31, 4, 0, 5, 759),       // stfdux f4, 0, r5 (fallback)
          D(54, 1, 6, -4),           // stfd f1, -4(r6) (page boundary)
          D(50, 5, 6, -4),           // lfd f5, -4(r6)
          X(31, 5, 7, 0, 983),       // stfiwx f5, 0, r7
      },
      {{5, 16}, {6, DATA_ADDRESS + 0x1000}, {7, DATA_ADDRESS + 0x200}},
      {{1, 0x3ff0000000000000ull}, {2, 0xc000000000000000ull}, {4, 0x4008000000000000ull}}, true,
      0));

  cases.push_back(MakeCase(
      "fp-dsi-code-and-top",
      {
          D(54, 1, 3, 0),  // stfd into read-only code -> DSI
      },
      {{3, CODE_ADDRESS + 0x100}}, {{1, 0x3ff0000000000000ull}}, true, 0));

  cases.push_back(MakeCase(
      "fp-dsi-straddle-top",
      {
          D(50, 1, 3, 0),  // lfd straddling top of window -> DSI
      },
      {{3, TOP_OF_DATA - 4}}, {}, true, 0));

  // Misaligned EAs ((ea & 3) != 0) with dirty FPR before fault
  for (u32 opcd : {48u, 50u, 52u, 54u})
  {
    cases.push_back(MakeCase(
        "fp-misaligned-op" + std::to_string(opcd),
        {
            X(63, 1, 0, 2, 72),  // fmr f1, f2 (dirty FPR before fault)
            D(opcd, 1, 3, 1),    // EA = DATA_ADDRESS + 0x101 -> alignment exception
        },
        {{3, DATA_ADDRESS + 0x100}},
        {{1, 0x3ff0000000000000ull}, {2, 0xfff8000012345678ull}}, true, 0));
  }
  cases.push_back(MakeCase(
      "fp-misaligned-stfiwx",
      {
          X(63, 1, 0, 2, 72),   // fmr f1, f2
          X(31, 1, 3, 4, 983),  // stfiwx f1, r3, r4 -> alignment exception
      },
      {{3, DATA_ADDRESS + 0x100}, {4, 2}},
      {{1, 0x3ff0000000000000ull}, {2, 0xfff8000012345678ull}}, true, 0));

  // fD dirtied in-block before a faulting lfXX (scoped temp_reg DSI preservation)
  cases.push_back(MakeCase(
      "fp-dirty-fd-before-dsi-lfs",
      {
          X(63, 1, 0, 2, 72),  // fmr f1, f2
          D(48, 1, 3, 0),      // lfs f1, 0(r3) on unmapped address -> DSI
      },
      {{3, WINDOW_ADDRESS - 4}},
      {{1, 0x3ff0000000000000ull}, {2, 0xfff80000ffe825abull}}, true, 0));

  // lfd (SNaN/denormal) -> stfs and frsp (SNaN, VE=1) -> stfs (ConvertDoubleToSingleLower)
  cases.push_back(MakeCase(
      "fp-snan-denorm-stfs",
      {
          D(50, 1, 3, 0),      // lfd f1, 0(r3) (from preset memory or f2/f4)
          D(54, 2, 3, 0),      // stfd f2 (SNaN) -> 0(r3)
          D(50, 1, 3, 0),      // lfd f1, 0(r3) (SNaN)
          D(52, 1, 3, 8),      // stfs f1, 8(r3) (must not quiet SNaN)
          D(54, 4, 3, 16),     // stfd f4 (denormal) -> 16(r3)
          D(50, 5, 3, 16),     // lfd f5, 16(r3)
          D(52, 5, 3, 24),     // stfs f5, 24(r3)
          X(63, 6, 0, 2, 12),  // frsp f6, f2 (SNaN, VE=1 -> f6 untouched)
          D(52, 6, 3, 32),     // stfs f6, 32(r3)
      },
      {{3, DATA_ADDRESS + 0x100}},
      {{2, 0x7ff0000000000001ull}, {4, 0x0000000000000001ull}, {6, 0x7ff0000000000002ull}},
      true, 0x80u));  // FPSCR.VE = 1

  // NI=1 fcmp of a denormal single (plan section 11 A1)
  cases.push_back(MakeCase(
      "fcmp-ni1-denormal-single",
      {
          Lis(3, 0x0040),
          D(36, 3, 4, 0),      // stw r3, 0(r4) -> 0x00400000 (denormal f32)
          D(48, 1, 4, 0),      // lfs f1, 0(r4)
          X(63, 0, 1, 2, 0),   // fcmpu cr0, f1, f2 (f2 = +0.0)
          X(63, 4, 1, 1, 32),  // fcmpo cr1, f1, f1
      },
      {{4, DATA_ADDRESS + 0x100}}, {{2, 0ull}}, true, 4u));  // FPSCR.NI = 1

  // fcmpu / fcmpo with NaNs, SNaNs, +-0, +-Inf, aliasing
  cases.push_back(MakeCase(
      "fcmp-nan-inf-zero",
      {
          X(63, 0, 1, 2, 0),   // fcmpu cr0, +0.0, -0.0
          X(63, 4, 3, 4, 0),   // fcmpu cr1, QNaN, 1.0
          X(63, 8, 3, 4, 32),  // fcmpo cr2, QNaN, 1.0 (VXVC)
          X(63, 12, 5, 4, 0),  // fcmpu cr3, SNaN, 1.0 (VXSNAN)
          X(63, 16, 5, 4, 32), // fcmpo cr4, SNaN, 1.0 (VXSNAN)
          X(63, 20, 6, 7, 32), // fcmpo cr5, +Inf, -Inf
      },
      {},
      {{1, 0ull},
       {2, 0x8000000000000000ull},
       {3, 0x7ff8000000000001ull},
       {4, 0x3ff0000000000000ull},
       {5, 0x7ff0000000000001ull},
       {6, 0x7ff0000000000000ull},
       {7, 0xfff0000000000000ull}},
      true, 0));

  // fsel, fmr, fneg, fabs, fnabs with -0.0, NaNs, aliasing
  cases.push_back(MakeCase(
      "fp-logic-fsel-edges",
      {
          A(63, 10, 1, 4, 5, 23),     // fsel f10, -0.0, f4, f5 -> f5
          A(63, 11, 2, 4, 5, 23),     // fsel f11, QNaN, f4, f5 -> f4
          A(63, 12, 3, 4, 5, 23),     // fsel f12, -denorm, f4, f5 -> f4
          X(63, 13, 0, 2, 264, 0),    // fabs f13, -QNaN
          X(63, 14, 0, 1, 136, 0),    // fnabs f14, -0.0
          X(63, 15, 0, 1, 40, 0),     // fneg f15, -0.0
          X(63, 16, 0, 2, 72, 1),     // fmr. f16, f2 (Rc=1)
      },
      {},
      {{1, 0x8000000000000000ull},
       {2, 0xfff8000000000001ull},
       {3, 0x8000000000000001ull},
       {4, 0x3ff0000000000000ull},
       {5, 0xc000000000000000ull}},
      true, 0));

  // frsp, fctiw, fctiwz across rounding modes and special values (-0.0 -> 0xfff80001)
  for (u32 rm = 0; rm < 4; rm++)
  {
    cases.push_back(MakeCase(
        "frsp-fctiw-rm" + std::to_string(rm),
        {
            X(63, 10, 0, 1, 12),   // frsp f10, f1 (inexact)
            X(63, 11, 0, 2, 12),   // frsp f11, f2 (overflow)
            X(63, 12, 0, 3, 12),   // frsp f12, f3 (underflow)
            X(63, 13, 0, 4, 14),   // fctiw f13, f4 (-0.0 -> 0xfff80001...)
            X(63, 14, 0, 5, 14),   // fctiw f14, f5 (1.5)
            X(63, 15, 0, 6, 15),   // fctiwz f15, f6 (-1.5)
            X(63, 16, 0, 7, 14),   // fctiw f16, f7 (SNaN)
            X(63, 17, 0, 8, 15),   // fctiwz f17, f8 (overflow +1e20)
        },
        {},
        {{1, 0x3ff0000010000001ull},
         {2, 0x47f0000000000000ull},
         {3, 0x3800000000000001ull},
         {4, 0x8000000000000000ull},
         {5, 0x3ff8000000000000ull},
         {6, 0xbff8000000000000ull},
         {7, 0x7ff0000000000001ull},
         {8, 0x4415af1d78b58c40ull}},
        true, rm));
  }

  // FPSCR instructions: mffs, mtfsf, mtfsfi, mtfsb0, mtfsb1, mcrfs
  cases.push_back(MakeCase(
      "fpscr-ops",
      {
          X(63, 1, 0, 0, 583),   // mffs f1
          Mtfsfi(7, 0x7),        // mtfsfi 7, 7 (NI=1, RM=3)
          Mtfsfi(1, 0x4),        // mtfsfi 1, 4 (OX=1 -> FX/FEX/VX)
          X(63, 0, 0, 0, 70),    // mtfsb0 0 (clear FX)
          X(63, 3, 0, 0, 38),    // mtfsb1 3 (set OX, updates FX)
          X(63, 0, 0, 0, 64),    // mcrfs cr0, 0
          X(63, 4, 4, 0, 64),    // mcrfs cr1, 1
          Mtfsf(0x55, 2),        // mtfsf 0x55, f2
          X(63, 3, 0, 0, 583),   // mffs f3
      },
      {}, {{2, 0xfff8000012345673ull}}, true, 0x80000000u));

  return cases;
}
}  // namespace

const Group FP_GROUP = {"fp", GenerateFP, FPEdgeCases, false};

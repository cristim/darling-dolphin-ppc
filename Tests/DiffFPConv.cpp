// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G7 of the differential test: fcmpu/fcmpo, frsp, fctiw/fctiwz and fsel on values chosen to
// sit on the edges of what the JITs run natively: NaNs, Inf, +-0, denormals, the single-precision
// range and its rounding ties, and the int32 range with its halfway cases, under all four rounding
// modes, NI=0/1 and FPSCR trap enables. The random streams start from FPRs of such values.

#include "DiffGroups.h"

#include <bit>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

namespace
{
constexpr u32 A(u32 fd, u32 fa, u32 fb, u32 fc, u32 xo, u32 rc = 0)
{
  return (63u << 26) | (fd << 21) | (fa << 16) | (fb << 11) | (fc << 6) | (xo << 1) | rc;
}
constexpr u32 Frsp(u32 fd, u32 fb, u32 rc = 0) { return A(fd, 0, fb, 0, 12, rc); }
constexpr u32 Fctiw(u32 fd, u32 fb, u32 rc = 0) { return A(fd, 0, fb, 0, 14, rc); }
constexpr u32 Fctiwz(u32 fd, u32 fb, u32 rc = 0) { return A(fd, 0, fb, 0, 15, rc); }
constexpr u32 Fsel(u32 fd, u32 fa, u32 fb, u32 fc, u32 rc = 0) { return A(fd, fa, fb, fc, 23, rc); }
constexpr u32 Fcmpu(u32 crfd, u32 fa, u32 fb) { return A(crfd << 2, fa, fb, 0, 0); }
constexpr u32 Fcmpo(u32 crfd, u32 fa, u32 fb) { return A(crfd << 2, fa, fb, 0, 32); }
constexpr u32 Cror(u32 bd, u32 ba, u32 bb)
{
  return (19u << 26) | (bd << 21) | (ba << 16) | (bb << 11) | (449u << 1);
}
constexpr u32 Lfs(u32 fd, u32 ra, s32 d) { return (48u << 26) | (fd << 21) | (ra << 16) | (u32(d) & 0xffff); }
constexpr u32 Stw(u32 rs, u32 ra, s32 d) { return (36u << 26) | (rs << 21) | (ra << 16) | (u32(d) & 0xffff); }
constexpr u32 Mffs(u32 fd) { return A(fd, 0, 0, 0, 583); }
constexpr u32 Mtfsfi(u32 crfd, u32 imm) { return A(crfd << 2, 0, imm << 1, 0, 134); }
constexpr u32 Mtfsb0(u32 bit) { return A(bit, 0, 0, 0, 70); }
constexpr u32 Mtfsb1(u32 bit) { return A(bit, 0, 0, 0, 38); }

constexpr u32 FPSCR_NI = 4;
constexpr u32 FPSCR_XE = 0x08;
constexpr u32 FPSCR_UE = 0x20;
constexpr u32 FPSCR_OE = 0x40;
constexpr u32 FPSCR_VE = 0x80;

constexpr u64 SPECIALS[] = {
    0x0000000000000000ull,  // +0.0
    0x8000000000000000ull,  // -0.0
    0x0000000000000001ull,  // smallest denormal
    0x8000000000000001ull,
    0x000fffffffffffffull,  // largest denormal
    0x0010000000000000ull,  // smallest normal double
    0x3800000000000000ull,  // 2^-127, a single denormal
    0x380fffffffffffffull,  // just below the smallest single normal
    0x3810000000000000ull,  // 2^-126, the smallest single normal
    0xb810000000000000ull,
    0x3810000000000001ull,
    0x381fffffe0000000ull,  // 2^-126 * (2 - 2^-22)
    0x37f0000000000000ull,  // 2^-144
    0x3ff0000000000000ull,  // 1.0
    0xbff0000000000000ull,
    0x3ff0000000000001ull,  // 1.0 + eps
    0x3ff0000010000000ull,  // 1.0 + 2^-24: a tie for single rounding
    0x3ff0000010000001ull,
    0x3ff000000fffffffull,
    0x3ff0000030000000ull,  // 1.0 + 3 * 2^-24: a tie, rounds up to even
    0x3fe0000000000000ull,  // 0.5
    0xbfe0000000000000ull,
    0x3fd999999999999aull,  // 0.4
    0xbfd999999999999aull,
    0x3fdfffffffffffffull,  // just below 0.5
    0xbfdfffffffffffffull,
    0x3fe0000000000001ull,  // just above 0.5
    0xbfe0000000000001ull,
    0x3ff8000000000000ull,  // 1.5
    0xbff8000000000000ull,
    0x4004000000000000ull,  // 2.5
    0xc004000000000000ull,
    0x400c000000000000ull,  // 3.5
    0x41dfffffffc00000ull,  // 2147483647.0
    0x41dfffffffa00000ull,  // 2147483646.5
    0x41dfffffffbfffffull,  // just below 2147483647.0 - 2^-21: close to the guard
    0x41dfffffffc00001ull,  // just above 2147483647.0
    0x41dfffffffe00000ull,  // 2147483647.5
    0x41e0000000000000ull,  // 2147483648.0
    0xc1e0000000000000ull,  // -2147483648.0
    0xc1e0000000200000ull,  // -2147483648.5
    0xc1e0000000100000ull,  // -2147483648.25
    0xc1dfffffffc00000ull,  // -2147483647.0
    0xc1dfffffffe00000ull,  // -2147483647.5
    0x41e0000000200000ull,  // 2147483648.5
    0x4415af1d78b58c40ull,  // 1e20
    0xc415af1d78b58c40ull,
    0x47efffffe0000000ull,  // FLT_MAX
    0xc7efffffe0000000ull,
    0x47effffff0000000ull,  // halfway between FLT_MAX and 2^128: rounds to Inf in RN
    0x47efffffefffffffull,
    0x47f0000000000000ull,  // 2^128
    0x7fefffffffffffffull,  // DBL_MAX
    0xffefffffffffffffull,
    0x7ff0000000000000ull,  // +Inf
    0xfff0000000000000ull,  // -Inf
    0x7ff8000000000000ull,  // QNaN
    0xfff8000000000001ull,
    0x7ff8000012345678ull,
    0x7ff0000000000001ull,  // SNaN
    0xfff0000000000002ull,
    0x7ff00000ffffffffull,
};

u64 Make(u64 sign, u64 exponent, u64 mantissa)
{
  return (sign << 63) | (exponent << 52) | (mantissa & 0xfffffffffffffull);
}

u64 PickValue(std::mt19937_64& rng)
{
  const u64 r = rng();
  const u64 sign = (r >> 20) & 1;
  switch (rng() % 12)
  {
  case 0:
  case 1:
  case 2: return SPECIALS[rng() % std::size(SPECIALS)];
  case 3: return Make(sign, 0x381 + rng() % 0xff, r);  // the single-precision range
  case 4:  // a double that is one rounding step from a single, including the ties
  {
    static constexpr u64 LOW[] = {0, 1, 0x10000000, 0x0fffffff, 0x10000001, 0x1fffffff, 0x18000000};
    return Make(sign, 0x381 + rng() % 0xfe, (r & ~0x1fffffffull) | LOW[rng() % std::size(LOW)]);
  }
  case 5: return Make(sign, 0x3f0 + rng() % 0x30, r);  // around the int32 range
  case 6:  // an integer plus a fraction that is, or is next to, a halfway case
  {
    static constexpr double FRAC[] = {0.0, 0.25, 0.5, 0.75, 0.4999999999999999, 0.5000000000000001};
    const double base = double(s32(rng() >> 31 >> (rng() % 32)));
    const double value = base + (base < 0 ? -FRAC[rng() % std::size(FRAC)] : FRAC[rng() % std::size(FRAC)]);
    return std::bit_cast<u64>(value);
  }
  case 7: return Make(sign, 0x3ff + rng() % 3, r);  // small values, 1 to 8
  case 8: return Make(sign, 0, r);  // zero and denormals
  case 9: return Make(sign, 0x3e0 + rng() % 0x20, r);  // below 1, the results round to 0 or +-1
  default: return rng();
  }
}

std::vector<std::pair<u32, u64>> PresetFprs(std::mt19937_64& rng)
{
  std::vector<std::pair<u32, u64>> fprs;
  for (u32 i = 0; i < 32; i++)
    fprs.emplace_back(i, PickValue(rng));
  return fprs;
}

std::vector<u32> GenerateFPConv(std::mt19937_64& rng, u32 length, const GenOptions& options)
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
    const u32 pick = u32(rng() % 100);
    const u32 rc = rng() % 8 == 0 ? 1 : 0;
    const u32 fd = u32(rng() % 32);
    if (pick < 8)
    {
      words.push_back(Mtfsfi(7, u32(rng() % 8)));  // rounding mode and NI; not a reserved bit
    }
    else if (pick < 14)
    {
      // Any bit but the two computed summaries and the reserved one; FX is a normal bit here
      u32 bit = u32(rng() % 32);
      if (bit == 1 || bit == 2 || bit == 20)
        bit = 24;
      words.push_back(rng() % 2 ? Mtfsb1(bit) : Mtfsb0(bit));
    }
    else if (pick < 18)
    {
      words.push_back(Mffs(fd));
      record_fpr(fd);
    }
    else if (pick < 40)
    {
      words.push_back(Frsp(fd, pick_fpr(), rc));
      record_fpr(fd);
    }
    else if (pick < 58)
    {
      words.push_back(rng() % 2 ? Fctiw(fd, pick_fpr(), rc) : Fctiwz(fd, pick_fpr(), rc));
      record_fpr(fd);
    }
    else if (pick < 90)
    {
      const u32 crfd = u32(rng() % 8);
      words.push_back(rng() % 2 ? Fcmpu(crfd, pick_fpr(), pick_fpr()) :
                                  Fcmpo(crfd, pick_fpr(), pick_fpr()));
    }
    else
    {
      words.push_back(Fsel(fd, pick_fpr(), pick_fpr(), pick_fpr(), rc));
      record_fpr(fd);
    }
  }
  return words;
}

Case MakeCase(std::string name, std::vector<u32> stream, std::vector<std::pair<u32, u64>> fprs,
              u32 fpscr)
{
  Case c;
  c.name = std::move(name);
  c.stream = std::move(stream);
  c.fprs = std::move(fprs);
  c.preset_fpscr = true;
  c.fpscr = fpscr;
  return c;
}

std::vector<Case> FPConvEdgeCases()
{
  std::vector<Case> cases;

  // FPSCR starting points: every rounding mode with NI=0/1, no traps and VE/XE set, and with the
  // sticky and result bits (FI, FR, FPRF, XX, VXSNAN) set to see that they are cleared or kept
  struct Mode
  {
    std::string tag;
    u32 fpscr;
  };
  std::vector<Mode> modes;
  for (u32 ni : {0u, FPSCR_NI})
  {
    for (u32 rn = 0; rn < 4; rn++)
    {
      const std::string tag = "rn" + std::to_string(rn) + "ni" + std::to_string(ni >> 2);
      modes.push_back({tag + "-clean", ni | rn});
      modes.push_back({tag + "-ve-xe", ni | rn | FPSCR_VE | FPSCR_XE});
      modes.push_back({tag + "-oe", ni | rn | FPSCR_OE});
      modes.push_back({tag + "-ue", ni | rn | FPSCR_UE});
      modes.push_back({tag + "-sticky", ni | rn | 0x0006f000u | 0x02000000u});
    }
  }

  // One value at a time through frsp, fctiw and fctiwz, with the FPSCR read after each
  for (const Mode& mode : modes)
  {
    for (size_t i = 0; i < std::size(SPECIALS); i++)
    {
      cases.push_back(MakeCase("conv-" + mode.tag + "-v" + std::to_string(i),
                               {Frsp(20, 1), Mffs(21), Fctiw(22, 1), Mffs(23), Fctiwz(24, 1),
                                Mffs(25)},
                               {{1, SPECIALS[i]}, {20, 0x400921fb54442d18ull},
                                {22, 0x400921fb54442d18ull}, {24, 0x400921fb54442d18ull}},
                               mode.fpscr));
    }
  }

  // Every pair of a smaller set of values through fcmpu and fcmpo, aliased operands included
  constexpr size_t PAIR_VALUES[] = {0, 1, 2, 3, 8, 13, 14, 20, 21, 33, 39, 51, 52, 53, 54, 55, 58, 59};
  for (u32 fpscr : {0u, FPSCR_NI, FPSCR_VE, FPSCR_VE | FPSCR_NI, 1u | FPSCR_XE, 0x0006f000u | 3u})
  {
    for (size_t i : PAIR_VALUES)
    {
      for (size_t j : PAIR_VALUES)
      {
        cases.push_back(MakeCase(
            "cmp-fpscr" + std::to_string(fpscr) + "-" + std::to_string(i) + "-" + std::to_string(j),
            {Fcmpu(0, 1, 2), Mffs(21), Fcmpo(3, 1, 2), Mffs(22), Fcmpu(5, 2, 2), Fcmpo(6, 1, 1)},
            {{1, SPECIALS[i]}, {2, SPECIALS[j]}}, fpscr));
      }
    }
  }

  // fcmp followed by a cror on its own field, which Jit64 merges into the compare; a NaN operand
  // makes the interpreter run the compare alone and the cror run after it
  for (size_t i : PAIR_VALUES)
  {
    for (size_t j : PAIR_VALUES)
    {
      cases.push_back(MakeCase(
          "cmp-cror-" + std::to_string(i) + "-" + std::to_string(j),
          {Fcmpu(0, 1, 2), Cror(2, 0, 2), Fcmpo(1, 1, 2), Cror(6, 5, 6), Mffs(21)},
          {{1, SPECIALS[i]}, {2, SPECIALS[j]}}, 0));
    }
  }

  // fsel: a is the selector, b and c are distinct payloads; the destination aliases each input
  for (u32 fpscr : {0u, FPSCR_NI})
  {
    for (size_t i = 0; i < std::size(SPECIALS); i++)
    {
      const std::string tag = "fsel-fpscr" + std::to_string(fpscr) + "-v" + std::to_string(i);
      const std::vector<std::pair<u32, u64>> fprs = {
          {1, SPECIALS[i]}, {2, 0x3ff0000000000000ull}, {3, 0x4000000000000000ull}};
      cases.push_back(MakeCase(tag, {Fsel(10, 1, 2, 3, 0)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-da", {Fsel(1, 1, 2, 3, 0)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-db", {Fsel(2, 1, 2, 3, 0)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-dc", {Fsel(3, 1, 2, 3, 0)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-same", {Fsel(10, 1, 1, 1, 0)}, fprs, fpscr));
    }
  }

  // fsel on a single denormal selector loaded by lfs, so the JIT sees a single-typed register: with
  // NI=1 the interpreter's double compare sees a nonzero value, a host compare flushed by FZ would see 0
  for (u32 fpscr : {0u, FPSCR_NI})
  {
    for (u32 bits : {0x80000001u, 0x00000001u, 0x807fffffu, 0x007fffffu})
    {
      Case c = MakeCase("fsel-single-denormal-fpscr" + std::to_string(fpscr) + "-" +
                            std::to_string(bits),
                        {Stw(4, 3, 0), Lfs(1, 3, 0), Fsel(10, 1, 2, 3), Mffs(11)},
                        {{2, 0x3ff0000000000000ull}, {3, 0x4000000000000000ull}}, fpscr);
      c.gprs = {{3, DATA_ADDRESS}, {4, bits}};
      cases.push_back(std::move(c));
    }
  }

  // VE=1 keeps the FPCC of an fcmp when a later frsp of an SNaN is suppressed, so the compare must
  // not skip its FPCC write just because the frsp would overwrite FPRF. The leading mffs takes the
  // block's first-FPU-instruction slot, which always keeps FPRF.
  for (u32 fpscr : {FPSCR_VE, FPSCR_VE | FPSCR_NI})
  {
    for (u64 snan : {0x7ff0000000000001ull, 0xfff0000000000002ull})
    {
      cases.push_back(MakeCase("fcmp-ve-frsp-snan-fpscr" + std::to_string(fpscr) + "-" +
                                   std::to_string(snan >> 63),
                               {Mffs(22), Fcmpu(0, 1, 2), Frsp(20, 3), Mffs(21)},
                               {{1, 0x3ff0000000000000ull}, {2, 0x4000000000000000ull}, {3, snan}},
                               fpscr));
    }
  }

  // Rc=1 and aliased destinations of the conversions
  for (size_t i : {1u, 8u, 13u, 28u, 33u, 51u, 55u})
  {
    for (u32 fpscr : {0u, FPSCR_NI | 1u})
    {
      const std::vector<std::pair<u32, u64>> fprs = {{1, SPECIALS[i]}};
      const std::string tag = "alias-v" + std::to_string(i) + "-fpscr" + std::to_string(fpscr);
      cases.push_back(MakeCase(tag + "-frsp-rc", {Frsp(1, 1, 1)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-frsp", {Frsp(1, 1), Frsp(2, 1)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-fctiw-rc", {Fctiw(1, 1, 1)}, fprs, fpscr));
      cases.push_back(MakeCase(tag + "-fctiwz", {Fctiwz(1, 1), Fctiw(2, 1)}, fprs, fpscr));
    }
  }

  return cases;
}
}  // namespace

const Group FP_CONV_GROUP = {"fpconv", GenerateFPConv, FPConvEdgeCases, true, PresetFprs};

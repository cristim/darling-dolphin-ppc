// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G8 of the differential test: mtfsb0, mtfsb1, mtfsfi, mtfsf, mcrfs and mffs on FPSCR states
// a program cannot reach by running (VX and FEX out of step with the cause bits, every enable and
// cause bit set), and the operations that read the rounding mode and NI that they change.

#include "DiffGroups.h"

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
constexpr u32 Mffs(u32 fd, u32 rc = 0) { return A(fd, 0, 0, 0, 583, rc); }
constexpr u32 Mtfsb0(u32 bit, u32 rc = 0) { return A(bit, 0, 0, 0, 70, rc); }
constexpr u32 Mtfsb1(u32 bit, u32 rc = 0) { return A(bit, 0, 0, 0, 38, rc); }
constexpr u32 Mtfsfi(u32 crfd, u32 imm, u32 rc = 0) { return A(crfd << 2, 0, imm << 1, 0, 134, rc); }
constexpr u32 Mtfsf(u32 fm, u32 fb, u32 rc = 0)
{
  return (63u << 26) | ((fm & 0xff) << 17) | (fb << 11) | (711u << 1) | rc;
}
constexpr u32 Mcrfs(u32 crfd, u32 crfs) { return A(crfd << 2, crfs << 2, 0, 0, 64); }

u64 PickValue(std::mt19937_64& rng)
{
  switch (rng() % 6)
  {
  case 0: return 0xfff8000000000000ull | u32(rng());
  case 1: return u64(u32(rng())) | (u64(0x3ff) << 52);
  case 2: return 0xffffffffffffffffull;
  case 3: return 0;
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

std::vector<u32> GenerateFPSCR(std::mt19937_64& rng, u32 length, const GenOptions& options)
{
  std::vector<u32> words;
  words.reserve(length);
  std::vector<u32> recent;

  auto pick_fpr = [&]() -> u32 {
    if (!recent.empty() && rng() % 100 < options.reuse_percent)
      return recent[rng() % recent.size()];
    return u32(rng() % 32);
  };

  for (u32 i = 0; i < length; i++)
  {
    const u32 rc = rng() % 8 == 0 ? 1 : 0;
    switch (rng() % 9)
    {
    case 0: words.push_back(Mtfsb0(u32(rng() % 32), rc)); break;
    case 1: words.push_back(Mtfsb1(u32(rng() % 32), rc)); break;
    case 2: words.push_back(Mtfsfi(u32(rng() % 8), u32(rng() % 16), rc)); break;
    case 3: words.push_back(Mtfsf(u32(rng()), pick_fpr(), rc)); break;
    case 4: words.push_back(Mcrfs(u32(rng() % 8), u32(rng() % 8))); break;
    case 5:
    {
      const u32 fd = u32(rng() % 32);
      words.push_back(Mffs(fd, rc));
      recent.push_back(fd);
      break;
    }
    default:
    {
      // Something that depends on the rounding mode and NI: fadd of two values, frsp and fctiw
      const u32 fd = u32(rng() % 32);
      const u32 kind = u32(rng() % 3);
      words.push_back(kind == 0 ? A(fd, pick_fpr(), pick_fpr(), 0, 21) :
                                  A(fd, 0, pick_fpr(), 0, kind == 1 ? 12 : 14));
      recent.push_back(fd);
      break;
    }
    }
    if (recent.size() > 8)
      recent.erase(recent.begin());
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

std::vector<Case> FPSCREdgeCases()
{
  std::vector<Case> cases;

  // FPSCR starting points. The reserved bit 11 cannot be preset: the state masks it.
  struct Start
  {
    const char* tag;
    u32 fpscr;
  };
  constexpr Start STARTS[] = {
      {"zero", 0},
      {"all", 0xfffff7ffu},
      {"all-but-summaries", 0x9ffff7ffu},
      {"vx-only", 0x20000000u},   // VX set with no cause behind it
      {"fex-only", 0x40000000u},  // FEX set with no cause behind it
      {"causes-no-summaries", 0x01f80700u},
      {"causes-and-enables", 0x01f807f8u},
      {"ox-oe", 0x10000040u},
      {"fx-rn3-ni", 0x80000007u},
  };

  for (const Start& start : STARTS)
  {
    // Every mtfsb0 and mtfsb1 bit, with the FPSCR read back afterwards
    for (u32 bit = 0; bit < 32; bit++)
    {
      cases.push_back(MakeCase(std::string("mtfsb0-") + start.tag + "-bit" + std::to_string(bit),
                               {Mtfsb0(bit), Mffs(1)}, {}, start.fpscr));
      cases.push_back(MakeCase(std::string("mtfsb1-") + start.tag + "-bit" + std::to_string(bit),
                               {Mtfsb1(bit), Mffs(1)}, {}, start.fpscr));
    }

    // Every field with every immediate
    for (u32 crfd = 0; crfd < 8; crfd++)
    {
      for (u32 imm = 0; imm < 16; imm++)
      {
        cases.push_back(MakeCase(std::string("mtfsfi-") + start.tag + "-f" + std::to_string(crfd) +
                                     "-i" + std::to_string(imm),
                                 {Mtfsfi(crfd, imm), Mffs(1)}, {}, start.fpscr));
      }
    }

    // mcrfs on every field, twice so that the second sees the cleared bits
    for (u32 crfs = 0; crfs < 8; crfs++)
    {
      cases.push_back(MakeCase(std::string("mcrfs-") + start.tag + "-f" + std::to_string(crfs),
                               {Mcrfs(crfs, crfs), Mffs(1), Mcrfs(7 - crfs, crfs), Mffs(2)}, {},
                               start.fpscr));
    }

    // mtfsf: single fields, pairs, all, none, with source bits that include the reserved bit
    constexpr u32 FMS[] = {0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80,
                           0x03, 0x06, 0x0c, 0x30, 0xc0, 0x0f, 0xf0, 0xff, 0xaa, 0x55, 0x7f, 0xfe};
    constexpr u64 SOURCES[] = {0xfff80000ffffffffull, 0xfff8000000000000ull, 0xfff8000020000000ull,
                               0xfff8000040000000ull, 0xfff80000a0000007ull, 0xfff8000000000800ull,
                               0x0000000000000003ull, 0xfff8000000000004ull};
    for (u32 fm : FMS)
    {
      for (size_t i = 0; i < std::size(SOURCES); i++)
      {
        cases.push_back(MakeCase(std::string("mtfsf-") + start.tag + "-fm" + std::to_string(fm) +
                                     "-s" + std::to_string(i),
                                 {Mtfsf(fm, 3), Mffs(1)}, {{3, SOURCES[i]}}, start.fpscr));
      }
    }
  }

  // The rounding mode and NI take effect for what follows: values with a visible rounding
  const std::vector<std::pair<u32, u64>> values = {{1, 0x3ff0000000000001ull},
                                                   {2, 0x3ff0000010000000ull},
                                                   {4, 0x4004000000000000ull},
                                                   {5, 0x0000000000000001ull},
                                                   {6, 0x3800000000000000ull}};
  for (u32 imm = 0; imm < 8; imm++)
  {
    cases.push_back(MakeCase("mtfsfi-mode-" + std::to_string(imm),
                             {Mtfsfi(7, imm), A(10, 1, 2, 0, 21), A(11, 0, 1, 0, 12),
                              A(12, 0, 4, 0, 14), A(13, 5, 5, 0, 21), A(14, 0, 6, 0, 12)},
                             values, 0));
    cases.push_back(MakeCase("mtfsb-mode-" + std::to_string(imm),
                             {(imm & 4) ? Mtfsb1(29) : Mtfsb0(29), (imm & 2) ? Mtfsb1(30) : Mtfsb0(30),
                              (imm & 1) ? Mtfsb1(31) : Mtfsb0(31), A(10, 1, 2, 0, 21),
                              A(11, 0, 1, 0, 12), A(12, 0, 4, 0, 14), A(13, 5, 5, 0, 21)},
                             values, 0));
    cases.push_back(MakeCase("mtfsf-mode-" + std::to_string(imm),
                             {Mtfsf(1, 3), A(10, 1, 2, 0, 21), A(11, 0, 1, 0, 12),
                              A(12, 0, 4, 0, 14), A(13, 5, 5, 0, 21)},
                             {{1, values[0].second}, {2, values[1].second}, {3, imm},
                              {4, values[2].second}, {5, values[3].second}},
                             0));
  }

  return cases;
}
}  // namespace

const Group FP_SCR_GROUP = {"fpscr", GenerateFPSCR, FPSCREdgeCases, true, PresetFprs};

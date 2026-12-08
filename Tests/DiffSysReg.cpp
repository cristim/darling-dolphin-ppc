// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G4 of the differential test: system registers (mfspr, mtspr, mftb), trap instructions
// (tw, twi), and user-mode privileged-instruction exceptions (mfmsr, mtmsr, rfi, dcbi, tlbie,
// tlbsync, mfsr, mfsrin, mtsr, mtsrin, plus privileged SPRs).

#include "DiffGroups.h"

#include <array>
#include <iterator>
#include <string>

#include "Core/PowerPC/Gekko.h"

namespace
{
constexpr u32 SPR_VRSAVE = 256;
constexpr u32 SPR_USPRG3 = 259;

u32 EncodeSPR(u32 spr)
{
  return ((spr & 0x1F) << 16) | (((spr >> 5) & 0x1F) << 11);
}

u32 Mfspr(u32 rd, u32 spr)
{
  return (31u << 26) | (rd << 21) | EncodeSPR(spr) | (339u << 1);
}

u32 Mtspr(u32 rs, u32 spr)
{
  return (31u << 26) | (rs << 21) | EncodeSPR(spr) | (467u << 1);
}

u32 Mftb(u32 rd, u32 tbr)
{
  return (31u << 26) | (rd << 21) | EncodeSPR(tbr) | (371u << 1);
}

u32 Tw(u32 to, u32 ra, u32 rb)
{
  return (31u << 26) | (to << 21) | (ra << 16) | (rb << 11) | (4u << 1);
}

u32 Twi(u32 to, u32 ra, s16 simm)
{
  return (3u << 26) | (to << 21) | (ra << 16) | (u32(u16(simm)));
}

u32 Addi(u32 rd, u32 ra, s16 simm)
{
  return (14u << 26) | (rd << 21) | (ra << 16) | (u32(u16(simm)));
}

u32 Addis(u32 rd, u32 ra, s16 simm)
{
  return (15u << 26) | (rd << 21) | (ra << 16) | (u32(u16(simm)));
}

u32 Ori(u32 ra, u32 rs, u16 uimm)
{
  return (24u << 26) | (rs << 21) | (ra << 16) | uimm;
}

constexpr u32 X(u32 opcd, u32 a, u32 b, u32 c, u32 xo)
{
  return (opcd << 26) | (a << 21) | (b << 16) | (c << 11) | (xo << 1);
}

struct PrivOp
{
  const char* name;
  u32 word;
};

constexpr std::array<PrivOp, 10> PRIV_OPS = {{
    {"mfmsr", X(31, 3, 0, 0, 83)},
    {"mtmsr", X(31, 3, 0, 0, 146)},
    {"rfi", X(19, 0, 0, 0, 50)},
    {"dcbi", X(31, 0, 3, 4, 470)},
    {"tlbie", X(31, 0, 0, 4, 306)},
    {"tlbsync", X(31, 0, 0, 0, 566)},
    {"mfsr", X(31, 3, 5, 0, 595)},
    {"mfsrin", X(31, 3, 0, 4, 659)},
    {"mtsr", X(31, 3, 5, 0, 210)},
    {"mtsrin", X(31, 3, 0, 4, 242)},
}};

constexpr std::array<u32, 7> USER_READ_SPRS = {
    SPR_XER, SPR_LR, SPR_CTR, SPR_VRSAVE, SPR_USPRG3, SPR_TL, SPR_TU,
};
constexpr std::array<u32, 4> USER_WRITE_SPRS = {
    SPR_XER, SPR_LR, SPR_CTR, SPR_VRSAVE,
};
constexpr std::array<u32, 10> PRIV_SPRS = {
    SPR_PVR, SPR_DAR, SPR_SRR0, SPR_SRR1, SPR_SPRG0, SPR_SPRG3, SPR_USPRG3, SPR_TL, SPR_TU, 0,
};
constexpr std::array<u32, 2> TB_SPRS = {SPR_TL, SPR_TU};
constexpr std::array<u32, 4> NON_TB_SPRS = {SPR_XER, SPR_LR, SPR_TL_W, 0};

std::vector<u32> GenerateSysReg(std::mt19937_64& rng, u32 length, const GenOptions& options)
{
  std::vector<u32> words;
  std::array<u32, 4> recent{};
  size_t written = 0;
  auto pick_reg = [&]() -> u32 {
    if (written && rng() % 100 < options.reuse_percent)
      return recent[rng() % std::min<size_t>(written, recent.size())];
    return u32(rng() % 32);
  };
  auto record = [&](u32 r) { recent[written++ % recent.size()] = r; };

  while (words.size() < length)
  {
    const u32 pick = u32(rng() % 100);
    if (pick < 28)
    {
      const u32 rd = u32(rng() % 32);
      const u32 spr = USER_READ_SPRS[rng() % USER_READ_SPRS.size()];
      words.push_back(Mfspr(rd, spr));
      record(rd);
    }
    else if (pick < 50)
    {
      const u32 rs = pick_reg();
      const u32 spr = USER_WRITE_SPRS[rng() % USER_WRITE_SPRS.size()];
      words.push_back(Mtspr(rs, spr));
    }
    else if (pick < 68)
    {
      const u32 rd = u32(rng() % 32);
      const u32 tbr = TB_SPRS[rng() % TB_SPRS.size()];
      words.push_back(Mftb(rd, tbr));
      record(rd);
    }
    else if (pick < 82)
    {
      const u32 to = u32(rng() % 32);
      const u32 ra = pick_reg();
      const u32 rb = rng() % 5 == 0 ? ra : pick_reg();
      words.push_back(Tw(to, ra, rb));
    }
    else if (pick < 94)
    {
      static constexpr s16 IMMS[] = {0, 1, -1, 0x7fff, -0x8000, 31, -32};
      const u32 to = u32(rng() % 32);
      const u32 ra = pick_reg();
      const s16 imm = rng() % 2 == 0 ? IMMS[rng() % std::size(IMMS)] : s16(rng() & 0xffff);
      words.push_back(Twi(to, ra, imm));
    }
    else if (pick < 97)
    {
      const u32 spr = PRIV_SPRS[rng() % PRIV_SPRS.size()];
      if (rng() & 1)
        words.push_back(Mfspr(u32(rng() % 32), spr));
      else
        words.push_back(Mtspr(pick_reg(), spr));
    }
    else if (pick < 99)
    {
      words.push_back(Mftb(u32(rng() % 32), NON_TB_SPRS[rng() % NON_TB_SPRS.size()]));
    }
    else
    {
      words.push_back(PRIV_OPS[rng() % PRIV_OPS.size()].word);
    }
  }
  return words;
}

Case MakeCase(std::string name, std::vector<u32> stream,
              std::vector<std::pair<u32, u32>> gprs = {})
{
  Case c;
  c.name = std::move(name);
  c.stream = std::move(stream);
  c.gprs = std::move(gprs);
  return c;
}

void LoadConstant(std::vector<u32>& stream, u32 reg, u32 value)
{
  stream.push_back(Addis(reg, 0, s16(value >> 16)));
  stream.push_back(Ori(reg, reg, u16(value & 0xffff)));
}

std::vector<Case> SysRegEdgeCases()
{
  std::vector<Case> cases;

  // mfspr user-mode SPRs (including XER, USPRG3 -> SPRG3, TL, TU)
  for (const u32 spr : USER_READ_SPRS)
  {
    Case c = MakeCase("mfspr " + std::to_string(spr), {Mfspr(5, spr), Addi(6, 5, 1)}, {{5, 0xdeadbeef}});
    if (spr == SPR_XER)
    {
      c.preset_xer = true;
      c.xer_ca = 1;
      c.xer_so_ov = 3;
    }
    cases.push_back(std::move(c));
  }

  // mtspr -> mfspr round-trips for user-mode SPRs (including distinct CA/OV/SO XER bits)
  for (const u32 spr : USER_WRITE_SPRS)
  {
    static constexpr u32 VALS[] = {0,          1,          0xffffffff, 0xe000007f, 0x12345678,
                                   0x20000000, 0x40000000, 0x80000000, 0x60000000, 0xa0000000,
                                   0xc0000000};
    for (const u32 val : VALS)
    {
      cases.push_back(MakeCase("mtspr/mfspr " + std::to_string(spr),
                               {Mtspr(3, spr), Mfspr(5, spr)}, {{3, val}, {5, 0xa5a5a5a5}}));
    }
  }

  // mfspr / mtspr privileged SPRs (must raise PrivilegedInstruction)
  for (const u32 spr : PRIV_SPRS)
  {
    if (spr != SPR_USPRG3 && spr != SPR_TL && spr != SPR_TU)
      cases.push_back(MakeCase("mfspr priv " + std::to_string(spr),
                               {Mfspr(5, spr), Addi(6, 0, 1)}));
    cases.push_back(MakeCase("mtspr priv " + std::to_string(spr),
                             {Mtspr(3, spr), Addi(6, 0, 1)}));
  }

  // mftb valid and invalid TBRs
  for (const u32 tbr : TB_SPRS)
    cases.push_back(MakeCase("mftb " + std::to_string(tbr), {Mftb(5, tbr), Addi(6, 5, 1)}));
  for (const u32 tbr : NON_TB_SPRS)
    cases.push_back(MakeCase("mftb invalid " + std::to_string(tbr),
                             {Mftb(5, tbr), Addi(6, 0, 1)}));

  // tw: all 32 TO combinations over signed/unsigned edge pairs + following instruction
  static constexpr std::array<std::pair<u32, u32>, 9> TW_PAIRS = {{
      {0, 0},
      {0, 1},
      {1, 0},
      {0, 0xffffffff},
      {0xffffffff, 0},
      {0x80000000, 0x7fffffff},
      {0x7fffffff, 0x80000000},
      {0x80000000, 0},
      {0xffffffff, 1},
  }};
  for (u32 to = 0; to < 32; to++)
  {
    for (const auto& [a, b] : TW_PAIRS)
    {
      cases.push_back(MakeCase("tw to=" + std::to_string(to),
                               {Tw(to, 3, 4), Addi(5, 5, 1)}, {{3, a}, {4, b}, {5, 10}}));
    }
    cases.push_back(MakeCase("tw aliased to=" + std::to_string(to),
                             {Tw(to, 3, 3), Addi(5, 5, 1)}, {{3, 0x80000000}, {5, 10}}));
  }

  // twi: all 32 TO combinations over edge values & immediates + constant rA
  static constexpr std::array<std::pair<u32, s16>, 8> TWI_PAIRS = {{
      {0, 0},
      {1, 0},
      {0xffffffff, 0},
      {0xffffffff, -1},
      {0x80000000, -0x8000},
      {0x7fffffff, 0x7fff},
      {0x00007fff, 0x7fff},
      {0xffff8000, -0x8000},
  }};
  for (u32 to = 0; to < 32; to++)
  {
    for (const auto& [a, imm] : TWI_PAIRS)
    {
      cases.push_back(MakeCase("twi to=" + std::to_string(to),
                               {Twi(to, 3, imm), Addi(5, 5, 1)}, {{3, a}, {5, 10}}));
    }
    std::vector<u32> const_stream;
    LoadConstant(const_stream, 3, 0x80000000);
    const_stream.push_back(Twi(to, 3, -1));
    const_stream.push_back(Addi(5, 5, 1));
    cases.push_back(MakeCase("twi const to=" + std::to_string(to), std::move(const_stream), {{5, 10}}));
  }

  // twi with an unreferenced dirty non-zero constant-propagated GPR (both trap and fallthrough)
  cases.push_back(MakeCase("twi dirty const trap",
                           {Addi(4, 0, 42), Twi(31, 3, 0), Addi(5, 4, 1)}, {{3, 0}}));
  cases.push_back(MakeCase("twi dirty const fallthrough",
                           {Addi(4, 0, 42), Twi(0, 3, 0), Addi(5, 4, 1)}, {{3, 0}}));

  // tw under >28 live GPRs (both fallthrough and trap)
  {
    std::vector<u32> stream;
    for (u32 r = 1; r < 30; r++)
      stream.push_back(Addi(r, r, s16(r + 1)));
    stream.push_back(Tw(4, 30, 31));  // 0 != 1, non-trapping
    stream.push_back(Addi(31, 0, 10));
    for (u32 r = 1; r < 30; r++)
      stream.push_back(Addi(r, r, 10));
    cases.push_back(MakeCase("tw >28 live gprs fallthrough", std::move(stream), {{30, 0}, {31, 1}}));
  }
  {
    std::vector<u32> stream;
    for (u32 r = 1; r < 30; r++)
      stream.push_back(Addi(r, r, s16(r + 1)));
    stream.push_back(Tw(31, 30, 31));  // unconditional trap
    stream.push_back(Addi(31, 0, 10));
    cases.push_back(MakeCase("tw >28 live gprs trap", std::move(stream), {{30, 0}, {31, 1}}));
  }

  // Privileged instructions: must raise PrivilegedInstruction before executing Addi
  for (const auto& op : PRIV_OPS)
    cases.push_back(MakeCase(std::string("priv ") + op.name, {op.word, Addi(5, 5, 1)}, {{5, 10}}));

  return cases;
}
}  // namespace

const Group SYSREG_GROUP = {"sysreg", GenerateSysReg, SysRegEdgeCases, false};

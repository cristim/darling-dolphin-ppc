// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G2 of the differential test: branches, the CR logical instructions, mcrf, mcrxr, mfcr and
// mtcrf. A stream is a tree of items that are laid out in order: forward skips over whole items,
// calls that return with blr, and loops that count down in CTR or in a register. Every branch
// target is inside the stream or its sc, and every loop is bounded, so each stream ends at its sc
// and a Budget outcome means a bug.
//
// r30 and r31 count the loops, r29 holds an address for bcctr or the CTR of a loop, and the
// random instructions write r0 to r27 only. CTR is not touched inside a CTR loop, nor LR inside a
// call, and every bclr or bcctr gets its LR or CTR from the stream itself.

#include "DiffGroups.h"

#include <array>

namespace
{
constexpr u32 SPR_LR = 8;
constexpr u32 SPR_CTR = 9;
constexpr u32 SCRATCH = 29;  // an address for bcctr, the count of a CTR loop
constexpr u32 DATA_REGS = 28;
constexpr u32 NO_DECREMENT = 4;  // the BO bit that stops a branch from decrementing CTR

// Every BO, including the ones with reserved bits set. The y bit is a hint.
constexpr std::array<u32, 32> BO_ALL = {0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10,
                                        11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21,
                                        22, 23, 24, 25, 26, 27, 28, 29, 30, 31};
// The BOs that do not decrement CTR
constexpr std::array<u32, 16> BO_NO_CTR = {4,  5,  6,  7,  12, 13, 14, 15,
                                           20, 21, 22, 23, 28, 29, 30, 31};
// Decrement CTR and branch while it is not 0 (with the condition, for the first four)
constexpr std::array<u32, 6> BO_LOOP = {0, 1, 8, 9, 16, 17};

u32 Spr(u32 spr) { return (spr & 0x1f) << 5 | spr >> 5; }
u32 Addi(u32 rd, u32 ra, u32 imm) { return 14u << 26 | rd << 21 | ra << 16 | (imm & 0xffff); }
u32 Lis(u32 rd, u32 imm) { return 15u << 26 | rd << 21 | (imm & 0xffff); }
u32 Ori(u32 ra, u32 rs, u32 imm) { return 24u << 26 | rs << 21 | ra << 16 | (imm & 0xffff); }
u32 AddicRc(u32 rd, u32 ra, u32 imm) { return 13u << 26 | rd << 21 | ra << 16 | (imm & 0xffff); }
u32 AndiRc(u32 ra, u32 rs, u32 imm) { return 28u << 26 | rs << 21 | ra << 16 | (imm & 0xffff); }
u32 AddRc(u32 rd, u32 ra, u32 rb) { return 31u << 26 | rd << 21 | ra << 16 | rb << 11 | 266u << 1 | 1; }
u32 Cmpwi(u32 crf, u32 ra, u32 imm) { return 11u << 26 | crf << 23 | ra << 16 | (imm & 0xffff); }
u32 Cmplwi(u32 crf, u32 ra, u32 imm) { return 10u << 26 | crf << 23 | ra << 16 | (imm & 0xffff); }
u32 Cmpw(u32 crf, u32 ra, u32 rb) { return 31u << 26 | crf << 23 | ra << 16 | rb << 11; }
u32 Cmplw(u32 crf, u32 ra, u32 rb) { return 31u << 26 | crf << 23 | ra << 16 | rb << 11 | 32u << 1; }
u32 Mtspr(u32 spr, u32 rs) { return 31u << 26 | rs << 21 | Spr(spr) << 11 | 467u << 1; }
u32 Mfspr(u32 rd, u32 spr) { return 31u << 26 | rd << 21 | Spr(spr) << 11 | 339u << 1; }
u32 Mtcrf(u32 crm, u32 rs) { return 31u << 26 | rs << 21 | crm << 12 | 144u << 1; }
u32 Mfcr(u32 rd) { return 31u << 26 | rd << 21 | 19u << 1; }
u32 Mcrxr(u32 crfd) { return 31u << 26 | crfd << 23 | 512u << 1; }
u32 Mcrf(u32 crfd, u32 crfs) { return 19u << 26 | crfd << 23 | crfs << 18; }
u32 CrOp(u32 xo, u32 d, u32 a, u32 b) { return 19u << 26 | d << 21 | a << 16 | b << 11 | xo << 1; }
// A branch with its offset in bytes from the instruction itself
u32 B(s32 offset, u32 lk = 0) { return 18u << 26 | (u32(offset) & 0x3fffffc) | lk; }
u32 Bc(u32 bo, u32 bi, s32 offset, u32 lk = 0)
{
  return 16u << 26 | bo << 21 | bi << 16 | (u32(offset) & 0xfffc) | lk;
}
u32 Bclr(u32 bo, u32 bi, u32 lk = 0) { return 19u << 26 | bo << 21 | bi << 16 | 16u << 1 | lk; }
u32 Bcctr(u32 bo, u32 bi, u32 lk = 0) { return 19u << 26 | bo << 21 | bi << 16 | 528u << 1 | lk; }

// The xo of the eight CR logical instructions
constexpr std::array<u32, 8> CR_OPS = {257, 129, 289, 225, 33, 449, 417, 193};

struct Context
{
  bool ctr_locked = false;  // inside a CTR loop: CTR is not touched
  bool lr_locked = false;   // inside a call: LR is not touched
  u32 reg_loops = 0;        // register loops around: the counters r31, r30 are taken
  u32 depth = 0;
};

class BranchStream
{
public:
  BranchStream(std::mt19937_64& rng) : m_rng(rng) {}

  std::vector<u32> words;

  void Item(const Context& ctx)
  {
    const u32 pick = m_rng() % 100;
    if (ctx.depth >= 3 || pick < 55)
      return Plain(ctx);
    if (pick < 65)
      return SkipConditional(ctx);
    if (pick < 70)
      return SkipUnconditional(ctx);
    if (pick < 76)
      return ctx.ctr_locked ? Plain(ctx) : SkipIndirect(ctx);
    if (pick < 84)
      return ctx.lr_locked ? Plain(ctx) : Call(ctx);
    if (pick < 91)
      return ctx.ctr_locked ? Plain(ctx) : CtrLoop(ctx);
    if (pick < 98)
      return ctx.reg_loops < 2 ? RegLoop(ctx) : Plain(ctx);
    // bcl 20,31,$+4: the way to read the pc
    return ctx.lr_locked ? Plain(ctx) : words.push_back(Bc(20, 31, 4, 1));
  }

private:
  u32 Data() { return m_rng() % DATA_REGS; }
  u32 Source() { return m_rng() % 32; }
  u32 Bit() { return m_rng() % 32; }
  u32 Imm() { return m_rng() & 3 ? u32(m_rng()) & 0xffff : (0x7fff + m_rng() % 3) & 0xffff; }

  void Items(const Context& ctx, u32 count)
  {
    Context inner = ctx;
    inner.depth++;
    for (u32 i = 0; i < count; i++)
      Item(inner);
  }

  template <size_t N>
  u32 Pick(const std::array<u32, N>& values)
  {
    return values[m_rng() % N];
  }

  // A BO for a branch that is not a loop closer: any, unless CTR must not change
  u32 PickBo(const Context& ctx) { return ctx.ctr_locked ? Pick(BO_NO_CTR) : Pick(BO_ALL); }
  u32 PickLk(const Context& ctx) { return !ctx.lr_locked && m_rng() % 5 == 0; }

  void Plain(const Context& ctx)
  {
    const u32 pick = m_rng() % 100;
    if (pick < 40)
    {
      const u32 a = Bit();
      // crset, crclr and crmove forms need both sources to be the same bit
      const u32 b = m_rng() % 8 == 0 ? a : Bit();
      words.push_back(CrOp(Pick(CR_OPS), Bit(), a, b));
    }
    else if (pick < 48)
      words.push_back(Mcrf(m_rng() % 8, m_rng() % 8));
    else if (pick < 53)
      words.push_back(Mcrxr(m_rng() % 8));
    else if (pick < 59)
      words.push_back(Mfcr(Data()));
    else if (pick < 67)
    {
      static constexpr std::array<u32, 5> CRM = {0, 0xff, 0x80, 0x01, 0x3c};
      words.push_back(Mtcrf(m_rng() % 3 == 0 ? Pick(CRM) : m_rng() & 0xff, Source()));
    }
    else if (pick < 83)
    {
      const u32 crf = m_rng() % 8;
      switch (m_rng() % 4)
      {
      case 0: words.push_back(Cmpwi(crf, Source(), Imm())); break;
      case 1: words.push_back(Cmplwi(crf, Source(), Imm())); break;
      case 2: words.push_back(Cmpw(crf, Source(), Source())); break;
      default: words.push_back(Cmplw(crf, Source(), Source())); break;
      }
    }
    else if (pick < 91)
    {
      switch (m_rng() % 3)
      {
      case 0: words.push_back(Addi(Data(), m_rng() % 4 ? Source() : 0, Imm())); break;
      case 1: words.push_back(Ori(Data(), Source(), Imm())); break;
      default: words.push_back(Lis(Data(), Imm())); break;
      }
    }
    else if (pick < 96)
    {
      switch (m_rng() % 3)
      {
      case 0: words.push_back(AddRc(Data(), Source(), Source())); break;
      case 1: words.push_back(AddicRc(Data(), Source(), Imm())); break;
      default: words.push_back(AndiRc(Data(), Source(), Imm())); break;
      }
    }
    else if (pick < 98)
      words.push_back(Mfspr(Data(), m_rng() & 1 ? SPR_LR : SPR_CTR));
    else if (m_rng() & 1)
    {
      // Writing LR or CTR is fine where nothing waits on it
      if (!ctx.lr_locked && m_rng() & 1)
        words.push_back(Mtspr(SPR_LR, Source()));
      else if (!ctx.ctr_locked)
        words.push_back(Mtspr(SPR_CTR, Source()));
      else
        words.push_back(Mfcr(Data()));
    }
    else
      words.push_back(Mfcr(Data()));
  }

  // A branch over the items that follow it
  void SkipConditional(const Context& ctx)
  {
    const size_t at = words.size();
    words.push_back(0);
    const u32 bo = PickBo(ctx), bi = Bit(), lk = PickLk(ctx);
    Items(ctx, 1 + m_rng() % 3);
    words[at] = Bc(bo, bi, s32(words.size() - at) * 4, lk);
  }

  void SkipUnconditional(const Context& ctx)
  {
    const size_t at = words.size();
    words.push_back(0);
    const u32 lk = PickLk(ctx);
    Items(ctx, 1 + m_rng() % 3);
    words[at] = B(s32(words.size() - at) * 4, lk);
  }

  // The same through CTR: lis, ori, mtctr, then bcctr (any BO). The low bits of
  // the address are not part of the target.
  void SkipIndirect(const Context& ctx)
  {
    const size_t at = words.size();
    words.insert(words.end(), 4, 0);
    const u32 bo = Pick(BO_ALL), bi = Bit(), lk = PickLk(ctx);
    Items(ctx, 1 + m_rng() % 3);
    const u32 target = CODE_ADDRESS + u32(words.size()) * 4 + m_rng() % 4;
    words[at] = Lis(SCRATCH, target >> 16);
    words[at + 1] = Ori(SCRATCH, SCRATCH, target & 0xffff);
    words[at + 2] = Mtspr(SPR_CTR, SCRATCH);
    words[at + 3] = Bcctr(bo, bi, lk);
  }

  // bl (or a conditional branch with LK) over `b end` into a body that returns with bclr, which
  // may or may not be taken
  void Call(const Context& ctx)
  {
    const size_t at = words.size();
    if (m_rng() % 10 < 7)
      words.push_back(B(8, 1));
    else
      words.push_back(Bc(PickBo(ctx), Bit(), 8, 1));
    words.push_back(0);
    Context body = ctx;
    body.lr_locked = true;
    Items(body, m_rng() % 4);
    words.push_back(Bclr(PickBo(ctx), Bit(), m_rng() % 4 == 0));
    words[at + 1] = B(s32(words.size() - (at + 1)) * 4);
  }

  void CtrLoop(const Context& ctx)
  {
    words.push_back(Addi(SCRATCH, 0, 1 + m_rng() % 4));
    words.push_back(Mtspr(SPR_CTR, SCRATCH));
    const size_t start = words.size();
    Context body = ctx;
    body.ctr_locked = true;
    // An empty body is a branch to itself
    Items(body, m_rng() % 4);
    words.push_back(Bc(Pick(BO_LOOP), Bit(), s32(start - words.size()) * 4));
  }

  void RegLoop(const Context& ctx)
  {
    const u32 counter = 31 - ctx.reg_loops;
    words.push_back(Addi(counter, 0, 1 + m_rng() % 4));
    const size_t start = words.size();
    Context body = ctx;
    body.reg_loops++;
    Items(body, m_rng() % 4);
    const u32 hint = m_rng() & 1;
    if (m_rng() & 1)
    {
      words.push_back(AddicRc(counter, counter, u32(-1)));
      words.push_back(Bc(4 | hint, 2, s32(start - words.size()) * 4));  // bne cr0
    }
    else
    {
      const u32 crf = m_rng() % 8;
      words.push_back(Addi(counter, counter, u32(-1)));
      words.push_back(Cmpwi(crf, counter, 0));
      // bgt or bne: the count is not below 0 here
      words.push_back(m_rng() & 1 ? Bc(12 | hint, crf * 4 + 1, s32(start - words.size()) * 4) :
                                    Bc(4 | hint, crf * 4 + 2, s32(start - words.size()) * 4));
    }
  }

  std::mt19937_64& m_rng;
};

std::vector<u32> GenerateBranch(std::mt19937_64& rng, u32 length, const GenOptions&)
{
  BranchStream stream(rng);
  while (stream.words.size() < length)
    stream.Item({});
  return std::move(stream.words);
}
}  // namespace

const Group BRANCH_GROUP = {"branch", GenerateBranch, nullptr, true};

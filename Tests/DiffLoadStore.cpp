// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G3 of the differential test: loads and stores (update, indexed and byte-reversed forms),
// lmw, stmw, dcbz, the string instructions, and the fences and cache hints. An access that faults
// ends its stream with a DSI, so the group does not claim that every stream reaches its sc, and
// the comparison covers pc, DAR, the registers and the memory a faulting instruction left.
//
// r20 to r23 are base registers and r24 to r27 index registers. Each is set at the start of the
// stream, to a constant or from a random register, to an address in the data window, next to a page
// boundary, next to the window's edges or outside it. An address can lie in the stream's code, which
// the harness makes read-only, so a store there is a DSI on every core. No address is within 4
// bytes of the top of the 4 GiB space, where an access that straddles the top reads past the
// guest's memory.

#include "DiffGroups.h"

#include <array>
#include <iterator>
#include <string>

namespace
{
enum class Form : u8
{
  D,       // rT, d(rA)
  X,       // rT, rA, rB
  Multi,   // lmw, stmw: rT is the first register
  Dcbz,    // rA, rB
  Plain,   // sync, eieio, isync, the cache hints: no access that can fault
  StrImm,  // lswi, stswi: rT, rA, the byte count NB
};

struct Op
{
  const char* name;
  Form form;
  u8 opcd;
  u16 xo;
  bool load;
  bool update;
  u8 size;  // of one access, in bytes
};

constexpr Op OPS[] = {
    {"lbz", Form::D, 34, 0, true, false, 1},     {"lbzu", Form::D, 35, 0, true, true, 1},
    {"lhz", Form::D, 40, 0, true, false, 2},     {"lhzu", Form::D, 41, 0, true, true, 2},
    {"lha", Form::D, 42, 0, true, false, 2},     {"lhau", Form::D, 43, 0, true, true, 2},
    {"lwz", Form::D, 32, 0, true, false, 4},     {"lwzu", Form::D, 33, 0, true, true, 4},
    {"stb", Form::D, 38, 0, false, false, 1},    {"stbu", Form::D, 39, 0, false, true, 1},
    {"sth", Form::D, 44, 0, false, false, 2},    {"sthu", Form::D, 45, 0, false, true, 2},
    {"stw", Form::D, 36, 0, false, false, 4},    {"stwu", Form::D, 37, 0, false, true, 4},
    {"lbzx", Form::X, 31, 87, true, false, 1},   {"lbzux", Form::X, 31, 119, true, true, 1},
    {"lhzx", Form::X, 31, 279, true, false, 2},  {"lhzux", Form::X, 31, 311, true, true, 2},
    {"lhax", Form::X, 31, 343, true, false, 2},  {"lhaux", Form::X, 31, 375, true, true, 2},
    {"lwzx", Form::X, 31, 23, true, false, 4},   {"lwzux", Form::X, 31, 55, true, true, 4},
    {"lhbrx", Form::X, 31, 790, true, false, 2}, {"lwbrx", Form::X, 31, 534, true, false, 4},
    {"stbx", Form::X, 31, 215, false, false, 1}, {"stbux", Form::X, 31, 247, false, true, 1},
    {"sthx", Form::X, 31, 407, false, false, 2}, {"sthux", Form::X, 31, 439, false, true, 2},
    {"stwx", Form::X, 31, 151, false, false, 4}, {"stwux", Form::X, 31, 183, false, true, 4},
    {"sthbrx", Form::X, 31, 918, false, false, 2}, {"stwbrx", Form::X, 31, 662, false, false, 4},
    {"lmw", Form::Multi, 46, 0, true, false, 4}, {"stmw", Form::Multi, 47, 0, false, false, 4},
    {"dcbz", Form::Dcbz, 31, 1014, false, false, 32},
    {"sync", Form::Plain, 31, 598, false, false, 0},
    {"eieio", Form::Plain, 31, 854, false, false, 0},
    {"isync", Form::Plain, 19, 150, false, false, 0},
    {"dcbt", Form::Plain, 31, 278, false, false, 0},
    {"dcbtst", Form::Plain, 31, 246, false, false, 0},
    {"dcbst", Form::Plain, 31, 54, false, false, 0},
    {"dcbf", Form::Plain, 31, 86, false, false, 0},
    {"dcba", Form::Plain, 31, 758, false, false, 0},
    {"lswx", Form::X, 31, 533, true, false, 1},
    {"stswx", Form::X, 31, 661, false, false, 1},
    {"lswi", Form::StrImm, 31, 597, true, false, 1},
    {"stswi", Form::StrImm, 31, 725, false, false, 1},
    {"lwarx", Form::X, 31, 20, true, false, 4},
    {"stwcx.", Form::X, 31, 150, false, false, 4},
};
// Where the table's groups are
constexpr u32 NUM_LOAD_STORE = 32;  // the D and X forms, up to lmw
constexpr u32 LMW = 32, DCBZ = 34;
constexpr u32 FIRST_PLAIN = 35, NUM_PLAIN = 8;
constexpr u32 FIRST_STRING = 43, NUM_STRING = 4;
constexpr u32 FIRST_RESERVE = 47, NUM_RESERVE = 2;

// r23 holds a multiple of 4, where lmw and stmw of a clean stream start
constexpr u32 FIRST_BASE = 20, NUM_BASES = 4, ALIGNED_BASE = 23;
constexpr u32 FIRST_INDEX = 24, NUM_INDEXES = 4;
constexpr u32 TOP_OF_DATA = WINDOW_ADDRESS + WINDOW_SIZE;
// The least base address: stores update it by at most 0x40 a time, 64 times, and may add a
// displacement of -0x4000, which still leaves them above the code
constexpr u32 LOW_BASE = DATA_ADDRESS + 0x4100;

u32 D(u32 opcd, u32 rt, u32 ra, s32 imm) { return opcd << 26 | rt << 21 | ra << 16 | (u32(imm) & 0xffff); }
u32 X(u32 opcd, u32 rt, u32 ra, u32 rb, u32 xo) { return opcd << 26 | rt << 21 | ra << 16 | rb << 11 | xo << 1; }
u32 Encode(const Op& op, u32 rt, u32 ra, u32 rb, s32 imm)
{
  switch (op.form)
  {
  case Form::D:
  case Form::Multi: return D(op.opcd, rt, ra, imm);
  default: return X(op.opcd, rt, ra, rb, op.xo) | (op.opcd == 31 && op.xo == 150 ? 1u : 0u);
  }
}
u32 Lis(u32 rd, u32 imm) { return D(15, rd, 0, s32(imm & 0xffff)); }
u32 Ori(u32 ra, u32 rs, u32 imm) { return D(24, rs, ra, s32(imm & 0xffff)); }
u32 Oris(u32 ra, u32 rs, u32 imm) { return D(25, rs, ra, s32(imm & 0xffff)); }
u32 Addi(u32 rd, u32 ra, s32 imm) { return D(14, rd, ra, imm); }
// rlwinm ra, rs, 0, mb, 31
u32 MaskLow(u32 ra, u32 rs, u32 mb) { return 21u << 26 | rs << 21 | ra << 16 | mb << 6 | 31u << 1; }

// sync, eieio and isync have no operands
bool NoOperands(const Op& op) { return op.opcd == 19 || op.xo == 598 || op.xo == 854; }

class Stream
{
public:
  // A clean stream keeps to the data window: none of its accesses fault, so it runs to its sc. The
  // others use addresses and registers that may make an access fault, and mostly end in a DSI.
  Stream(std::mt19937_64& rng) : m_rng(rng), m_clean(rng() % 100 < 45) {}

  std::vector<u32> words;

  void Prologue()
  {
    for (u32 i = 0; i < NUM_BASES; i++)
      SetBase(FIRST_BASE + i);
    for (u32 i = 0; i < NUM_INDEXES; i++)
      SetIndex(FIRST_INDEX + i);
  }

  void Instruction()
  {
    const u32 pick = m_rng() % 100;
    const Op* op;
    if (pick < 66)
      op = &OPS[Below(NUM_LOAD_STORE)];
    else if (pick < 74)
      op = &OPS[LMW + Below(2)];
    else if (pick < 80)
      op = &OPS[DCBZ];
    else if (pick < 88)
      op = &OPS[FIRST_PLAIN + Below(NUM_PLAIN)];
    else if (pick < 94)
      op = &OPS[FIRST_RESERVE + Below(NUM_RESERVE)];
    else if (m_clean)
      op = &OPS[FIRST_STRING + 1 + 2 * Below(2)];  // stswx, stswi: lswx and lswi write any register
    else
      op = &OPS[FIRST_STRING + Below(NUM_STRING)];
    words.push_back(Make(*op));
  }

private:
  u32 Below(u32 n) { return m_rng() % n; }

  // An address in the data window, near a page boundary or near an edge of the window, or one
  // outside it
  u32 BaseValue()
  {
    const u32 pick = Below(m_clean ? 82 : 100);
    if (pick < 70)
      return LOW_BASE + Below(0x3e00);
    if (pick < 82)  // 4 KiB and 16 KiB boundaries of the window
      return DATA_ADDRESS + 0x1000 * (4 + Below(8)) - Below(8);
    if (pick < 90)
      return TOP_OF_DATA - 8 + Below(16);
    if (pick < 96)
      return WINDOW_ADDRESS - 16 + Below(16);
    static constexpr std::array<u32, 3> OUTSIDE = {0, 0x80000000, 0xffff0000};
    return OUTSIDE[Below(3)];
  }

  void SetBase(u32 reg)
  {
    if (Below(100) < 55)
    {
      // From a register the harness filled with random bits: 0x10008000 + (rs & 0x3fff)
      words.push_back(MaskLow(reg, Below(20), 18));
      words.push_back(Ori(reg, reg, 0x8000));
      words.push_back(Oris(reg, reg, 0x1000));
    }
    else
    {
      const u32 value = BaseValue();
      words.push_back(Lis(reg, value >> 16));
      words.push_back(Ori(reg, reg, value & 0xffff));
    }
    if (reg == ALIGNED_BASE)
      words.push_back(21u << 26 | reg << 21 | reg << 16 | 29u << 1);  // rlwinm reg, reg, 0, 0, 29
  }

  void SetIndex(u32 reg)
  {
    const u32 pick = Below(m_clean ? 70 : 100);
    if (pick < 40)
    {
      words.push_back(MaskLow(reg, Below(20), 23));  // 0 to 0x1ff
      words.push_back(Addi(reg, reg, -0x100));
      return;
    }
    s32 value;
    if (pick < 70)
      value = s32(Below(0x201)) - 0x100;
    else if (pick < 85)
      value = (Below(2) ? 0x1000 : -0x1000) * s32(1 + Below(4)) + s32(Below(8)) - 4;
    else if (pick < 95)
      value = s32(Below(8));
    else
    {
      static constexpr std::array<u32, 4> FAR = {0x10000, 0xffff0000, 0x100000, 0x80000000};
      value = s32(FAR[Below(4)]);
    }
    words.push_back(Lis(reg, u32(value) >> 16));
    words.push_back(Ori(reg, reg, u32(value) & 0xffff));
  }

  s32 Displacement(bool update)
  {
    const u32 pick = Below(m_clean ? 80 : 100);
    if (pick < 50)
      return update ? s32(Below(0x81)) - 0x40 : s32(Below(0x201)) - 0x100;
    if (pick < 80)
      return (s32(Below(0x41)) - 0x20) * 4;
    if (update || pick < 90)
      return s32(Below(8));
    if (pick < 96)
      return s32(Below(0xc000)) - 0x4000;
    static constexpr std::array<s32, 4> EDGES = {0x7ffc, -0x4000, 0x7fff, 0};
    return EDGES[Below(4)];
  }

  u32 Base() { return FIRST_BASE + Below(NUM_BASES); }
  u32 Index() { return FIRST_INDEX + Below(NUM_INDEXES); }
  u32 AnyRegister() { return Below(28); }

  // The register that is rA: a base, or rarely any register, or r0 (no base; invalid for the
  // update forms, which the interpreter defines all the same)
  u32 RegA()
  {
    const u32 pick = Below(100);
    return m_clean || pick < 92 ? Base() : pick < 96 ? AnyRegister() : 0;
  }

  u32 Make(const Op& op)
  {
    // A clean stream updates a base only in the update forms, and r23 stays aligned
    const u32 ra = m_clean && op.update ? FIRST_BASE + Below(NUM_BASES - 1) : RegA();
    switch (op.form)
    {
    case Form::Plain: return NoOperands(op) ? Encode(op, 0, 0, 0, 0) : Encode(op, 0, ra, Index(), 0);
    case Form::Dcbz: return Encode(op, 0, ra, m_clean || Below(4) ? Index() : AnyRegister(), 0);
    case Form::StrImm: return Encode(op, AnyRegister(), ra, Below(32), 0);
    case Form::Multi:
    {
      // Mostly the last few registers, as a prologue or epilogue saves them
      const u32 first = m_clean ? FIRST_INDEX + NUM_INDEXES + Below(4) :
                                  Below(3) ? 31 - Below(8) : Below(32);
      const s32 imm = m_clean || Below(4) ? s32(Below(0x41) - 0x20) * 4 : Displacement(false);
      const u32 base = m_clean ? ALIGNED_BASE : !op.load || Below(8) ? ra : first;
      return Encode(op, first, base, 0, imm);
    }
    default: break;
    }
    // A load writes a data register, or in a stream that may fault a base or the register that
    // addresses it
    u32 rt = op.load ? (m_clean || Below(10) < 8 ? Below(20) : Below(2) ? Base() : ra) : AnyRegister();
    if (!op.load && Below(6) == 0)
      rt = ra;  // stwu r1, -16(r1)
    const u32 rb = m_clean || Below(10) < 8 ? Index() : Below(2) ? Base() : AnyRegister();
    return Encode(op, rt, ra, rb, Displacement(op.update));
  }

  std::mt19937_64& m_rng;
  const bool m_clean;
};

std::vector<u32> GenerateLoadStore(std::mt19937_64& rng, u32 length, const GenOptions&)
{
  Stream stream(rng);
  stream.Prologue();
  for (u32 i = 0; i < length; i++)
    stream.Instruction();
  return stream.words;
}

// The targeted cases. r3 is rA, r4 rB, and the other registers keep the random values the harness
// gave them, so a register that a fault must leave alone is told from one that was written.
constexpr u32 R_A = 3, R_B = 4;

Case Targeted(std::string name, std::vector<u32> stream, u32 a, u32 b)
{
  Case c;
  c.name = std::move(name);
  c.stream = std::move(stream);
  c.gprs = {{R_A, a}, {R_B, b}};
  return c;
}

// An address inside the window and outside it, aligned and not, either side of the boundaries of
// 4 KiB and 16 KiB pages and the edges of the window
std::vector<u32> EdgeAddresses()
{
  std::vector<u32> eas;
  for (u32 k = 0; k < 4; k++)
    eas.push_back(DATA_ADDRESS + 0x100 + k);
  for (const u32 boundary : {DATA_ADDRESS + 0x1000, DATA_ADDRESS + 0x4000})
  {
    for (u32 k = 0; k < 8; k++)
      eas.push_back(boundary - k);
  }
  for (u32 k = 0; k < 9; k++)
    eas.push_back(TOP_OF_DATA - k);
  eas.push_back(TOP_OF_DATA + 4);
  for (u32 k = 0; k < 5; k++)
    eas.push_back(WINDOW_ADDRESS - k);
  for (const u32 ea : {0u, 0x80000000u, 0xffff0000u, 0xfffffffcu})
    eas.push_back(ea);
  return eas;
}

bool FitsSigned16(u32 ea) { return s32(ea) >= -0x8000 && s32(ea) < 0x8000; }

// One load, store or dcbz at each address, through rA plus a displacement or rB, and through rB
// alone. The registers it names are r5 (rT), r3 and r4.
void AccessCases(std::vector<Case>& cases)
{
  for (u32 i = 0; i <= DCBZ; i++)
  {
    const Op& op = OPS[i];
    if (op.form == Form::Multi)
      continue;
    for (const u32 ea : EdgeAddresses())
    {
      const std::string where = std::string(op.name) + " at " + std::to_string(ea);
      if (op.form == Form::D)
      {
        cases.push_back(Targeted(where + " +16", {Encode(op, 5, R_A, 0, 16)}, ea - 16, 0));
        cases.push_back(Targeted(where + " -32", {Encode(op, 5, R_A, 0, -32)}, ea + 32, 0));
        if (FitsSigned16(ea) && !op.update)
          cases.push_back(Targeted(where + " ra0", {Encode(op, 5, 0, 0, s32(ea))}, 0, 0));
        continue;
      }
      cases.push_back(Targeted(where + " ra+rb", {Encode(op, 5, R_A, R_B, 0)}, ea - 16, 16));
      cases.push_back(Targeted(where + " rb", {Encode(op, 5, 0, R_B, 0)}, 0, ea));
      if (!(ea & 1))
        cases.push_back(Targeted(where + " ra=rb", {Encode(op, 5, R_A, R_A, 0)}, ea / 2, 0));
    }
  }
}

// The registers that alias: rT is rA or rB, in a load that works and in one that faults
void AliasCases(std::vector<Case>& cases)
{
  for (u32 i = 0; i < NUM_LOAD_STORE; i++)
  {
    const Op& op = OPS[i];
    for (const u32 ea : {DATA_ADDRESS + 0x102, 0x0ffffff0u, TOP_OF_DATA - 2})
    {
      const std::string where = std::string(op.name) + " rt=ra at " + std::to_string(ea);
      if (op.form == Form::D)
      {
        cases.push_back(Targeted(where, {Encode(op, R_A, R_A, 0, 8)}, ea - 8, 0));
        continue;
      }
      cases.push_back(Targeted(where, {Encode(op, R_A, R_A, R_B, 0)}, ea - 8, 8));
      cases.push_back(Targeted(where + " rt=rb", {Encode(op, R_B, R_A, R_B, 0)}, ea - 8, 8));
    }
  }
}

// lmw and stmw from each first register, at addresses that fault at the first word, in the middle
// and at the last, and that are misaligned; with rA being r3, r0, the first register, one above
// and one below it, and r31
void MultipleCases(std::vector<Case>& cases)
{
  for (const u32 opi : {LMW, LMW + 1})
  {
    const Op& op = OPS[opi];
    for (u32 first = 0; first < 32; first++)
    {
      std::vector<u32> eas = {DATA_ADDRESS + 0x100, DATA_ADDRESS + 0x1000 - 8, DATA_ADDRESS + 0x101,
                              DATA_ADDRESS + 0x102, DATA_ADDRESS + 0x103, WINDOW_ADDRESS - 4,
                              WINDOW_ADDRESS - 8, 0xfffffffc, 0};
      for (const u32 words : {1u, 2u, 3u, 32 - first - 1, 32 - first, 32 - first + 1})
      {
        if (words > 0 && words <= 33 - first)
          eas.push_back(TOP_OF_DATA - 4 * words);
      }
      for (const u32 ea : eas)
      {
        const std::string where = std::string(op.name) + " r" + std::to_string(first) + " at " +
                                  std::to_string(ea);
        for (u32 ra : {R_A, 0u, first, first + 1, first - 1, 31u})
        {
          if (ra > 31 || (ra == 0 && !FitsSigned16(ea)))
            continue;
          Case c = Targeted(where + " ra=r" + std::to_string(ra),
                            {Encode(op, first, ra, 0, ra == 0 ? s32(ea) : 0)}, ea, 0);
          if (ra != R_A)
            c.gprs = {{ra, ea}};
          cases.push_back(std::move(c));
        }
      }
    }
  }
}

// A misaligned lmw or stmw while the register cache holds a dirty register: the exit to the
// alignment exception must write it back. A register stays dirty across the instruction only if a
// later instruction writes it again, so each case writes it before the access and after.
void MisalignedAfterWriteCases(std::vector<Case>& cases)
{
  const auto fmr = [](u32 frd, u32 frb) { return 63u << 26 | frd << 21 | frb << 11 | 72u << 1; };
  for (const u32 opi : {LMW, LMW + 1})
  {
    const Op& op = OPS[opi];
    const u32 multiple = Encode(op, 28, R_A, 0, 0);
    const std::string name = std::string(op.name) + " misaligned with a dirty ";
    const u32 ea = DATA_ADDRESS + 0x102;
    cases.push_back(Targeted(name + "immediate", {Addi(5, 0, 0x1234), multiple, Addi(5, 0, 0x5678)}, ea, 0));
    cases.push_back(Targeted(name + "gpr", {Addi(5, R_B, 1), multiple, Addi(5, R_B, 2)}, ea, 0x4321));
    cases.push_back(Targeted(name + "fpr", {fmr(5, 6), multiple, fmr(5, 7)}, ea, 0));
    cases.push_back(Targeted(name + "rA", {Addi(R_A, R_A, 2), multiple, Addi(R_A, R_A, 1)},
                             DATA_ADDRESS + 0x100, 0));
  }
}

// An access with a fence or a cache hint in between, and the fences alone
void FenceCases(std::vector<Case>& cases)
{
  const u32 load = Encode(OPS[6], 5, R_A, 0, 0), store = Encode(OPS[12], 6, R_A, 0, 4);
  for (u32 i = FIRST_PLAIN; i < FIRST_PLAIN + NUM_PLAIN; i++)
  {
    const Op& op = OPS[i];
    const u32 fence = NoOperands(op) ? Encode(op, 0, 0, 0, 0) : Encode(op, 0, R_A, R_B, 0);
    cases.push_back(Targeted(std::string(op.name) + " between", {load, fence, store, fence},
                             DATA_ADDRESS + 0x100, 0));
    cases.push_back(Targeted(std::string(op.name) + " then a fault", {fence, load},
                             WINDOW_ADDRESS - 4, 0));
  }
}

// lwarx and stwcx.: alignment, DSI, reservation match/mismatch, CAS mismatch, XER.SO, aliasing
void ReservationCases(std::vector<Case>& cases)
{
  const Op& lwarx_op = OPS[FIRST_RESERVE];
  const Op& stwcx_op = OPS[FIRST_RESERVE + 1];
  const u32 stw_op = Encode(OPS[12], 6, R_A, 0, 0);
  const u32 cmpwi_0 = 11u << 26 | 5u << 16;  // cmpwi cr0, r5, 0

  for (const u32 so_ov : {0u, 1u, 2u, 3u})
  {
    Case ok = Targeted("lwarx+stwcx ok so_ov=" + std::to_string(so_ov),
                       {Encode(lwarx_op, 5, R_A, R_B, 0), Addi(5, 5, 1),
                        Encode(stwcx_op, 5, R_A, R_B, 0)},
                       DATA_ADDRESS + 0x100, 4);
    ok.preset_xer = true;
    ok.xer_so_ov = so_ov;
    cases.push_back(std::move(ok));

    Case mismatch = Targeted("lwarx+stw+stwcx mismatch so_ov=" + std::to_string(so_ov),
                             {Encode(lwarx_op, 5, R_A, 0, 0), stw_op, Addi(5, 5, 1),
                              Encode(stwcx_op, 5, R_A, 0, 0)},
                             DATA_ADDRESS + 0x104, 0);
    mismatch.gprs.push_back({R_B, 0});
    mismatch.preset_xer = true;
    mismatch.xer_so_ov = so_ov;
    cases.push_back(std::move(mismatch));
  }

  // Different address and missing reservation: must not fault on unmapped or read-only addresses
  for (const u32 target : {DATA_ADDRESS + 0x108, 0u, CODE_ADDRESS})
  {
    cases.push_back(Targeted("lwarx+stwcx addr mismatch at " + std::to_string(target),
                             {Encode(lwarx_op, 5, R_A, 0, 0), Encode(stwcx_op, 6, 0, R_B, 0)},
                             DATA_ADDRESS + 0x100, target));
    cases.push_back(Targeted("stwcx no reserve at " + std::to_string(target),
                             {Encode(lwarx_op, 5, R_A, 0, 0), Encode(stwcx_op, 6, R_A, 0, 0),
                              Encode(stwcx_op, 6, 0, R_B, 0)},
                             DATA_ADDRESS + 0x100, target));
  }

  // Read-only page with matching reservation after lwarx: must raise DSI and keep reservation
  cases.push_back(Targeted("lwarx+stwcx ro dsi",
                           {Encode(lwarx_op, 5, R_A, 0, 0), Encode(stwcx_op, 5, R_A, 0, 0)},
                           CODE_ADDRESS, 0));
  // Faulting stwcx. after dirty CR0: CR0 must keep its prior value
  cases.push_back(Targeted("lwarx+stwcx ro dsi dirty cr0",
                           {Encode(lwarx_op, 5, R_A, 0, 0), Addi(6, 0, 1), 11u << 26 | 6u << 16,
                            Encode(stwcx_op, 5, R_A, 0, 0), Addi(5, 0, 0x5678)},
                           CODE_ADDRESS, 0));
  // Unmapped lwarx: must raise DSI without modifying rD (including dirty / dirty imm rD) or reserve
  cases.push_back(Targeted("lwarx unmapped dsi", {Encode(lwarx_op, R_A, R_A, R_B, 0)},
                           WINDOW_ADDRESS - 4, 0));
  cases.push_back(Targeted("lwarx unmapped dirty rd",
                           {Addi(5, R_A, 7), Encode(lwarx_op, 5, R_A, R_B, 0), Addi(5, 0, 0x5678)},
                           WINDOW_ADDRESS - 4, 0));
  cases.push_back(Targeted("lwarx unmapped dirty imm rd",
                           {Addi(5, 0, 0x1234), Encode(lwarx_op, 5, R_A, R_B, 0),
                            Addi(5, 0, 0x5678)},
                           WINDOW_ADDRESS - 4, 0));

  // Misalignment after dirty registers and after a valid lwarx
  for (const u32 off : {1u, 2u, 3u})
  {
    cases.push_back(Targeted("lwarx misaligned +" + std::to_string(off),
                             {Addi(5, 0, 0x1234), cmpwi_0, Encode(lwarx_op, R_A, R_A, R_B, 0),
                              Addi(5, 0, 0x5678)},
                             DATA_ADDRESS + 0x100 + off, 0));
    cases.push_back(Targeted("stwcx misaligned +" + std::to_string(off),
                             {Encode(lwarx_op, 5, R_A, 0, 0), cmpwi_0,
                              Encode(stwcx_op, 5, R_A, R_B, 0), Addi(5, 0, 0x5678)},
                             DATA_ADDRESS + 0x100, off));
  }

  // Register aliasing: rD == rA, rD == rB, rA == 0, rA == rB
  cases.push_back(Targeted("lwarx rd=ra", {Encode(lwarx_op, R_A, R_A, R_B, 0)},
                           DATA_ADDRESS + 0x100, 8));
  cases.push_back(Targeted("lwarx rd=rb", {Encode(lwarx_op, R_B, R_A, R_B, 0)},
                           DATA_ADDRESS + 0x100, 8));
  cases.push_back(Targeted("lwarx ra=0", {Encode(lwarx_op, 5, 0, R_B, 0)},
                           0, DATA_ADDRESS + 0x104));
  cases.push_back(Targeted("lwarx ra=rb", {Encode(lwarx_op, 5, R_A, R_A, 0)},
                           (DATA_ADDRESS + 0x100) / 2, 0));
}

std::vector<Case> LoadStoreEdgeCases()
{
  std::vector<Case> cases;
  AccessCases(cases);
  AliasCases(cases);
  MultipleCases(cases);
  MisalignedAfterWriteCases(cases);
  FenceCases(cases);
  ReservationCases(cases);
  return cases;
}
}  // namespace

const Group LOAD_STORE_GROUP = {"loadstore", GenerateLoadStore, LoadStoreEdgeCases, false};

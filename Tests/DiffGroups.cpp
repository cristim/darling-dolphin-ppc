// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Group G1 of the differential test: the integer ALU, compare, XER, rotate and shift instructions.
// No loads, stores or branches, so every stream ends at its sc. mcrxr, mfcr and mtcrf belong to
// G2, the CR group.

#include "DiffGroups.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <span>
#include <string>

namespace
{
enum class Form : u8
{
  XO,     // rD, rA, rB, OE, Rc
  X,      // rS, rA (the destination), rB, Rc
  XSh,    // srawi: rS, rA (the destination), SH, Rc
  Cmp,    // crfD, rA, rB
  DCmp,   // crfD, rA, 16-bit immediate
  D,      // rD, rA, 16-bit immediate
  DLogic, // rS, rA (the destination), 16-bit immediate
  M,      // rlwimi, rlwinm: rS, rA (the destination), SH, MB, ME, Rc
  MReg,   // rlwnm: rS, rA (the destination), rB, MB, ME, Rc
};

constexpr u8 NO_B = 1;    // the rB field must be zero
constexpr u8 NO_OE = 2;   // the OE bit is reserved and must be zero
constexpr u8 USES_CA = 4; // reads XER[CA]

struct Op
{
  const char* name;
  Form form;
  u8 opcd;
  u16 xo;
  u8 flags = 0;
};

constexpr Op OPS[] = {
    {"add", Form::XO, 31, 266},
    {"addc", Form::XO, 31, 10},
    {"adde", Form::XO, 31, 138, USES_CA},
    {"addme", Form::XO, 31, 234, NO_B | USES_CA},
    {"addze", Form::XO, 31, 202, NO_B | USES_CA},
    {"subf", Form::XO, 31, 40},
    {"subfc", Form::XO, 31, 8},
    {"subfe", Form::XO, 31, 136, USES_CA},
    {"subfme", Form::XO, 31, 232, NO_B | USES_CA},
    {"subfze", Form::XO, 31, 200, NO_B | USES_CA},
    {"neg", Form::XO, 31, 104, NO_B},
    {"mullw", Form::XO, 31, 235},
    {"mulhw", Form::XO, 31, 75, NO_OE},
    {"mulhwu", Form::XO, 31, 11, NO_OE},
    {"divw", Form::XO, 31, 491},
    {"divwu", Form::XO, 31, 459},
    {"and", Form::X, 31, 28},
    {"andc", Form::X, 31, 60},
    {"or", Form::X, 31, 444},
    {"orc", Form::X, 31, 412},
    {"xor", Form::X, 31, 316},
    {"nor", Form::X, 31, 124},
    {"nand", Form::X, 31, 476},
    {"eqv", Form::X, 31, 284},
    {"slw", Form::X, 31, 24},
    {"srw", Form::X, 31, 536},
    {"sraw", Form::X, 31, 792},
    {"extsb", Form::X, 31, 954, NO_B},
    {"extsh", Form::X, 31, 922, NO_B},
    {"cntlzw", Form::X, 31, 26, NO_B},
    {"srawi", Form::XSh, 31, 824},
    {"cmp", Form::Cmp, 31, 0},
    {"cmpl", Form::Cmp, 31, 32},
    {"cmpli", Form::DCmp, 10, 0},
    {"cmpi", Form::DCmp, 11, 0},
    {"mulli", Form::D, 7, 0},
    {"subfic", Form::D, 8, 0},
    {"addic", Form::D, 12, 0},
    {"addic.", Form::D, 13, 0},
    {"addi", Form::D, 14, 0},
    {"addis", Form::D, 15, 0},
    {"ori", Form::DLogic, 24, 0},
    {"oris", Form::DLogic, 25, 0},
    {"xori", Form::DLogic, 26, 0},
    {"xoris", Form::DLogic, 27, 0},
    {"andi.", Form::DLogic, 28, 0},
    {"andis.", Form::DLogic, 29, 0},
    {"rlwimi", Form::M, 20, 0},
    {"rlwinm", Form::M, 21, 0},
    {"rlwnm", Form::MReg, 23, 0},
};

struct Fields
{
  u32 rt, ra, rb; // rD or rS, rA, rB; the SH of srawi is in sh
  u32 oe = 0, rc = 0, imm = 0, sh = 0, mb = 0, me = 0, crf = 0;
};

bool DestIsRa(Form form)
{
  return form == Form::X || form == Form::XSh || form == Form::DLogic || form == Form::M ||
         form == Form::MReg;
}

bool HasDest(Form form) { return form != Form::Cmp && form != Form::DCmp; }

u32 Encode(const Op& op, const Fields& f)
{
  const u32 head = u32(op.opcd) << 26 | f.rt << 21 | f.ra << 16;
  const u32 rb = op.flags & NO_B ? 0 : f.rb << 11;
  switch (op.form)
  {
  case Form::XO: return head | rb | (op.flags & NO_OE ? 0 : f.oe << 10) | u32(op.xo) << 1 | f.rc;
  case Form::X: return head | rb | u32(op.xo) << 1 | f.rc;
  case Form::XSh: return head | f.sh << 11 | u32(op.xo) << 1 | f.rc;
  case Form::Cmp:
    return u32(op.opcd) << 26 | f.crf << 23 | f.ra << 16 | f.rb << 11 | u32(op.xo) << 1;
  case Form::DCmp: return u32(op.opcd) << 26 | f.crf << 23 | f.ra << 16 | f.imm;
  case Form::D:
  case Form::DLogic: return head | f.imm;
  case Form::M: return head | f.sh << 11 | f.mb << 6 | f.me << 1 | f.rc;
  case Form::MReg: return head | f.rb << 11 | f.mb << 6 | f.me << 1 | f.rc;
  }
  return 0;
}

const Op& Find(const char* name)
{
  return *std::find_if(std::begin(OPS), std::end(OPS),
                       [&](const Op& op) { return !std::strcmp(op.name, name); });
}

// One random stream. A register operand is, with the chance in the options, one of the last four
// written, so that results feed later instructions.
class IntStream
{
public:
  IntStream(std::mt19937_64& rng, const GenOptions& options) : m_rng(rng), m_options(options) {}

  std::vector<u32> words;

  void Next(u32 length)
  {
    const Op& op = OPS[m_rng() % std::size(OPS)];
    Fields f{Reg(), Reg(), Reg()};
    f.oe = m_rng() & 1;
    f.rc = m_rng() & 1;
    f.imm = Imm16();
    f.sh = Amount();
    f.mb = Amount();
    f.me = Amount();
    f.crf = m_rng() % 8;
    if ((op.opcd == 14 || op.opcd == 15) && m_rng() % 8 == 0)
      f.ra = 0; // the literal-zero form of addi and addis
    const bool divide = op.form == Form::XO && (op.xo == 491 || op.xo == 459);
    if (divide && m_rng() % 3 == 0 && words.size() + 3 <= length)
    {
      // Force the cases that divide by zero or overflow: rA = 0x80000000, rB = 0 or -1
      f.rb = f.rb == f.ra ? (f.ra + 1) % 32 : f.rb;
      Emit(Find("addis"), {f.ra, 0, 0, 0, 0, 0x8000});
      Emit(Find("addi"), {f.rb, 0, 0, 0, 0, m_rng() & 1 ? 0xffffu : 0u});
    }
    Emit(op, f);
  }

private:
  void Emit(const Op& op, const Fields& f)
  {
    words.push_back(Encode(op, f));
    if (HasDest(op.form))
      m_recent[m_written++ % m_recent.size()] = DestIsRa(op.form) ? f.ra : f.rt;
  }

  u32 Reg()
  {
    if (m_written && m_rng() % 100 < m_options.reuse_percent)
      return m_recent[m_rng() % std::min<size_t>(m_written, m_recent.size())];
    return m_rng() % 32;
  }

  u32 Imm16()
  {
    static constexpr u32 edges[] = {0, 1, 0xffff, 0x7fff, 0x8000, 0x8001, 0x00ff, 0xff00};
    switch (m_rng() % 8)
    {
    case 0:
    case 1: return edges[m_rng() % std::size(edges)];
    case 2: return 1u << (m_rng() % 16);
    default: return m_rng() & 0xffff;
    }
  }

  u32 Amount() // a shift, rotate or mask bit
  {
    static constexpr u32 edges[] = {0, 1, 8, 16, 24, 30, 31};
    return m_rng() % 4 == 0 ? edges[m_rng() % std::size(edges)] : m_rng() % 32;
  }

  std::mt19937_64& m_rng;
  const GenOptions& m_options;
  std::array<u32, 4> m_recent{};
  size_t m_written = 0;
};

std::vector<u32> GenerateInt(std::mt19937_64& rng, u32 length, const GenOptions& options)
{
  IntStream stream(rng, options);
  while (stream.words.size() < length)
    stream.Next(length);
  return std::move(stream.words);
}

constexpr std::array<u32, 12> EDGE_VALUES = {0,          1,          31,         32,
                                             63,         0x7fff,     0x7fffffff, 0x80000000,
                                             0x80000001, 0xffff8000, 0xfffffffe, 0xffffffff};
constexpr std::array<u32, 5> FEW_VALUES = {0, 1, 0x7fffffff, 0x80000000, 0xffffffff};
// The register operand when the other one is a constant
constexpr std::array<u32, 4> OTHER_VALUES = {0, 1, 0x80000000, 0xffffffff};
// The divisors of a constant-divisor division are turned into a multiplier and a shift, which
// fails for some divisors only: 3, 5 and 7 and their negatives, as well as the edge values
constexpr std::array<u32, 18> DIVISORS = {0,          1,          31,         32,         63,
                                          0x7fff,     0x7fffffff, 0x80000000, 0x80000001, 0xffff8000,
                                          0xfffffffe, 0xffffffff, 3,          5,          7,
                                          0xfffffffd, 0xfffffffb, 0xfffffff9};
constexpr std::array<u32, 2> BOTH_VALUES = {0x80000000, 0xffffffff};
constexpr std::array<u32, 3> ROTATE_VALUES = {0x80000001, 0x7fffffff, 0xffffffff};
constexpr std::array<u32, 5> SHIFT_AMOUNTS = {0, 1, 31, 32, 63};
// MB, ME of 24, 31 and 16, 31 make the 0xff and 0xffff masks, which a JIT may special-case when SH
// is a multiple of 8
constexpr std::array<u32, 6> ROTATIONS = {0, 1, 8, 16, 24, 31};
constexpr std::array<u32, 8> BIT_NUMBERS = {0, 1, 8, 15, 16, 23, 24, 31};
constexpr std::array<u32, 4> FEW_BIT_NUMBERS = {0, 16, 24, 31};
constexpr std::array<u32, 5> IMMEDIATES = {0, 1, 0x7fff, 0x8000, 0xffff};

// Which registers of an instruction are the same one: its destination D, first source A, second B
enum class Alias
{
  None,
  DestA,
  DestB,
  AB
};

// The OE, Rc, SH, MB, ME and immediate settings to try for an instruction. Aliased variants try
// fewer rotate masks.
std::vector<Fields> Variants(const Op& op, bool aliased)
{
  std::vector<Fields> variants;
  const Form form = op.form;
  const bool has_rc = form == Form::XO || form == Form::X || form == Form::XSh || form == Form::M ||
                      form == Form::MReg;
  const std::span<const u32> bits =
      aliased ? std::span<const u32>(FEW_BIT_NUMBERS) : std::span<const u32>(BIT_NUMBERS);
  for (u32 oe = 0; oe < (form == Form::XO && !(op.flags & NO_OE) ? 2u : 1u); oe++)
  {
    for (u32 rc = 0; rc < (has_rc ? 2u : 1u); rc++)
    {
      Fields f{0, 0, 0, oe, rc};
      if (form == Form::D || form == Form::DLogic || form == Form::DCmp)
      {
        for (const u32 imm : IMMEDIATES)
          variants.push_back((f.imm = imm, f));
      }
      else if (form == Form::XSh)
      {
        for (const u32 sh : ROTATIONS)
          variants.push_back((f.sh = sh, f));
      }
      else if (form == Form::M || form == Form::MReg)
      {
        for (const u32 sh : form == Form::M ? std::span<const u32>(ROTATIONS) :
                                              std::span<const u32>(ROTATIONS).first(1))
          for (const u32 mb : bits)
            for (const u32 me : bits)
              variants.push_back((f.sh = sh, f.mb = mb, f.me = me, f));
      }
      else
      {
        variants.push_back(f);
      }
    }
  }
  return variants;
}

constexpr u32 CONST_A = 1, CONST_B = 2;

// lis and ori of `value` into `reg`
void LoadConstant(std::vector<u32>& stream, u32 reg, u32 value)
{
  stream.push_back(Encode(Find("addis"), {reg, 0, 0, 0, 0, value >> 16}));
  stream.push_back(Encode(Find("ori"), {reg, reg, 0, 0, 0, value & 0xffff}));
}

// Every instruction, with every OE and Rc combination, over the edge operands, and with its
// registers aliased: one instruction per stream, with its operands preset. The first source is in
// r3, the second in r4, the destination is r5 unless aliased. n cycles the CR field of a compare and
// the XER bits that are not edge cases of their own; Rc=1 forms and compares read SO, and the
// instructions that read CA get both values. Each of those is repeated with rA, rB or both loaded
// by a lis and an ori before the instruction, which a JIT sees as constants.
std::vector<Case> IntEdgeCases()
{
  constexpr u32 JUNK = 0xa5c3a5c3;
  std::vector<Case> cases;
  u32 n = 0;
  for (const Op& op : OPS)
  {
    const bool rotate = op.form == Form::M || op.form == Form::MReg;
    const bool reads_b = !(op.flags & NO_B) && (op.form == Form::XO || op.form == Form::X ||
                                                op.form == Form::Cmp || op.form == Form::MReg);
    std::vector<Alias> aliases = {Alias::None};
    if (HasDest(op.form))
      aliases.push_back(Alias::DestA);
    if (reads_b && HasDest(op.form))
      aliases.insert(aliases.end(), {Alias::DestB, Alias::AB});
    if (op.form == Form::Cmp)
      aliases.push_back(Alias::AB);
    for (const Alias alias : aliases)
    for (const u32 consts : {0u, CONST_A, CONST_B, CONST_A | CONST_B})
    {
      // The constants are tried with distinct registers; a rotate with a constant rS only
      if (consts && (alias != Alias::None || (rotate && consts != CONST_A)))
        continue;
      if (consts & CONST_B && !reads_b)
        continue;
      const bool aliased = alias != Alias::None;
      const bool uses_b = reads_b && op.form != Form::MReg;
      const std::span<const u32> some = FEW_VALUES;
      const std::span<const u32> all = aliased ? some : std::span<const u32>(EDGE_VALUES);
      std::span<const u32> a_values = rotate ? std::span<const u32>(ROTATE_VALUES) : all;
      std::span<const u32> b_values = op.form == Form::MReg ? std::span<const u32>(SHIFT_AMOUNTS) :
                                      uses_b                ? all :
                                                              some.first(1);
      if (alias == Alias::AB)
        b_values = b_values.first(1);  // rB is rA
      if (consts == CONST_A && uses_b)
        b_values = OTHER_VALUES;
      if (consts == CONST_B)
        a_values = OTHER_VALUES;
      if (consts == (CONST_A | CONST_B))
        a_values = BOTH_VALUES;
      if (consts & CONST_B && op.opcd == 31 && (op.xo == 491 || op.xo == 459))
        b_values = DIVISORS;
      const u32 reg_a = 3, reg_b = alias == Alias::AB ? reg_a : 4;
      const u32 reg_d = alias == Alias::DestA ? reg_a : alias == Alias::DestB ? reg_b : 5;
      const char* const alias_name = alias == Alias::DestA   ? " d=a" :
                                     alias == Alias::DestB   ? " d=b" :
                                     alias == Alias::AB      ? " a=b" :
                                                               "";
      const char* const const_name = consts == CONST_A ? " const a" :
                                     consts == CONST_B ? " const b" :
                                     consts          ? " const a b" :
                                                       "";
      for (Fields f : Variants(op, aliased || (consts && rotate)))
      {
        f.rt = DestIsRa(op.form) ? reg_a : reg_d;
        f.ra = DestIsRa(op.form) ? reg_d : reg_a;
        f.rb = reg_b;
        for (const u32 a : a_values)
        {
          for (const u32 b : b_values)
          {
            for (u32 ca = 0; ca < (op.flags & USES_CA ? 2u : 1u); ca++, n++)
            {
              f.crf = n % 8;
              Case c;
              c.name = std::string(op.name) + (f.oe ? " oe" : "") + (f.rc ? " rc" : "") +
                       alias_name + const_name;
              if (consts & CONST_A)
                LoadConstant(c.stream, reg_a, a);
              if (consts & CONST_B)
                LoadConstant(c.stream, reg_b, b);
              c.stream.push_back(Encode(op, f));
              c.gprs = {{reg_d, JUNK}, {reg_b, b}, {reg_a, a}};
              c.preset_xer = true;
              c.xer_ca = op.flags & USES_CA ? ca : n & 1;
              c.xer_so_ov = (n >> 1) & 3;
              cases.push_back(std::move(c));
            }
          }
        }
      }
    }
  }
  return cases;
}
} // namespace

const Group INT_GROUP = {"int", GenerateInt, IntEdgeCases, true};

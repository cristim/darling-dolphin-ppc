// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Checks the guarded read of guest code (the fault guard and TryReadInstruction), and that the code
// analyzer ends a block at a word it cannot read, on real unmapped host pages. Also checks that the
// translator's instruction table classifies every word as the interpreter's does.

#include <csignal>
#include <cstdio>
#include <iterator>
#include <map>
#include <memory>
#include <string_view>
#include <vector>

#include <sys/mman.h>
#include <unistd.h>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/HostFault.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PPCAnalyst.h"
#include "Core/PowerPC/PPCTables.h"
#include "Core/PowerPC/PowerPC.h"
#include "PPCEncoding.h"

namespace
{
int s_failures = 0;

#define CHECK_EQ(a, b)                                                                             \
  do                                                                                               \
  {                                                                                                \
    const auto va = (a);                                                                           \
    const auto vb = (b);                                                                           \
    if (!(va == vb))                                                                               \
    {                                                                                              \
      std::fprintf(stderr, "%s:%d: %s != %s\n", __FILE__, __LINE__, #a, #b);                       \
      ++s_failures;                                                                                \
    }                                                                                              \
  } while (0)

// A multiple of every host page up to 16 KiB: qemu-user reports 4 KiB pages but cannot protect less
// than one host page.
constexpr u32 BLOCK = 0x4000;

// Three blocks of guest memory, the middle one inaccessible, so that a guest address in
// [BLOCK, 2 * BLOCK) faults on the host.
class GuestMemory
{
public:
  GuestMemory()
  {
    m_memory = static_cast<u8*>(
        mmap(nullptr, 3 * BLOCK, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    CHECK_EQ(m_memory != MAP_FAILED, true);
    CHECK_EQ(mprotect(m_memory + BLOCK, BLOCK, PROT_NONE), 0);
  }
  ~GuestMemory() { munmap(m_memory, 3 * BLOCK); }
  GuestMemory(const GuestMemory&) = delete;
  GuestMemory& operator=(const GuestMemory&) = delete;

  u8* Base() const { return m_memory; }

private:
  u8* m_memory;
};

void HostFaultHandler(int sig, siginfo_t* info, void* context)
{
  if (!PowerPC::HandleHostFault(info->si_addr, context))
    std::signal(sig, SIG_DFL);  // not the guest's: the fault happens again and ends the test
}

// Installs the host's fault handler for the life of the object.
class FaultHandler
{
public:
  FaultHandler()
  {
    struct sigaction action = {};
    action.sa_sigaction = HostFaultHandler;
    action.sa_flags = SA_SIGINFO | SA_NODEFER;
    sigemptyset(&action.sa_mask);
    sigaction(SIGSEGV, &action, &m_old_segv);
    sigaction(SIGBUS, &action, &m_old_bus);
  }
  ~FaultHandler()
  {
    sigaction(SIGSEGV, &m_old_segv, nullptr);
    sigaction(SIGBUS, &m_old_bus, nullptr);
  }
  FaultHandler(const FaultHandler&) = delete;
  FaultHandler& operator=(const FaultHandler&) = delete;

private:
  struct sigaction m_old_segv, m_old_bus;
};

void TestGuard()
{
  GuestMemory memory;
  FaultHandler handler;
  const uintptr_t base = reinterpret_cast<uintptr_t>(memory.Base());
  auto read = [&](u32 address) {
    return PowerPC::Guarded(base, [&] { (void)*reinterpret_cast<volatile u8*>(base + address); });
  };

  CHECK_EQ(read(0), true);
  CHECK_EQ(read(BLOCK), false);
  // The guard is disarmed again after a fault and after a completed access
  CHECK_EQ(read(2 * BLOCK), true);
  CHECK_EQ(read(BLOCK + 4), false);

  // A fault in a nested guard goes to the innermost one; the outer one carries on
  bool outer_completed = false;
  const bool outer = PowerPC::Guarded(base, [&] {
    CHECK_EQ(read(BLOCK), false);
    outer_completed = true;
  });
  CHECK_EQ(outer, true);
  CHECK_EQ(outer_completed, true);

  // An address outside the guard's 4 GiB, or any address with no guard armed, is not the guest's
  CHECK_EQ(PowerPC::HandleHostFault(memory.Base() + BLOCK, nullptr), false);
  CHECK_EQ(PowerPC::Guarded(base, [&] {
             CHECK_EQ(PowerPC::HandleHostFault(reinterpret_cast<void*>(base - 1), nullptr), false);
           }),
           true);
}

void TestTryReadInstruction()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  mmu.Write<u32>(0x38600001, BLOCK - 4);

  PowerPC::TryReadInstResult result = mmu.TryReadInstruction(BLOCK - 4);
  CHECK_EQ(result.valid, true);
  CHECK_EQ(result.hex, 0x38600001u);
  CHECK_EQ(result.physical_address, BLOCK - 4);
  result = mmu.TryReadInstruction(BLOCK);
  CHECK_EQ(result.valid, false);
  result = mmu.TryReadInstruction(2 * BLOCK);
  CHECK_EQ(result.valid, true);
}

constexpr u32 BEQ_BO = 12;
constexpr u32 CR0_EQ = 2;

// What the analyzer found in a block that starts at `address`, with the options a JIT sets
struct Analysis
{
  PPCAnalyst::CodeBlock block;
  PPCAnalyst::CodeBuffer code;
  u32 next_address;
};

std::unique_ptr<Analysis> Analyze(const PowerPC::MMU& mmu, u32 address, bool branch_merge = false)
{
  PPCAnalyst::PPCAnalyzer analyzer(mmu);
  analyzer.SetOption(PPCAnalyst::PPCAnalyzer::OPTION_CONDITIONAL_CONTINUE);
  if (branch_merge)
    analyzer.SetOption(PPCAnalyst::PPCAnalyzer::OPTION_BRANCH_MERGE);
  analyzer.SetOption(PPCAnalyst::PPCAnalyzer::OPTION_BRANCH_FOLLOW);
  analyzer.SetBranchFollowingEnabled(true);

  static PPCAnalyst::BlockStats stats;
  static PPCAnalyst::BlockRegStats gpa, fpa;
  auto result = std::make_unique<Analysis>();
  result->block.m_stats = &stats;
  result->block.m_gpa = &gpa;
  result->block.m_fpa = &fpa;
  result->next_address = analyzer.Analyze(address, &result->block, &result->code, 32);
  return result;
}

void TestBlockEndsBeforeUnmappedPage()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  for (u32 i = 0; i < 4; i++)
    mmu.Write<u32>(addi(3, 3, 1), BLOCK - 16 + 4 * i);

  // The last readable word is the last of its block, and the word after it is unreadable: the
  // block ends there and the guest raises nothing until it runs past it.
  const auto analysis = Analyze(mmu, BLOCK - 16);
  CHECK_EQ(analysis->block.m_num_instructions, 4u);
  CHECK_EQ(analysis->block.m_memory_exception, false);
  CHECK_EQ(analysis->next_address, BLOCK);
}

void TestBranchesIntoUnmappedPage()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  // A conditional branch is never followed, and a followed one stops the block at its target
  constexpr u32 START = 0x100;
  constexpr u32 CONDITIONAL_TARGET = BLOCK + 0x40;
  constexpr u32 FOLLOWED_TARGET = BLOCK + 0x80;
  mmu.Write<u32>(cmpwi(0, 3, 0), START);
  mmu.Write<u32>(bc(BEQ_BO, CR0_EQ, CONDITIONAL_TARGET - (START + 4)), START + 4);
  mmu.Write<u32>(b(FOLLOWED_TARGET - (START + 8)), START + 8);

  const auto analysis = Analyze(mmu, START);
  CHECK_EQ(analysis->block.m_num_instructions, 3u);
  CHECK_EQ(analysis->block.m_memory_exception, false);
  CHECK_EQ(analysis->code[1].branchTo, CONDITIONAL_TARGET);
  CHECK_EQ(analysis->code[2].branchAction == PPCAnalyst::BranchAction::Follow, true);
  CHECK_EQ(analysis->next_address, FOLLOWED_TARGET);
}

void TestFirstWordUnmapped()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);

  // Only a block that cannot read its first word is an instruction fetch fault
  const auto analysis = Analyze(mmu, BLOCK + 8);
  CHECK_EQ(analysis->block.m_num_instructions, 0u);
  CHECK_EQ(analysis->block.m_memory_exception, true);
}

// The registers that lswi and stswi move: from RD or RS on, wrapping from r31 to r0, as many as NB
// bytes need. stswx may read them all, and lswx, which may write any, ends its block.
void TestStringInstructionRegisters()
{
  GuestMemory memory;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  constexpr u32 START = 0x100;
  constexpr u32 BLR = 0x4e800020;
  const auto string_op = [](u32 xo, u32 rt, u32 nb) {
    return 31u << 26 | rt << 21 | 3u << 16 | nb << 11 | xo << 1;
  };
  const u32 words[] = {string_op(597, 30, 7), string_op(597, 30, 9), string_op(597, 5, 0),
                       string_op(725, 31, 5), string_op(661, 10, 4), BLR};
  for (u32 i = 0; i < std::size(words); i++)
    mmu.Write<u32>(words[i], START + 4 * i);

  const auto analysis = Analyze(mmu, START);
  CHECK_EQ(analysis->block.m_num_instructions, u32(std::size(words)));
  CHECK_EQ(analysis->code[0].regsOut == (BitSet32{30, 31}), true);  // 7 bytes: 2 registers
  CHECK_EQ(analysis->code[1].regsOut == (BitSet32{30, 31, 0}), true);  // 9 bytes: 3 registers
  CHECK_EQ(analysis->code[2].regsOut == BitSet32(0xff << 5), true);  // NB = 0 is 32 bytes
  CHECK_EQ(analysis->code[3].regsIn == (BitSet32{31, 0, 3}), true);  // 5 bytes from r31, rA r3
  CHECK_EQ(analysis->code[4].regsIn == BitSet32(0xffffffffu), true);

  // lswx writes registers the analysis cannot name, and the block ends after it
  mmu.Write<u32>(string_op(533, 10, 4), START);
  mmu.Write<u32>(addi(3, 3, 1), START + 4);
  const auto lswx = Analyze(mmu, START);
  CHECK_EQ(lswx->block.m_num_instructions, 1u);
  CHECK_EQ(lswx->code[0].regsOut == BitSet32{}, true);

  // A buffer starting empty grows on demand up to max_block_size and stops there.
  constexpr u32 LONG_START = 0x200;
  for (u32 i = 0; i < 40; i++)
    mmu.Write<u32>(addi(3, 3, 1), LONG_START + 4 * i);
  mmu.Write<u32>(BLR, LONG_START + 40 * 4);
  const auto capped = Analyze(mmu, LONG_START);
  CHECK_EQ(capped->block.m_num_instructions, 32u);
  CHECK_EQ(capped->code.size(), size_t{32});
  CHECK_EQ(capped->block.m_broken, true);
}

constexpr u32 MCRXR_CR5 = 31u << 26 | 5u << 23 | 512u << 1;

// Moving compares next to their branch (Jit64's branch merging) keeps the order of a compare and an
// earlier instruction that changes XER[SO], which the compare copies into its CR field
void TestCompareStaysAfterMcrxr()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  constexpr u32 START = 0x100;

  // An instruction the compare does not depend on: the compare moves down to the branch
  mmu.Write<u32>(cmpwi(4, 3, 0), START);
  mmu.Write<u32>(addi(5, 5, 1), START + 4);
  mmu.Write<u32>(bc(BEQ_BO, 4 * 4 + 2, 8), START + 8);
  auto analysis = Analyze(mmu, START, true);
  CHECK_EQ(analysis->code[0].inst.hex, addi(5, 5, 1));
  CHECK_EQ(analysis->code[1].inst.hex, cmpwi(4, 3, 0));

  // mcrxr into another field: the compare reads the SO that mcrxr has cleared, so it stays after it
  mmu.Write<u32>(MCRXR_CR5, START);
  mmu.Write<u32>(cmpwi(4, 3, 0), START + 4);
  analysis = Analyze(mmu, START, true);
  CHECK_EQ(analysis->code[0].inst.hex, MCRXR_CR5);
  CHECK_EQ(analysis->code[1].inst.hex, cmpwi(4, 3, 0));
}

constexpr u32 PRIMARY_SHIFT = 26;

// Opcode 31 and 19 words, with the extended opcode in bits 1-10
UGeckoInstruction Op31(u32 xo)
{
  return UGeckoInstruction{31u << PRIMARY_SHIFT | xo << 1};
}
UGeckoInstruction Op19(u32 xo)
{
  return UGeckoInstruction{19u << PRIMARY_SHIFT | xo << 1};
}

const GekkoOPInfo& Info(UGeckoInstruction inst)
{
  return *PPCTables::GetOpInfo(inst, 0);
}

void TestTableMatchesInterpreter()
{
  // The tables decode the primary opcode (bits 26-31) and bits 0-10, so these words cover them all.
  std::map<std::string_view, Interpreter::Instruction> handler_of;
  std::vector<u32> mismatches;
  for (u32 opcode = 0; opcode < 64; opcode++)
  {
    for (u32 low = 0; low < 2048; low++)
    {
      const UGeckoInstruction inst{opcode << PRIMARY_SHIFT | low};
      const GekkoOPInfo& info = Info(inst);
      const Interpreter::Instruction handler = Interpreter::GetInterpreterOp(inst);
      const bool interpreter_knows = handler != Interpreter::unknown_instruction;
      const bool table_knows = info.type != OpType::Unknown && info.type != OpType::Invalid;
      if (interpreter_knows != table_knows || PPCTables::IsValidInstruction(inst, 0) != table_knows)
        mismatches.push_back(inst.hex);

      const std::string_view name = info.opname;
      CHECK_EQ(name.starts_with("ps_") || name.starts_with("psq_") || name == "dcbz_l", false);
      if (interpreter_knows)
      {
        // One table entry is one interpreter function; some functions serve several entries
        // (addx and addox)
        // This cannot catch two names whose handlers are swapped: it only checks that each name
        // keeps one handler.
        const auto [it, inserted] = handler_of.emplace(name, handler);
        if (it->second != handler)
          mismatches.push_back(inst.hex);
      }
    }
  }
  if (!mismatches.empty())
    std::fprintf(stderr, "first mismatch: %08x (%zu)\n", mismatches.front(), mismatches.size());
  CHECK_EQ(mismatches.size(), size_t{0});
  CHECK_EQ(Info(UGeckoInstruction{0}).type == OpType::Unknown, true);
}

void TestTableFlags()
{
  // Privileged in user mode: every one raises an exception, and no other instruction is flagged
  const UGeckoInstruction privileged[] = {Op31(83),  Op31(146), Op19(50),  Op31(470), Op31(566),
                                          Op31(306), Op31(595), Op31(659), Op31(210), Op31(242)};
  for (const UGeckoInstruction inst : privileged)
  {
    CHECK_EQ((Info(inst).flags & FL_PRIVILEGED) != 0, true);
    CHECK_EQ((Info(inst).flags & FL_PROGRAMEXCEPTION) != 0, true);
  }
  size_t flagged = 0;
  for (u32 opcode = 0; opcode < 64; opcode++)
  {
    for (u32 xo = 0; xo < 1024; xo++)
      flagged += (Info(UGeckoInstruction{opcode << PRIMARY_SHIFT | xo << 1}).flags & FL_PRIVILEGED) != 0;
  }
  // rfi, mfmsr and the like are each flagged by one (opcode, xo) pair
  CHECK_EQ(flagged, std::size(privileged));

  // sc is the host's system call, never run by the interpreter
  const UGeckoInstruction sc{17u << PRIMARY_SHIFT | 2};
  CHECK_EQ((Info(sc).flags & FL_ENDBLOCK) != 0, true);
  CHECK_EQ((Info(sc).flags & FL_PRIVILEGED) != 0, false);

  // icbi and isync end the block, which is where the next block sees other threads' invalidations
  CHECK_EQ((Info(Op31(982)).flags & FL_ENDBLOCK) != 0, true);
  CHECK_EQ((Info(Op19(150)).flags & FL_ENDBLOCK) != 0, true);

  // fsqrt and fsqrts, which the Gekko lacks
  CHECK_EQ(std::string_view(Info(UGeckoInstruction{63u << PRIMARY_SHIFT | 22 << 1}).opname),
           std::string_view("fsqrtx"));
  CHECK_EQ(std::string_view(Info(UGeckoInstruction{59u << PRIMARY_SHIFT | 22 << 1}).opname),
           std::string_view("fsqrtsx"));
}

void TestIsyncConditionalContinue()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  constexpr u32 START = 0x100;

  mmu.Write<u32>(cmpwi(0, 3, 0), START);
  mmu.Write<u32>(isync(), START + 4);
  mmu.Write<u32>(addi(3, 3, 1), START + 8);
  mmu.Write<u32>(bc(BEQ_BO, CR0_EQ, 8), START + 12);
  mmu.Write<u32>(BLR, START + 16);

  // With OPTION_CONDITIONAL_CONTINUE: isync continues inline and blocks reordering across it.
  const auto cont = Analyze(mmu, START, true);
  CHECK_EQ(cont->block.m_num_instructions, 5u);
  CHECK_EQ(cont->block.m_broken, false);
  CHECK_EQ(cont->code[0].inst.hex, cmpwi(0, 3, 0));
  CHECK_EQ(cont->code[1].inst.hex, isync());
  CHECK_EQ(cont->code[2].inst.hex, addi(3, 3, 1));

  // If the block hits its size limit right at isync, it is marked broken so DoJit emits the exit.
  PPCAnalyst::PPCAnalyzer analyzer(mmu);
  analyzer.SetOption(PPCAnalyst::PPCAnalyzer::OPTION_CONDITIONAL_CONTINUE);
  static PPCAnalyst::BlockStats stats;
  static PPCAnalyst::BlockRegStats gpa, fpa;
  PPCAnalyst::CodeBlock block;
  block.m_stats = &stats;
  block.m_gpa = &gpa;
  block.m_fpa = &fpa;
  PPCAnalyst::CodeBuffer buf(2);
  const u32 next = analyzer.Analyze(START, &block, &buf, 2);
  CHECK_EQ(block.m_num_instructions, 2u);
  CHECK_EQ(block.m_broken, true);
  CHECK_EQ(next, START + 8);

  // Without OPTION_CONDITIONAL_CONTINUE (CachedInterpreter): isync ends the block cleanly.
  analyzer.ClearOption(PPCAnalyst::PPCAnalyzer::OPTION_CONDITIONAL_CONTINUE);
  buf.resize(8);
  const u32 end_next = analyzer.Analyze(START, &block, &buf, 8);
  CHECK_EQ(block.m_num_instructions, 2u);
  CHECK_EQ(block.m_broken, false);
  CHECK_EQ(end_next, START + 8);
}

// An FPSCR move (mtfsb0/mtfsb1/mtfsfi/mtfsf) writes no FPR but changes NI and the rounding mode, so
// no register stays store-safe across it: the result of an earlier single-precision op was
// computed under the old mode.
void TestFpscrMoveForgetsStoreSafe()
{
  GuestMemory memory;
  FaultHandler handler;
  PowerPC::PowerPCState ppc_state;
  const PowerPC::MMU mmu(memory.Base(), ppc_state);
  constexpr u32 START = 0x100;
  constexpr u32 MTFSB1_29 = 63u << 26 | 29u << 21 | 38u << 1;
  constexpr u32 MTFSB0_29 = 63u << 26 | 29u << 21 | 70u << 1;
  constexpr u32 MTFSFI = 63u << 26 | 7u << 23 | 4u << 12 | 134u << 1;
  constexpr u32 MTFSF = 63u << 26 | 0xffu << 17 | 3u << 11 | 711u << 1;

  for (const u32 mtfs : {MTFSB1_29, MTFSB0_29, MTFSFI, MTFSF})
  {
    mmu.Write<u32>(fadds(1, 2, 3), START);
    mmu.Write<u32>(mtfs, START + 4);
    mmu.Write<u32>(fadds(4, 2, 3), START + 8);
    mmu.Write<u32>(BLR, START + 12);
    const auto analysis = Analyze(mmu, START);
    CHECK_EQ(analysis->block.m_num_instructions, 4u);
    CHECK_EQ(analysis->code[1].fprIsStoreSafeBeforeInst[1], true);
    CHECK_EQ(analysis->code[1].fprIsStoreSafeAfterInst[1], false);
    CHECK_EQ(analysis->code[2].fprIsStoreSafeBeforeInst[1], false);
    CHECK_EQ(analysis->code[2].fprIsStoreSafeAfterInst[4], true);
  }
}
}  // namespace

int main()
{
  TestTableMatchesInterpreter();
  TestTableFlags();
  TestGuard();
  TestTryReadInstruction();
  TestBlockEndsBeforeUnmappedPage();
  TestBranchesIntoUnmappedPage();
  TestFirstWordUnmapped();
  TestStringInstructionRegisters();
  TestCompareStaysAfterMcrxr();
  TestIsyncConditionalContinue();
  TestFpscrMoveForgetsStoreSafe();
  if (s_failures != 0)
  {
    std::fprintf(stderr, "%d check(s) failed\n", s_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}

// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Checks the guarded read of guest code (the fault guard and TryReadInstruction), and that the code
// analyzer ends a block at a word it cannot read, on real unmapped host pages.

#include <csignal>
#include <cstdio>
#include <memory>
#include <vector>

#include <sys/mman.h>
#include <unistd.h>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/HostFault.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PPCAnalyst.h"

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
  const PowerPC::MMU mmu(memory.Base());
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

constexpr u32 addi(u32 d, u32 a, u32 imm)
{
  return 14u << 26 | d << 21 | a << 16 | (imm & 0xffff);
}
constexpr u32 cmpwi(u32 a, u32 imm)
{
  return 11u << 26 | a << 16 | (imm & 0xffff);
}
// bc BO, BI, target: `displacement` is in bytes from the branch
constexpr u32 bc(u32 bo, u32 bi, s32 displacement)
{
  return 16u << 26 | bo << 21 | bi << 16 | (u32(displacement) & 0xfffc);
}
constexpr u32 b(s32 displacement)
{
  return 18u << 26 | (u32(displacement) & 0x3fffffc);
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

std::unique_ptr<Analysis> Analyze(const PowerPC::MMU& mmu, u32 address)
{
  PPCAnalyst::PPCAnalyzer analyzer(mmu);
  analyzer.SetOption(PPCAnalyst::PPCAnalyzer::OPTION_CONDITIONAL_CONTINUE);
  analyzer.SetOption(PPCAnalyst::PPCAnalyzer::OPTION_BRANCH_FOLLOW);
  analyzer.SetBranchFollowingEnabled(true);

  static PPCAnalyst::BlockStats stats;
  static PPCAnalyst::BlockRegStats gpa, fpa;
  auto result = std::make_unique<Analysis>();
  result->block.m_stats = &stats;
  result->block.m_gpa = &gpa;
  result->block.m_fpa = &fpa;
  result->code.resize(32);
  result->next_address = analyzer.Analyze(address, &result->block, &result->code, 32);
  return result;
}

void TestBlockEndsBeforeUnmappedPage()
{
  GuestMemory memory;
  FaultHandler handler;
  const PowerPC::MMU mmu(memory.Base());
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
  const PowerPC::MMU mmu(memory.Base());
  // A conditional branch is never followed, and a followed one stops the block at its target
  constexpr u32 START = 0x100;
  constexpr u32 CONDITIONAL_TARGET = BLOCK + 0x40;
  constexpr u32 FOLLOWED_TARGET = BLOCK + 0x80;
  mmu.Write<u32>(cmpwi(3, 0), START);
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
  const PowerPC::MMU mmu(memory.Base());

  // Only a block that cannot read its first word is an instruction fetch fault
  const auto analysis = Analyze(mmu, BLOCK + 8);
  CHECK_EQ(analysis->block.m_num_instructions, 0u);
  CHECK_EQ(analysis->block.m_memory_exception, true);
}
}  // namespace

int main()
{
  TestGuard();
  TestTryReadInstruction();
  TestBlockEndsBeforeUnmappedPage();
  TestBranchesIntoUnmappedPage();
  TestFirstWordUnmapped();
  if (s_failures != 0)
  {
    std::fprintf(stderr, "%d check(s) failed\n", s_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}

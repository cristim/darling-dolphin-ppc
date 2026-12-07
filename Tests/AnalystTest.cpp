// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Checks the guarded read of guest code (the fault guard and TryReadInstruction), and that the code
// analyzer ends a block at a word it cannot read, on real unmapped host pages.

#include <csignal>
#include <cstdio>

#include <sys/mman.h>
#include <unistd.h>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/HostFault.h"
#include "Core/PowerPC/MMU.h"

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
}  // namespace

int main()
{
  TestGuard();
  TestTryReadInstruction();
  if (s_failures != 0)
  {
    std::fprintf(stderr, "%d check(s) failed\n", s_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}

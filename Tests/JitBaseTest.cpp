// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Builds the smallest JitBase and its block cache, and checks that a block is found at its guest
// address and dropped by an invalidation, and that invalidating an empty cache does nothing.

#include <cstdio>
#include <utility>
#include <vector>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/JitCommon/JitBase.h"
#include "Core/PowerPC/JitCommon/JitCache.h"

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

class StubBlockCache final : public JitBaseBlockCache
{
public:
  using JitBaseBlockCache::JitBaseBlockCache;

  // (exit address, destination) of every link written; a null destination is an unlink.
  std::vector<std::pair<u32, const JitBlock*>> links;

private:
  void WriteLinkBlock(const JitBlock::LinkData& source, const JitBlock* dest) override
  {
    links.emplace_back(source.exitAddress, dest);
  }
};

class StubJit final : public JitBase
{
public:
  explicit StubJit(PowerPC::CPUContext& context) : JitBase(context), m_cache(*this) {}

  bool Init() override { return CheckValidity() && m_cache.Init(); }
  void Shutdown() override { m_cache.Shutdown(); }
  void ClearCache() override { m_cache.Clear(); }
  void Run() override {}
  void SingleStep() override {}
  const char* GetName() const override { return "stub"; }
  StubBlockCache& Cache() { return m_cache; }
  JitBaseBlockCache* GetBlockCache() override { return &m_cache; }
  void Jit(u32) override {}
  void EraseSingleBlock(const JitBlock& block) override { m_cache.EraseSingleBlock(block); }
  std::vector<MemoryStats> GetMemoryStats() const override { return {}; }
  const CommonAsmRoutinesBase* GetAsmRoutines() override { return nullptr; }
  bool HandleFault(uintptr_t, SContext*) override { return false; }

private:
  StubBlockCache m_cache;
};

void TestBlockCache()
{
  PowerPC::CPUContext context(0);
  StubJit jit(context);
  CHECK_EQ(jit.Init(), true);
  StubBlockCache& cache = jit.Cache();

  // Nothing to find, nothing to drop.
  CHECK_EQ(cache.GetBlockCount(), size_t{0});
  context.GetPPCState().pc = 0x1010;
  CHECK_EQ(cache.Dispatch() == nullptr, true);
  cache.InvalidateICache(0, 0xffffffff, true);
  cache.InvalidateICacheLine(0x1000);
  CHECK_EQ(cache.GetBlockCount(), size_t{0});

  // A block of two words at 0x1010 is found there, and only an overlapping invalidation drops it.
  PPCAnalyst::CodeBlock code_block;
  code_block.m_physical_addresses.insert(0x1010, 0x1018);
  code_block.m_num_instructions = 2;
  static u8 entry;
  JitBlock* block = cache.AllocateBlock(0x1010);
  CHECK_EQ(block->physicalAddress, 0x1010u);
  block->normalEntry = &entry;
  cache.FinalizeBlock(*block, false, code_block);
  CHECK_EQ(cache.GetBlockCount(), size_t{1});
  CHECK_EQ(cache.Dispatch() == &entry, true);
  // The assembly dispatchers index this map by (pc >> 2) & 0xffff.
  CHECK_EQ(cache.GetFastBlockMapFallback()[(0x1010 >> 2) & 0xffff] == block, true);

  // The range is [0x1010, 0x1018): only a range that shares a byte with it drops the block.
  cache.InvalidateICache(0x2000, 0x1000, false);
  cache.InvalidateICache(0x1018, 4, false);
  cache.InvalidateICache(0x100c, 4, false);
  CHECK_EQ(cache.GetBlockCount(), size_t{1});
  cache.InvalidateICache(0x1017, 1, false);
  CHECK_EQ(cache.GetBlockCount(), size_t{0});
  CHECK_EQ(cache.Dispatch() == nullptr, true);

  // A cache line invalidation drops a block in that line.
  block = cache.AllocateBlock(0x1010);
  block->normalEntry = &entry;
  cache.FinalizeBlock(*block, false, code_block);
  cache.InvalidateICacheLine(0x1014);
  CHECK_EQ(cache.GetBlockCount(), size_t{0});

  // Invalidating the target of a link unlinks the source, which can be linked again.
  PPCAnalyst::CodeBlock source_code;
  source_code.m_physical_addresses.insert(0x2000, 0x2004);
  JitBlock* target = cache.AllocateBlock(0x1010);
  target->normalEntry = &entry;
  cache.FinalizeBlock(*target, true, code_block);
  JitBlock* source = cache.AllocateBlock(0x2000);
  source->normalEntry = &entry;
  source->linkData.push_back({});
  source->linkData[0].exitAddress = 0x1010;
  cache.FinalizeBlock(*source, true, source_code);
  CHECK_EQ(cache.links.size(), size_t{1});
  CHECK_EQ(source->linkData[0].linkStatus, true);
  cache.InvalidateICache(0x1010, 4, false);
  CHECK_EQ(cache.links.size(), size_t{2});
  CHECK_EQ(cache.links.back().first, 0x1010u);
  CHECK_EQ(cache.links.back().second == nullptr, true);
  CHECK_EQ(source->linkData[0].linkStatus, false);

  // Clear drops what is left.
  block = cache.AllocateBlock(0x1010);
  block->normalEntry = &entry;
  cache.FinalizeBlock(*block, false, code_block);
  jit.ClearCache();
  CHECK_EQ(cache.GetBlockCount(), size_t{0});
  CHECK_EQ(cache.Dispatch() == nullptr, true);
}
}  // namespace

int main()
{
  TestBlockCache();
  if (s_failures != 0)
  {
    std::fprintf(stderr, "%d check(s) failed\n", s_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}

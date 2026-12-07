// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/JitCommon/JitCache.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <utility>

#include "Common/Align.h"
#include "Common/CommonTypes.h"
#include "Core/PowerPC/Gekko.h"
#include "Core/PowerPC/JitCommon/JitBase.h"
#include "Core/PowerPC/PowerPC.h"

#ifdef _WIN32
#include <windows.h>
#endif

bool JitBlock::OverlapsPhysicalRange(u32 address, u32 length) const
{
  return physical_addresses.overlaps(address, address + length);
}

JitBaseBlockCache::JitBaseBlockCache(JitBase& jit) : m_jit{jit}
{
}

JitBaseBlockCache::~JitBaseBlockCache() = default;

bool JitBaseBlockCache::Init()
{
  if (!valid_block.IsValid())
  {
    ERROR_LOG_FMT(DYNA_REC, "Failed to create valid_block");
    return false;
  }

  Clear();

  return true;
}

void JitBaseBlockCache::Shutdown()
{
}

// This clears the JIT cache. It's called from JitCache.cpp when the JIT cache
// is full and when saving and loading states.
void JitBaseBlockCache::Clear()
{
  m_jit.js.fifoWriteAddresses.Clear();
  m_jit.js.pairedQuantizeAddresses.Clear();
  m_jit.js.noSpeculativeConstantsAddresses.Clear();
  for (auto& e : block_map)
  {
    DestroyBlock(e.second);
  }
  block_map.clear();
  links_to.clear();
  block_range_map.clear();

  valid_block.Clear();
}

bool JitBaseBlockCache::Reset()
{
  Shutdown();
  return Init();
}

JitBlock** JitBaseBlockCache::GetFastBlockMapFallback()
{
  return m_fast_block_map_fallback.data();
}

JitBlock* JitBaseBlockCache::AllocateBlock(u32 em_address)
{
  // Guest addresses are never translated: the physical address is the effective one.
  const u32 physical_address = em_address;
  JitBlock& b = block_map.emplace(physical_address, JitBlock{})->second;
  b.effectiveAddress = em_address;
  b.physicalAddress = physical_address;
  b.feature_flags = m_jit.m_ppc_state.feature_flags;
  b.linkData.clear();
  b.fast_block_map_index = 0;
  return &b;
}

void JitBaseBlockCache::FinalizeBlock(JitBlock& block, bool block_link,
                                      const PPCAnalyst::CodeBlock& code_block)
{
  size_t index = FastLookupIndexForAddress(block.effectiveAddress);
  m_fast_block_map_fallback[index] = &block;
  block.fast_block_map_index = index;

  block.physical_addresses = code_block.m_physical_addresses;

  block.originalSize = code_block.m_num_instructions;

  for (auto [range_start, range_end] : block.physical_addresses)
  {
    valid_block.SetBits(range_start / VALID_BLOCK_CACHE_LINE_SIZE,
                        Common::DivideRoundingUp(range_end, VALID_BLOCK_CACHE_LINE_SIZE));

    for (u32 i = range_start & BLOCK_RANGE_MAP_MASK; i < range_end; i += BLOCK_RANGE_SIZE)
      block_range_map[i].insert(&block);
  }

  if (block_link)
  {
    for (const auto& e : block.linkData)
    {
      links_to[e.exitAddress].insert(&block);
    }

    LinkBlock(block);
  }
}

JitBlock* JitBaseBlockCache::GetBlockFromStartAddress(u32 addr, CPUEmuFeatureFlags feature_flags)
{
  auto iter = block_map.equal_range(addr);
  for (; iter.first != iter.second; iter.first++)
  {
    JitBlock& b = iter.first->second;
    if (b.effectiveAddress == addr && b.feature_flags == feature_flags)
      return &b;
  }

  return nullptr;
}

const u8* JitBaseBlockCache::Dispatch()
{
  const auto& ppc_state = m_jit.m_ppc_state;

  JitBlock* block = m_fast_block_map_fallback[FastLookupIndexForAddress(ppc_state.pc)];

  if (!block || block->effectiveAddress != ppc_state.pc ||
      block->feature_flags != ppc_state.feature_flags)
  {
    block = MoveBlockIntoFastCache(ppc_state.pc, ppc_state.feature_flags);
  }

  if (!block)
    return nullptr;

  return block->normalEntry;
}

void JitBaseBlockCache::InvalidateICacheLine(u32 address)
{
  const u32 cache_line_address = address & ~0x1f;
  InvalidateICacheInternal(cache_line_address, cache_line_address, 32, false);
}

void JitBaseBlockCache::InvalidateICache(u32 address, u32 length, bool forced)
{
  if (length > 0)
    InvalidateICacheInternal(address, address, length, forced);
}

void JitBaseBlockCache::InvalidateICacheInternal(u32 physical_address, u32 address, u32 length,
                                                 bool forced)
{
  // Optimization for the case of invalidating a single cache line, which is used by the dcb*
  // instructions. If the valid_block bit for that cacheline is not set, we can safely skip
  // the remaining invalidation logic.
  bool destroy_block = true;
  if (length == 32 && (physical_address & 0x1fu) == 0)
  {
    if (!valid_block.TestBit(physical_address / VALID_BLOCK_CACHE_LINE_SIZE))
      destroy_block = false;
    else
      valid_block.ClearBit(physical_address / VALID_BLOCK_CACHE_LINE_SIZE);
  }
  else if (length > 32)
  {
    // Even if we can't check the set for optimization, we still want to remove all fully covered
    // cache lines from the valid_block set so that later calls don't try to invalidate already
    // cleared regions.
    const u32 covered_block_start = (physical_address + 0x1f) / VALID_BLOCK_CACHE_LINE_SIZE;
    const u32 covered_block_end = (physical_address + length) / VALID_BLOCK_CACHE_LINE_SIZE;
    valid_block.ClearBits(covered_block_start, covered_block_end);
  }

  if (destroy_block)
  {
    // destroy JIT blocks
    ErasePhysicalRange(physical_address, length);

    // If the code was actually modified, we need to clear the relevant entries from the
    // FIFO write address cache, so we don't end up with FIFO checks in places they shouldn't
    // be (this can clobber flags, and thus break any optimization that relies on flags
    // being in the right place between instructions).
    if (!forced)
    {
      const size_t start_bit = address / sizeof(UGeckoInstruction);
      const size_t end_bit = (address + length) / sizeof(UGeckoInstruction);
      m_jit.js.fifoWriteAddresses.ClearBits(start_bit, end_bit);
      m_jit.js.pairedQuantizeAddresses.ClearBits(start_bit, end_bit);
      m_jit.js.noSpeculativeConstantsAddresses.ClearBits(start_bit, end_bit);
    }
  }
}

void JitBaseBlockCache::ErasePhysicalRange(u32 address, u32 length)
{
  // Iterate over all macro blocks which overlap the given range.
  auto start = block_range_map.lower_bound(address & BLOCK_RANGE_MAP_MASK);
  auto end = block_range_map.lower_bound(address + length);
  while (start != end)
  {
    // Iterate over all blocks in the macro block.
    auto iter = start->second.begin();
    while (iter != start->second.end())
    {
      JitBlock* block = *iter;
      if (block->OverlapsPhysicalRange(address, length))
      {
        // If the block overlaps, also remove all other occupied slots in the other macro blocks.
        // This will leak empty macro blocks, but they may be reused or cleared later on.
        for (auto [range_start, range_end] : block->physical_addresses)
        {
          DEBUG_ASSERT(range_start != range_end);
          for (u32 i = range_start & BLOCK_RANGE_MAP_MASK; i < range_end; i += BLOCK_RANGE_SIZE)
          {
            if (i != start->first)
              block_range_map[i].erase(block);
          }
        }

        // And remove the block.
        DestroyBlock(*block);
        auto block_map_iter = block_map.equal_range(block->physicalAddress);
        while (block_map_iter.first != block_map_iter.second)
        {
          if (&block_map_iter.first->second == block)
          {
            block_map.erase(block_map_iter.first);
            break;
          }
          block_map_iter.first++;
        }
        iter = start->second.erase(iter);
      }
      else
      {
        iter++;
      }
    }

    // If the macro block is empty, drop it.
    if (start->second.empty())
      start = block_range_map.erase(start);
    else
      start++;
  }
}

void JitBaseBlockCache::EraseSingleBlock(const JitBlock& block)
{
  const auto equal_range = block_map.equal_range(block.physicalAddress);
  const auto block_map_iter = std::ranges::find(equal_range.first, equal_range.second, &block,
                                                [](const auto& kv) { return &kv.second; });
  if (block_map_iter == equal_range.second) [[unlikely]]
    return;

  JitBlock& mutable_block = block_map_iter->second;

  for (auto [range_start, range_end] : mutable_block.physical_addresses)
  {
    for (u32 i = range_start & BLOCK_RANGE_MAP_MASK; i < range_end; i += BLOCK_RANGE_SIZE)
      block_range_map[i].erase(&mutable_block);
  }

  DestroyBlock(mutable_block);
  block_map.erase(block_map_iter);  // The original JitBlock reference is now dangling.
}

const u32* JitBaseBlockCache::GetBlockBitSet() const
{
  return valid_block.GetRawMemory();
}

void JitBaseBlockCache::WriteDestroyBlock(const JitBlock& block)
{
}

// Block linker
// Make sure to have as many blocks as possible compiled before calling this
// It's O(N), so it's fast :)
// Can be faster by doing a queue for blocks to link up, and only process those
// Should probably be done

void JitBaseBlockCache::LinkBlockExits(JitBlock& block)
{
  for (auto& e : block.linkData)
  {
    if (!e.linkStatus)
    {
      JitBlock* destinationBlock = GetBlockFromStartAddress(e.exitAddress, block.feature_flags);
      if (destinationBlock)
      {
        WriteLinkBlock(e, destinationBlock);
        e.linkStatus = true;
      }
    }
  }
}

void JitBaseBlockCache::LinkBlock(JitBlock& block)
{
  LinkBlockExits(block);
  const auto it = links_to.find(block.effectiveAddress);
  if (it == links_to.end())
    return;

  for (JitBlock* b2 : it->second)
  {
    if (block.feature_flags == b2->feature_flags)
      LinkBlockExits(*b2);
  }
}

void JitBaseBlockCache::UnlinkBlock(const JitBlock& block)
{
  // Unlink all exits of this block.
  for (auto& e : block.linkData)
  {
    WriteLinkBlock(e, nullptr);
  }

  // Unlink all exits of other blocks which points to this block
  const auto it = links_to.find(block.effectiveAddress);
  if (it == links_to.end())
    return;
  for (JitBlock* sourceBlock : it->second)
  {
    if (sourceBlock->feature_flags != block.feature_flags)
      continue;

    for (auto& e : sourceBlock->linkData)
    {
      if (e.exitAddress == block.effectiveAddress)
      {
        WriteLinkBlock(e, nullptr);
        e.linkStatus = false;
      }
    }
  }
}

void JitBaseBlockCache::DestroyBlock(JitBlock& block)
{
  if (m_fast_block_map_fallback[block.fast_block_map_index] == &block)
    m_fast_block_map_fallback[block.fast_block_map_index] = nullptr;

  UnlinkBlock(block);

  // Delete linking addresses
  for (const auto& e : block.linkData)
  {
    auto it = links_to.find(e.exitAddress);
    if (it == links_to.end())
      continue;
    it->second.erase(&block);
    if (it->second.empty())
      links_to.erase(it);
  }

  // Raise an signal if we are going to call this block again
  WriteDestroyBlock(block);
}

JitBlock* JitBaseBlockCache::MoveBlockIntoFastCache(u32 addr, CPUEmuFeatureFlags feature_flags)
{
  JitBlock* block = GetBlockFromStartAddress(addr, feature_flags);

  if (!block)
    return nullptr;

  // Drop old fast block map entry
  if (m_fast_block_map_fallback[block->fast_block_map_index] == block)
    m_fast_block_map_fallback[block->fast_block_map_index] = nullptr;

  // And create a new one
  size_t index = FastLookupIndexForAddress(addr);
  m_fast_block_map_fallback[index] = block;
  block->fast_block_map_index = index;

  return block;
}

size_t JitBaseBlockCache::FastLookupIndexForAddress(u32 address)
{
  return (address >> 2) & FAST_BLOCK_MAP_FALLBACK_MASK;
}

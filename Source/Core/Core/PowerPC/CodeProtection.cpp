// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CodeProtection.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <mutex>

#include <sys/mman.h>

#include "Core/PowerPC/CodeInvalidation.h"

namespace PowerPC
{
namespace
{
enum PageState : u32
{
  Unknown = 0,
  ReadOnly = 1,
  Writable = 2,
};

constexpr u32 PAGE_SHIFT = 12;
constexpr u32 STATE_BITS = 2;
constexpr u32 PAGES_PER_WORD = 32 / STATE_BITS;
constexpr u64 PAGE_COUNT = u64{1} << (32 - PAGE_SHIFT);

// 2 bits for each of the 1M pages: 256 KiB, all unknown. Readers use relaxed loads; writers hold
// CodeLock(), so two of them never lose each other's bits of a shared word, and a fork never lands
// in the middle of one.
std::array<std::atomic<u32>, PAGE_COUNT / PAGES_PER_WORD> s_pages;
}  // namespace

void ProtectCode(u32 address, u32 length, int prot)
{
  if (length == 0)
    return;

  const PageState state = (prot & PROT_WRITE) ? Writable : prot != PROT_NONE ? ReadOnly : Unknown;
  const u64 first = address >> PAGE_SHIFT;
  const u64 end = std::min(((u64{address} + length - 1) >> PAGE_SHIFT) + 1, PAGE_COUNT);

  std::lock_guard lock(CodeLock());
  for (u64 page = first; page < end; page++)
  {
    const u32 shift = (page % PAGES_PER_WORD) * STATE_BITS;
    std::atomic<u32>& word = s_pages[page / PAGES_PER_WORD];
    word.store((word.load(std::memory_order_relaxed) & ~(0x3u << shift)) | (state << shift),
               std::memory_order_relaxed);
  }
}

bool IsCodeReadOnly(u32 address)
{
  const u64 page = address >> PAGE_SHIFT;
  const u32 word = s_pages[page / PAGES_PER_WORD].load(std::memory_order_relaxed);
  return ((word >> ((page % PAGES_PER_WORD) * STATE_BITS)) & 0x3u) == ReadOnly;
}
}  // namespace PowerPC

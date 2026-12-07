// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/PowerPC/CodeInvalidation.h"

#include <mutex>
#include <thread>
#include <utility>

#include <pthread.h>

namespace PowerPC
{
namespace
{
struct Registry
{
  std::mutex mutex;
  // Each queue and the thread that made it; guarded by mutex
  std::vector<std::pair<InvalidationQueue*, std::thread::id>> queues;
};

// Never destroyed: a thread's context can outlive the static destructors of a process that exits
// while other threads run. The fork handlers use it directly, because a fork that runs while a
// thread is inside GetRegistry's first call must not wait for that call's initialisation guard.
Registry* s_registry;

Registry& GetRegistry()
{
  [[maybe_unused]] static const bool initialised = [] {
    s_registry = new Registry;
    // Like emu_dlsym32.c: a fork never lands in the middle of an append or a ProtectCode, and the
    // child does not inherit a lock that another thread held.
    pthread_atfork([] { s_registry->mutex.lock(); }, [] { s_registry->mutex.unlock(); },
                   [] {
                     // The child has only the forking thread, so the other queues' threads are gone
                     const std::thread::id self = std::this_thread::get_id();
                     std::erase_if(s_registry->queues,
                                   [self](const auto& entry) { return entry.second != self; });
                     s_registry->mutex.unlock();
                   });
    return true;
  }();
  return *s_registry;
}
}  // namespace

std::mutex& CodeLock()
{
  return GetRegistry().mutex;
}

InvalidationQueue::InvalidationQueue()
{
  std::lock_guard lock(CodeLock());
  GetRegistry().queues.emplace_back(this, std::this_thread::get_id());
}

InvalidationQueue::~InvalidationQueue()
{
  std::lock_guard lock(CodeLock());
  std::erase_if(GetRegistry().queues, [this](const auto& entry) { return entry.first == this; });
}

void InvalidationQueue::QueueForOthers(u32 address, u32 length)
{
  if (length == 0)
    return;
  std::lock_guard lock(CodeLock());
  for (const auto& [queue, owner] : GetRegistry().queues)
  {
    if (queue == this)
      continue;
    queue->m_ranges.push_back({address, length});
    queue->m_pending.store(true, std::memory_order_release);
  }
}

std::vector<CodeRange> InvalidationQueue::Take()
{
  std::lock_guard lock(CodeLock());
  m_pending.store(false, std::memory_order_relaxed);
  return std::exchange(m_ranges, {});
}

size_t InvalidationQueue::RegisteredCount()
{
  std::lock_guard lock(CodeLock());
  return GetRegistry().queues.size();
}
}  // namespace PowerPC

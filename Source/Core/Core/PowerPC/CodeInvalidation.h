// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <atomic>
#include <mutex>
#include <vector>

#include "Common/CommonTypes.h"

namespace PowerPC
{
// A guest range whose translated blocks are stale (plan section 3)
struct CodeRange
{
  u32 address;
  u32 length;
};

// The one lock of the process's code state: the registry of queues, every queue's ranges, and the
// table of read-only pages (CodeProtection.h). A single lock lets the fork handlers cover all of it.
std::mutex& CodeLock();

// One context's inbox of invalidations from other threads. Each context that translates code owns
// one, registered for the context's life. A context that invalidates a range applies it to its own
// cache directly and calls QueueForOthers; the owner of each other queue applies it at its next
// poll (a dispatcher, the downcount refill, isync).
//
// A fork's child keeps only the queues made by the forking thread, because the others' threads do
// not exist there.
class InvalidationQueue
{
public:
  InvalidationQueue();
  ~InvalidationQueue();
  InvalidationQueue(const InvalidationQueue&) = delete;
  InvalidationQueue& operator=(const InvalidationQueue&) = delete;

  // Appends the range to every other registered queue and sets its pending flag. The caller's
  // write of the new code must come first, and for a page that becomes writable ProtectCode must
  // come before this call, so that a queue drained at once does not translate it as read-only.
  void QueueForOthers(u32 address, u32 length);

  // The same for a caller that has no queue of its own (a thread that never ran guest code), so
  // every registered queue gets the range, and nothing is registered for the call.
  static void QueueForAll(u32 address, u32 length);

  // True if Take would return something. A cheap load for the owner's poll; the lock is taken only
  // when it is set.
  bool Pending() const { return m_pending.load(std::memory_order_relaxed); }
  // The flag Pending reads, for emitted code that tests it
  const std::atomic<bool>& Flag() const { return m_pending; }

  // Hands the owner the ranges queued since the last call and clears the flag. The owner applies
  // them to its cache outside the lock. A queue that its owner leaves undrained stays bounded: a
  // range that touches the last one is merged into it (a loop of icbi over a region is one entry),
  // and past MAX_RANGES entries the queue forgets them and Take returns the whole address space, in
  // two halves because a length is 32 bits.
  std::vector<CodeRange> Take();

  static constexpr size_t MAX_RANGES = 1024;

  // How many queues are registered in this process
  static size_t RegisteredCount();

private:
  static void Distribute(const InvalidationQueue* except, u32 address, u32 length);
  void Append(u32 address, u32 length);

  std::atomic<bool> m_pending{false};
  // Both guarded by CodeLock()
  std::vector<CodeRange> m_ranges;
  bool m_everything = false;  // more than MAX_RANGES were queued: Take returns everything
};
}  // namespace PowerPC

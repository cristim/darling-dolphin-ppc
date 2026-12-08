// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Checks the registry of invalidation queues (plan section 3): a queue gets the ranges that other
// queues' contexts invalidate, a context that ends leaves the registry, and a fork's child keeps only
// the queues of the thread that forked and never inherits a lock another thread held.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <thread>
#include <vector>

#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/CodeInvalidation.h"
#include "Core/PowerPC/CodeProtection.h"

namespace
{
using PowerPC::CodeRange;
using PowerPC::InvalidationQueue;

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

constexpr u32 ADDRESS = 0x1000;
constexpr u32 LENGTH = 0x20;

// Waits for `condition`, which another thread makes true; false if it does not within 10 seconds
template <typename Condition>
bool WaitFor(Condition condition)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!condition())
  {
    if (std::chrono::steady_clock::now() > deadline)
      return false;
    std::this_thread::yield();
  }
  return true;
}

// Runs `function` in a forked child and returns its result, or minus the signal that ended it. A
// child that waits for a lock no thread of it can release is ended by the alarm.
int RunInChild(const std::function<int()>& function)
{
  const pid_t pid = fork();
  if (pid == 0)
  {
    alarm(10);
    _exit(function());
  }
  int status = 0;
  CHECK_EQ(waitpid(pid, &status, 0), pid);
  return WIFSIGNALED(status) ? -WTERMSIG(status) : WEXITSTATUS(status);
}

// A queue gets the ranges of the others' invalidations, in order, and not its own
void TestQueueForOthers()
{
  const size_t baseline = InvalidationQueue::RegisteredCount();
  InvalidationQueue a;
  InvalidationQueue b;
  InvalidationQueue c;
  CHECK_EQ(InvalidationQueue::RegisteredCount(), baseline + 3);

  a.QueueForOthers(ADDRESS, LENGTH);
  a.QueueForOthers(0x2000, 0);  // an empty range queues nothing
  CHECK_EQ(a.Pending(), false);
  CHECK_EQ(b.Pending(), true);
  CHECK_EQ(c.Pending(), true);

  b.QueueForOthers(0x3000, 4);
  const std::vector<CodeRange> taken = c.Take();
  CHECK_EQ(taken.size(), size_t{2});
  if (taken.size() == 2)
  {
    CHECK_EQ(taken[0].address, ADDRESS);
    CHECK_EQ(taken[0].length, LENGTH);
    CHECK_EQ(taken[1].address, 0x3000u);
    CHECK_EQ(taken[1].length, 4u);
  }
  CHECK_EQ(c.Pending(), false);
  CHECK_EQ(c.Take().empty(), true);

  // What c took is gone for c only
  CHECK_EQ(b.Pending(), true);
  CHECK_EQ(a.Pending(), true);
  CHECK_EQ(a.Take().size(), size_t{1});
  CHECK_EQ(b.Take().size(), size_t{1});
}

// A caller without a queue reaches every registered queue, and registers nothing
void TestQueueForAll()
{
  const size_t baseline = InvalidationQueue::RegisteredCount();
  InvalidationQueue a;
  InvalidationQueue b;
  CHECK_EQ(InvalidationQueue::RegisteredCount(), baseline + 2);

  InvalidationQueue::QueueForAll(0x2000, 0);  // an empty range queues nothing
  CHECK_EQ(a.Pending(), false);
  CHECK_EQ(b.Pending(), false);

  InvalidationQueue::QueueForAll(ADDRESS, LENGTH);
  CHECK_EQ(InvalidationQueue::RegisteredCount(), baseline + 2);
  for (InvalidationQueue* queue : {&a, &b})
  {
    CHECK_EQ(queue->Pending(), true);
    const std::vector<CodeRange> taken = queue->Take();
    CHECK_EQ(taken.size(), size_t{1});
    if (taken.size() == 1)
    {
      CHECK_EQ(taken[0].address, ADDRESS);
      CHECK_EQ(taken[0].length, LENGTH);
    }
  }
}

// A queue its owner does not drain stays bounded: ranges that touch merge into one, and past
// MAX_RANGES separate ranges the queue holds the whole address space instead.
void TestQueueBounded()
{
  constexpr size_t MAX = InvalidationQueue::MAX_RANGES;
  InvalidationQueue a;
  InvalidationQueue b;

  // A loop of icbi over 10 MB is one range
  for (u32 i = 0; i < 0x50000; i++)
    a.QueueForOthers(0x100000 + i * 32, 32);
  std::vector<CodeRange> taken = b.Take();
  CHECK_EQ(taken.size(), size_t{1});
  if (taken.size() == 1)
  {
    CHECK_EQ(taken[0].address, 0x100000u);
    CHECK_EQ(taken[0].length, 0xa00000u);
  }

  // Overlapping ranges merge, a gap does not, and only the last entry is looked at
  a.QueueForOthers(0x1000, 0x20);
  a.QueueForOthers(0x1010, 0x20);
  a.QueueForOthers(0x1000, 4);
  a.QueueForOthers(0x2000, 0x20);
  a.QueueForOthers(0x1000, 0x20);
  taken = b.Take();
  CHECK_EQ(taken.size(), size_t{3});
  if (taken.size() == 3)
  {
    CHECK_EQ(taken[0].address == 0x1000 && taken[0].length == 0x30, true);
    CHECK_EQ(taken[1].address == 0x2000 && taken[1].length == 0x20, true);
    CHECK_EQ(taken[2].address == 0x1000 && taken[2].length == 0x20, true);
  }

  // Two halves of the address space make one range that a 32-bit length can hold
  a.QueueForOthers(0, 0x80000000);
  a.QueueForOthers(0x80000000, 0x80000000);
  taken = b.Take();
  CHECK_EQ(taken.size(), size_t{1});
  if (taken.size() == 1)
  {
    CHECK_EQ(taken[0].address, 0u);
    CHECK_EQ(taken[0].length, 0xffffffffu);
  }

  // MAX separate ranges are kept
  for (u32 i = 0; i < MAX; i++)
    a.QueueForOthers(0x10000 + i * 64, 32);
  CHECK_EQ(b.Take().size(), MAX);

  // One more makes the queue hold everything, in two halves, whatever follows until it is taken
  for (u32 i = 0; i <= MAX; i++)
    a.QueueForOthers(0x10000 + i * 64, 32);
  a.QueueForOthers(0x900000, 4);
  taken = b.Take();
  CHECK_EQ(taken.size(), size_t{2});
  if (taken.size() == 2)
  {
    CHECK_EQ(taken[0].address == 0 && taken[0].length == 0x80000000, true);
    CHECK_EQ(taken[1].address == 0x80000000 && taken[1].length == 0x80000000, true);
  }
  CHECK_EQ(b.Pending(), false);

  // and then it works as before
  a.QueueForOthers(0x1000, 0x20);
  CHECK_EQ(b.Take().size(), size_t{1});
}

// Threads that make a queue and end, while another thread invalidates: no queue stays registered
// and no invalidation reaches one that has gone.
void TestThreadsComeAndGo()
{
  constexpr int THREADS = 2000;
  const size_t baseline = InvalidationQueue::RegisteredCount();
  InvalidationQueue observer;
  std::atomic<bool> stop{false};
  std::thread invalidator([&] {
    InvalidationQueue mine;
    while (!stop.load(std::memory_order_relaxed))
    {
      mine.QueueForOthers(ADDRESS, LENGTH);
      std::this_thread::yield();
    }
  });
  // The loop below starts once the invalidator has queued its first range, so that the queues that
  // come and go overlap its appends: how many do is up to the scheduler.
  CHECK_EQ(WaitFor([&] { return observer.Pending(); }), true);

  std::atomic<int> bad_ranges{0};
  for (int i = 0; i < THREADS; i++)
  {
    std::thread worker([&] {
      InvalidationQueue queue;
      for (const CodeRange& range : queue.Take())
        bad_ranges += range.address != ADDRESS || range.length != LENGTH;
    });
    worker.join();
  }
  stop = true;
  invalidator.join();
  CHECK_EQ(bad_ranges.load(), 0);
  CHECK_EQ(InvalidationQueue::RegisteredCount(), baseline + 1);
}

// The child of a fork has only the forking thread: it keeps that thread's queues and drops the
// others, and invalidating there reaches the kept ones only.
void TestForkDropsOtherThreads()
{
  const size_t baseline = InvalidationQueue::RegisteredCount();
  InvalidationQueue mine;
  InvalidationQueue* theirs = nullptr;
  std::atomic<bool> registered{false};
  std::atomic<bool> release{false};
  std::thread other([&] {
    InvalidationQueue queue;
    theirs = &queue;
    registered = true;
    WaitFor([&] { return release.load(); });
  });
  CHECK_EQ(WaitFor([&] { return registered.load(); }), true);
  CHECK_EQ(InvalidationQueue::RegisteredCount(), baseline + 2);

  const int result = RunInChild([&] {
    if (InvalidationQueue::RegisteredCount() != baseline + 1)
      return 1;
    mine.QueueForOthers(ADDRESS, LENGTH);
    if (theirs->Pending())
      return 2;
    InvalidationQueue child_queue;
    mine.QueueForOthers(ADDRESS, LENGTH);
    if (child_queue.Take().size() != 1)
      return 3;
    PowerPC::ProtectCode(0x7000, 0x1000, PROT_READ);
    if (!PowerPC::IsCodeReadOnly(0x7000))
      return 4;
    PowerPC::ProtectCode(0x7000, 0x1000, PROT_NONE);
    return 0;
  });
  CHECK_EQ(result, 0);

  release = true;
  other.join();
  CHECK_EQ(InvalidationQueue::RegisteredCount(), baseline + 1);
}

// A fork while another thread is inside the registry's lock does not leave the child with that lock
// held. One thread keeps the lock busy (ProtectCode and QueueForOthers take it, for a long range),
// and each child does both. Whether a fork lands inside the lock is up to the scheduler, but with the
// lock busy for most of the time it does in nearly every run; a child without the fork handlers is
// then ended by its alarm.
void TestForkWhileLockBusy()
{
  constexpr int FORKS = 100;
  InvalidationQueue mine;
  std::atomic<bool> stop{false};
  std::thread busy([&] {
    InvalidationQueue queue;
    for (bool read_only = true; !stop.load(std::memory_order_relaxed); read_only = !read_only)
    {
      PowerPC::ProtectCode(0x100000, 0x400000, read_only ? PROT_READ : PROT_READ | PROT_WRITE);
      queue.QueueForOthers(ADDRESS, LENGTH);
    }
  });
  for (int i = 0; i < FORKS; i++)
  {
    const int result = RunInChild([&] {
      PowerPC::ProtectCode(0x200000, 0x1000, PROT_READ);
      mine.QueueForOthers(ADDRESS, LENGTH);
      return 0;
    });
    CHECK_EQ(result, 0);
    if (result != 0)
      break;
  }
  stop = true;
  busy.join();
  PowerPC::ProtectCode(0x100000, 0x400000, PROT_NONE);
  PowerPC::ProtectCode(0x200000, 0x1000, PROT_NONE);
}
}  // namespace

int main()
{
  TestQueueForOthers();
  TestQueueForAll();
  TestQueueBounded();
  TestThreadsComeAndGo();
  TestForkDropsOtherThreads();
  TestForkWhileLockBusy();
  if (s_failures != 0)
  {
    std::fprintf(stderr, "%d check(s) failed\n", s_failures);
    return 1;
  }
  std::puts("ok");
  return 0;
}

// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Differential test: runs random instruction streams from the same random initial state through
// the reference core (the interpreter) and a core under test, and compares what a guest can see
// when the stream ends. A new core plugs in with a Core subclass and one RunDiff call in main().
//
//   difftest [--seed S] [--streams N] [--max-len L]
//
// A failure prints its seed; `difftest --seed <it> --streams 1 --max-len L` replays it. Guest
// memory is a 64 KiB window at a fixed low address with the guest's base at 0, as in Darling: a
// stray guest address faults (DSI or ISI) instead of touching host memory.

#include <algorithm>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <sys/mman.h>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/Host.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PowerPC.h"

namespace
{
constexpr u32 WINDOW = 0x10000000;
constexpr u32 WINDOW_SIZE = 0x10000;
constexpr u32 CODE = WINDOW + 0x1000;
constexpr u32 DATA = WINDOW + 0x4000;
constexpr u32 MAX_LEN = (DATA - CODE) / 4 - 1;  // the stream and its sc fit before the data
constexpr u32 SC = 0x44000002;
constexpr u32 SPR_VRSAVE = 256;

unsigned long long ull(u64 value) { return value; }  // for printf's %llx

[[noreturn]] void Die(const char* message, const char* detail = "")
{
  std::fprintf(stderr, "difftest: %s%s%s%s\n", message, *detail ? " (" : "", detail, *detail ? ")" : "");
  std::exit(2);
}

enum class Outcome : u32
{
  None,
  SystemCall,  // reached the sc after the stream
  Exception,   // a program, alignment, DSI or ISI exception
};

// What the guest could see when the host was called, 
struct Snapshot
{
  u32 outcome = u32(Outcome::None);
  u32 sc_word = 0;
  u32 cr = 0;  // in PowerPC format, not the interpreter's internal one
  PowerPC::PowerPCState state;
  std::array<u8, WINDOW_SIZE> window{};
};

// Calls v(name, index, field) for every compared field, index being -1 for a scalar
template <class S, class V>
void VisitFields(S& s, V&& v)
{
  auto& st = s.state;
  v("outcome", -1, s.outcome);
  v("sc_word", -1, s.sc_word);
  v("cr", -1, s.cr);
  v("pc", -1, st.pc);
  v("npc", -1, st.npc);
  v("Exceptions", -1, st.Exceptions);
  v("msr", -1, st.msr.Hex);
  v("fpscr", -1, st.fpscr.Hex);
  v("xer_ca", -1, st.xer_ca);
  v("xer_so_ov", -1, st.xer_so_ov);
  v("xer_stringctrl", -1, st.xer_stringctrl);
  v("reserve", -1, st.reserve);
  v("reserve_address", -1, st.reserve_address);
  v("reserve_value", -1, st.reserve_value);
  for (int i = 0; i < 32; i++)
    v("gpr", i, st.gpr[i]);
  for (int i = 0; i < 32; i++)
    v("fpr", i, st.ps[i].ps0);
  for (int i = 0; i < 1024; i++)
    v("spr", i, st.spr[i]);
}

std::vector<u64> Values(const Snapshot& s)
{
  std::vector<u64> values;
  VisitFields(s, [&](const char*, int, const auto& field) { values.push_back(u64(field)); });
  return values;
}

std::string FieldName(const Snapshot& s, size_t index)
{
  std::string name;
  size_t i = 0;
  VisitFields(s, [&](const char* field_name, int field_index, const auto&) {
    if (i++ == index)
      name = field_index < 0 ? field_name : std::string(field_name) + "[" + std::to_string(field_index) + "]";
  });
  return name;
}

// The host of a run: snapshots the guest when it is called, which also stops the run
struct StreamHost final : PowerPC::Host
{
  explicit StreamHost(const u8* window) : window(window) {}

  void SystemCall(PowerPC::PowerPCState& state, u32 inst) override
  {
    Record(state, Outcome::SystemCall, inst);
  }

  void Exception(PowerPC::PowerPCState& state) override
  {
    Record(state, Outcome::Exception, 0);
    state.Exceptions = 0;
    state.npc = state.pc + 4;
  }

  u64 TimeBase() override { return 0x0000000123456789ull; }

  void Record(PowerPC::PowerPCState& state, Outcome outcome, u32 sc_word)
  {
    snapshot = std::make_unique<Snapshot>();
    snapshot->outcome = u32(outcome);
    snapshot->sc_word = sc_word;
    std::memcpy(static_cast<void*>(&snapshot->state), &state, sizeof(state));  // BitFields do not copy
    snapshot->cr = state.cr.Get();
    std::memcpy(snapshot->window.data(), window, WINDOW_SIZE);
    stop();
  }

  const u8* window;
  std::function<void()> stop;  // set by the core: ends its Run
  std::unique_ptr<Snapshot> snapshot;
};

// A core under test. Run executes from state.pc until the host stops it.
struct Core
{
  virtual ~Core() = default;
  virtual const char* Name() const = 0;
  virtual void Run(PowerPC::PowerPCState& state, PowerPC::MMU& mmu, StreamHost& host) = 0;
};

struct InterpreterCore : Core
{
  const char* Name() const override { return "interpreter"; }
  void Run(PowerPC::PowerPCState& state, PowerPC::MMU& mmu, StreamHost& host) override
  {
    Interpreter interpreter(state, mmu, host);
    host.stop = [&] { interpreter.Stop(); };
    interpreter.Run();
  }
};

void OnHostFault(int sig, siginfo_t* info, void*)
{
  if (!Interpreter::HandleHostFault(info->si_addr))
    std::signal(sig, SIG_DFL);  // not the guest's: the fault happens again and ends the test
}

void Install(int sig, void (*handler)(int, siginfo_t*, void*), int flags)
{
  struct sigaction action = {};
  action.sa_sigaction = handler;
  action.sa_flags = SA_SIGINFO | flags;
  sigemptyset(&action.sa_mask);
  if (sigaction(sig, &action, nullptr) != 0)
    Die("sigaction failed", std::strerror(errno));
}

// Maps the guest's window, and aborts unless it is the only thing mapped below 4 GiB, so that a
// guest address outside it can only fault
u8* MapWindow()
{
  void* window = mmap(reinterpret_cast<void*>(WINDOW), WINDOW_SIZE, PROT_READ | PROT_WRITE,
                      MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
  if (window != reinterpret_cast<void*>(WINDOW))
    Die("cannot map the guest window at its fixed address", std::strerror(errno));
  FILE* maps = std::fopen("/proc/self/maps", "r");
  if (!maps)
    Die("cannot read /proc/self/maps", std::strerror(errno));
  char line[512];
  while (std::fgets(line, sizeof(line), maps))
  {
    const u64 start = std::strtoull(line, nullptr, 16);
    if (start < (1ull << 32) && start != WINDOW)
      Die("the low 4 GiB are not empty, and guest memory needs them", line);
  }
  std::fclose(maps);
  return static_cast<u8*>(window);
}

u32 PickU32(std::mt19937_64& rng)
{
  static constexpr u32 edges[] = {0, ~0u, 0x80000000u, 0x7fffffffu, 1, 0xffff, 0x8000};
  return rng() % 3 == 0 ? edges[rng() % std::size(edges)] : u32(rng());
}

u64 PickDouble(std::mt19937_64& rng)
{
  const u64 sign = rng() & 1 ? 1ull << 63 : 0;
  switch (rng() % 8)
  {
  case 0: return sign;  // +-0
  case 1: return sign | 0x7ff0000000000000ull;  // +-Inf
  case 2: return sign | 0x7ff8000000000000ull | (rng() & 0x7ffffffffffffull);  // quiet NaN
  case 3: return sign | 0x7ff0000000000000ull | ((rng() & 0x7ffffffffffffull) | 1);  // signaling NaN
  case 4: return sign | ((rng() & 0xfffffffffffffull) | 1);  // denormal
  case 5: return sign | 0x3ff0000000000000ull;  // +-1
  default: return rng();
  }
}

void InitState(u64 seed, PowerPC::PowerPCState& state, PowerPC::MMU& mmu)
{
  std::mt19937_64 rng(seed ^ 0x5851f42d4c957f2dull);
  for (u32& r : state.gpr)
    r = PickU32(rng);
  for (auto& f : state.ps)
    f.ps0 = PickDouble(rng);
  state.cr.Set(u32(rng()));
  state.xer_ca = rng() & 1;
  state.xer_so_ov = rng() & 3;
  state.xer_stringctrl = rng() & 0xff7f;
  state.spr[SPR_LR] = PickU32(rng);
  state.spr[SPR_CTR] = PickU32(rng);
  state.spr[SPR_VRSAVE] = u32(rng());
  state.spr[SPR_SPRG3] = u32(rng());
  // The bits a program can set: not VX and FEX, which are computed, nor the reserved bit
  state.fpscr = u32(rng()) & 0x9ffff7ff;
  state.reserve = rng() & 1;
  state.reserve_address = DATA + (rng() % 0x1000) * 4;
  state.reserve_value = u32(rng());
  state.msr.PR = 1;
  state.msr.FP = 1;
  state.pc = CODE;
  for (u32 i = 0; i < WINDOW_SIZE; i += 8)
    mmu.Write<u64>(rng(), WINDOW + i);
}

using Generator = u32 (*)(std::mt19937_64&);

// Placeholder: only enough instruction kinds to exercise the harness
u32 GeneratePlaceholder(std::mt19937_64& rng)
{
  const u32 rd = rng() % 32, ra = rng() % 32, rb = rng() % 32, imm = rng() & 0xffff, rc = rng() & 1;
  switch (rng() % 5)
  {
  case 0: return (14u << 26) | (rd << 21) | (ra << 16) | imm;  // addi
  case 1: return (24u << 26) | (rd << 21) | (ra << 16) | imm;  // ori
  case 2:  // rlwinm
    return (21u << 26) | (rd << 21) | (ra << 16) | ((rng() % 32) << 11) | ((rng() % 32) << 6) |
           ((rng() % 32) << 1) | rc;
  case 3:  // add
    return (31u << 26) | (rd << 21) | (ra << 16) | (rb << 11) | ((rng() & 1) << 10) | (266 << 1) | rc;
  default: return (31u << 26) | ((rng() % 8) << 23) | (ra << 16) | (rb << 11);  // cmpw
  }
}

std::vector<u32> MakeStream(u64 seed, u32 max_len, Generator generator)
{
  std::mt19937_64 rng(seed);
  std::vector<u32> stream(1 + rng() % max_len);
  for (u32& word : stream)
    word = generator(rng);
  return stream;
}

std::unique_ptr<Snapshot> RunStream(Core& core, u64 seed, const std::vector<u32>& stream)
{
  PowerPC::PowerPCState state;
  PowerPC::MMU mmu(uintptr_t{0});
  StreamHost host(reinterpret_cast<const u8*>(WINDOW));
  InitState(seed, state, mmu);
  for (size_t i = 0; i < stream.size(); i++)
    mmu.Write<u32>(stream[i], CODE + u32(i) * 4);
  mmu.Write<u32>(SC, CODE + u32(stream.size()) * 4);
  core.Run(state, mmu, host);
  if (!host.snapshot)
    Die("a core returned without a snapshot", core.Name());
  return std::move(host.snapshot);
}

bool Equal(const Snapshot& a, const Snapshot& b) { return Values(a) == Values(b) && a.window == b.window; }

u64 Hash(const u8* bytes, size_t size)  // FNV-1a
{
  u64 hash = 0xcbf29ce484222325ull;
  while (size--)
    hash = (hash ^ *bytes++) * 0x100000001b3ull;
  return hash;
}

void Report(const Core& test, u64 seed, u32 max_len, const std::vector<u32>& stream,
            const Snapshot& expected, const Snapshot& actual)
{
  std::printf("MISMATCH: %s differs from the interpreter\n  seed: 0x%llx\n  replay: difftest --seed "
              "0x%llx --streams 1 --max-len %u\n  stream:",
              test.Name(), ull(seed), ull(seed), max_len);
  for (const u32 word : stream)
    std::printf(" %08x", word);
  std::printf("\n");
  const auto e = Values(expected), a = Values(actual);
  for (size_t i = 0; i < e.size(); i++)
  {
    if (e[i] != a[i])
      std::printf("  %s: expected 0x%llx actual 0x%llx\n", FieldName(expected, i).c_str(), ull(e[i]),
                  ull(a[i]));
  }
  if (expected.window != actual.window)
  {
    const size_t at =
        std::mismatch(expected.window.begin(), expected.window.end(), actual.window.begin()).first -
        expected.window.begin();
    std::printf("  memory: hash expected 0x%llx actual 0x%llx; first difference at 0x%x: "
                "expected 0x%02x actual 0x%02x\n",
                ull(Hash(expected.window.data(), WINDOW_SIZE)),
                ull(Hash(actual.window.data(), WINDOW_SIZE)), WINDOW + u32(at), expected.window[at],
                actual.window[at]);
  }
}

// Returns how many streams differed, and prints the first `max_reports` of them
u64 RunDiff(Core& reference, Core& test, u64 first_seed, u64 streams, u32 max_len,
            Generator generator, u64 max_reports)
{
  u64 mismatches = 0;
  for (u64 i = 0; i < streams; i++)
  {
    // Stream 0 uses first_seed itself, so `--seed <printed seed> --streams 1` replays a failure
    const u64 seed = first_seed + i * 0x9e3779b97f4a7c15ull;
    const auto stream = MakeStream(seed, max_len, generator);
    const auto expected = RunStream(reference, seed, stream);
    const auto actual = RunStream(test, seed, stream);
    if (Equal(*expected, *actual))
      continue;
    if (mismatches++ < max_reports)
      Report(test, seed, max_len, stream, *expected, *actual);
  }
  return mismatches;
}
}  // namespace

int main(int argc, char** argv)
{
  u64 seed = std::random_device{}() | u64(std::random_device{}()) << 32;
  u64 streams = 20000;
  u32 max_len = 64;
  for (int i = 1; i < argc; i++)
  {
    const std::string arg = argv[i];
    if (arg == "--seed" && i + 1 < argc)
      seed = std::strtoull(argv[++i], nullptr, 0);
    else if (arg == "--streams" && i + 1 < argc)
      streams = std::strtoull(argv[++i], nullptr, 0);
    else if (arg == "--max-len" && i + 1 < argc)
      max_len = std::strtoul(argv[++i], nullptr, 0);
    else
      Die("usage: difftest [--seed S] [--streams N] [--max-len L]");
  }

  Install(SIGSEGV, OnHostFault, SA_NODEFER);
  Install(SIGBUS, OnHostFault, SA_NODEFER);
  MapWindow();
  InterpreterCore reference;
  std::printf("difftest: seed 0x%llx, %llu streams of 1 to %u instructions\n", ull(seed),
              ull(streams), max_len);
  InterpreterCore interpreter;  // until another core exists, the interpreter is its own test
  const u64 mismatches = RunDiff(reference, interpreter, seed, streams, max_len, GeneratePlaceholder, 5);
  std::printf("%s: %llu of %llu streams differ\n", interpreter.Name(), ull(mismatches), ull(streams));
  return mismatches == 0 ? 0 : 1;
}

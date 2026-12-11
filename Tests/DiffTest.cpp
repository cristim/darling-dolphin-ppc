// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

// Differential test: runs random instruction streams from the same random initial state through
// the reference core (the interpreter) and a core under test, and compares what a guest can see
// when the stream ends. A new core plugs in with a Core subclass and one RunDiff call in main().
//
//   difftest [--core C] [--group G] [--edge] [--reuse P] [--seed S] [--streams N]
//            [--max-len L] [--budget N] [--reports N] [--interpreted-hits N] [--self-test]
//
// --group picks the instruction generator, and --edge runs the group's list of targeted cases
// instead of random streams. --core picks the core under test: interpreter (the default, which
// then only tests the harness), cached or, on aarch64 and x86_64, jit. A failure prints a replay line with its group and seed. Guest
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
#include <type_traits>
#include <vector>

#include <sys/mman.h>
#include <unistd.h>

#include "Common/CommonTypes.h"
#include "DiffGroups.h"
#include "Core/PowerPC/CPUContext.h"
#include "Core/PowerPC/Host.h"
#include "Core/PowerPC/HostFault.h"
#include "Core/PowerPC/Interpreter/Interpreter.h"
#include "Core/PowerPC/JitCommon/JitBase.h"
#include "Core/PowerPC/MMU.h"
#include "Core/PowerPC/PowerPC.h"

namespace
{
constexpr u32 WINDOW = WINDOW_ADDRESS;
constexpr u32 CODE = CODE_ADDRESS;
constexpr u32 DATA = DATA_ADDRESS;
constexpr u32 MAX_LEN = (DATA - CODE) / 4 - 1;  // the stream and its sc fit before the data
constexpr u32 SC = 0x44000002;
constexpr u32 SPR_VRSAVE = 256;

// How many instructions a stream may run before a core stops it
int g_budget = 10000;
// How often the jit interprets a block's start before it translates it: 0, so that the streams test
// the translated code, unless --interpreted-hits says otherwise
u32 g_interpreted_hits = 0;

#if defined(_M_ARM_64) || defined(_M_X86_64)
constexpr bool HAS_JIT = true;
#else
constexpr bool HAS_JIT = false;  // there is no JIT core for this host
#endif
unsigned long long ull(u64 value) { return value; }  // for printf's %llx

[[noreturn]] void Die(const char* message, const char* detail = "")
{
  std::fprintf(stderr, "difftest: %s%s%s%s\n", message, *detail ? " (" : "", detail, *detail ? ")" : "");
  std::exit(2);
}

bool g_compare_ps1 = false;

enum class Outcome : u32
{
  None,
  SystemCall,  // reached the sc after the stream
  Exception,   // a program, alignment, DSI or ISI exception
  Budget,      // still running when the instruction budget ran out
};

// What the guest could see when the host was called, or nothing if the budget ran out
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
  if (g_compare_ps1)
  {
    for (int i = 0; i < 32; i++)
      v("fpr_ps1", i, st.ps[i].ps1);
  }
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

// The host of a run: snapshots the guest when it is called and stops the run
struct StreamHost final : PowerPC::Host
{
  explicit StreamHost(const u8* window) : window(window) {}

  void SystemCall(PowerPC::PowerPCState& state, u32 inst) override
  {
    Record(state, Outcome::SystemCall, inst);
    stop();
  }

  void Exception(PowerPC::PowerPCState& state) override
  {
    Record(state, Outcome::Exception, 0);
    state.Exceptions = 0;
    state.npc = state.pc + 4;
    stop();
  }

  u64 TimeBase() override { return 0x0000000123456789ull; }

  void Record(PowerPC::PowerPCState& state, Outcome outcome, u32 sc_word)
  {
    snapshot = std::make_unique<Snapshot>();
    snapshot->outcome = u32(outcome);
    snapshot->sc_word = sc_word;
    // A core that counts blocks stops a little past the budget, so the guest's state is not compared
    if (outcome != Outcome::Budget)
    {
      std::memcpy(static_cast<void*>(&snapshot->state), &state, sizeof(state));  // BitFields do not copy
      snapshot->cr = state.cr.Get();
      std::memcpy(snapshot->window.data(), window, WINDOW_SIZE);
    }
  }

  const u8* window;
  std::function<void()> stop;  // set by the core: ends its Run
  std::unique_ptr<Snapshot> snapshot;
};

// A core under test. Run executes from state.pc until the host stops it, or until g_budget
// instructions have run, when it calls host.Record(state, Outcome::Budget, 0).
struct Core
{
  virtual ~Core() = default;
  virtual const char* Name() const = 0;
  virtual const char* ReplayFlags() const { return ""; }  // for the replay line of a report
  virtual void Run(PowerPC::PowerPCState& state, PowerPC::MMU& mmu, StreamHost& host) = 0;
};

struct InterpreterCore : Core
{
  const char* Name() const override { return "interpreter"; }
  void Run(PowerPC::PowerPCState& state, PowerPC::MMU& mmu, StreamHost& host) override
  {
    Interpreter interpreter(state, mmu, host);
    host.stop = [&] { interpreter.Stop(); };
    if (interpreter.Run(g_budget) == PowerPC::RunEnd::Budget)
      host.Record(state, Outcome::Budget, 0);
  }
};

// A block-based core (the cached interpreter or the JIT), on one context for all streams: each
// stream's code is new, so the code area's blocks are dropped before it, and the registers it
// starts from are copied in.
struct BlockCore final : Core
{
  BlockCore(PowerPC::CoreType type, const char* name, const char* replay_flags)
      : type(type), name(name), replay_flags(replay_flags)
  {
  }
  const char* Name() const override { return name; }
  const char* ReplayFlags() const override { return replay_flags; }
  void Run(PowerPC::PowerPCState& state, PowerPC::MMU& mmu, StreamHost& host) override
  {
    if (!context)
    {
      context = std::make_unique<PowerPC::CPUContext>(mmu.GetBase(), type);
      if (!context->SetInterpretedHits(g_interpreted_hits))
        Die("--interpreted-hits is out of range");
    }
    PowerPC::PowerPCState& own = context->GetPPCState();
    u8* const mem_ptr = own.mem_ptr;
    std::memcpy(static_cast<void*>(&own), &state, sizeof(state));
    own.mem_ptr = mem_ptr;
    context->InvalidateCode(CODE, MAX_LEN * 4 + 8);
    host.stop = [&] { context->Stop(); };
    if (context->Run(host, g_budget) == PowerPC::RunEnd::Budget)
      host.Record(own, Outcome::Budget, 0);
  }

  const PowerPC::CoreType type;
  const char* const name;
  const char* const replay_flags;
  std::unique_ptr<PowerPC::CPUContext> context;
};

template <class T>
void Flip(T& field, u64 r)
{
  if constexpr (std::is_same_v<T, bool>)
    field = !field;
  else
    field = T(field ^ (T(1) << (r % (8 * sizeof(T)))));
}

// Self-test only: the interpreter, then one corruption of what it recorded. The targets are listed
// here by hand, not with VisitFields, so that a comparison deleted from VisitFields goes undetected.
// Target i % size() is corrupted in the i-th run, and the bit is picked from the initial state.
struct CorruptingCore final : InterpreterCore
{
  using Corruption = std::function<void(Snapshot&, u64)>;
#define CORRUPT(field) targets.push_back([=](Snapshot& s, u64 r) { Flip(s.field, r); })
  CorruptingCore()
  {
    size_t i = 0;
    CORRUPT(outcome);
    CORRUPT(sc_word);
    CORRUPT(cr);
    CORRUPT(state.pc);
    CORRUPT(state.npc);
    CORRUPT(state.Exceptions);
    CORRUPT(state.msr.Hex);
    CORRUPT(state.fpscr.Hex);
    CORRUPT(state.xer_ca);
    CORRUPT(state.xer_so_ov);
    CORRUPT(state.xer_stringctrl);
    CORRUPT(state.reserve);
    CORRUPT(state.reserve_address);
    CORRUPT(state.reserve_value);
    for (i = 0; i < 32; i++)
    {
      CORRUPT(state.gpr[i]);
      CORRUPT(state.ps[i].ps0);
    }
    for (i = 0; i < 1024; i++)
      CORRUPT(state.spr[i]);
    targets.push_back([](Snapshot& s, u64 r) { s.window[r % WINDOW_SIZE] ^= u8(1 << (r >> 32) % 8); });
  }
#undef CORRUPT

  // The corrupted field is picked by run index, so a replay by seed is not exact
  const char* Name() const override { return "corrupting (field picked by run index, not by seed)"; }
  const char* ReplayFlags() const override { return "--self-test "; }
  void Run(PowerPC::PowerPCState& state, PowerPC::MMU& mmu, StreamHost& host) override
  {
    std::mt19937_64 rng(state.gpr[0] | u64(state.gpr[1]) << 32);
    InterpreterCore::Run(state, mmu, host);
    targets[runs++ % targets.size()](*host.snapshot, rng());
  }

  std::vector<Corruption> targets;
  u64 runs = 0;
};

void OnHostFault(int sig, siginfo_t* info, void* context)
{
  if (!PowerPC::HandleHostFault(info->si_addr, context))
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
  if (u64(sysconf(_SC_PAGESIZE)) > DATA - WINDOW)
    Die("the host page is larger than the code area, so the code cannot be made read-only");
  return static_cast<u8*>(window);
}

// A store into its own code would run differently on a core that caches blocks, so the code is
// read-only while a stream runs: such a store is a DSI on every core
void SetCodeProtection(int prot)
{
  if (mprotect(reinterpret_cast<void*>(WINDOW), DATA - WINDOW, prot) != 0)
    Die("cannot change the protection of the code pages", std::strerror(errno));
}

u32 PickU32(std::mt19937_64& rng)
{
  static constexpr u32 edges[] = {0,      ~0u,        0x80000000u, 0x7fffffffu, 1,
                                  0xffff, 0x8000,     0xffff8000u, 0xfffffffeu, 0x80000001u,
                                  31,     32,         63,          0x10000};
  return rng() % 3 == 0 ? edges[rng() % std::size(edges)] : u32(rng());
}

u64 PickDouble(std::mt19937_64& rng)
{
  const u64 sign = rng() & 1 ? 1ull << 63 : 0;
  switch (rng() % 10)
  {
  case 8:  // normal double well inside the single range
    return sign | (u64(1023 - 100 + rng() % 200) << 52) | (rng() & 0xfffffffffffffull);
  case 9:  // value a single can hold, exponent biased toward the single range edges
  {
    const u64 exponent = rng() % 2 ? 1023 - 126 + rng() % 4 : 1023 + 123 + rng() % 4;
    return sign | (exponent << 52) | ((rng() & 0x7fffffull) << 29);
  }
  case 0: return sign;  // +-0
  case 1: return sign | 0x7ff0000000000000ull;  // +-Inf
  case 2: return sign | 0x7ff8000000000000ull | (rng() & 0x7ffffffffffffull);  // quiet NaN
  case 3: return sign | 0x7ff0000000000000ull | ((rng() & 0x7ffffffffffffull) | 1);  // signaling NaN
  case 4: return sign | ((rng() & 0xfffffffffffffull) | 1);  // denormal
  case 5: return sign | 0x3ff0000000000000ull;  // +-1
  default: return rng();
  }
}

void InitState(u64 seed, const Case& test_case, PowerPC::PowerPCState& state, PowerPC::MMU& mmu)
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
  for (const auto& [reg, value] : test_case.gprs)
    state.gpr[reg] = value;
  for (const auto& [reg, value] : test_case.fprs)
    state.ps[reg].SetPS0(value);
  if (test_case.preset_xer)
  {
    state.xer_ca = test_case.xer_ca;
    state.xer_so_ov = test_case.xer_so_ov;
  }
  if (test_case.preset_fpscr)
    state.fpscr = test_case.fpscr;
}

// Placeholder: only enough instruction kinds to exercise the harness
u32 PlaceholderWord(std::mt19937_64& rng)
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

std::vector<u32> GeneratePlaceholder(std::mt19937_64& rng, u32 length, const GenOptions&)
{
  std::vector<u32> stream(length);
  for (u32& word : stream)
    word = PlaceholderWord(rng);
  return stream;
}

const Group PLACEHOLDER_GROUP = {"placeholder", GeneratePlaceholder, nullptr, true};
const Group* const GROUPS[] = {&PLACEHOLDER_GROUP, &INT_GROUP, &BRANCH_GROUP, &LOAD_STORE_GROUP,
                                 &SYSREG_GROUP, &FP_GROUP, &FP_ARITH_GROUP, &FP_CONV_GROUP,
                                 &FP_SCR_GROUP};
constexpr const char* DEFAULT_GROUP = "int";

const Group* FindGroup(const std::string& name)
{
  for (const Group* group : GROUPS)
  {
    if (name == group->name)
      return group;
  }
  return nullptr;
}

// Where the cases of a run come from: random streams of a group, or its list of targeted cases
struct CaseSource
{
  const Group& group;
  GenOptions options;
  u32 max_len;
  const std::vector<Case>* edge_cases;  // null for random streams
  u64 first_seed;

  Case Get(u64 index, u64 seed) const
  {
    if (edge_cases)
      return (*edge_cases)[index];
    std::mt19937_64 rng(seed);
    Case test_case;
    test_case.stream = group.generate(rng, 1 + rng() % max_len, options);
    if (group.preset_fprs)
      test_case.fprs = group.preset_fprs(rng);
    return test_case;
  }

  std::string Replay(const Core& test, u64 seed) const
  {
    char line[256];
    if (edge_cases)
      std::snprintf(line, sizeof(line), "difftest %s--group %s --edge --seed 0x%llx --budget %d",
                    test.ReplayFlags(), group.name, ull(first_seed), g_budget);
    else
      std::snprintf(line, sizeof(line),
                    "difftest %s--group %s --reuse %u --seed 0x%llx --streams 1 --max-len %u "
                    "--budget %d",
                    test.ReplayFlags(), group.name, options.reuse_percent, ull(seed), max_len,
                    g_budget);
    return line;
  }
};

std::unique_ptr<Snapshot> RunStream(Core& core, u64 seed, const Case& test_case)
{
  PowerPC::PowerPCState state;
  PowerPC::MMU mmu(uintptr_t{0}, state);
  StreamHost host(reinterpret_cast<const u8*>(WINDOW));
  SetCodeProtection(PROT_READ | PROT_WRITE);
  InitState(seed, test_case, state, mmu);
  const auto& stream = test_case.stream;
  for (size_t i = 0; i < stream.size(); i++)
    mmu.Write<u32>(stream[i], CODE + u32(i) * 4);
  mmu.Write<u32>(SC, CODE + u32(stream.size()) * 4);
  SetCodeProtection(PROT_READ);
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

void Report(const Core& test, const CaseSource& source, u64 seed, const Case& test_case,
            const Snapshot& expected, const Snapshot& actual)
{
  std::printf("MISMATCH: %s differs from the interpreter%s%s\n  replay: %s\n  stream:",
              test.Name(), test_case.name.empty() ? "" : "\n  case: ", test_case.name.c_str(),
              source.Replay(test, seed).c_str());
  for (const u32 word : test_case.stream)
    std::printf(" %08x", word);
  std::printf("\n");
  for (const auto& [reg, value] : test_case.gprs)
    std::printf("  preset: r%u = 0x%08x\n", reg, value);
  for (const auto& [reg, value] : test_case.fprs)
    std::printf("  preset: f%u = 0x%016llx\n", reg, ull(value));
  if (test_case.preset_xer)
    std::printf("  preset: xer ca %u so/ov %u\n", test_case.xer_ca, test_case.xer_so_ov);
  if (test_case.preset_fpscr)
    std::printf("  preset: fpscr = 0x%08x\n", test_case.fpscr);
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
u64 RunDiff(Core& reference, Core& test, u64 first_seed, u64 streams, const CaseSource& source,
            u64 max_reports, u64* exception_endings = nullptr)
{
  u64 mismatches = 0;
  for (u64 i = 0; i < streams; i++)
  {
    // Random streams: stream 0 uses first_seed itself, so the replay line's `--seed S --streams 1`
    // reruns a failure
    const u64 seed = first_seed + i * 0x9e3779b97f4a7c15ull;
    const Case test_case = source.Get(i, seed);
    const auto expected = RunStream(reference, seed, test_case);
    const auto actual = RunStream(test, seed, test_case);
    if (exception_endings && expected->outcome == u32(Outcome::Exception))
      ++*exception_endings;
    const bool reference_timed_out = expected->outcome == u32(Outcome::Budget);
    const bool test_timed_out = actual->outcome == u32(Outcome::Budget);
    // A group that claims its streams reach the sc has emitted what the interpreter rejects
    const bool missed_sc = source.group.reaches_sc && expected->outcome != u32(Outcome::SystemCall);
    // A generated stream that hits the budget is a runaway, whichever core it is: the budget is
    // not a way for a stream to end
    if (!missed_sc && !reference_timed_out && !test_timed_out && Equal(*expected, *actual))
      continue;
    if (mismatches++ >= max_reports)
      continue;
    if (missed_sc)
    {
      std::printf("FAIL: the reference did not reach the stream's sc (outcome %u)\n"
                  "  replay: %s\n  stream:",
                  expected->outcome, source.Replay(reference, seed).c_str());
      for (const u32 word : test_case.stream)
        std::printf(" %08x", word);
      std::printf("\n");
    }
    else if (reference_timed_out && test_timed_out)
      std::printf("FAIL: both cores ran out of the budget of %d instructions (a runaway stream)\n"
                  "  replay: %s\n",
                  g_budget, source.Replay(test, seed).c_str());
    else if (reference_timed_out || test_timed_out)
      std::printf("FAIL: only %s ran out of the budget of %d instructions\n  replay: %s\n",
                  reference_timed_out ? reference.Name() : test.Name(), g_budget,
                  source.Replay(test, seed).c_str());
    else
      Report(test, source, seed, test_case, *expected, *actual);
  }
  return mismatches;
}

// The harness relies on a DSI, an ISI and the budget ending a stream and being recorded, on the
// core under test too; an address far outside the window must fault, not reach the host
bool CheckEndings(Core& core)
{
  const u32 lis_r3_8000 = (15u << 26) | (3 << 21) | 0x8000;
  const u32 lwz_r4 = (32u << 26) | (4 << 21) | (3 << 16);
  const u32 stw_r4 = (36u << 26) | (4 << 21) | (3 << 16) | 4;
  const u32 b_far = (18u << 26) | 0x1000000;
  const u32 b_self = (18u << 26);
  const auto load = RunStream(core, 1, {"", {lis_r3_8000, lwz_r4}});
  const auto store = RunStream(core, 1, {"", {lis_r3_8000, stw_r4}});
  const auto fetch = RunStream(core, 1, {"", {b_far}});
  const auto loop = RunStream(core, 1, {"", {b_self}});
  auto is = [](const Snapshot& s, u32 exceptions, u32 dar, u32 pc) {
    return s.outcome == u32(Outcome::Exception) && s.state.Exceptions == exceptions &&
           (exceptions != EXCEPTION_DSI || s.state.spr[SPR_DAR] == dar) && s.state.pc == pc;
  };
  const bool ok = is(*load, EXCEPTION_DSI, 0x80000000, CODE + 4) &&
                  is(*store, EXCEPTION_DSI, 0x80000004, CODE + 4) &&
                  is(*fetch, EXCEPTION_ISI, 0, CODE + 0x1000000) &&
                  loop->outcome == u32(Outcome::Budget);
  if (!ok)
    std::fprintf(stderr, "FAIL: a DSI, an ISI or the budget is not recorded as expected\n");
  return ok;
}

u64 ParseNumber(const char* option, const char* text, u64 min, u64 max)
{
  char* end = nullptr;
  errno = 0;
  const u64 value = std::strtoull(text, &end, 0);
  if (*text == '\0' || *end != '\0' || errno != 0 || value < min || value > max)
  {
    std::fprintf(stderr, "difftest: %s needs a number from %llu to %llu, not '%s'\n", option, ull(min),
                 ull(max), text);
    std::exit(2);
  }
  return value;
}
}  // namespace

int main(int argc, char** argv)
{
  u64 seed = std::random_device{}() | u64(std::random_device{}()) << 32;
  bool seed_given = false;
  u64 streams = 20000;
  u64 reports = 5;
  u32 max_len = 64;
  bool self_test = false;
  bool edge = false;
  std::string core_name = "interpreter";
  GenOptions options;
  const Group* group = FindGroup(DEFAULT_GROUP);
  for (int i = 1; i < argc; i++)
  {
    const std::string arg = argv[i];
    const char* const value = i + 1 < argc ? argv[i + 1] : "";
    if (arg == "--self-test")
      self_test = true;
    else if (arg == "--edge")
      edge = true;
    else if (arg == "--core")
    {
      core_name = value;
      if (core_name != "interpreter" && core_name != "cached" && !(HAS_JIT && core_name == "jit"))
        Die("unknown core", value);
      i++;
    }
    else if (arg == "--group")
    {
      group = FindGroup(value);
      if (!group)
        Die("unknown group", value);
      i++;
    }
    else if (arg == "--reuse")
      options.reuse_percent = u32(ParseNumber("--reuse", value, 0, 100)), i++;
    else if (arg == "--seed")
      seed = ParseNumber("--seed", value, 0, UINT64_MAX), seed_given = true, i++;
    else if (arg == "--streams")
      streams = ParseNumber("--streams", value, 1, UINT64_MAX), i++;
    else if (arg == "--max-len")
      max_len = u32(ParseNumber("--max-len", value, 1, MAX_LEN)), i++;
    else if (arg == "--reports")
      reports = ParseNumber("--reports", value, 0, UINT64_MAX), i++;
    else if (arg == "--budget")
      g_budget = int(ParseNumber("--budget", value, 1, INT32_MAX)), i++;
    else if (arg == "--interpreted-hits")
      g_interpreted_hits = u32(ParseNumber("--interpreted-hits", value, 0, JitBase::MAX_INTERPRETED_HITS)), i++;
    else
      Die("usage: difftest [--core interpreter|cached|jit] [--group G] [--edge] [--reuse P] [--seed S] [--streams N] [--max-len L] "
          "[--budget N] [--reports N] [--interpreted-hits N] [--self-test]");
  }
  if (edge && !group->edge_cases)
    Die("the group has no edge cases", group->name);
  if (edge && !seed_given)
    seed = 0;  // the edge cases are a fixed list, and their state should be too

  Install(SIGSEGV, OnHostFault, SA_NODEFER);
  Install(SIGBUS, OnHostFault, SA_NODEFER);
  MapWindow();
  InterpreterCore reference;
  g_compare_ps1 = group->compare_ps1;
  const std::vector<Case> edge_cases = edge ? group->edge_cases() : std::vector<Case>();
  if (edge)
    streams = edge_cases.size();
  const CaseSource source{*group, options, max_len, edge ? &edge_cases : nullptr, seed};
  std::printf("difftest: group %s, seed 0x%llx, %llu %s%s\n", group->name, ull(seed), ull(streams),
              edge ? "edge cases" : "streams", self_test ? " (self-test)" : "");
  InterpreterCore interpreter;  // with --core interpreter, the interpreter is its own test
  BlockCore cached_core(PowerPC::CoreType::CachedInterpreter, "cached interpreter",
                        "--core cached ");
  const std::string jit_replay_flags =
      "--core jit " +
      (g_interpreted_hits == 0 ? "" : "--interpreted-hits " + std::to_string(g_interpreted_hits) + " ");
  BlockCore jit_core(PowerPC::CoreType::JIT, "jit", jit_replay_flags.c_str());
  Core& test = core_name == "jit"    ? static_cast<Core&>(jit_core) :
               core_name == "cached" ? static_cast<Core&>(cached_core) :
                                       static_cast<Core&>(interpreter);
  if (!CheckEndings(test))
    return 1;
  if (self_test)
  {
    // The harness must catch a core corrupted in every stream, in every compared field in turn
    CorruptingCore corrupting;
    const u64 runs = std::max<u64>(streams, corrupting.targets.size());
    if (edge && runs > streams)
      Die("the self-test needs more cases than the edge list has");
    const u64 detected = RunDiff(reference, corrupting, seed, runs, source, 1);
    std::printf("self-test: %llu of %llu corrupted streams detected, %zu fields corrupted in turn\n",
                ull(detected), ull(runs), corrupting.targets.size());
    return detected == runs ? 0 : 1;
  }
  u64 exception_endings = 0;
  const u64 mismatches = RunDiff(reference, test, seed, streams, source, reports, &exception_endings);
  std::printf("%s: %llu of %llu streams differ (%llu ended in an exception)\n", test.Name(),
              ull(mismatches), ull(streams), ull(exception_endings));
  return mismatches == 0 ? 0 : 1;
}

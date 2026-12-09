# darling-dolphin-ppc

The 32-bit PowerPC interpreter of the Dolphin emulator (https://github.com/dolphin-emu/dolphin), taken out of
Dolphin so that Darling can run PowerPC Mac OS X programs. Darling builds it into an emulator backend that
its loader, mldr, uses for PowerPC images.

Only the CPU core and what it needs are kept; the GameCube and Wii hardware is not. The files keep Dolphin's
paths under `Source/Core`, so that they can be compared with Dolphin. `DOLPHIN_VERSION` names the Dolphin commit
they were taken from.

## Licence

GPL-2.0-or-later (`LICENSES/GPL-2.0-or-later.txt`, see `COPYING`). The files taken from Dolphin keep their
headers; files added for Darling name their own copyright holder.
Four of the Dolphin files (`Source/Core/Common/Align.h`, `BitSet.h`, `SmallVector.h` and `TypeUtils.h`) are CC0-1.0
(`LICENSES/CC0-1.0.txt`).
The JIT support taken from Dolphin is in `Source/Core/Common`, `Source/Core/Core/PowerPC/JitCommon`, `CachedInterpreter`,
`PPCAnalyst.*` and `PPCTables.*`; `Tools/upstream-*.txt` list each file with its Dolphin blob.

## Use

The interpreter runs a PowerPC in user mode on a flat, big-endian 4 GiB memory (`Core/PowerPC/MMU.h`), one
`Interpreter` per guest thread. The program around it implements `PowerPC::Host` (`Core/PowerPC/Host.h`) for
system calls, exceptions and the time base. CMake builds the static library `dolphin-ppc`; built on its own,
it also builds the tests in `Tests/` (`ctest`).

`Interpreter::RequestInterrupt()` asks the run of the thread to call `Host::Interrupt` at its next safe point (between
instructions on the interpreter, at a block boundary on the other cores). It only stores a flag, so a signal handler or
another thread may call it. The host can then change the registers and where execution goes on, for example to run a
signal handler of the guest.

The host's SIGSEGV and SIGBUS handler, installed with `SA_NODEFER`, calls `PowerPC::HandleHostFault(si_addr,
ucontext)` (`Core/PowerPC/HostFault.h`). A fault in the guest's memory then becomes the guest's DSI or ISI
exception, or fails a guarded read (`MMU::TryReadInstruction`); any other fault is the host's, and it returns false.
On a JIT core the handler may also rewrite the faulting access in `ucontext` and return true, so the kernel's own
`ucontext` must be passed and the handler must return when this does.

## Testing on x86_64 from another host

On an aarch64 host, clang and `qemu-x86_64-static` build and run the x86_64 tests. The sysroot is a pinned
set of Debian amd64 packages (about 35 MB of files, more on disk with 16 KiB pages) and goes outside the
source tree, in an empty or new directory. It needs `clang`, `lld`, `cmake`, `qemu-x86_64-static`, `curl`,
`ar`, `xz` and `sha256sum`.

```sh
Tools/fetch-x86_64-sysroot.sh /tmp/x86_64-sysroot
cmake -S . -B build-x86_64 -DCMAKE_TOOLCHAIN_FILE=Tools/x86_64-linux-gnu.cmake -DDOLPHIN_PPC_X86_64_SYSROOT=/tmp/x86_64-sysroot
cmake --build build-x86_64 && ctest --test-dir build-x86_64 --output-on-failure
```

qemu runs prove behaviour, not speed. Its CPU reports MOVBE, FMA, AVX, AVX2, BMI1 and BMI2; set
`QEMU_CPU=Nehalem` to turn them off, to test the code paths for a host without them.

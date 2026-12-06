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

## Use

The interpreter runs a PowerPC in user mode on a flat, big-endian 4 GiB memory (`Core/PowerPC/MMU.h`), one
`Interpreter` per guest thread. The program around it implements `PowerPC::Host` (`Core/PowerPC/Host.h`) for
system calls, exceptions and the time base. CMake builds the static library `dolphin-ppc`; built on its own,
it also builds the tests in `Tests/` (`ctest`).

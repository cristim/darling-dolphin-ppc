# darling-dolphin-ppc

The 32-bit PowerPC interpreter of the Dolphin emulator (https://github.com/dolphin-emu/dolphin), taken out of
Dolphin so that Darling can run PowerPC Mac OS X programs. Darling builds it into an emulator backend that
its loader, mldr, uses for PowerPC images.

Only the CPU core and what it needs are kept; the GameCube and Wii hardware is not. The files keep Dolphin's
paths under `Source/Core`, so that they can be compared with Dolphin. `DOLPHIN_VERSION` names the Dolphin commit
they were taken from.

## Licence

The files taken from Dolphin keep their headers: GPL-2.0-or-later (`LICENSES/GPL-2.0-or-later.txt`), and
CC0-1.0 for `Common/Align.h`, `Common/BitSet.h` and `Common/TypeUtils.h` (`LICENSES/CC0-1.0.txt`); see
`COPYING`. Files added for Darling name their own copyright holder and are GPL-2.0-or-later as well.

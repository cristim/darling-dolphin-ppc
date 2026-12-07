# Copyright (C) 2026 Lubos Dolezel
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Cross-compiles for x86_64 Linux with clang and runs the tests under qemu-x86_64-static, from another
# host (for example aarch64). Build the sysroot with Tools/fetch-x86_64-sysroot.sh, then:
#   cmake -S . -B build-x86_64 -DCMAKE_TOOLCHAIN_FILE=Tools/x86_64-linux-gnu.cmake \
#         -DDOLPHIN_PPC_X86_64_SYSROOT=<sysroot-dir>

set(DOLPHIN_PPC_X86_64_SYSROOT "" CACHE PATH "Debian amd64 sysroot from Tools/fetch-x86_64-sysroot.sh")
if (NOT DOLPHIN_PPC_X86_64_SYSROOT)
	message(FATAL_ERROR "set DOLPHIN_PPC_X86_64_SYSROOT to a sysroot made by Tools/fetch-x86_64-sysroot.sh")
endif()

# CMake includes this file again for each try_compile project, which does not see the cache.
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES DOLPHIN_PPC_X86_64_SYSROOT)

if (NOT EXISTS ${DOLPHIN_PPC_X86_64_SYSROOT}/.dolphin-ppc-x86_64-sysroot)
	message(FATAL_ERROR "${DOLPHIN_PPC_X86_64_SYSROOT} is not a finished sysroot of Tools/fetch-x86_64-sysroot.sh")
endif()

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

set(CMAKE_C_COMPILER clang)
set(CMAKE_CXX_COMPILER clang++)
set(CMAKE_C_COMPILER_TARGET x86_64-linux-gnu)
set(CMAKE_CXX_COMPILER_TARGET x86_64-linux-gnu)
set(CMAKE_SYSROOT ${DOLPHIN_PPC_X86_64_SYSROOT})
set(CMAKE_EXE_LINKER_FLAGS_INIT "-fuse-ld=lld")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "-fuse-ld=lld")

find_program(DOLPHIN_PPC_QEMU_X86_64 qemu-x86_64-static REQUIRED)
set(CMAKE_CROSSCOMPILING_EMULATOR ${DOLPHIN_PPC_QEMU_X86_64} -L ${DOLPHIN_PPC_X86_64_SYSROOT})

set(CMAKE_FIND_ROOT_PATH ${DOLPHIN_PPC_X86_64_SYSROOT})
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

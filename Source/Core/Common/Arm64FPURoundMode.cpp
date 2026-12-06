// Copyright 2013 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Common/FPURoundMode.h"

#include "Common/CommonTypes.h"

namespace Common::FPU
{
static u64 ReadFPCR()
{
  u64 fpcr;
  asm volatile("mrs %0, fpcr" : "=r"(fpcr));
  return fpcr;
}

static void WriteFPCR(u64 fpcr)
{
  asm volatile("msr fpcr, %0" : : "r"(fpcr));
}

// Get the default FPCR here.
static u64 saved_fpcr = ReadFPCR();
static const u64 default_fpcr = ReadFPCR();

void SetSIMDMode(RoundMode rounding_mode, bool non_ieee_mode)
{
  // FPCR.RMode, bits 23:22
  const u64 RMODE_MASK = 3ull << 22;
  // Flush-To-Zero (non-IEEE mode). Unlike x86's FTZ, ARM's FZ also flushes denormal inputs.
  const u64 FZ = 1ull << 24;
  // lookup table for FPSCR.RN-to-FPCR.RMode translation
  static const u64 rounding_table[] = {
      0ull << 22,  // nearest (RN)
      3ull << 22,  // zero (RZ)
      1ull << 22,  // +inf (RP)
      2ull << 22,  // -inf (RM)
  };
  // Floating-point exception trap enables, IDE, IXE, UFE, OFE, DZE and IOE: always off, as the x64 mode has them
  const u64 TRAP_MASK = (1ull << 15) | (0x1full << 8);
  u64 fpcr = (default_fpcr & ~(RMODE_MASK | FZ | TRAP_MASK)) | rounding_table[rounding_mode];

  if (non_ieee_mode)
    fpcr |= FZ;
  WriteFPCR(fpcr);
}

void SaveSIMDState()
{
  saved_fpcr = ReadFPCR();
}
void LoadSIMDState()
{
  WriteFPCR(saved_fpcr);
}
void LoadDefaultSIMDState()
{
  WriteFPCR(default_fpcr);
}
}  // namespace Common::FPU

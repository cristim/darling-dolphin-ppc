// Copyright 2015 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include "Common/CommonTypes.h"
#include "Core/PowerPC/Jit64Common/EmuCodeBlock.h"
#include "Core/PowerPC/JitCommon/JitAsmCommon.h"

class Jit64;

class CommonAsmRoutines : public CommonAsmRoutinesBase, public EmuCodeBlock
{
public:
  explicit CommonAsmRoutines(Jit64& jit) : EmuCodeBlock(jit) {}
  void GenFrsqrte();
  void GenFres();
  void GenMfcr();

protected:
  void GenConvertDoubleToSingle();
  void GenerateFmaddsEft();
};

// Copyright (C) 2026 Lubos Dolezel
// SPDX-License-Identifier: GPL-2.0-or-later

#pragma once

#include <atomic>
#include <bit>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "Common/CommonTypes.h"
#include "Core/PowerPC/HostFault.h"

namespace PowerPC
{
struct TryReadInstResult
{
  bool valid = false;
  u32 hex = 0;
  u32 physical_address = 0;  // the guest address: there is no translation
};

// The guest's memory as one flat, big-endian 4 GiB space: guest address `ea` is host address
// base + ea, where base may be 0 (the guest's memory is the host's low 4 GiB). The host maps what is
// valid; an access to anything else faults on the host, which the host turns into the guest's
// exception with PowerPC::HandleHostFault. There is no address translation, cache or MMIO.
class MMU
{
public:
  explicit MMU(uintptr_t base) : m_base(base) {}
  explicit MMU(u8* base) : m_base(reinterpret_cast<uintptr_t>(base)) {}

  uintptr_t GetBase() const { return m_base; }
  u8* HostAddress(u32 address) const { return reinterpret_cast<u8*>(m_base + address); }

  template <typename T>
  T Read(u32 address) const
  {
    static_assert(std::is_unsigned_v<T>);
    T value;
    std::memcpy(&value, HostAddress(address), sizeof(T));
    return FromBigEndian(value);
  }

  template <typename T>
  void Write(T value, u32 address) const
  {
    static_assert(std::is_unsigned_v<T>);
    value = FromBigEndian(value);
    std::memcpy(HostAddress(address), &value, sizeof(T));
  }

  // The instruction at `address`. Never 0 for a fetch that worked: 0 is not a valid instruction.
  u32 Read_Opcode(u32 address) const { return Read<u32>(address); }

  // The instruction at `address`, or valid = false if the host faults reading it. This is the
  // translator's read: a word it cannot read ends a block and is not an exception.
  TryReadInstResult TryReadInstruction(u32 address) const
  {
    TryReadInstResult result;
    result.physical_address = address;
    result.valid = Guarded(m_base, [&] { result.hex = Read_Opcode(address); });
    return result;
  }

  // sthbrx and stwbrx: the value is stored byte-reversed, that is little-endian.
  void Write_U16_Swap(u32 value, u32 address) const { Write<u16>(std::byteswap(u16(value)), address); }
  void Write_U32_Swap(u32 value, u32 address) const { Write<u32>(std::byteswap(value), address); }

  // The word at `address` (aligned) as stored, that is big-endian, read atomically.
  u32 ReadRaw32(u32 address) const
  {
    return std::atomic_ref<u32>(*reinterpret_cast<u32*>(HostAddress(address)))
        .load(std::memory_order_acquire);
  }

  // Stores `desired` at `address` (aligned) if the word there is still `expected`, atomically with
  // respect to every host thread. Both are as stored, that is big-endian.
  bool CompareAndSwapRaw32(u32 address, u32 expected, u32 desired) const
  {
    return std::atomic_ref<u32>(*reinterpret_cast<u32*>(HostAddress(address)))
        .compare_exchange_strong(expected, desired, std::memory_order_acq_rel);
  }

  // dcbz: a cache block is 32 bytes on the PowerPC 750 and 7400.
  static constexpr u32 CACHE_BLOCK_SIZE = 32;
  void ClearDCacheLine(u32 address) const
  {
    std::memset(HostAddress(address & ~(CACHE_BLOCK_SIZE - 1)), 0, CACHE_BLOCK_SIZE);
  }

  template <typename T>
  static T FromBigEndian(T value)
  {
    if constexpr (sizeof(T) == 1 || std::endian::native == std::endian::big)
      return value;
    else
      return std::byteswap(value);
  }

private:
  uintptr_t m_base;
};
}  // namespace PowerPC

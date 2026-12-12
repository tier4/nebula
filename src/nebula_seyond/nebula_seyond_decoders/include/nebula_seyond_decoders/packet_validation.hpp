// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <nebula_seyond_decoders/seyond_packet.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace nebula::drivers
{
// SDK 3.103.8 InnoPacketReader::calculate_packet_crc32 covers the entire packet,
// including magic/version, but excluding the checksum field. InnoUtils uses CRC-32C
// (Castagnoli), not IEEE CRC-32; captured-packet known answers pin this coverage.
inline uint32_t seyond_packet_checksum(const uint8_t * data, size_t size)
{
  static constexpr auto table = [] {
    std::array<uint32_t, 256> result{};
    for (uint32_t i = 0; i < result.size(); ++i) {
      uint32_t crc = i;
      for (int bit = 0; bit < 8; ++bit) {
        crc = (crc >> 1) ^ ((crc & 1U) ? 0x82f63b78U : 0U);
      }
      result[i] = crc;
    }
    return result;
  }();
  uint32_t crc = 0xffffffffU;
  for (size_t i = 0; i < size; ++i) {
    if (i >= offsetof(SeyondPacketCommon, checksum) && i < offsetof(SeyondPacketCommon, size)) {
      continue;
    }
    crc = table[(crc ^ data[i]) & 0xffU] ^ (crc >> 8);
  }
  return crc ^ 0xffffffffU;
}

inline bool seyond_packet_is_valid(const std::vector<uint8_t> & data)
{
  if (data.size() < sizeof(SeyondPacketCommon)) return false;
  SeyondPacketCommon common{};
  std::memcpy(&common, data.data(), sizeof(common));
  return common.magic_number == 0x176a && common.size >= sizeof(common) &&
         common.size <= data.size() &&
         common.checksum == seyond_packet_checksum(data.data(), common.size);
}
}  // namespace nebula::drivers

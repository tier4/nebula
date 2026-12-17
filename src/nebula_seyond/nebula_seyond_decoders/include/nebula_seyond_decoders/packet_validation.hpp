// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#ifndef NEBULA_SEYOND_DECODERS__PACKET_VALIDATION_HPP_
#define NEBULA_SEYOND_DECODERS__PACKET_VALIDATION_HPP_

#include <nebula_seyond_decoders/seyond_packet.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace nebula::drivers
{
// The vendor packet checksum covers the entire packet,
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

#endif  // NEBULA_SEYOND_DECODERS__PACKET_VALIDATION_HPP_

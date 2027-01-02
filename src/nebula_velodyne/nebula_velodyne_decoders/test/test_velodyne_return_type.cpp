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

#include "nebula_velodyne_decoders/decoders/vlp16_decoder.hpp"
#include "nebula_velodyne_decoders/decoders/vlp32_decoder.hpp"
#include "nebula_velodyne_decoders/decoders/vls128_decoder.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace nebula::drivers
{

namespace
{
struct Echo
{
  uint16_t distance;
  uint8_t intensity;
};

/// Decode one dual return packet with the same two echoes in every channel and check the return
/// type of each point. Even blocks carry `even` and odd blocks carry `odd`.
template <typename Decoder>
void check_return_types(
  const std::string & calibration_file, const std::vector<uint16_t> & banks, const Echo & even,
  const Echo & odd, ReturnType expected_closer, ReturnType expected_farther)
{
  struct TestDecoder : public Decoder
  {
    using Decoder::Decoder;
    const NebulaPointCloud & points() const { return *this->scan_pc_; }
  };

  auto calibration = std::make_shared<VelodyneCalibrationConfiguration>();
  ASSERT_EQ(
    calibration->load_from_file(std::string(CALIBRATION_DIR) + "/" + calibration_file), Status::OK);
  auto sensor = std::make_shared<VelodyneSensorConfiguration>();
  sensor->return_mode = ReturnMode::DUAL;
  sensor->min_range = 0.3;
  sensor->max_range = 300.0;
  sensor->cloud_min_angle = 0;
  sensor->cloud_max_angle = 359;

  std::vector<uint8_t> packet(sizeof(raw_packet_t), 0);
  packet[g_return_mode_index] = g_return_mode_dual;
  const uint16_t azimuth = 9000;
  for (int block = 0; block < g_blocks_per_packet; ++block) {
    uint8_t * data = packet.data() + block * g_size_block;
    const Echo & echo = block % 2 ? odd : even;
    const uint16_t bank = banks[block / 2 % banks.size()];
    std::memcpy(data, &bank, sizeof(bank));
    std::memcpy(data + 2, &azimuth, sizeof(azimuth));
    for (int channel = 0; channel < g_scans_per_block; ++channel) {
      uint8_t * channel_data = data + 4 + channel * g_raw_scan_size;
      std::memcpy(channel_data, &echo.distance, sizeof(echo.distance));
      channel_data[2] = echo.intensity;
    }
  }

  TestDecoder decoder(sensor, calibration);
  ASSERT_EQ(decoder.unpack(packet, 1.0), PacketDecodeStatus::OK);

  size_t n_closer = 0;
  size_t n_farther = 0;
  const float split_distance_m = 30.0F;  // the echoes are at less than 20 m and at more than 40 m
  for (const auto & point : decoder.points()) {
    const bool is_closer = point.distance < split_distance_m;
    is_closer ? ++n_closer : ++n_farther;
    EXPECT_EQ(
      static_cast<ReturnType>(point.return_type), is_closer ? expected_closer : expected_farther)
      << "channel " << point.channel << ", distance " << point.distance;
  }
  EXPECT_GT(n_closer, 0U);
  EXPECT_EQ(n_closer, n_farther);
}

/// Each sensor sends the last echo in the even blocks and the strongest one in the odd blocks. If
/// they are the same echo, the other block has the second strongest one.
template <typename Decoder>
void check_all_cases(const std::string & calibration_file, const std::vector<uint16_t> & banks)
{
  // A weak echo of a semi-transparent object, in front of a strong one of a solid object
  check_return_types<Decoder>(
    calibration_file, banks, {20000, 90}, {4000, 10}, ReturnType::FIRST_WEAK,
    ReturnType::LAST_STRONGEST);
  // A strong echo in front of a weak one
  check_return_types<Decoder>(
    calibration_file, banks, {20000, 10}, {4000, 90}, ReturnType::FIRST_STRONGEST,
    ReturnType::LAST_WEAK);
}
}  // namespace

TEST(TestVelodyneReturnType, Vlp16)
{
  check_all_cases<vlp16::Vlp16Decoder>("VLP16.yaml", {g_upper_bank});
}

TEST(TestVelodyneReturnType, Vlp32)
{
  check_all_cases<vlp32::Vlp32Decoder>("VLP32.yaml", {g_upper_bank});
}

TEST(TestVelodyneReturnType, Vls128)
{
  check_all_cases<vls128::Vls128Decoder>(
    "VLS128.yaml", {g_vls128_bank_1, g_vls128_bank_2, g_vls128_bank_3, g_vls128_bank_4});
}

}  // namespace nebula::drivers

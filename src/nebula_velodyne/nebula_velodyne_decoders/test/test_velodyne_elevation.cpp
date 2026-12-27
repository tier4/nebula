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

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace nebula::drivers
{

namespace
{
/// Decode one single return packet with an echo in every channel and check each point's elevation
/// against the calibrated vertical angle of its ring.
template <typename Decoder>
void check_elevation(const std::string & calibration_file, const std::vector<uint16_t> & banks)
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
  sensor->return_mode = ReturnMode::SINGLE_STRONGEST;
  sensor->min_range = 0.3;
  sensor->max_range = 300.0;
  sensor->cloud_min_angle = 0;
  sensor->cloud_max_angle = 359;

  std::vector<uint8_t> packet(sizeof(raw_packet_t), 0);
  packet[g_return_mode_index] = g_return_mode_strongest;
  const uint16_t azimuth = 9000;
  const uint16_t distance = 5000;
  for (int block = 0; block < g_blocks_per_packet; ++block) {
    uint8_t * data = packet.data() + block * g_size_block;
    const uint16_t bank = banks[block % banks.size()];
    std::memcpy(data, &bank, sizeof(bank));
    std::memcpy(data + 2, &azimuth, sizeof(azimuth));
    for (int channel = 0; channel < g_scans_per_block; ++channel) {
      std::memcpy(data + 4 + channel * g_raw_scan_size, &distance, sizeof(distance));
    }
  }

  TestDecoder decoder(sensor, calibration);
  ASSERT_EQ(decoder.unpack(packet, 1.0), PacketDecodeStatus::OK);
  ASSERT_FALSE(decoder.points().empty());

  std::map<uint16_t, float> angle_of_ring;  // [rad]
  float steepest = 0.0F;
  for (const auto & correction : calibration->velodyne_calibration.laser_corrections) {
    angle_of_ring[correction.laser_ring] = correction.vert_correction;
    steepest = std::max(steepest, std::abs(correction.vert_correction));
  }
  ASSERT_GT(steepest, 0.25F);  // steep enough to tell an angle from its sine
  for (const auto & point : decoder.points()) {
    EXPECT_FLOAT_EQ(point.elevation, angle_of_ring.at(point.channel)) << "ring " << point.channel;
  }
}
}  // namespace

TEST(TestVelodyneElevation, Vlp16IsInRadians)
{
  check_elevation<vlp16::Vlp16Decoder>("VLP16.yaml", {g_upper_bank});
}

TEST(TestVelodyneElevation, Vlp32IsInRadians)
{
  check_elevation<vlp32::Vlp32Decoder>("VLP32.yaml", {g_upper_bank});
}

TEST(TestVelodyneElevation, Vls128IsInRadians)
{
  check_elevation<vls128::Vls128Decoder>(
    "VLS128.yaml", {g_vls128_bank_1, g_vls128_bank_2, g_vls128_bank_3, g_vls128_bank_4});
}

}  // namespace nebula::drivers

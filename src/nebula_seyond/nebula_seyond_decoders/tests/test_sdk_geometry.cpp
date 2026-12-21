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

#include <nebula_seyond_decoders/falcon_nps_adjustment.hpp>
#include <nebula_seyond_decoders/packet_validation.hpp>
#include <nebula_seyond_decoders/robin_w_nps_adjustment.hpp>
#include <nebula_seyond_decoders/seyond_decoder.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <set>
#include <type_traits>
#include <vector>

namespace nebula::drivers
{
namespace
{
template <typename Header, typename Block>
NebulaPointCloudPtr decode(
  SeyondSensorModel model, uint8_t type, const Block & block,
  SeyondCalibrationData calibration = {}, uint64_t * invalid_packets = nullptr)
{
  Header header{};
  header.common.magic_number = 0x176a;
  header.common.major_version =
    std::is_same_v<Header, SeyondFalconDataPacket> ? 1 : 4;  // short header is protocol 1
  header.common.size = sizeof(header) + sizeof(block);
  header.common.ts_start_us = 1000000;
  header.type = type;
  header.item_number = 1;
  header.item_size = sizeof(block);
  header.multi_return_mode = 1;
  header.is_first_sub_frame = true;
  header.is_last_sub_frame = true;
  std::vector<uint8_t> bytes(header.common.size);
  std::memcpy(bytes.data(), &header, sizeof(header));
  std::memcpy(bytes.data() + sizeof(header), &block, sizeof(block));
  const auto crc = seyond_packet_checksum(bytes.data(), bytes.size());
  std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
  SeyondSensorConfiguration config{};
  config.sensor_model = model;
  NebulaPointCloudPtr cloud;
  SeyondDecoder decoder(config, [&](auto points, auto) { cloud = points; }, calibration);
  decoder.unpack(bytes);
  if (invalid_packets) *invalid_packets = decoder.telemetry().invalid_packets.load();
  return cloud;
}

SeyondCalibrationData robin_calibration(int16_t pitch = 0, int16_t yaw = 0)
{
  SeyondCalibrationData calibration;
  calibration.angle_hv_table.resize(10 + 4 * 65 * 6 * 8 * 4);
  const int16_t angle[]{pitch, yaw};
  for (size_t offset = 10; offset < calibration.angle_hv_table.size(); offset += sizeof(angle)) {
    std::memcpy(calibration.angle_hv_table.data() + offset, angle, sizeof(angle));
  }
  return calibration;
}

TEST(SeyondSdkGeometry, RobinWUsesSdkVehicleAxesWithoutMountingRotation)
{
  constexpr int16_t yaw = 2048;
  constexpr int16_t pitch = -4096;
  // Both indices and quantization follow the vendor SDK's zero-padded runtime table.
  const size_t index = (yaw + 27 * 512) / 512;
  const auto adjustment = [index](size_t axis) {
    return std::floor(robin_w_ps_to_nps_adjustment[axis][0][index] + 0.5) * .001;
  };
  const double h = yaw * M_PI / 32768;
  const double v = pitch * M_PI / 32768;
  const double sdk_forward = 100 * std::cos(v) * std::cos(h) + adjustment(2);
  const double sdk_right = 100 * std::cos(v) * std::sin(h) + adjustment(1);
  const double sdk_up = 100 * std::sin(v) + adjustment(0);
  for (bool compact : {false, true}) {
    NebulaPointCloudPtr cloud;
    if (compact) {
      SeyondCoBlock block{};
      block.points[0].radius = 40000;
      cloud = decode<SeyondDataPacket>(
        SeyondSensorModel::ROBIN_W, 13, block, robin_calibration(pitch, yaw));
    } else {
      SeyondEnBlock block{};
      block.header.h_angle = yaw;
      block.header.v_angle = pitch;
      block.points[0].radius = 40000;
      cloud = decode<SeyondDataPacket>(SeyondSensorModel::ROBIN_W, 7, block);
    }
    ASSERT_TRUE(cloud);
    ASSERT_EQ(cloud->size(), 1U);
    EXPECT_NEAR(cloud->front().x, sdk_forward, 1e-4);
    EXPECT_NEAR(cloud->front().y, -sdk_right, 1e-4);
    EXPECT_NEAR(cloud->front().z, sdk_up, 1e-4);
  }
}

TEST(SeyondSdkGeometry, PublishedAnglesAreRadians)
{
  SeyondBlock block{};
  block.header.h_angle = 20000;
  block.header.v_angle = 10000;
  block.points[0].radius = 200;
  const auto cloud = decode<SeyondFalconDataPacket>(SeyondSensorModel::FALCON_K, 1, block);
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->size(), 1U);
  EXPECT_NEAR(cloud->front().azimuth, 20000 * M_PI / 32768, 1e-6);
  EXPECT_NEAR(cloud->front().elevation, 10000 * M_PI / 32768, 1e-6);
}

TEST(SeyondSdkGeometry, FalconNegativeIndexDivisionMatchesSdk)
{
  bool distinguishes_floor_from_truncation = false;
  for (int h : {-1, -511, -512, -513, -1023}) {
    for (int v : {-1, -511, -512, -513, -1023}) {
      for (size_t channel = 0; channel < 4; ++channel) {
        SeyondBlock block{};
        block.header.h_angle = h;
        // Cancel the SDK's per-channel vertical base without overflowing packed differences.
        block.header.v_angle = v - static_cast<int>(channel) * 196;
        block.points[channel].radius = 400;
        const auto cloud = decode<SeyondFalconDataPacket>(SeyondSensorModel::FALCON_K, 1, block);
        ASSERT_TRUE(cloud);
        ASSERT_EQ(cloud->size(), 1U);
        const size_t hi = h / 512 + 22;
        const size_t vi = v / 512 + 6;
        const auto quantize = [](double value) { return std::floor(value / .0025 + .5) * .0025; };
        const double up = quantize(falcon_ps_to_nps_adjustment[0][channel][vi][hi]);
        const double forward = quantize(falcon_ps_to_nps_adjustment[1][channel][vi][hi]);
        const double hr = h * M_PI / 32768;
        const double vr = v * M_PI / 32768;
        EXPECT_NEAR(cloud->front().x, 2 * std::cos(vr) * std::cos(hr) + forward, 1e-6);
        EXPECT_NEAR(cloud->front().z, 2 * std::sin(vr) + up, 1e-6);
        const size_t old_hi = static_cast<int>(std::floor(h / 512.0)) + 22;
        const size_t old_vi = static_cast<int>(std::floor(v / 512.0)) + 6;
        distinguishes_floor_from_truncation |=
          up != quantize(falcon_ps_to_nps_adjustment[0][channel][old_vi][old_hi]) ||
          forward != quantize(falcon_ps_to_nps_adjustment[1][channel][old_vi][old_hi]);
      }
    }
  }
  EXPECT_TRUE(distinguishes_floor_from_truncation);
}

TEST(SeyondSdkGeometry, RobinPaddedIndicesDoNotReadAdjacentRows)
{
  SeyondEnBlock block{};
  block.header.h_angle = 18000;
  block.points[0].radius = 400;
  const auto cloud = decode<SeyondDataPacket>(SeyondSensorModel::ROBIN_W, 7, block);
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->size(), 1U);
  const double h = 18000 * M_PI / 32768;
  EXPECT_NEAR(cloud->front().x, std::cos(h), 1e-6);
  EXPECT_NEAR(cloud->front().y, -std::sin(h), 1e-6);
  EXPECT_FLOAT_EQ(cloud->front().z, 0);
}

TEST(SeyondSdkGeometry, RobinLayoutsAgreeOnEveryPhysicalChannelAndRejectInvalidGroups)
{
  const auto calibration = robin_calibration();
  std::set<uint16_t> observed;
  for (size_t facet = 0; facet < 4; ++facet) {
    for (size_t index = 0; index < 48; ++index) {
      SeyondEnBlock enhanced{};
      enhanced.header.facet = facet;
      enhanced.header.scan_id = index / 4;
      enhanced.points[index % 4].radius = 400;
      SeyondCoBlock compact{};
      compact.header.facet = facet;
      compact.header.scan_id = index / 8;
      compact.points[index % 8].radius = 400;
      const auto en =
        decode<SeyondDataPacket>(SeyondSensorModel::ROBIN_W, 7, enhanced, calibration);
      const auto co =
        decode<SeyondDataPacket>(SeyondSensorModel::ROBIN_W, 13, compact, calibration);
      ASSERT_TRUE(en);
      ASSERT_TRUE(co);
      ASSERT_EQ(en->size(), 1U);
      ASSERT_EQ(co->size(), 1U);
      // Vendor SDK: four interleaved groups of twelve, then the facet offset.
      // Express the reference ordering independently rather than copying the decoder table.
      const size_t sdk_channel = 4 * (index % 12) + index / 12 + facet * 48;
      EXPECT_EQ(en->front().channel, sdk_channel);
      EXPECT_EQ(en->front().channel, co->front().channel);
      observed.insert(en->front().channel);
    }
  }
  EXPECT_EQ(observed.size(), 192U);
  SeyondEnBlock enhanced{};
  enhanced.header.scan_id = 12;
  enhanced.points[0].radius = 400;
  uint64_t invalid = 0;
  EXPECT_FALSE(
    decode<SeyondDataPacket>(SeyondSensorModel::ROBIN_W, 7, enhanced, calibration, &invalid));
  EXPECT_EQ(invalid, 1U);
  SeyondCoBlock compact{};
  compact.header.scan_id = 6;
  compact.points[0].radius = 400;
  EXPECT_FALSE(
    decode<SeyondDataPacket>(SeyondSensorModel::ROBIN_W, 13, compact, calibration, &invalid));
  EXPECT_EQ(invalid, 1U);
}
}  // namespace
}  // namespace nebula::drivers

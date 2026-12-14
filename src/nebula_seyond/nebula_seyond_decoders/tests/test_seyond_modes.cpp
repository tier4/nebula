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

#include <nebula_seyond_decoders/packet_validation.hpp>
#include <nebula_seyond_decoders/seyond_decoder.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace nebula::drivers
{
namespace
{
struct CompactDual
{
  SeyondCoBlockHeader header{};
  SeyondCoChannelPoint points[16]{};
};
static_assert(
  sizeof(CompactDual) == sizeof(SeyondCoBlockHeader) + 16 * sizeof(SeyondCoChannelPoint));

template <typename Header, typename Block>
std::vector<uint8_t> wire_packet(uint8_t type, uint8_t mode, const Block & block)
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
  header.multi_return_mode = mode;
  header.is_first_sub_frame = true;
  header.is_last_sub_frame = true;
  std::vector<uint8_t> data(header.common.size);
  std::memcpy(data.data(), &header, sizeof(header));
  std::memcpy(data.data() + sizeof(header), &block, sizeof(block));
  const auto crc = seyond_packet_checksum(data.data(), data.size());
  std::memcpy(data.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
  return data;
}

class SeyondModeTest : public ::testing::TestWithParam<int>
{
};

TEST_P(SeyondModeTest, FalconAllReturnsAndDistanceResolution)
{
  const auto mode = static_cast<uint8_t>(GetParam());
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::FALCON_K;
  NebulaPointCloudPtr cloud;
  uint64_t timestamp = 0;
  SeyondDecoder decoder(config, [&](auto points, auto stamp) {
    cloud = points;
    timestamp = stamp;
  });
  EXPECT_FALSE(decoder.has_compact_calibration());
  SeyondBlockDual dual{};
  dual.header.h_angle = 20000;
  dual.header.v_angle = 10000;
  dual.header.ts_10us = 5;
  dual.points[0].radius = 200;
  dual.points[0].refl = 200;
  dual.points[4].radius = 400;
  dual.points[4].refl = 100;
  std::vector<uint8_t> packet;
  if (mode == 1) {
    SeyondBlock single{};
    single.header = dual.header;
    single.points[0] = dual.points[0];
    packet = wire_packet<SeyondFalconDataPacket>(1, mode, single);
  } else {
    packet = wire_packet<SeyondFalconDataPacket>(1, mode, dual);
  }
  EXPECT_EQ(decoder.unpack(packet).points_unpacked, mode == 1 ? 1U : 2U);
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->size(), mode == 1 ? 1U : 2U);
  EXPECT_EQ(timestamp, 1000000000ULL);
  const auto & point = (*cloud)[0];
  // Angles outside the SDK near-point adjustment table have no geometric correction.
  const double h = 20000 * M_PI / 32768;
  const double v = 10000 * M_PI / 32768;
  EXPECT_NEAR(point.x, std::cos(v) * std::cos(h), 1e-6);
  EXPECT_NEAR(point.y, -std::cos(v) * std::sin(h), 1e-6);
  EXPECT_NEAR(point.z, std::sin(v), 1e-6);
  EXPECT_EQ(point.time_stamp, 50000U);
  EXPECT_EQ(point.intensity, 200);
  if (mode != 1) {
    EXPECT_EQ(
      (*cloud)[1].return_type,
      static_cast<uint8_t>(mode == 2 ? ReturnType::SECONDSTRONGEST : ReturnType::LAST));
  }
}

TEST_P(SeyondModeTest, CompactAllModelsAllReturnsAndCalibrationPolicy)
{
  const auto mode = static_cast<uint8_t>(GetParam());
  struct CompactLayout
  {
    SeyondSensorModel model;
    uint8_t type;
    size_t table_size;
  };
  // The E1X streams Robin Elite items (12 sets); E2X items need the 24-set table.
  for (const auto & [model, type, size] : std::vector<CompactLayout>{
         {SeyondSensorModel::ROBIN_W, 13, 10 + 4 * 65 * 6 * 8 * 4},
         {SeyondSensorModel::ROBIN_E1X, 16, 10 + 4 * 65 * 12 * 8 * 4},
         {SeyondSensorModel::ROBIN_E1X, 19, 10 + 4 * 65 * 24 * 8 * 4},
         {SeyondSensorModel::HUMMINGBIRD_D1, 22, 10 + 192 * 256 * 4}}) {
    SCOPED_TRACE(static_cast<int>(type));
    SeyondSensorConfiguration config{};
    config.sensor_model = model;
    SeyondCalibrationData calibration;
    calibration.angle_hv_table.resize(size);
    CompactDual dual{};
    dual.points[0].radius = 400;
    dual.points[0].refl = 4095;
    dual.points[8].radius = 800;
    dual.points[8].refl = 2048;
    std::vector<uint8_t> packet;
    if (mode == 1) {
      SeyondCoBlock single{};
      single.points[0] = dual.points[0];
      packet = wire_packet<SeyondDataPacket>(type, mode, single);
    } else {
      packet = wire_packet<SeyondDataPacket>(type, mode, dual);
    }
    NebulaPointCloudPtr cloud;
    SeyondDecoder decoder(config, [&](auto points, auto) { cloud = points; }, calibration);
    EXPECT_TRUE(decoder.has_compact_calibration());
    EXPECT_EQ(decoder.unpack(packet).points_unpacked, mode == 1 ? 1U : 2U);
    ASSERT_TRUE(cloud);
    ASSERT_EQ(cloud->size(), mode == 1 ? 1U : 2U);
    EXPECT_EQ((*cloud)[0].intensity, 255);
    EXPECT_EQ((*cloud)[0].return_type, static_cast<uint8_t>(ReturnType::STRONGEST));
    if (mode != 1) {
      EXPECT_EQ(
        (*cloud)[1].return_type,
        static_cast<uint8_t>(mode == 2 ? ReturnType::SECONDSTRONGEST : ReturnType::LAST));
    }
    if (model == SeyondSensorModel::HUMMINGBIRD_D1) {
      EXPECT_FLOAT_EQ((*cloud)[0].x, 1.0F);
      EXPECT_FLOAT_EQ((*cloud)[0].y, 0.0F);
      EXPECT_FLOAT_EQ((*cloud)[0].z, 0.0F);
      EXPECT_EQ((*cloud)[0].channel, 0);
    }
    calibration.angle_hv_table.resize(size - 1);
    SeyondDecoder missing(
      config, [](auto, auto) { FAIL() << "Incomplete calibration published"; }, calibration);
    // A 12-set table still serves Elite items, so only the E2X layout lacks one.
    EXPECT_EQ(missing.has_compact_calibration(), type == 19);
    EXPECT_EQ(missing.unpack(packet).points_unpacked, 0U);
    EXPECT_EQ(missing.telemetry().missing_calibration_packets.load(), 1U);
  }
}

INSTANTIATE_TEST_SUITE_P(ReturnModes, SeyondModeTest, ::testing::Values(1, 2, 3));

template <typename Header, typename Block>
void expect_malformed_headers(SeyondSensorModel model, uint8_t type)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = model;
  SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Malformed packet published"; });
  Block block{};
  block.points[0].radius = 400;
  const auto valid = wire_packet<Header>(type, 1, block);
  auto update_crc = [](auto & bytes) {
    const auto crc = seyond_packet_checksum(bytes.data(), bytes.size());
    std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
  };
  size_t invalid_count = 0;
  for (double timestamp :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1.0,
        std::numeric_limits<double>::max()}) {
    auto bytes = valid;
    auto * header = reinterpret_cast<Header *>(bytes.data());
    header->common.ts_start_us = timestamp;
    update_crc(bytes);
    EXPECT_EQ(decoder.unpack(bytes).points_unpacked, 0U);
    EXPECT_EQ(decoder.telemetry().invalid_packets.load(), ++invalid_count);
  }
  auto bytes = valid;
  reinterpret_cast<Header *>(bytes.data())->item_number = 2;
  update_crc(bytes);
  EXPECT_EQ(decoder.unpack(bytes).points_unpacked, 0U);
  EXPECT_EQ(decoder.telemetry().invalid_packets.load(), ++invalid_count);
  bytes.resize(sizeof(SeyondPacketCommon));
  reinterpret_cast<SeyondPacketCommon *>(bytes.data())->size = bytes.size();
  update_crc(bytes);
  EXPECT_EQ(decoder.unpack(bytes).points_unpacked, 0U);
  EXPECT_EQ(decoder.telemetry().invalid_packets.load(), ++invalid_count);
}

TEST(SeyondValidation, InvalidTimestampAndHeaderLayoutsForEveryModel)
{
  expect_malformed_headers<SeyondFalconDataPacket, SeyondBlock>(SeyondSensorModel::FALCON_K, 1);
  expect_malformed_headers<SeyondDataPacket, SeyondEnBlock>(SeyondSensorModel::ROBIN_W, 7);
  expect_malformed_headers<SeyondDataPacket, SeyondCoBlock>(SeyondSensorModel::ROBIN_E1X, 16);
  expect_malformed_headers<SeyondDataPacket, SeyondCoBlock>(SeyondSensorModel::HUMMINGBIRD_D1, 22);
}

}  // namespace
}  // namespace nebula::drivers

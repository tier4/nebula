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
#include <nebula_seyond_decoders/seyond_decoder_settings.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace nebula::drivers
{
namespace
{
template <typename Packet, typename Block>
std::vector<uint8_t> make_packet(
  uint8_t type, uint8_t mode, const Block & block, bool frame_sync_locked = false)
{
  Packet packet{};
  packet.common.magic_number = 0x176a;
  packet.common.major_version =
    std::is_same_v<Packet, SeyondFalconDataPacket> ? 1 : 4;  // short header is protocol 1
  packet.common.size = sizeof(Packet) + sizeof(Block);
  packet.common.ts_start_us = 1000000;
  packet.type = type;
  packet.item_number = 1;
  packet.item_size = sizeof(Block);
  packet.multi_return_mode = mode;
  packet.is_first_sub_frame = true;
  packet.is_last_sub_frame = true;
  packet.frame_sync_locked = frame_sync_locked;
  std::vector<uint8_t> data(packet.common.size);
  std::memcpy(data.data(), &packet, sizeof(packet));
  std::memcpy(data.data() + sizeof(packet), &block, sizeof(block));
  const auto crc = seyond_packet_checksum(data.data(), data.size());
  std::memcpy(data.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
  return data;
}
}  // namespace

TEST(SeyondDecoder, EnhancedSingleAndBothDualModes)
{
  {
    SeyondSensorConfiguration config{};
    config.sensor_model = SeyondSensorModel::ROBIN_W;
    NebulaPointCloudPtr cloud;
    SeyondDecoder decoder(config, [&](auto points, auto) { cloud = points; });
    const uint8_t type = 7;
    SeyondEnBlock single{};
    single.points[0].radius = 400;
    auto data = make_packet<SeyondDataPacket>(type, 1, single);
    EXPECT_EQ(decoder.unpack(data).points_unpacked, 1U);
    ASSERT_TRUE(cloud);
    EXPECT_EQ(cloud->size(), 1U);
    for (uint8_t mode : {2, 3}) {
      SeyondEnBlockDual dual{};
      dual.points[0].radius = 400;
      dual.points[4].radius = 800;
      data = make_packet<SeyondDataPacket>(type, mode, dual);
      EXPECT_EQ(decoder.unpack(data).points_unpacked, 2U);
      EXPECT_EQ(cloud->size(), 2U);
    }
  }
}

TEST(SeyondDecoder, FrameSyncLockedIsReportedFromTheFlagTheSensorSets)
{
  // Seyond places this flag at bit 10 of the 16-bit flags word that begins at
  // offset 48 of the data packet header. Pin the layout as well as the plumbing,
  // because a field added above it would move the bit without failing to compile.
  SeyondEnBlock block{};
  block.points[0].radius = 400;
  const auto unlocked = make_packet<SeyondDataPacket>(7, 1, block, false);
  const auto locked = make_packet<SeyondDataPacket>(7, 1, block, true);
  ASSERT_GT(unlocked.size(), 50U);
  uint16_t flags_unlocked = 0;
  uint16_t flags_locked = 0;
  std::memcpy(&flags_unlocked, unlocked.data() + 48, sizeof(flags_unlocked));
  std::memcpy(&flags_locked, locked.data() + 48, sizeof(flags_locked));
  EXPECT_EQ(static_cast<uint16_t>(flags_locked ^ flags_unlocked), uint16_t{1} << 10);

  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  SeyondDecoder decoder(config, [](auto, auto) {});

  // It defaults to false rather than to an optimistic true before any packet.
  EXPECT_FALSE(decoder.telemetry().frame_sync_locked.load());
  decoder.unpack(unlocked);
  EXPECT_FALSE(decoder.telemetry().frame_sync_locked.load());
  decoder.unpack(locked);
  EXPECT_TRUE(decoder.telemetry().frame_sync_locked.load());
  // It tracks the sensor rather than latching, so a sensor that loses the lock
  // stops claiming it.
  decoder.unpack(unlocked);
  EXPECT_FALSE(decoder.telemetry().frame_sync_locked.load());
}

TEST(SeyondDecoder, RobinE1XDoesNotGuessAtSpherePackets)
{
  // The vendor conversion defines no sphere geometry for this model.
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::ROBIN_E1X;
  SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Sphere packet published"; });
  SeyondEnBlock block{};
  block.points[0].radius = 400;
  EXPECT_EQ(decoder.unpack(make_packet<SeyondDataPacket>(5, 1, block)).points_unpacked, 0U);
  EXPECT_EQ(decoder.telemetry().unsupported_packets.load(), 1U);
}

TEST(SeyondDecoder, MessagePacketsAreNotRejectedOrCountedAsPointTraffic)
{
  for (auto model :
       {SeyondSensorModel::FALCON_K, SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    SeyondSensorConfiguration config;
    config.sensor_model = model;
    for (uint8_t type : {2, 3}) {
      for (bool short_header : {false, true}) {
        SCOPED_TRACE(static_cast<int>(model));
        SCOPED_TRACE(type);
        SCOPED_TRACE(short_header);
        const auto bytes = short_header ? make_packet<SeyondFalconDataPacket>(type, 0, uint32_t{})
                                        : make_packet<SeyondDataPacket>(type, 0, uint32_t{});
        SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Message published a cloud"; });
        const auto result = decoder.unpack(bytes);
        EXPECT_EQ(result.points_unpacked, 0U);
        EXPECT_FALSE(result.scan_complete);
        EXPECT_EQ(decoder.telemetry().ignored_packets.load(), 1U);
        EXPECT_EQ(decoder.telemetry().packets.load(), 0U);
        EXPECT_EQ(decoder.telemetry().unsupported_packets.load(), 0U);
        EXPECT_EQ(decoder.telemetry().invalid_packets.load(), 0U);
      }
    }
  }
}

TEST(SeyondDecoder, CorruptAndTruncatedMessagesAreStillInvalid)
{
  SeyondSensorConfiguration config;
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  for (uint8_t type : {2, 3}) {
    const auto valid = make_packet<SeyondDataPacket>(type, 0, uint32_t{});
    for (int fault = 0; fault < 3; ++fault) {
      auto bytes = valid;
      if (fault == 0) {
        bytes.back() ^= 1;
      } else {
        if (fault == 1) bytes.resize(sizeof(SeyondFalconDataPacket));
        const uint32_t size = bytes.size();
        std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, size), &size, sizeof(size));
        if (fault == 2) {
          const uint16_t oversized_item = bytes.size();
          std::memcpy(
            bytes.data() + offsetof(SeyondDataPacket, item_size), &oversized_item,
            sizeof(oversized_item));
        }
        const auto crc = seyond_packet_checksum(bytes.data(), bytes.size());
        std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
      }
      SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Invalid message published"; });
      decoder.unpack(bytes);
      EXPECT_EQ(decoder.telemetry().ignored_packets.load(), 0U);
      EXPECT_EQ(decoder.telemetry().invalid_packets.load(), 1U);
    }
  }
}

TEST(SeyondDecoder, FalconHeaderFollowsProtocolVersion)
{
  // The same block decodes the same way behind either header layout.
  SeyondBlock block{};
  block.header.h_angle = 1000;
  block.points[0].radius = 4000;
  std::vector<NebulaPoint> points;
  for (const bool protocol_v1 : {true, false}) {
    SeyondSensorConfiguration config{};
    config.sensor_model = SeyondSensorModel::FALCON_K;
    NebulaPointCloudPtr cloud;
    SeyondDecoder decoder(config, [&](auto published, auto) { cloud = published; });
    const auto data = protocol_v1 ? make_packet<SeyondFalconDataPacket>(1, 1, block)
                                  : make_packet<SeyondDataPacket>(1, 1, block);
    EXPECT_EQ(decoder.unpack(data).points_unpacked, 1U);
    ASSERT_TRUE(cloud);
    points.push_back(cloud->front());
  }
  EXPECT_FLOAT_EQ(points[0].x, points[1].x);
  EXPECT_FLOAT_EQ(points[0].y, points[1].y);
  EXPECT_FLOAT_EQ(points[0].z, points[1].z);
  EXPECT_NEAR(points[0].distance, 20.0F, 0.05F);
}

TEST(SeyondDecoder, RejectsCalibrationThatCannotBeUsedInPacketArithmetic)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::FALCON_K;
  for (const double value :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), 1e300,
        -1e300}) {
    SeyondCalibrationData calibration;
    calibration.v_angle_offset = value;
    EXPECT_THROW(SeyondDecoder(config, [](auto, auto) {}, calibration), std::invalid_argument);
  }
}

TEST(SeyondDecoder, RejectsCorruptionAndTruncation)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Invalid packet published"; });
  SeyondEnBlock block{};
  block.points[0].radius = 400;
  auto data = make_packet<SeyondDataPacket>(7, 1, block);
  ASSERT_TRUE(seyond_packet_is_valid(data));
  data.back() ^= 1;
  EXPECT_FALSE(seyond_packet_is_valid(data));
  EXPECT_EQ(decoder.unpack(data).points_unpacked, 0U);
  data.resize(30);
  EXPECT_EQ(decoder.unpack(data).points_unpacked, 0U);
}

TEST(SeyondDecoder, CompactRequiresCalibration)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Uncalibrated cloud published"; });
  SeyondCoBlock block{};
  block.points[0].radius = 400;
  EXPECT_EQ(decoder.unpack(make_packet<SeyondDataPacket>(13, 1, block)).points_unpacked, 0U);
}

TEST(SeyondDecoder, FalconMinimalSinglePacketAndOutOfEffectiveNpsRange)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::FALCON_K;
  SeyondDecoder decoder(config, [](auto, auto) {});
  SeyondBlock block{};
  block.header.h_angle = 20000;
  block.header.v_angle = 10000;
  block.points[0].radius = 200;
  EXPECT_EQ(decoder.unpack(make_packet<SeyondFalconDataPacket>(1, 1, block)).points_unpacked, 1U);
}

TEST(SeyondDecoder, RejectsInvalidReturnModesAndMismatchedLayouts)
{
  SeyondSensorConfiguration config{};
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  SeyondDecoder decoder(config, [](auto, auto) { FAIL() << "Invalid return layout published"; });
  SeyondEnBlock single{};
  single.points[0].radius = 400;
  for (uint8_t mode : {0, 2, 3, 4}) {
    EXPECT_EQ(decoder.unpack(make_packet<SeyondDataPacket>(7, mode, single)).points_unpacked, 0U);
  }
  SeyondEnBlockDual dual{};
  dual.points[0].radius = 400;
  EXPECT_EQ(decoder.unpack(make_packet<SeyondDataPacket>(7, 1, dual)).points_unpacked, 0U);
  EXPECT_EQ(decoder.telemetry().unsupported_packets.load(), 5U);
}

TEST(SeyondDecoder, UsesSelectedScanOriginAndClassifiesDualReturns)
{
  for (bool sensor_time : {false, true}) {
    SeyondSensorConfiguration config{};
    config.sensor_model = SeyondSensorModel::ROBIN_W;
    config.use_sensor_time = sensor_time;
    NebulaPointCloudPtr cloud;
    uint64_t stamp = 0;
    SeyondDecoder decoder(config, [&](auto points, auto timestamp) {
      cloud = points;
      stamp = timestamp;
    });
    SeyondEnBlockDual dual{};
    dual.points[0].radius = 400;
    dual.points[0].intensity = 200;
    dual.points[4].radius = 800;
    dual.points[4].intensity = 100;
    EXPECT_EQ(
      decoder.unpack(make_packet<SeyondDataPacket>(7, 3, dual), 2000000000ULL).points_unpacked, 2U);
    ASSERT_TRUE(cloud);
    ASSERT_EQ(cloud->size(), 2U);
    EXPECT_EQ(stamp, sensor_time ? 1000000000ULL : 2000000000ULL);
    EXPECT_EQ((*cloud)[0].return_type, static_cast<uint8_t>(ReturnType::STRONGEST));
    EXPECT_EQ((*cloud)[1].return_type, static_cast<uint8_t>(ReturnType::LAST));
  }
}

TEST(SeyondDecoder, RecordedPayloads)
{
  const auto * fixture = std::getenv("NEBULA_SEYOND_UDP_FIXTURE");
  const auto * model = std::getenv("NEBULA_SEYOND_MODEL");
  const auto * calibration_path = std::getenv("NEBULA_SEYOND_CALIBRATION");
  if (!fixture || !model || !calibration_path)
    GTEST_SKIP() << "Optional local recording not supplied";
  const auto calibration = SeyondCalibrationData::load_from_file(calibration_path);
  ASSERT_TRUE(calibration.has_value());
  SeyondSensorConfiguration config{};
  config.sensor_model = seyond_sensor_model_from_string(model);
  ASSERT_NE(config.sensor_model, SeyondSensorModel::UNKNOWN);
  size_t clouds = 0;
  size_t points = 0;
  SeyondDecoder decoder(
    config,
    [&](auto cloud, auto stamp) {
      EXPECT_GT(stamp, 0U);
      EXPECT_FALSE(cloud->empty());
      for (const auto & point : *cloud) {
        EXPECT_TRUE(std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z));
      }
      ++clouds;
      points += cloud->size();
    },
    calibration.value());
  std::ifstream stream(fixture, std::ios::binary);
  ASSERT_TRUE(stream.is_open());
  while (stream.peek() != std::char_traits<char>::eof()) {
    uint8_t header[4];
    ASSERT_TRUE(stream.read(reinterpret_cast<char *>(header), sizeof(header)));
    const size_t size = header[2] | (static_cast<size_t>(header[3]) << 8);
    std::vector<uint8_t> data(size);
    ASSERT_TRUE(stream.read(reinterpret_cast<char *>(data.data()), size));
    decoder.unpack(data);
  }
  EXPECT_GT(clouds, 0U);
  EXPECT_GT(points, 1000U);
  std::cout << "Seyond replay: clouds=" << clouds << " points=" << points << '\n';
}

TEST(SeyondDecoder, SharedValidationDoesNotRequireNetworkOrDeviceControl)
{
  for (auto model :
       {SeyondSensorModel::FALCON_K, SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    SeyondSensorConfiguration config;
    config.sensor_model = model;
    EXPECT_TRUE(validate_decoder_settings(config).has_value());
    EXPECT_NO_THROW(SeyondDecoder(config, [](auto, auto) {}));
    EXPECT_THROW(SeyondDecoder(config, {}), std::invalid_argument);
    config.return_mode = ReturnMode::UNKNOWN;
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
    EXPECT_THROW(SeyondDecoder(config, [](auto, auto) {}), std::invalid_argument);
    config.return_mode = ReturnMode::STRONGEST;
    config.fov.azimuth.start = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
  }
}

TEST(SeyondSettings, EverySupportedModelReturnAndReflectanceCombination)
{
  for (auto model :
       {SeyondSensorModel::FALCON_K, SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    for (auto mode : {ReturnMode::STRONGEST, ReturnMode::DUAL, ReturnMode::DUAL_LAST_STRONGEST}) {
      for (auto reflectance :
           {SeyondReflectanceMode::NONE, SeyondReflectanceMode::INTENSITY,
            SeyondReflectanceMode::REFLECTIVITY}) {
        SeyondSensorConfiguration config;
        config.sensor_model = model;
        config.return_mode = mode;
        config.reflectance_mode = reflectance;
        EXPECT_TRUE(validate_decoder_settings(config).has_value());
        EXPECT_NO_THROW(SeyondDecoder(config, [](auto, auto) {}));
      }
    }
  }
}

TEST(SeyondSettings, EveryValidationRejectionAndFovBoundary)
{
  SeyondSensorConfiguration valid;
  valid.sensor_model = SeyondSensorModel::ROBIN_W;
  auto config = valid;
  config.sensor_model = SeyondSensorModel::UNKNOWN;
  EXPECT_FALSE(validate_decoder_settings(config).has_value());
  config = valid;
  config.frame_id.clear();
  EXPECT_FALSE(validate_decoder_settings(config).has_value());
  config = valid;
  config.reflectance_mode = static_cast<SeyondReflectanceMode>(255);
  EXPECT_FALSE(validate_decoder_settings(config).has_value());
  for (auto mode : {ReturnMode::UNKNOWN, ReturnMode::TRIPLE, ReturnMode::SINGLE_FIRST}) {
    config = valid;
    config.return_mode = mode;
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
    EXPECT_THROW(SeyondDecoder(config, [](auto, auto) {}), std::invalid_argument);
  }
  for (size_t field = 0; field < 4; ++field) {
    for (float value :
         {-361.0F, 361.0F, std::numeric_limits<float>::quiet_NaN(),
          std::numeric_limits<float>::infinity(), -360.0F, 360.0F}) {
      config = valid;
      float * angles[] = {
        &config.fov.azimuth.start, &config.fov.azimuth.end, &config.fov.elevation.start,
        &config.fov.elevation.end};
      *angles[field] = value;
      EXPECT_EQ(validate_decoder_settings(config).has_value(), value == -360 || value == 360);
    }
  }
  EXPECT_THROW(SeyondDecoder(valid, {}), std::invalid_argument);
}
}  // namespace nebula::drivers

// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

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
  header.common.major_version = 4;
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

TEST(SeyondConfiguration, AllModelAliasesAndModeConversions)
{
  const std::vector<std::pair<std::string, std::string>> models{
    {"FalconK", "falcon_k"},
    {"RobinW", "robin_w"},
    {"RobinE1X", "robin_e1x"},
    {"HummingbirdD1", "hummingbird_d1"}};
  for (size_t i = 0; i < models.size(); ++i) {
    const auto model = static_cast<SeyondSensorModel>(i + 1);
    EXPECT_EQ(seyond_sensor_model_from_string(models[i].first), model);
    EXPECT_EQ(seyond_sensor_model_from_string(models[i].second), model);
    std::ostringstream stream;
    stream << model;
    EXPECT_EQ(stream.str(), models[i].first);
  }
  EXPECT_EQ(seyond_sensor_model_from_string("invalid"), SeyondSensorModel::UNKNOWN);
  std::ostringstream stream;
  stream << SeyondSensorModel::UNKNOWN;
  EXPECT_EQ(stream.str(), "Unknown");
  EXPECT_EQ(return_mode_from_string_seyond("Single"), ReturnMode::STRONGEST);
  EXPECT_EQ(return_mode_from_string_seyond("1"), ReturnMode::STRONGEST);
  EXPECT_EQ(return_mode_from_string_seyond("Dual"), ReturnMode::DUAL);
  EXPECT_EQ(return_mode_from_string_seyond("2"), ReturnMode::DUAL);
  EXPECT_EQ(return_mode_from_string_seyond("StrongestFurthest"), ReturnMode::DUAL_LAST_STRONGEST);
  EXPECT_EQ(return_mode_from_string_seyond("3"), ReturnMode::DUAL_LAST_STRONGEST);
  EXPECT_EQ(return_mode_from_string_seyond("invalid"), ReturnMode::UNKNOWN);
  EXPECT_EQ(reflectance_mode_from_string_seyond("Intensity"), SeyondReflectanceMode::INTENSITY);
  EXPECT_EQ(
    reflectance_mode_from_string_seyond("Reflectivity"), SeyondReflectanceMode::REFLECTIVITY);
  EXPECT_EQ(reflectance_mode_from_string_seyond("None"), SeyondReflectanceMode::NONE);
  const std::vector<std::string> sync_modes{"Host", "PTP", "GPS", "File", "NTP"};
  for (size_t i = 0; i < sync_modes.size(); ++i) {
    EXPECT_EQ(sync_mode_from_string_seyond(sync_modes[i]), static_cast<SeyondSyncMode>(i));
  }
  EXPECT_THROW(sync_mode_from_string_seyond("invalid"), std::invalid_argument);
}

TEST(SeyondConfiguration, JsonRoundTripAndIntegerBoundaryRejections)
{
  SeyondSensorConfiguration config;
  config.sensor_model = SeyondSensorModel::ROBIN_E1X;
  config.connection = {"127.0.0.1", "127.0.0.2", "255.0.0.0", "0.0.0.0", 1, 0, 65535};
  config.connection.multicast_ip = "239.1.2.3";
  config.fov.azimuth = {10, 20};
  config.fov.elevation = {-10, 10};
  const nlohmann::json original = config;
  const auto restored = original.get<SeyondSensorConfiguration>();
  EXPECT_EQ(nlohmann::json(restored), original);
  for (const auto & field : {"sensor_model", "return_mode", "reflectance_mode", "sync_mode"}) {
    for (const nlohmann::json & value :
         {nlohmann::json(-1), nlohmann::json(256), nlohmann::json(1.5), nlohmann::json("1"),
          nlohmann::json(std::numeric_limits<uint64_t>::max())}) {
      auto invalid = original;
      invalid[field] = value;
      EXPECT_THROW(invalid.get<SeyondSensorConfiguration>(), std::invalid_argument);
    }
  }
  for (const auto & field :
       {"udp_port", "udp_message_port", "udp_status_port", "udp_source_port"}) {
    for (int value : {-1, 65536}) {
      auto invalid = original;
      invalid["connection"][field] = value;
      EXPECT_THROW(invalid.get<SeyondSensorConfiguration>(), std::invalid_argument);
    }
  }
  auto missing = original;
  missing["connection"].erase("sensor_ip");
  EXPECT_THROW(missing.get<SeyondSensorConfiguration>(), nlohmann::json::out_of_range);
  auto defaults = original;
  for (const auto & field :
       {"return_mode", "reflectance_mode", "sync_mode", "frame_rate", "horizontal_roi",
        "vertical_roi"})
    defaults.erase(field);
  for (const auto & field :
       {"netmask", "gateway", "udp_message_port", "udp_status_port", "udp_source_port",
        "multicast_ip"}) {
    defaults["connection"].erase(field);
  }
  EXPECT_NO_THROW(defaults.get<SeyondSensorConfiguration>());
  EXPECT_TRUE(defaults.get<SeyondSensorConfiguration>().connection.multicast_ip.empty());
  EXPECT_EQ(defaults.get<SeyondSensorConfiguration>().connection.udp_source_port, 0);
  auto boundary = original;
  boundary["connection"]["udp_source_port"] = 65535;
  EXPECT_EQ(boundary.get<SeyondSensorConfiguration>().connection.udp_source_port, 65535);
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
  for (const auto model :
       {SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    SCOPED_TRACE(static_cast<int>(model));
    SeyondSensorConfiguration config{};
    config.sensor_model = model;
    const uint8_t type = model == SeyondSensorModel::ROBIN_W     ? 13
                         : model == SeyondSensorModel::ROBIN_E1X ? 19
                                                                 : 22;
    SeyondCalibrationData calibration;
    const size_t size = model == SeyondSensorModel::HUMMINGBIRD_D1
                          ? 10 + 192 * 256 * 4
                          : 10 + 4 * 65 * (model == SeyondSensorModel::ROBIN_W ? 6 : 24) * 8 * 4;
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
    EXPECT_FALSE(missing.has_compact_calibration());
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
  expect_malformed_headers<SeyondDataPacket, SeyondEnBlock>(SeyondSensorModel::ROBIN_E1X, 5);
  expect_malformed_headers<SeyondDataPacket, SeyondCoBlock>(SeyondSensorModel::HUMMINGBIRD_D1, 22);
}

class CalibrationFileTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char path[] = "/tmp/nebula-calibration-XXXXXX";
    const int fd = mkstemp(path);
    ASSERT_GE(fd, 0);
    close(fd);
    path_ = path;
  }
  void TearDown() override { std::remove(path_.c_str()); }
  std::string path_;
};

TEST_F(CalibrationFileTest, ContainerRoundTripAndCorruptHeaders)
{
  SeyondCalibrationData data;
  data.v_angle_offset = -1.25;
  data.angle_hv_table = {0, 1, 2};
  data.geo_yaml = {3, 4};
  data.sn_yaml = {5};
  ASSERT_TRUE(data.save_to_file(path_).has_value());
  const auto loaded = SeyondCalibrationData::load_from_file(path_);
  ASSERT_TRUE(loaded.has_value());
  EXPECT_DOUBLE_EQ(loaded.value().v_angle_offset, -1.25);
  EXPECT_EQ(loaded.value().angle_hv_table, data.angle_hv_table);
  EXPECT_EQ(loaded.value().geo_yaml, data.geo_yaml);
  EXPECT_EQ(loaded.value().sn_yaml, data.sn_yaml);
  for (const size_t size : {12U, 15U, 35U, 40U}) {
    ASSERT_TRUE(data.save_to_file(path_).has_value());
    ASSERT_EQ(truncate(path_.c_str(), size), 0);
    EXPECT_FALSE(SeyondCalibrationData::load_from_file(path_).has_value());
  }
  data.v_angle_offset = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(data.save_to_file(path_).has_value());
  EXPECT_FALSE(SeyondCalibrationData::load_from_file(path_).has_value());
  EXPECT_FALSE(SeyondCalibrationData::load_from_file(path_ + "/missing").has_value());
  EXPECT_FALSE(data.save_to_file(path_ + "/missing").has_value());
}

TEST_F(CalibrationFileTest, LegacyRawAndTextPrefixedTables)
{
  for (bool prefix : {false, true}) {
    {
      std::ofstream stream(path_, std::ios::binary | std::ios::trunc);
      if (prefix) stream << "1.25\n";
      const char table[] = {'x', '\0', 'y'};
      stream.write(table, sizeof(table));
    }
    const auto loaded = SeyondCalibrationData::load_from_file(path_);
    ASSERT_TRUE(loaded.has_value());
    EXPECT_DOUBLE_EQ(loaded.value().v_angle_offset, prefix ? 1.25 : 0);
    EXPECT_EQ(loaded.value().angle_hv_table, (std::vector<uint8_t>{'x', 0, 'y'}));
  }
}

TEST(SeyondCalibration, NormalizesOnlySupportedCompletePacketWrappers)
{
  for (uint8_t type : {100, 101, 103, 104}) {
    detail::SeyondDataPacketHeader header{};
    header.common.magic_number = 0x176a;
    header.common.size = sizeof(header) + 3;
    header.type = type;
    SeyondCalibrationData data;
    data.angle_hv_table.resize(sizeof(header) + 5, 42);
    std::memcpy(data.angle_hv_table.data(), &header, sizeof(header));
    data.normalize_angle_hv_table();
    EXPECT_EQ(data.angle_hv_table, (std::vector<uint8_t>{42, 42, 42}));
    data.normalize_angle_hv_table();
    EXPECT_EQ(data.angle_hv_table.size(), 3U);
    header.common.size = sizeof(header) - 1;
    data.angle_hv_table.resize(sizeof(header));
    std::memcpy(data.angle_hv_table.data(), &header, sizeof(header));
    const auto before = data.angle_hv_table;
    data.normalize_angle_hv_table();
    EXPECT_EQ(data.angle_hv_table, before);
  }
}
}  // namespace
}  // namespace nebula::drivers

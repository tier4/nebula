// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include "nebula_robosense_common/robosense_diagnostics.hpp"
#include "nebula_robosense_decoders/decoders/e1.hpp"
#include "nebula_robosense_decoders/decoders/em4.hpp"
#include "nebula_robosense_decoders/decoders/emx.hpp"
#include "nebula_robosense_decoders/decoders/robosense_decoder_directional.hpp"
#include "nebula_robosense_decoders/decoders/robosense_info_decoder.hpp"
#include "nebula_robosense_decoders/directional_calibration.hpp"
#include "nebula_robosense_decoders/robosense_decoder_settings.hpp"
#include "nebula_robosense_decoders/robosense_driver.hpp"
#include "nebula_robosense_decoders/robosense_info_driver.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nebula::drivers
{
namespace
{
class TestLogger : public loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string &) override {}
  void error(const std::string &) override {}
  std::shared_ptr<loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<TestLogger>();
  }
};

struct SmallEMX : EMX
{
  static constexpr size_t max_scan_buffer_points = 20 * 192;
};

template <typename T>
std::vector<uint8_t> bytes(const T & packet)
{
  std::vector<uint8_t> raw(sizeof(packet));
  std::memcpy(raw.data(), &packet, sizeof(packet));
  return raw;
}

template <typename SensorT>
typename SensorT::packet_t make_packet(uint16_t sequence, uint8_t mode = 4)
{
  typename SensorT::packet_t packet{};
  constexpr uint8_t magic[] = {0x55, 0xaa, 0x5a, 0xa5};
  std::memcpy(&packet.header, magic, sizeof(magic));
  packet.header.pkt_seq = sequence;
  packet.header.return_mode = mode;
  packet.header.timestamp.seconds = 100;
  for (auto & block : packet.body.blocks) {
    block.units[0].distance = 200;
    block.units[0].reflectivity = 42;
  }
  return packet;
}

TEST(DirectionalDecoder, PacketLayoutsMatchSdk)
{
  EXPECT_EQ(sizeof(E1::packet_t), 1200U);
  EXPECT_EQ(sizeof(EM4::packet_t), 1084U);
  EXPECT_EQ(sizeof(EMX::packet_t), 812U);
  EXPECT_EQ(sizeof(robosense_packet::emx::InfoPacket), 654U);
  EXPECT_EQ(offsetof(robosense_packet::emx::InfoPacket, time_sync_status), 101U);
  EXPECT_EQ(offsetof(robosense_packet::emx::InfoPacket, pitch_angle), 140U);
}

TEST(DirectionalDecoder, SdkReturnOrderingAndRanges)
{
  auto em4 = make_packet<EM4>(1, 0);
  EXPECT_EQ(EM4::get_msop_return_type(em4, 0), ReturnType::FIRST);
  EXPECT_EQ(EM4::get_msop_return_type(em4, 1), ReturnType::SECOND);
  auto emx = make_packet<EMX>(1, 0);
  EXPECT_EQ(EMX::get_msop_return_type(emx, 0), ReturnType::FIRST);
  EXPECT_EQ(EMX::get_msop_return_type(emx, 1), ReturnType::LAST);
  emx.header.return_mode = 5;
  EXPECT_EQ(EMX::get_msop_return_type(emx, 0), ReturnType::LAST);
  emx.header.return_mode = 6;
  EXPECT_EQ(EMX::get_msop_return_type(emx, 0), ReturnType::FIRST);
  EXPECT_FLOAT_EQ(EMX::min_range, 0.2F);
  EXPECT_FLOAT_EQ(EMX::max_range, 300.F);
  EXPECT_FLOAT_EQ(EM4::min_range, 0.5F);
  EXPECT_FLOAT_EQ(EM4::max_range, 350.F);
}

TEST(DirectionalDecoder, InvalidPacketsCannotRepublishCompletedScan)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->use_sensor_time = true;
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(192);
  RobosenseDecoderDirectional<SmallEMX> decoder(
    config, calibration, std::make_shared<TestLogger>());
  for (uint16_t sequence = 1; sequence <= 20; ++sequence) {
    EXPECT_GE(decoder.unpack(bytes(make_packet<EMX>(sequence))), 0);
  }
  EXPECT_GE(decoder.unpack(bytes(make_packet<EMX>(1))), 0);
  ASSERT_TRUE(decoder.has_scanned());
  auto [cloud, stamp] = decoder.get_pointcloud();
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->size(), 20U * 192U);
  EXPECT_DOUBLE_EQ(stamp, 100.0);
  for (const auto & point : *cloud) {
    EXPECT_TRUE(std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z));
    EXPECT_GT(point.x * point.x + point.y * point.y + point.z * point.z, 0.9F);
  }
  EXPECT_LT(decoder.unpack({}), 0);
  EXPECT_FALSE(decoder.has_scanned());
  auto packet = make_packet<EMX>(2);
  packet.header.surface_id = 2;
  EXPECT_LT(decoder.unpack(bytes(packet)), 0);
  packet = make_packet<EMX>(0);
  EXPECT_LT(decoder.unpack(bytes(packet)), 0);
  packet = make_packet<EMX>(2);
  packet.header.timestamp.microseconds = 1000000;
  EXPECT_LT(decoder.unpack(bytes(packet)), 0);
  auto raw = bytes(make_packet<EMX>(2));
  raw[0] = 0;
  EXPECT_LT(decoder.unpack(raw), 0);
  raw.push_back(0);
  EXPECT_LT(decoder.unpack(raw), 0);
}

TEST(DirectionalDecoder, LargeForwardLossStillRecognizesNextFrame)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->use_sensor_time = true;
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(192);
  RobosenseDecoderDirectional<SmallEMX> decoder(
    config, calibration, std::make_shared<TestLogger>());
  for (const auto sequence : {1, 2, 100, 101}) {
    ASSERT_GE(decoder.unpack(bytes(make_packet<EMX>(sequence))), 0);
    EXPECT_FALSE(decoder.has_scanned());
  }
  ASSERT_GE(decoder.unpack(bytes(make_packet<EMX>(1))), 0);
  ASSERT_TRUE(decoder.has_scanned());
  const auto [cloud, stamp] = decoder.get_pointcloud();
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->size(), 4U * 192U);
  EXPECT_DOUBLE_EQ(stamp, 100.0);
}

TEST(DirectionalDecoder, InfoSpecializationsAreVisibleToConsumers)
{
  auto logger = std::make_shared<TestLogger>();
  RobosenseInfoDecoder<EM4> em4(logger);
  RobosenseInfoDecoder<EMX> emx(logger);
  EXPECT_FALSE(em4.parse_packet({}));
  EXPECT_FALSE(emx.parse_packet({}));
  robosense_packet::emx::InfoPacket256 packet{};
  constexpr char serial[] = "123456789ABCDEFG";
  static_assert(sizeof(serial) - 1 == sizeof(packet.sn));
  std::memcpy(packet.sn, serial, sizeof(packet.sn));
  ASSERT_TRUE(emx.parse_packet(bytes(packet)));
  EXPECT_EQ(emx.get_sensor_info().at("sn"), "123456789ABCDEFG");
  packet.sn[3] = 0;
  ASSERT_TRUE(emx.parse_packet(bytes(packet)));
  EXPECT_EQ(emx.get_sensor_info().at("sn"), "123");
}

TEST(DirectionalDecoder, SharedCalibrationChecksEveryDirectionalTable)
{
  for (const auto model : {SensorModel::ROBOSENSE_EM4, SensorModel::ROBOSENSE_EMX}) {
    const auto calibration = make_directional_calibration(model);
    ASSERT_TRUE(directional_calibration_ready(model, *calibration));
    calibration->half_vcsel_yaw_offset.pop_back();
    EXPECT_FALSE(directional_calibration_ready(model, *calibration));
  }
}

TEST(DirectionalDecoder, EmxUsesActualSyncStatusAndCalibrationOffsets)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_EMX;
  RobosenseInfoDriver driver(config, std::make_shared<TestLogger>());
  robosense_packet::emx::InfoPacket packet{};
  packet.work_mode = 1;
  packet.time_mode = 3;
  packet.time_sync_status = 0;
  packet.pitch_angle[0] = -1234;
  packet.yaw_offset[0] = -12;
  EXPECT_EQ(driver.decode_info_packet(bytes(packet)), Status::OK);
  EXPECT_FALSE(driver.get_sync_status());
  EXPECT_EQ(driver.get_sensor_calibration().pixel_pitch[0], -1234);
  EXPECT_EQ(driver.get_sensor_calibration().half_vcsel_yaw_offset[0], -12);
  packet.work_mode = 0;
  packet.time_sync_status = 1;
  EXPECT_EQ(driver.decode_info_packet(bytes(packet)), Status::OK);
  EXPECT_TRUE(driver.get_sync_status());
  EXPECT_EQ(driver.get_sensor_info().at("time_sync_mode"), "gptp");
}

TEST(DirectionalDecoder, Em4WaitsForCalibrationNotStatusOnly)
{
  EM4 sensor;
  robosense_packet::em4::CombinedInfo info{};
  info.packet1_received = true;
  EXPECT_TRUE(sensor.get_sensor_calibration(info).surface_pitch_offset.empty());
  info.calibration_received = true;
  EXPECT_EQ(sensor.get_sensor_calibration(info).surface_pitch_offset.size(), 4U);
  auto packet = make_packet<EM4>(1);
  packet.header.pack_mode = 3;
  EXPECT_FALSE(EM4::is_valid_packet(packet));
}

// Optional UDP fixture produced by extract_udp_fixture.py. No capture is shipped with the tests.
TEST(DirectionalDecoder, OptionalEmxCaptureProducesFiniteNonblankClouds)
{
  const auto * path = std::getenv("NEBULA_ROBOSENSE_EMX_UDP_FIXTURE");
  if (!path) GTEST_SKIP() << "No environmental EMX UDP fixture supplied";
  std::ifstream stream(path, std::ios::binary);
  ASSERT_TRUE(stream);
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_EMX;
  const auto logger = std::make_shared<TestLogger>();
  config->frame_id = "robosense";
  config->return_mode = ReturnMode::SINGLE_STRONGEST;
  RobosenseInfoDriver info(config, logger);
  std::vector<std::vector<uint8_t>> msop;
  size_t info_count = 0;
  while (stream.peek() != std::char_traits<char>::eof()) {
    uint8_t header[4]{};
    ASSERT_TRUE(stream.read(reinterpret_cast<char *>(header), sizeof(header)));
    const uint16_t port = header[0] | (header[1] << 8);
    const uint16_t size = header[2] | (header[3] << 8);
    std::vector<uint8_t> packet(size);
    ASSERT_TRUE(stream.read(reinterpret_cast<char *>(packet.data()), size));
    if (port == 6699) {
      msop.push_back(std::move(packet));
    } else if (info.decode_info_packet(packet) == Status::OK) {
      ++info_count;
    }
  }
  ASSERT_GT(info_count, 0U);
  const auto calibration =
    std::make_shared<RobosenseCalibrationConfiguration>(info.get_sensor_calibration());
  ASSERT_EQ(calibration->pixel_pitch.size(), 192U);
  const bool sensor_calibrated = calibration->surface_pitch_offset.size() == 2;
  if (!sensor_calibrated) calibration->set_channel_size(192);
  config->use_sensor_time = true;
  RobosenseDriver driver(config, calibration, logger);
  size_t clouds = 0;
  size_t points = 0;
  for (const auto & packet : msop) {
    const auto [cloud, stamp] = driver.parse_cloud_packet(packet);
    if (!cloud) continue;
    EXPECT_TRUE(std::isfinite(stamp));
    ++clouds;
    points += cloud->size();
    for (const auto & point : *cloud) {
      ASSERT_TRUE(std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z));
      ASSERT_GT(point.x * point.x + point.y * point.y + point.z * point.z, 0.F);
      ASSERT_LT(point.channel, 192U);
    }
  }
  EXPECT_GT(clouds, 0U);
  EXPECT_GT(points, 0U);
  std::cout << "EMX capture: " << info_count << " DIFOP, " << msop.size() << " MSOP, " << clouds
            << " clouds, " << points << " finite nonblank points, calibration="
            << (sensor_calibrated ? "DIFOP" : "SDK defaults (no DIFOP2 in capture)") << '\n';
}

TEST(DirectionalDecoder, HostReceiveTimeAndE1BlockOffsetsAreConsistent)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_E1;
  config->frame_id = "robosense";
  config->return_mode = ReturnMode::SINGLE_STRONGEST;
  config->use_sensor_time = false;
  RobosenseDriver driver(config, nullptr, std::make_shared<TestLogger>());
  EXPECT_FALSE(std::get<0>(driver.parse_cloud_packet(bytes(make_packet<E1>(1)))));
  for (uint16_t sequence = 1; sequence <= 20; ++sequence) {
    auto packet = make_packet<E1>(sequence);
    packet.body.blocks[0].time_offset = 7;
    packet.body.blocks[0].units[0].x = 32767;
    driver.parse_cloud_packet(bytes(packet), 200000000000ULL + sequence * 100000ULL);
  }
  const auto [cloud, stamp] = driver.parse_cloud_packet(bytes(make_packet<E1>(1)), 200003000000ULL);
  ASSERT_TRUE(cloud);
  EXPECT_NEAR(stamp, 200.0001, 1e-9);
  EXPECT_EQ(cloud->front().time_stamp, 7000U);
}

TEST(DirectionalDecoder, DiagnosticsCannotReportOkForStaleOrUnsynchronizedData)
{
  EXPECT_EQ(robosense_diagnostic_summary({}, true).first, 3);
  EXPECT_EQ(robosense_diagnostic_summary({}, false).first, 1);
  EXPECT_EQ(robosense_diagnostic_summary({{"sync_status", "failed"}}, false).first, 1);
  EXPECT_EQ(robosense_diagnostic_summary({{"sync_status", "timeout"}}, false).first, 1);
  EXPECT_EQ(robosense_diagnostic_summary({{"sync_status", "success"}}, false).first, 0);
  EXPECT_EQ(robosense_diagnostic_summary({{"sync_status", "success"}}, true).first, 3);
}

TEST(DirectionalDecoder, SharesConfigurationAndCalibrationWithoutNetworkSettings)
{
  for (auto model :
       {SensorModel::ROBOSENSE_E1, SensorModel::ROBOSENSE_EM4, SensorModel::ROBOSENSE_EMX}) {
    auto config = std::make_shared<RobosenseSensorConfiguration>();
    config->sensor_model = model;
    config->frame_id = "offline";
    config->return_mode = ReturnMode::SINGLE_STRONGEST;
    EXPECT_TRUE(validate_decoder_settings(*config).has_value());
    const auto calibration = make_directional_calibration(model);
    EXPECT_TRUE(directional_calibration_ready(model, *calibration));
    EXPECT_NO_THROW(RobosenseDriver(config, calibration, std::make_shared<TestLogger>()));
    RobosenseDriver driver(config, calibration, std::make_shared<TestLogger>());
    const auto rejected = driver.decode_packet({}, 1);
    ASSERT_FALSE(rejected.has_value());
    EXPECT_EQ(rejected.error(), RobosenseDecodeError::PACKET_PARSE_FAILED);
    if (model != SensorModel::ROBOSENSE_E1) {
      auto invalid_calibration = std::make_shared<RobosenseCalibrationConfiguration>(*calibration);
      invalid_calibration->half_vcsel_yaw_offset.clear();
      EXPECT_THROW(
        RobosenseDriver(config, invalid_calibration, std::make_shared<TestLogger>()),
        std::invalid_argument);
    }
    config->return_mode = ReturnMode::UNKNOWN;
    EXPECT_FALSE(validate_decoder_settings(*config).has_value());
    EXPECT_THROW(
      RobosenseDriver(config, calibration, std::make_shared<TestLogger>()), std::invalid_argument);
  }
  RobosenseSensorConfiguration config;
  config.sensor_model = SensorModel::ROBOSENSE_E1;
  config.frame_id = "offline";
  config.return_mode = ReturnMode::DUAL;
  EXPECT_FALSE(validate_decoder_settings(config).has_value());
  config.return_mode = ReturnMode::SINGLE_STRONGEST;
  config.scan_phase = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate_decoder_settings(config).has_value());
  EXPECT_THROW(
    RobosenseDriver(nullptr, nullptr, std::make_shared<TestLogger>()), std::invalid_argument);
}
TEST(RobosenseSettings, EverySupportedModelAndReturnMode)
{
  for (auto model :
       {SensorModel::ROBOSENSE_BPEARL_V3, SensorModel::ROBOSENSE_BPEARL_V4,
        SensorModel::ROBOSENSE_HELIOS, SensorModel::ROBOSENSE_E1, SensorModel::ROBOSENSE_EM4,
        SensorModel::ROBOSENSE_EMX}) {
    for (auto mode :
         {ReturnMode::SINGLE_FIRST, ReturnMode::SINGLE_LAST, ReturnMode::SINGLE_STRONGEST,
          ReturnMode::DUAL}) {
      RobosenseSensorConfiguration config;
      config.sensor_model = model;
      config.frame_id = "lidar";
      config.return_mode = mode;
      EXPECT_EQ(
        validate_decoder_settings(config).has_value(),
        model != SensorModel::ROBOSENSE_E1 || mode == ReturnMode::SINGLE_STRONGEST);
    }
  }
}

TEST(RobosenseSettings, EveryValidationRejectionAndNumericBoundary)
{
  RobosenseSensorConfiguration valid;
  valid.sensor_model = SensorModel::ROBOSENSE_EMX;
  valid.frame_id = "lidar";
  valid.return_mode = ReturnMode::SINGLE_STRONGEST;
  for (auto model : {SensorModel::UNKNOWN, SensorModel::HESAI_PANDAR64}) {
    auto config = valid;
    config.sensor_model = model;
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
  }
  auto config = valid;
  config.frame_id.clear();
  EXPECT_FALSE(validate_decoder_settings(config).has_value());
  for (auto mode : {ReturnMode::UNKNOWN, ReturnMode::TRIPLE, ReturnMode::DUAL_LAST_STRONGEST}) {
    config = valid;
    config.return_mode = mode;
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
  }
  for (double value :
       {-1.0, 361.0, std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity()}) {
    config = valid;
    config.scan_phase = value;
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
  }
  for (double value : {0.0, 360.0}) {
    config = valid;
    config.scan_phase = value;
    EXPECT_TRUE(validate_decoder_settings(config).has_value());
  }
  for (double value :
       {-1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    config = valid;
    config.dual_return_distance_threshold = value;
    EXPECT_FALSE(validate_decoder_settings(config).has_value());
  }
  config = valid;
  config.dual_return_distance_threshold = 0;
  EXPECT_TRUE(validate_decoder_settings(config).has_value());
  EXPECT_THROW(RobosenseDriver(nullptr, nullptr, nullptr), std::invalid_argument);
  EXPECT_THROW(
    RobosenseDriver(std::make_shared<RobosenseSensorConfiguration>(valid), nullptr, nullptr),
    std::invalid_argument);
}

TEST(RobosenseSettings, EveryCalibrationReadinessCondition)
{
  for (auto model :
       {SensorModel::ROBOSENSE_E1, SensorModel::ROBOSENSE_EM4, SensorModel::ROBOSENSE_EMX}) {
    const auto calibration = make_directional_calibration(model);
    ASSERT_TRUE(calibration);
    EXPECT_TRUE(directional_calibration_ready(model, *calibration));
    if (model == SensorModel::ROBOSENSE_E1) continue;
    for (size_t field = 0; field < 3; ++field) {
      for (int change : {-1, 1}) {
        auto invalid = std::make_shared<RobosenseCalibrationConfiguration>(*calibration);
        auto & values = field == 0   ? invalid->pixel_pitch
                        : field == 1 ? invalid->half_vcsel_yaw_offset
                                     : invalid->surface_pitch_offset;
        values.resize(values.size() + change);
        EXPECT_FALSE(directional_calibration_ready(model, *invalid));
        auto config = std::make_shared<RobosenseSensorConfiguration>();
        config->sensor_model = model;
        config->frame_id = "lidar";
        config->return_mode = ReturnMode::SINGLE_STRONGEST;
        EXPECT_THROW(
          RobosenseDriver(config, invalid, std::make_shared<TestLogger>()), std::invalid_argument);
      }
    }
  }
  RobosenseCalibrationConfiguration empty;
  EXPECT_FALSE(directional_calibration_ready(SensorModel::UNKNOWN, empty));
  EXPECT_FALSE(directional_calibration_ready(SensorModel::HESAI_PANDAR64, empty));
  for (auto model :
       {SensorModel::ROBOSENSE_BPEARL_V3, SensorModel::ROBOSENSE_BPEARL_V4,
        SensorModel::ROBOSENSE_HELIOS}) {
    EXPECT_TRUE(directional_calibration_ready(model, empty));
    EXPECT_THROW(make_directional_calibration(model), std::invalid_argument);
  }
  EXPECT_THROW(make_directional_calibration(SensorModel::UNKNOWN), std::invalid_argument);
}
}  // namespace
}  // namespace nebula::drivers

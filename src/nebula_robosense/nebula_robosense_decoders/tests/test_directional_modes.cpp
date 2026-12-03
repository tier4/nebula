// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include <nebula_robosense_decoders/decoders/e1.hpp>
#include <nebula_robosense_decoders/decoders/em4.hpp>
#include <nebula_robosense_decoders/decoders/emx.hpp>
#include <nebula_robosense_decoders/decoders/robosense_decoder_directional.hpp>
#include <nebula_robosense_decoders/robosense_driver.hpp>
#include <nebula_robosense_decoders/robosense_info_driver.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace nebula::drivers
{
namespace
{
class QuietLogger : public loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string & message) override { warnings.push_back(message); }
  void error(const std::string &) override {}
  std::shared_ptr<loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<QuietLogger>();
  }
  std::vector<std::string> warnings;
};

template <typename Sensor>
struct BoundedSensor : Sensor
{
  static constexpr size_t max_scan_buffer_points =
    21 * Sensor::packet_t::n_blocks * Sensor::packet_t::n_channels;
};

template <typename Packet>
std::vector<uint8_t> wire(const Packet & packet)
{
  std::vector<uint8_t> result(sizeof(packet));
  std::memcpy(result.data(), &packet, sizeof(packet));
  return result;
}

template <typename Sensor>
typename Sensor::packet_t packet(uint16_t sequence, uint8_t mode)
{
  typename Sensor::packet_t result{};
  constexpr uint8_t magic[]{0x55, 0xaa, 0x5a, 0xa5};
  std::memcpy(&result.header, magic, sizeof(magic));
  result.header.pkt_seq = sequence;
  result.header.timestamp.seconds = 100;
  result.header.return_mode = mode;
  for (auto & block : result.body.blocks) {
    for (auto & point : block.units) {
      point.distance = 400;
      point.reflectivity = 42;
    }
  }
  return result;
}

template <typename Sensor>
void expect_frame(uint8_t mode, size_t channels, uint8_t packing = 0)
{
  auto make = [&](uint16_t sequence) {
    auto value = packet<Sensor>(sequence, mode);
    value.header.pack_mode = packing;
    return value;
  };
  SCOPED_TRACE(static_cast<int>(mode));
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->use_sensor_time = true;
  config->sensor_model = channels == 520 ? SensorModel::ROBOSENSE_EM4 : SensorModel::ROBOSENSE_EMX;
  config->frame_id = "lidar";
  config->return_mode = ReturnMode::SINGLE_STRONGEST;
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(channels);
  RobosenseDecoderDirectional<BoundedSensor<Sensor>> decoder(
    config, calibration, std::make_shared<QuietLogger>());
  RobosenseDriver driver(config, calibration, std::make_shared<QuietLogger>());
  for (uint16_t seq = 1; seq <= 20; ++seq) {
    ASSERT_GE(decoder.unpack(wire(make(seq))), 0);
    EXPECT_FALSE(decoder.has_scanned());
    EXPECT_FALSE(std::get<0>(driver.parse_cloud_packet(wire(make(seq)))));
  }
  ASSERT_GE(decoder.unpack(wire(make(1))), 0);
  ASSERT_TRUE(decoder.has_scanned());
  const auto [cloud, stamp] = decoder.get_pointcloud();
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->size(), 20 * Sensor::packet_t::n_blocks * Sensor::packet_t::n_channels);
  EXPECT_DOUBLE_EQ(stamp, 100.0);
  const auto [public_cloud, public_stamp] = driver.parse_cloud_packet(wire(make(1)));
  ASSERT_TRUE(public_cloud);
  EXPECT_EQ(public_cloud->size(), cloud->size());
  EXPECT_DOUBLE_EQ(public_stamp, stamp);
  for (size_t i = 0; i < cloud->size(); ++i) {
    const auto & point = (*cloud)[i];
    EXPECT_NEAR(point.x * point.x + point.y * point.y + point.z * point.z, 4.0F, 1e-4F);
    EXPECT_EQ(point.intensity, 42);
    EXPECT_LT(point.channel, channels);
    const auto block = i % Sensor::packet_t::n_blocks;
    EXPECT_EQ(
      point.return_type,
      static_cast<uint8_t>(Sensor::get_msop_return_type(packet<Sensor>(1, mode), block)));
  }
  EXPECT_LT(decoder.unpack({}), 0);
  EXPECT_FALSE(decoder.has_scanned());
  ASSERT_GE(decoder.unpack(wire(packet<Sensor>(2, mode))), 0);
  EXPECT_FALSE(decoder.has_scanned());
}

TEST(DirectionalModes, Em4CompleteFramesForEverySupportedWireMode)
{
  for (uint8_t packing : {0, 1, 0x80, 0x81}) {
    for (uint8_t mode : {0, 4, 5, 6}) expect_frame<EM4>(mode, 520, packing);
  }
}

TEST(DirectionalModes, EmxCompleteFramesForEverySupportedWireMode)
{
  for (uint8_t mode : {0, 1, 2, 4, 5, 6}) expect_frame<EMX>(mode, 192);
}

TEST(DirectionalModes, RejectsUnsupportedWireModesAndLayouts)
{
  for (uint8_t mode : {3, 7, 255}) {
    EXPECT_FALSE(EM4::is_valid_packet(packet<EM4>(1, mode)));
    EXPECT_FALSE(EMX::is_valid_packet(packet<EMX>(1, mode)));
    EXPECT_FALSE(E1::is_valid_packet(packet<E1>(1, mode)));
  }
  EXPECT_FALSE(E1::is_valid_packet(packet<E1>(1, 0)));
  auto em4 = packet<EM4>(1, 4);
  em4.header.pack_mode = 3;
  EXPECT_FALSE(EM4::is_valid_packet(em4));
  auto emx = packet<EMX>(1, 4);
  emx.header.surface_id = 2;
  EXPECT_FALSE(EMX::is_valid_packet(emx));
}

TEST(DirectionalModes, CalibratedEmxProjectionHasIndependentGeometryOracle)
{
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(192);
  // Raw calibration units: yaw 1/512 degree, pitch and mirror offset 1/200 degree.
  calibration->half_vcsel_yaw_offset[0] = 512;
  calibration->pixel_pitch[0] = 200;
  calibration->surface_pitch_offset[1] = 400;
  AngleCorrectorEMX corrector(calibration);
  auto data = packet<EMX>(1, 4);
  data.header.yaw_angle = 512;
  data.header.surface_id = 1;
  NebulaPoint point{};
  point.distance = 2;
  EMX sensor;
  sensor.populate_point_xyz(point, data, 0, 0, corrector);
  const double yaw = 2 * M_PI / 180;
  const double pitch = 3 * M_PI / 180;
  EXPECT_NEAR(point.x, 2 * std::cos(pitch) * std::cos(yaw), 1e-5);
  EXPECT_NEAR(point.y, 2 * std::cos(pitch) * std::sin(yaw), 1e-5);
  EXPECT_NEAR(point.z, 2 * std::sin(pitch), 1e-5);
}

template <typename Packet>
void expect_em4_calibration(RobosenseInfoDriver & driver)
{
  Packet packet{};
  packet.yaw_offset[0] = -12;
  packet.pitch_angle[519] = -1234;
  packet.surface_pitch_offset[3] = 42;
  ASSERT_EQ(driver.decode_info_packet(wire(packet)), Status::OK);
  const auto calibration = driver.get_sensor_calibration();
  ASSERT_EQ(calibration.half_vcsel_yaw_offset.size(), 26U);
  ASSERT_EQ(calibration.pixel_pitch.size(), 520U);
  ASSERT_EQ(calibration.surface_pitch_offset.size(), 4U);
  EXPECT_EQ(calibration.half_vcsel_yaw_offset.front(), -12);
  EXPECT_EQ(calibration.pixel_pitch.back(), -1234);
  EXPECT_EQ(calibration.surface_pitch_offset.back(), 42);
}

TEST(DirectionalInfo, EveryEm4CalibrationLayoutAndStatusBootstrap)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_EM4;
  RobosenseInfoDriver driver(config, std::make_shared<QuietLogger>());
  EXPECT_EQ(driver.get_status(), Status::OK);
  EXPECT_EQ(driver.get_return_mode(), ReturnMode::UNKNOWN);
  EXPECT_TRUE(driver.get_sensor_info().empty());
  EXPECT_FALSE(driver.get_sync_status());
  EXPECT_EQ(driver.decode_info_packet({}), Status::ERROR_1);
  expect_em4_calibration<robosense_packet::em4::InfoPacket2>(driver);
  expect_em4_calibration<robosense_packet::em4::InfoPacketCalibration>(driver);
  expect_em4_calibration<robosense_packet::em4::InfoPacketCalibration0624>(driver);
  const std::vector<ReturnMode> modes{
    ReturnMode::DUAL, ReturnMode::SINGLE_STRONGEST, ReturnMode::SINGLE_LAST,
    ReturnMode::SINGLE_FIRST, ReturnMode::UNKNOWN};
  const std::vector<int> flags{0, 4, 5, 6, 255};
  for (size_t i = 0; i < modes.size(); ++i) {
    robosense_packet::em4::InfoPacket packet{};
    packet.wave_mode = flags[i];
    packet.time_sync_mode = 3;
    packet.time_sync_status = 1;
    auto raw = wire(packet);
    if (i % 2) raw.resize(1248);
    ASSERT_EQ(driver.decode_info_packet(raw), Status::OK);
    EXPECT_EQ(driver.get_return_mode(), modes[i]);
    EXPECT_TRUE(driver.get_sync_status());
    EXPECT_EQ(driver.get_sensor_info().at("time_sync_mode"), "gptp");
  }
}

TEST(DirectionalInfo, EveryEmxLayoutAndCalibrationPrecedence)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_EMX;
  RobosenseInfoDriver driver(config, std::make_shared<QuietLogger>());
  EXPECT_EQ(driver.get_return_mode(), ReturnMode::UNKNOWN);
  EXPECT_FALSE(driver.get_sync_status());
  EXPECT_TRUE(driver.get_sensor_info().empty());
  robosense_packet::emx::InfoPacket256 status{};
  status.time_mode = 3;
  status.time_sync_status = 1;
  status.return_mode = 4;
  ASSERT_EQ(driver.decode_info_packet(wire(status)), Status::OK);
  EXPECT_EQ(driver.get_return_mode(), ReturnMode::SINGLE_STRONGEST);
  EXPECT_TRUE(driver.get_sync_status());
  EXPECT_EQ(driver.get_sensor_info().at("time_sync_mode"), "gptp");
  robosense_packet::emx::InfoPacket first{};
  first.wave_mode = 5;
  first.pitch_angle[0] = 100;
  ASSERT_EQ(driver.decode_info_packet(wire(first)), Status::OK);
  EXPECT_EQ(driver.get_return_mode(), ReturnMode::SINGLE_LAST);
  EXPECT_TRUE(driver.get_sensor_calibration().surface_pitch_offset.empty());
  robosense_packet::emx::InfoPacket2 second{};
  second.yaw_offset[23] = -5;
  second.pitch_angle[0] = -200;
  second.surface_pitch_offset[1] = 300;
  ASSERT_EQ(driver.decode_info_packet(wire(second)), Status::OK);
  const auto calibration = driver.get_sensor_calibration();
  EXPECT_EQ(calibration.pixel_pitch.front(), -200);
  EXPECT_EQ(calibration.half_vcsel_yaw_offset.back(), -5);
  EXPECT_EQ(calibration.surface_pitch_offset.back(), 300);
  EXPECT_EQ(driver.decode_info_packet({1, 2, 3}), Status::ERROR_1);
}

TEST(DirectionalInfo, E1SyncModesAndStatusValues)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_E1;
  RobosenseInfoDriver driver(config, std::make_shared<QuietLogger>());
  for (uint8_t mode : {0, 2, 3, 255}) {
    for (uint8_t sync : {0, 1, 2, 255}) {
      robosense_packet::e1::InfoPacket packet{};
      packet.time_mode = mode;
      packet.time_sync_status = sync;
      ASSERT_EQ(driver.decode_info_packet(wire(packet)), Status::OK);
      EXPECT_EQ(driver.get_sync_status(), sync == 1);
      EXPECT_EQ(driver.get_return_mode(), ReturnMode::UNKNOWN);
      EXPECT_EQ(
        driver.get_sensor_info().at("sync_status"), sync == 0   ? "failed"
                                                    : sync == 1 ? "success"
                                                    : sync == 2 ? "timeout"
                                                                : "n/a");
      EXPECT_FALSE(driver.get_sensor_info().at("time_sync_mode").empty());
    }
  }
}

TEST(DirectionalInfo, Em4AndEmxReportEverySupportedSynchronizationMode)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_EMX;
  RobosenseInfoDriver emx(config, std::make_shared<QuietLogger>());
  const std::vector<std::string> expected{"internal", "pps", "e2e", "gptp", "p2p", "n/a"};
  const std::vector<uint8_t> flags{0, 1, 2, 3, 4, 255};
  for (size_t i = 0; i < flags.size(); ++i) {
    robosense_packet::emx::InfoPacket256 status{};
    status.time_mode = flags[i];
    ASSERT_EQ(emx.decode_info_packet(wire(status)), Status::OK);
    EXPECT_EQ(emx.get_sensor_info().at("time_sync_mode"), expected[i]);
    EXPECT_FALSE(emx.get_sync_status());
  }
  config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_EM4;
  RobosenseInfoDriver em4(config, std::make_shared<QuietLogger>());
  for (const auto flag : flags) {
    robosense_packet::em4::InfoPacket status{};
    status.time_sync_mode = flag;
    ASSERT_EQ(em4.decode_info_packet(wire(status)), Status::OK);
    EXPECT_EQ(
      em4.get_sensor_info().at("time_sync_mode"), flag == 0   ? "internal"
                                                  : flag == 3 ? "gptp"
                                                              : "n/a");
    EXPECT_FALSE(em4.get_sync_status());
  }
}

TEST(DirectionalModes, AngleCorrectorsRejectAbsentCalibrationAndUseNominalEmxPitch)
{
  EXPECT_THROW(AngleCorrectorEM4(nullptr), std::runtime_error);
  EXPECT_THROW(AngleCorrectorEMX(nullptr), std::runtime_error);
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(192);
  calibration->pixel_pitch.assign(192, 0);
  AngleCorrectorEMX corrector(calibration);
  for (uint32_t channel : {0U, 95U, 191U}) {
    const auto angle = corrector.get_corrected_angle_data_emx(0, channel, 0);
    const auto degrees = (-4832 + static_cast<int>(channel) * 42) / 200.0;
    EXPECT_NEAR(angle.elevation_rad, degrees * M_PI / 180, 1e-6);
    EXPECT_EQ(angle.corrected_channel_id, channel);
  }
}

TEST(DirectionalModes, FirstPacketIsNotAClockStepAndZeroIsAValidOrigin)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->use_sensor_time = true;
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(192);
  auto logger = std::make_shared<QuietLogger>();
  RobosenseDecoderDirectional<BoundedSensor<EMX>> decoder(config, calibration, logger);
  auto data = packet<EMX>(1, 4);
  data.header.timestamp.seconds = 0;
  for (uint16_t sequence = 1; sequence <= 20; ++sequence) {
    data.header.pkt_seq = sequence;
    data.header.timestamp.microseconds = (sequence - 1) * 1000;
    ASSERT_GE(decoder.unpack(wire(data)), 0);
  }
  data.header.pkt_seq = 1;
  data.header.timestamp.microseconds = 20000;
  ASSERT_GE(decoder.unpack(wire(data)), 0);
  ASSERT_TRUE(decoder.has_scanned());
  const auto [cloud, stamp] = decoder.get_pointcloud();
  EXPECT_DOUBLE_EQ(stamp, 0);
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->size(), 20U * 192U);
  EXPECT_EQ((*cloud)[192].time_stamp, 1000000U);
  EXPECT_TRUE(logger->warnings.empty());
  RobosenseDecoderDirectional<BoundedSensor<EMX>> epoch_decoder(config, calibration, logger);
  ASSERT_GE(epoch_decoder.unpack(wire(packet<EMX>(1, 4))), 0);
  EXPECT_TRUE(logger->warnings.empty());
}

TEST(DirectionalModes, E1UsesSdkSingleRingAndBlockDirectionVectors)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->use_sensor_time = true;
  RobosenseDecoderDirectional<BoundedSensor<E1>> decoder(
    config, nullptr, std::make_shared<QuietLogger>());
  auto data = packet<E1>(1, 4);
  for (auto & block : data.body.blocks) block.units[0].x = 32767;
  for (uint16_t sequence = 1; sequence <= 20; ++sequence) {
    data.header.pkt_seq = sequence;
    ASSERT_GE(decoder.unpack(wire(data)), 0);
  }
  data.header.pkt_seq = 1;
  ASSERT_GE(decoder.unpack(wire(data)), 0);
  ASSERT_TRUE(decoder.has_scanned());
  const auto [cloud, stamp] = decoder.get_pointcloud();
  ASSERT_TRUE(cloud);
  ASSERT_EQ(cloud->size(), 20U * 96U);
  for (const auto & point : *cloud) {
    EXPECT_EQ(point.channel, 0);
    EXPECT_NEAR(point.x, 2.0 * 32767 / 32768, 1e-6);
    EXPECT_FLOAT_EQ(point.y, 0);
    EXPECT_FLOAT_EQ(point.z, 0);
  }
}

TEST(DirectionalModes, ClockStepsDropIncompleteFrameAndRecover)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->use_sensor_time = true;
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(192);
  RobosenseDecoderDirectional<BoundedSensor<EMX>> decoder(
    config, calibration, std::make_shared<QuietLogger>());
  auto data = packet<EMX>(1, 4);
  ASSERT_GE(decoder.unpack(wire(data)), 0);
  data.header.timestamp.seconds = 90;
  for (uint16_t seq = 1; seq <= 20; ++seq) {
    data.header.pkt_seq = seq;
    ASSERT_GE(decoder.unpack(wire(data)), 0);
  }
  data.header.pkt_seq = 1;
  ASSERT_GE(decoder.unpack(wire(data)), 0);
  ASSERT_TRUE(decoder.has_scanned());
  const auto [cloud, stamp] = decoder.get_pointcloud();
  EXPECT_DOUBLE_EQ(stamp, 90.0);
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->size(), 20U * 192U);
}
}  // namespace
}  // namespace nebula::drivers

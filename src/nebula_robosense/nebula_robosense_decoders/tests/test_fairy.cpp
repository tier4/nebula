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

#include "nebula_robosense_decoders/decoders/fairy.hpp"
#include "nebula_robosense_decoders/robosense_info_driver.hpp"

#include <nebula_core_common/loggers/console_logger.hpp>
#include <nebula_core_common/nebula_common.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace nebula::drivers
{
namespace
{

namespace fairy = robosense_packet::fairy;

/// Channel i looks at 15 - 0.3 * i degrees, so ring numbers count down from the top channel
float test_elevation(size_t channel_id)
{
  return 15.0f - 0.3f * static_cast<float>(channel_id);
}

std::shared_ptr<const RobosenseSensorConfiguration> make_config(ReturnMode return_mode)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::ROBOSENSE_FAIRY;
  config->return_mode = return_mode;
  config->scan_phase = 0.0;
  config->dual_return_distance_threshold = 0.1;
  return config;
}

/// A DIFOP packet with calibration for the first `n_channels` channels and the rest left zero,
/// as sent by the 96-beam (n_channels = 96) and 48-beam (n_channels = 48) variants
fairy::InfoPacket make_info_packet(size_t n_channels)
{
  fairy::InfoPacket info{};
  info.header = 0xA5FF005A11115555ULL;
  info.motor_speed = 600;
  info.return_mode = 0x00;
  info.serial_number.first_octet = 0x12;
  info.serial_number.sixth_octet = 0xAB;
  for (size_t i = 0; i < n_channels; ++i) {
    const float elevation = test_elevation(i);
    info.vertical_angles.angles[i].sign = elevation < 0 ? 0x01 : 0x00;
    info.vertical_angles.angles[i].angle =
      static_cast<uint16_t>(std::lround(std::fabs(elevation) * 100));
    info.horizontal_angles.angles[i].sign = 0x01;
    info.horizontal_angles.angles[i].angle = static_cast<uint16_t>(i + 1);
  }
  return info;
}

std::vector<uint8_t> to_bytes(const fairy::InfoPacket & info)
{
  std::vector<uint8_t> raw(sizeof(info));
  std::memcpy(raw.data(), &info, sizeof(info));
  return raw;
}

class FairyInfo : public ::testing::Test
{
protected:
  void decode(const fairy::InfoPacket & info)
  {
    ASSERT_EQ(driver_.get_status(), Status::OK);
    ASSERT_EQ(driver_.decode_info_packet(to_bytes(info)), Status::OK);
  }

  RobosenseInfoDriver driver_{
    make_config(ReturnMode::SINGLE_STRONGEST), std::make_shared<loggers::ConsoleLogger>("info")};
};

TEST(FairyLayout, BlockIndexFollowsBeamsAndReturns)
{
  const fairy::BlockLayout single_96{2, 1};
  EXPECT_EQ(single_96.groups_per_packet(), 4u);
  EXPECT_EQ(single_96.block_index(1, 0, 10), 2u);
  EXPECT_EQ(single_96.block_index(1, 0, 50), 3u);

  const fairy::BlockLayout dual_96{2, 2};
  EXPECT_EQ(dual_96.groups_per_packet(), 2u);
  EXPECT_EQ(dual_96.block_index(1, 1, 50), 7u);
  EXPECT_EQ(dual_96.block_index(0, 1, 0), 2u);

  const fairy::BlockLayout dual_48{1, 2};
  EXPECT_EQ(dual_48.groups_per_packet(), 4u);
  EXPECT_EQ(dual_48.block_index(3, 1, 47), 7u);
}

TEST(FairyLayout, LayoutIsReadFromTheMsopHeader)
{
  fairy::Header header{};
  header.lidar_mode = fairy::lidar_mode_48_beams;
  header.data_type[1] = fairy::echo_mode_dual;
  const auto dual_48 = fairy::BlockLayout::from_header(header);
  EXPECT_EQ(dual_48.blocks_per_return, 1u);
  EXPECT_EQ(dual_48.n_returns, 2u);
  EXPECT_EQ(dual_48.n_channels(), 48u);
  EXPECT_EQ(dual_48.channel_firing_offset_ns(47), 51040);

  header.lidar_mode = 0x02;
  header.data_type[1] = 0x00;
  const auto single_96 = fairy::BlockLayout::from_header(header);
  EXPECT_EQ(single_96.blocks_per_return, 2u);
  EXPECT_EQ(single_96.n_returns, 1u);
  EXPECT_EQ(single_96.n_channels(), 96u);
  EXPECT_EQ(single_96.channel_firing_offset_ns(95), 53856);
}

TEST(FairyLayout, HeaderTemperaturesAreLittleEndian)
{
  // Bytes as captured from a Fairy: 2664 little-endian, 26634 if read as big-endian
  const uint8_t bytes[2] = {0x68, 0x0A};
  fairy::Header header{};
  std::memcpy(
    reinterpret_cast<uint8_t *>(&header) + offsetof(fairy::Header, top_board_temperature), bytes,
    sizeof(bytes));
  EXPECT_EQ(header.top_board_temperature.value(), 2664);

  const uint8_t negative[2] = {0xFE, 0xFF};
  std::memcpy(
    reinterpret_cast<uint8_t *>(&header) + offsetof(fairy::Header, temperature), negative,
    sizeof(negative));
  EXPECT_EQ(header.temperature.value(), -2);
}

TEST(FairySensor, PointTimeOffsetUsesTheFiringGroupDuration)
{
  Fairy sensor;
  const auto single = make_config(ReturnMode::SINGLE_STRONGEST);
  // Block 2 holds channels 0-47 of the second firing group
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(2, 0, single), 69444);
  // Block 3 holds channels 48-95: channel 48 fires 31008 ns into the group
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(3, 0, single), 69444 + 31008);

  const auto dual = make_config(ReturnMode::DUAL);
  // In dual return mode a firing group spans 4 blocks
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(4, 0, dual), 69444);
}

struct ReturnModeCase
{
  uint8_t flag;
  ReturnMode expected;
  std::string name;
};

class FairyReturnMode : public FairyInfo, public ::testing::WithParamInterface<ReturnModeCase>
{
};

TEST_P(FairyReturnMode, DecodesTheDifopFlag)
{
  auto info = make_info_packet(96);
  info.return_mode = GetParam().flag;
  decode(info);
  EXPECT_EQ(driver_.get_return_mode(), GetParam().expected);
  EXPECT_EQ(driver_.get_sensor_info().at("return_mode"), GetParam().name);
}

INSTANTIATE_TEST_SUITE_P(
  AllModes, FairyReturnMode,
  ::testing::Values(
    ReturnModeCase{0x00, ReturnMode::SINGLE_STRONGEST, "strongest"},
    ReturnModeCase{0x01, ReturnMode::SINGLE_FIRST, "first"},
    ReturnModeCase{0x02, ReturnMode::SINGLE_LAST, "last"},
    ReturnModeCase{0x03, ReturnMode::DUAL, "dual"},
    ReturnModeCase{0x04, ReturnMode::UNKNOWN, "n/a"}));

TEST_F(FairyInfo, DecodesTimeSyncStatus)
{
  // As in the captured PCAPs: gPTP, not synchronized
  auto info = make_info_packet(96);
  info.time_sync_mode = 0x03;
  info.time_sync_status = 0x00;
  decode(info);
  EXPECT_FALSE(driver_.get_sync_status());
  auto sensor_info = driver_.get_sensor_info();
  EXPECT_EQ(sensor_info.at("time_sync_mode"), "gptp");
  EXPECT_EQ(sensor_info.at("sync_status"), "not_synchronized");

  info.time_sync_mode = 0x04;
  info.time_sync_status = 0x01;
  decode(info);
  EXPECT_TRUE(driver_.get_sync_status());
  sensor_info = driver_.get_sensor_info();
  EXPECT_EQ(sensor_info.at("time_sync_mode"), "e2e_l2");
  EXPECT_EQ(sensor_info.at("sync_status"), "synchronized");

  info.time_sync_mode = 0x07;
  info.time_sync_status = 0x02;
  decode(info);
  EXPECT_FALSE(driver_.get_sync_status());
  sensor_info = driver_.get_sensor_info();
  EXPECT_EQ(sensor_info.at("time_sync_mode"), "n/a");
  EXPECT_EQ(sensor_info.at("sync_status"), "n/a");
}

TEST_F(FairyInfo, DecodesCalibrationOf96Beams)
{
  decode(make_info_packet(96));
  auto calibration = driver_.get_sensor_calibration();
  ASSERT_EQ(calibration.calibration.size(), 96u);
  EXPECT_NEAR(calibration.calibration[0].elevation, 15.0f, 1e-4);
  EXPECT_NEAR(calibration.calibration[95].elevation, -13.5f, 1e-4);
  EXPECT_NEAR(calibration.calibration[95].azimuth, -0.96f, 1e-4);

  calibration.create_corrected_channels();
  EXPECT_EQ(calibration.calibration[0].channel, 95u);
  EXPECT_EQ(calibration.calibration[95].channel, 0u);
}

TEST_F(FairyInfo, LeavesOutUnusedEntriesOf48Beams)
{
  decode(make_info_packet(48));
  auto calibration = driver_.get_sensor_calibration();
  ASSERT_EQ(calibration.calibration.size(), 48u);

  // Channel IDs are contiguous: 0 for the lowest, 47 for the highest channel
  calibration.create_corrected_channels();
  std::vector<uint16_t> channels;
  for (const auto & correction : calibration.calibration) {
    channels.push_back(correction.channel);
  }
  std::sort(channels.begin(), channels.end());
  for (size_t i = 0; i < channels.size(); ++i) {
    EXPECT_EQ(channels[i], i);
  }
  EXPECT_EQ(calibration.calibration[0].channel, 47u);
}

TEST_F(FairyInfo, KeepsAllEntriesIfOnlySomeUpperChannelsAreZero)
{
  auto info = make_info_packet(96);
  info.vertical_angles.angles[60] = {};
  info.horizontal_angles.angles[60] = {};
  decode(info);
  EXPECT_EQ(driver_.get_sensor_calibration().calibration.size(), 96u);
}

TEST_F(FairyInfo, DecodesSensorInfoWithManualConversions)
{
  // Values as captured from a Fairy in single return mode
  auto info = make_info_packet(48);
  info.realtime_motor_speed = 600;
  info.mainboard_input_voltage = 1267;
  info.operating_status.voltage_main = 1156;
  info.operating_status.voltage_12v = 1218;
  info.operating_status.mainboard_transmit_temperature = 7304;
  info.operating_status.current_main = 42;
  info.time.seconds = 1068;
  info.time.microseconds = 342433;
  info.app_firmware_version.second_octet = 0x26;
  info.app_firmware_version.fifth_octet = 0x03;
  info.motor_firmware_version.second_octet = 0x25;
  decode(info);

  const auto sensor_info = driver_.get_sensor_info();
  EXPECT_EQ(sensor_info.at("motor_speed"), "600");
  EXPECT_EQ(sensor_info.at("realtime_motor_speed"), "600");
  EXPECT_EQ(sensor_info.at("serial_number"), "1200000000ab");
  EXPECT_EQ(sensor_info.at("app_firmware_version"), "0026000003");
  EXPECT_EQ(sensor_info.at("motor_firmware_version"), "0025000000");
  EXPECT_EQ(sensor_info.at("time"), "1068342433000");
  EXPECT_NEAR(std::stof(sensor_info.at("mainboard_input_voltage")), 12.67f, 1e-4);
  EXPECT_NEAR(std::stof(sensor_info.at("voltage_main")), 11.56f, 1e-4);
  EXPECT_NEAR(std::stof(sensor_info.at("voltage_12v")), 12.18f, 1e-4);
  EXPECT_NEAR(std::stof(sensor_info.at("mainboard_transmit_temperature")), 73.04f, 1e-4);
  EXPECT_EQ(sensor_info.at("current_main_raw"), "42");
  EXPECT_EQ(sensor_info.count("voltage_main_raw"), 0u);
}

}  // namespace
}  // namespace nebula::drivers

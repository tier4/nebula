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

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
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

TEST(FairyLayout, PacketSizesMatchTheWireFormat)
{
  EXPECT_EQ(sizeof(fairy::Header), 42u);
  EXPECT_EQ(sizeof(fairy::Packet), 1248u);
  EXPECT_EQ(sizeof(fairy::InfoPacket), 1248u);
  EXPECT_EQ(offsetof(fairy::InfoPacket, return_mode), 300u);
  EXPECT_EQ(offsetof(fairy::InfoPacket, vertical_angles), 468u);
  EXPECT_EQ(offsetof(fairy::InfoPacket, horizontal_angles), 756u);
}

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

TEST(FairyInfo, DecodesCalibrationAndReturnMode)
{
  fairy::InfoPacket info{};
  info.header = 0xA5FF005A11115555ULL;
  info.motor_speed = 600;
  info.return_mode = 0x03;
  info.serial_number.first_octet = 0x12;
  info.serial_number.sixth_octet = 0xAB;
  for (size_t i = 0; i < fairy::n_logical_channels; ++i) {
    const float elevation = test_elevation(i);
    info.vertical_angles.angles[i].sign = elevation < 0 ? 0x01 : 0x00;
    info.vertical_angles.angles[i].angle =
      static_cast<uint16_t>(std::lround(std::fabs(elevation) * 100));
    info.horizontal_angles.angles[i].sign = 0x01;
    info.horizontal_angles.angles[i].angle = static_cast<uint16_t>(i);
  }
  std::vector<uint8_t> raw(sizeof(info));
  std::memcpy(raw.data(), &info, sizeof(info));

  auto config = make_config(ReturnMode::SINGLE_STRONGEST);
  RobosenseInfoDriver driver(config, std::make_shared<loggers::ConsoleLogger>("info"));
  ASSERT_EQ(driver.get_status(), Status::OK);
  ASSERT_EQ(driver.decode_info_packet(raw), Status::OK);

  EXPECT_EQ(driver.get_return_mode(), ReturnMode::DUAL);
  EXPECT_TRUE(driver.get_sync_status());

  const auto calibration = driver.get_sensor_calibration();
  ASSERT_EQ(calibration.calibration.size(), 96u);
  EXPECT_NEAR(calibration.calibration[0].elevation, 15.0f, 1e-4);
  EXPECT_NEAR(calibration.calibration[95].elevation, -13.5f, 1e-4);
  EXPECT_NEAR(calibration.calibration[95].azimuth, -0.95f, 1e-4);

  // A sensor in single return mode reports 0x00
  raw[offsetof(fairy::InfoPacket, return_mode)] = 0x00;
  ASSERT_EQ(driver.decode_info_packet(raw), Status::OK);
  EXPECT_EQ(driver.get_return_mode(), ReturnMode::SINGLE_STRONGEST);

  const auto sensor_info = driver.get_sensor_info();
  EXPECT_EQ(sensor_info.at("motor_speed"), "600");
  EXPECT_EQ(sensor_info.at("serial_number"), "1200000000ab");
}

}  // namespace
}  // namespace nebula::drivers

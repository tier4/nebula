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

#include <nebula_seyond_common/seyond_calibration_data.hpp>
#include <nebula_seyond_common/seyond_configuration.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace nebula::drivers
{
namespace
{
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
  EXPECT_THROW(reflectance_mode_from_string_seyond("invalid"), std::invalid_argument);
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
        "vertical_roi", "frame_sync"})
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

TEST(SeyondConfiguration, ControlSettingsFollowEachModelsPublishedLimits)
{
  const std::vector<SeyondSensorModel> models = {
    SeyondSensorModel::FALCON_K, SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
    SeyondSensorModel::HUMMINGBIRD_D1};

  // Rates the manuals publish, and rates next to them that no model accepts.
  // Robin-W is the only model documented above 10 FPS; everything else takes
  // the one rate its datasheet gives it. The SDK tool's 5-20 Hz clamp belongs
  // to that tool, not to any sensor, so it widens nothing here.
  const std::vector<std::tuple<SeyondSensorModel, double, bool>> rates = {
    {SeyondSensorModel::FALCON_K, 10.0, true},
    {SeyondSensorModel::FALCON_K, 5.0, false},
    {SeyondSensorModel::FALCON_K, 15.0, false},
    {SeyondSensorModel::FALCON_K, 20.0, false},
    {SeyondSensorModel::ROBIN_W, 10.0, true},
    {SeyondSensorModel::ROBIN_W, 15.0, true},
    {SeyondSensorModel::ROBIN_W, 20.0, true},
    {SeyondSensorModel::ROBIN_W, 9.99, false},
    {SeyondSensorModel::ROBIN_W, 20.01, false},
    {SeyondSensorModel::ROBIN_E1X, 10.0, true},
    {SeyondSensorModel::ROBIN_E1X, 15.0, false},
    {SeyondSensorModel::ROBIN_E1X, 5.0, false},
    {SeyondSensorModel::HUMMINGBIRD_D1, 10.0, true},
    {SeyondSensorModel::HUMMINGBIRD_D1, 15.0, false}};
  for (const auto & [model, rate, accepted] : rates) {
    SeyondSensorConfiguration config;
    config.sensor_model = model;
    config.frame_rate = rate;
    EXPECT_EQ(valid_seyond_control_settings(config), accepted) << model << " at " << rate << " Hz";
  }

  for (auto model : models) {
    SeyondSensorConfiguration config;
    config.sensor_model = model;

    // Zero leaves the rate alone and is always allowed; nothing else unbounded is.
    config.frame_rate = 0.0;
    EXPECT_TRUE(valid_seyond_control_settings(config)) << model;
    for (double rate :
         {-1.0, std::numeric_limits<double>::infinity(),
          std::numeric_limits<double>::quiet_NaN()}) {
      config.frame_rate = rate;
      EXPECT_FALSE(valid_seyond_control_settings(config)) << model << " at " << rate;
    }
    config.frame_rate = 0.0;

    // HummingbirdD1 reports "Echo Mode: Single Echo" and must refuse both duals.
    const bool dual = model != SeyondSensorModel::HUMMINGBIRD_D1;
    for (auto [mode, expected] :
         {std::pair{ReturnMode::STRONGEST, true}, std::pair{ReturnMode::DUAL, dual},
          std::pair{ReturnMode::DUAL_LAST_STRONGEST, dual},
          std::pair{ReturnMode::UNKNOWN, false}}) {
      config.return_mode = mode;
      EXPECT_EQ(valid_seyond_control_settings(config), expected) << model;
    }
    config.return_mode = ReturnMode::STRONGEST;

    // Reflectance is the one setting every model treats alike.
    for (unsigned value = 0; value <= 255; ++value) {
      config.reflectance_mode = static_cast<SeyondReflectanceMode>(value);
      EXPECT_EQ(valid_seyond_control_settings(config), value <= 2) << model << " " << value;
    }
    config.reflectance_mode = SeyondReflectanceMode::REFLECTIVITY;

    // Only FalconK documents NTP; no model documents GPS or a time file.
    const bool ntp = model == SeyondSensorModel::FALCON_K;
    for (unsigned value = 0; value <= 255; ++value) {
      config.sync_mode = static_cast<SeyondSyncMode>(value);
      const bool expected = value == static_cast<unsigned>(SeyondSyncMode::HOST) ||
                            value == static_cast<unsigned>(SeyondSyncMode::PTP) ||
                            (ntp && value == static_cast<unsigned>(SeyondSyncMode::NTP));
      EXPECT_EQ(valid_seyond_control_settings(config), expected) << model << " " << value;
    }
    config.sync_mode = SeyondSyncMode::HOST;

    // The sentinel leaves the ROI alone whatever the model; nothing else may be
    // non-finite.
    config.horizontal_roi = k_seyond_roi_unchanged;
    config.vertical_roi = k_seyond_roi_unchanged;
    EXPECT_TRUE(valid_seyond_control_settings(config)) << model;
    for (double invalid :
         {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
      config.horizontal_roi = invalid;
      EXPECT_FALSE(valid_seyond_control_settings(config)) << model;
      config.horizontal_roi = k_seyond_roi_unchanged;
      config.vertical_roi = invalid;
      EXPECT_FALSE(valid_seyond_control_settings(config)) << model;
      config.vertical_roi = k_seyond_roi_unchanged;
    }
  }
}

TEST(SeyondConfiguration, OnlyFalconPublishesRoiTravelAndItIsEnforced)
{
  // Falcon Kinetic manual 3.3.5: horizontal [-20, 20], vertical [-6, 6].
  SeyondSensorConfiguration falcon;
  falcon.sensor_model = SeyondSensorModel::FALCON_K;
  for (auto [horizontal, vertical, accepted] :
       {std::tuple{0.0, 0.0, true}, std::tuple{20.0, 6.0, true}, std::tuple{-20.0, -6.0, true},
        std::tuple{20.01, 0.0, false}, std::tuple{0.0, 6.01, false},
        std::tuple{-21.0, 0.0, false}}) {
    falcon.horizontal_roi = horizontal;
    falcon.vertical_roi = vertical;
    EXPECT_EQ(valid_seyond_control_settings(falcon), accepted) << horizontal << ',' << vertical;
  }

  // The other models carry an ROI centre in their wire format but publish no
  // travel, so no bound is invented for them.
  for (auto model :
       {SeyondSensorModel::ROBIN_W, SeyondSensorModel::ROBIN_E1X,
        SeyondSensorModel::HUMMINGBIRD_D1}) {
    SeyondSensorConfiguration config;
    config.sensor_model = model;
    config.frame_rate = 0.0;
    config.horizontal_roi = 45.0;
    config.vertical_roi = -30.0;
    EXPECT_TRUE(valid_seyond_control_settings(config)) << model;
  }
}

TEST(SeyondConfiguration, FrameSyncIsOnlyAcceptedWhereTheVendorDescribesIt)
{
  // Seyond's 2026-09-18 frame-sync test report covers RobinW and HummingbirdD1,
  // and Seyond demonstrated RobinE1X in December 2026. Nothing describes FalconK.
  for (auto [model, supported] :
       {std::tuple{SeyondSensorModel::FALCON_K, false},
        std::tuple{SeyondSensorModel::ROBIN_W, true},
        std::tuple{SeyondSensorModel::ROBIN_E1X, true},
        std::tuple{SeyondSensorModel::HUMMINGBIRD_D1, true}}) {
    SeyondSensorConfiguration config;
    config.sensor_model = model;

    // Leaving it alone is valid everywhere, including where it is unsupported.
    EXPECT_EQ(config.frame_sync.target_time, k_seyond_frame_sync_unchanged);
    EXPECT_TRUE(valid_seyond_control_settings(config)) << model;

    config.frame_sync.target_time = 0;
    EXPECT_EQ(valid_seyond_control_settings(config), supported) << model;
  }

  SeyondSensorConfiguration config;
  config.sensor_model = SeyondSensorModel::HUMMINGBIRD_D1;

  // One whole 100 ms window, and nothing outside it.
  for (auto [target_time, accepted] :
       {std::tuple{0, true}, std::tuple{50, true}, std::tuple{99, true}, std::tuple{100, false},
        std::tuple{-2, false}}) {
    config.frame_sync.target_time = target_time;
    EXPECT_EQ(valid_seyond_control_settings(config), accepted) << target_time;
  }

  // Seyond: 0.5 ms recommended, 3 ms the maximum configurable value.
  config.frame_sync.target_time = 0;
  for (auto [precision, accepted] :
       {std::tuple{0.5, true}, std::tuple{3.0, true}, std::tuple{3.01, false},
        std::tuple{0.0, false}, std::tuple{-1.0, false}}) {
    config.frame_sync.precision = precision;
    EXPECT_EQ(valid_seyond_control_settings(config), accepted) << precision;
  }

  // The lock angles have no published travel, so only nonsense is refused.
  config.frame_sync.precision = 0.5;
  for (auto [angle, accepted] :
       {std::tuple{-90.0, true}, std::tuple{-60.0, true}, std::tuple{180.0, true},
        std::tuple{180.1, false}, std::tuple{std::numeric_limits<double>::quiet_NaN(), false}}) {
    config.frame_sync.h_angle = angle;
    EXPECT_EQ(valid_seyond_control_settings(config), accepted) << angle;
    config.frame_sync.h_angle = 0.0;
    config.frame_sync.v_angle = angle;
    EXPECT_EQ(valid_seyond_control_settings(config), accepted) << angle;
    config.frame_sync.v_angle = 0.0;
  }
}

TEST(SeyondConfiguration, AnUnknownModelIsNeverConfigured)
{
  SeyondSensorConfiguration config;
  EXPECT_EQ(config.sensor_model, SeyondSensorModel::UNKNOWN);
  // Even default settings issue network, return, reflectance and start commands.
  // A model must be identified before those writes, not only before rate changes.
  for (unsigned value = 0; value <= 255; ++value) {
    config.sensor_model = static_cast<SeyondSensorModel>(value);
    const bool supported = config.sensor_model == SeyondSensorModel::FALCON_K ||
                           config.sensor_model == SeyondSensorModel::ROBIN_W ||
                           config.sensor_model == SeyondSensorModel::ROBIN_E1X ||
                           config.sensor_model == SeyondSensorModel::HUMMINGBIRD_D1;
    EXPECT_EQ(valid_seyond_control_settings(config), supported) << value;
  }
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
  ASSERT_TRUE(data.save_to_file(path_).has_value());
  {
    std::fstream stream(path_, std::ios::in | std::ios::out | std::ios::binary);
    stream.seekp(16);
    const auto invalid = std::numeric_limits<double>::quiet_NaN();
    stream.write(reinterpret_cast<const char *>(&invalid), sizeof(invalid));
  }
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

TEST_F(CalibrationFileTest, RejectsOversizedRawFileBeforeReading)
{
  std::ofstream stream(path_, std::ios::binary | std::ios::trunc);
  stream.seekp(SeyondCalibrationData::max_payload_size + 65);
  stream.put('x');
  stream.close();
  EXPECT_FALSE(SeyondCalibrationData::load_from_file(path_).has_value());
}

TEST_F(CalibrationFileTest, RejectsNonfiniteLegacyOffset)
{
  for (const auto value : {"nan", "inf", "-inf"}) {
    {
      std::ofstream stream(path_);
      stream << value << "\nraw-table";
    }
    EXPECT_FALSE(SeyondCalibrationData::load_from_file(path_).has_value());
  }
}

TEST_F(CalibrationFileTest, ExclusiveCacheCannotOverwriteOrFollowSymlink)
{
  const auto target = path_ + ".target";
  {
    std::ofstream stream(target);
    stream << "original";
  }
  ASSERT_EQ(std::remove(path_.c_str()), 0);
  ASSERT_EQ(symlink(target.c_str(), path_.c_str()), 0);
  SeyondCalibrationData calibration;
  calibration.angle_hv_table = {1, 2, 3};
  EXPECT_FALSE(calibration.save_to_file(path_, false).has_value());
  EXPECT_TRUE(calibration.save_to_file(path_, true).has_value());
  std::ifstream stream(target);
  std::string content;
  stream >> content;
  EXPECT_EQ(content, "original");
  std::remove(target.c_str());
  EXPECT_TRUE(SeyondCalibrationData::load_from_file(path_).has_value());
}

TEST_F(CalibrationFileTest, InvalidCalibrationCannotReplaceExistingFile)
{
  SeyondCalibrationData calibration;
  ASSERT_TRUE(calibration.save_to_file(path_).has_value());
  calibration.v_angle_offset = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(calibration.save_to_file(path_).has_value());
  EXPECT_TRUE(SeyondCalibrationData::load_from_file(path_).has_value());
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
    // A wrapper that declares fewer bytes than its own header, or more bytes
    // than were delivered, is a truncated packet. Keeping it would leave the
    // table one header out of phase and still clear the decoder's size gate,
    // so it is discarded and the sensor is treated as having sent nothing.
    for (size_t declared : {sizeof(header) - 1, sizeof(header) + 64}) {
      header.common.size = static_cast<uint32_t>(declared);
      data.angle_hv_table.assign(sizeof(header) + 5, 42);
      std::memcpy(data.angle_hv_table.data(), &header, sizeof(header));
      data.normalize_angle_hv_table();
      EXPECT_TRUE(data.angle_hv_table.empty()) << type << ' ' << declared;
    }
  }
}

TEST(SeyondCalibration, ATruncatedTableIsDiscardedRatherThanDecodedOutOfPhase)
{
  // The shape --fault anglehv-truncated produces: a table large enough to pass
  // the decoder's minimum size, wrapped in a header that declares more bytes
  // than arrived. Before this was discarded it decoded without a word, and the
  // only sign was a point count that quietly fell as misread angles left the
  // field of view.
  detail::SeyondDataPacketHeader header{};
  header.common.magic_number = 0x176a;
  header.type = detail::hummingbird_angle_hv_table_type;
  const size_t delivered = 49936;
  header.common.size = static_cast<uint32_t>(delivered + 70);
  SeyondCalibrationData data;
  data.angle_hv_table.assign(delivered, 7);
  std::memcpy(data.angle_hv_table.data(), &header, sizeof(header));
  data.normalize_angle_hv_table();
  EXPECT_TRUE(data.angle_hv_table.empty());
}
}  // namespace
}  // namespace nebula::drivers

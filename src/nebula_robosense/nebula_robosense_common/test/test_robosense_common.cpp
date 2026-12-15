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

#include "nebula_robosense_common/robosense_common.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <initializer_list>
#include <istream>
#include <sstream>
#include <streambuf>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

using nebula::Status;
using nebula::drivers::ChannelCorrection;
using nebula::drivers::ReturnMode;
using nebula::drivers::RobosenseCalibrationConfiguration;
using nebula::drivers::RobosenseSensorConfiguration;
using nebula::drivers::SensorModel;

template <typename T>
std::string stream_to_string(const T & value)
{
  std::ostringstream stream;
  stream << value;
  return stream.str();
}

void expect_contains_all(
  const std::string & output, std::initializer_list<std::string_view> expected_substrings)
{
  for (const auto expected_substring : expected_substrings) {
    EXPECT_NE(output.find(expected_substring), std::string::npos) << output;
  }
}

std::filesystem::path make_temp_file_path(std::string_view stem)
{
  return std::filesystem::temp_directory_path() /
         (std::string(stem) + "_" + std::to_string(getpid()) + ".csv");
}

// std::istream cannot produce NaN (libstdc++ fails to parse "nan"), so this stream replays
// scripted values through ADL-selected operator>> overloads, to reach the NaN rejection in
// load_from_stream (a template on the stream type).
class ScriptedStream : public std::istream
{
public:
  struct Record
  {
    size_t laser_id;
    float elevation;
    float azimuth;
  };

  explicit ScriptedStream(std::vector<Record> records)
  : std::istream(&buffer_), buffer_("Laser id,Elevation,Azimuth\n"), records_(std::move(records))
  {
  }

  std::stringbuf buffer_;
  std::vector<Record> records_;
  size_t record_index_{0};
  int field_{0};

  template <typename T>
  void feed(T & value)
  {
    const auto & r = records_.at(record_index_);
    switch (field_) {
      case 0:
        value = static_cast<T>(r.laser_id);
        break;
      case 1:
        value = static_cast<T>(',');
        break;
      case 2:
        value = static_cast<T>(r.elevation);
        break;
      case 3:
        value = static_cast<T>(',');
        break;
      default:
        value = static_cast<T>(r.azimuth);
        break;
    }
    if (++field_ == 5) {
      field_ = 0;
      ++record_index_;
    }
  }
};

ScriptedStream & operator>>(ScriptedStream & stream, size_t & value)
{
  stream.feed(value);
  return stream;
}
ScriptedStream & operator>>(ScriptedStream & stream, char & value)
{
  stream.feed(value);
  return stream;
}
ScriptedStream & operator>>(ScriptedStream & stream, float & value)
{
  stream.feed(value);
  return stream;
}

TEST(RobosenseCommonTest, RobosenseReturnModeParsingCoversKnownAndUnknownValues)
{
  EXPECT_EQ(nebula::drivers::return_mode_from_string_robosense("Dual"), ReturnMode::DUAL);
  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_robosense("Strongest"), ReturnMode::SINGLE_STRONGEST);
  EXPECT_EQ(nebula::drivers::return_mode_from_string_robosense("Last"), ReturnMode::SINGLE_LAST);
  EXPECT_EQ(nebula::drivers::return_mode_from_string_robosense("First"), ReturnMode::SINGLE_FIRST);
  EXPECT_EQ(nebula::drivers::return_mode_from_string_robosense("unexpected"), ReturnMode::UNKNOWN);
}

TEST(RobosenseCommonTest, ChannelCorrectionHasValueTracksNanState)
{
  ChannelCorrection empty_correction{};
  EXPECT_FALSE(empty_correction.has_value());

  ChannelCorrection populated_correction{};
  populated_correction.azimuth = 1.25F;
  populated_correction.elevation = -2.5F;
  EXPECT_TRUE(populated_correction.has_value());
}

TEST(RobosenseCommonTest, DefaultInitializedSensorConfigurationStreamsWithoutCrashing)
{
  const RobosenseSensorConfiguration configuration{};
  EXPECT_NO_THROW({
    const auto output = stream_to_string(configuration);
    EXPECT_FALSE(output.empty());
  });
}

TEST(RobosenseCommonTest, SensorConfigurationStreamingReflectsConfiguredValues)
{
  RobosenseSensorConfiguration configuration{};
  configuration.sensor_model = SensorModel::ROBOSENSE_HELIOS;
  configuration.frame_id = "robosense_frame";
  configuration.host_ip = "192.168.1.10";
  configuration.sensor_ip = "192.168.1.200";
  configuration.data_port = 6699;
  configuration.return_mode = ReturnMode::SINGLE_LAST;
  configuration.packet_mtu_size = 1200;
  configuration.use_sensor_time = true;
  configuration.gnss_port = 7788;
  configuration.scan_phase = 45.5;

  const auto output = stream_to_string(configuration);

  expect_contains_all(
    output, {"Robosense Sensor Configuration:", "Sensor Model: HELIOS", "Frame ID: robosense_frame",
             "Host IP: 192.168.1.10", "Sensor IP: 192.168.1.200", "Data Port: 6699",
             "Return Mode: SingleLast", "MTU: 1200", "Use Sensor Time: 1", "GNSS Port: 7788",
             "Scan Phase: 45.5"});
}

TEST(RobosenseCommonTest, CalibrationConfigurationLoadsValidCalibrationAndCreatesChannels)
{
  RobosenseCalibrationConfiguration configuration{};
  configuration.set_channel_size(3);

  EXPECT_EQ(
    configuration.load_from_string(
      "Laser id,Elevation,Azimuth\n"
      "1,2.5,10.0\n"
      "2,-1.0,20.0\n"
      "3,0.5,30.0\n"),
    Status::OK);

  EXPECT_FLOAT_EQ(configuration.get_correction(0).elevation, 2.5F);
  EXPECT_FLOAT_EQ(configuration.get_correction(0).azimuth, 10.0F);
  EXPECT_FLOAT_EQ(configuration.get_correction(1).elevation, -1.0F);
  EXPECT_FLOAT_EQ(configuration.get_correction(1).azimuth, 20.0F);
  EXPECT_FLOAT_EQ(configuration.get_correction(2).elevation, 0.5F);
  EXPECT_FLOAT_EQ(configuration.get_correction(2).azimuth, 30.0F);

  configuration.create_corrected_channels();
  EXPECT_EQ(configuration.get_correction(0).channel, 2);
  EXPECT_EQ(configuration.get_correction(1).channel, 0);
  EXPECT_EQ(configuration.get_correction(2).channel, 1);
}

TEST(RobosenseCommonTest, CalibrationConfigurationRejectsDuplicateAndMissingData)
{
  RobosenseCalibrationConfiguration configuration{};
  configuration.set_channel_size(2);

  EXPECT_EQ(
    configuration.load_from_string(
      "Laser id,Elevation,Azimuth\n"
      "1,1.0,2.0\n"
      "1,3.0,4.0\n"),
    Status::INVALID_CALIBRATION_FILE);

  EXPECT_FALSE(configuration.get_correction(0).has_value());
  EXPECT_FALSE(configuration.get_correction(1).has_value());
  EXPECT_TRUE(std::isnan(configuration.get_correction(0).elevation));
  EXPECT_TRUE(std::isnan(configuration.get_correction(0).azimuth));
}

TEST(RobosenseCommonTest, CalibrationConfigurationLoadsAndSavesFiles)
{
  const auto file_path = make_temp_file_path("nebula_robosense_calibration");
  std::filesystem::remove(file_path);

  RobosenseCalibrationConfiguration saved_configuration{};
  saved_configuration.set_channel_size(2);
  saved_configuration.calibration[0] = ChannelCorrection{10.0F, 1.25F};
  saved_configuration.calibration[1] = ChannelCorrection{20.0F, -0.5F};

  ASSERT_EQ(saved_configuration.save_file(file_path.string()), Status::OK);

  RobosenseCalibrationConfiguration loaded_configuration{};
  loaded_configuration.set_channel_size(2);
  ASSERT_EQ(loaded_configuration.load_from_file(file_path.string()), Status::OK);

  EXPECT_FLOAT_EQ(loaded_configuration.get_correction(0).azimuth, 10.0F);
  EXPECT_FLOAT_EQ(loaded_configuration.get_correction(0).elevation, 1.25F);
  EXPECT_FLOAT_EQ(loaded_configuration.get_correction(1).azimuth, 20.0F);
  EXPECT_FLOAT_EQ(loaded_configuration.get_correction(1).elevation, -0.5F);

  std::filesystem::remove(file_path);
}

TEST(RobosenseCommonTest, CalibrationConfigurationReportsFileErrors)
{
  const auto missing_directory_file = std::filesystem::temp_directory_path() /
                                      ("nebula_robosense_missing_" + std::to_string(getpid())) /
                                      "calibration.csv";

  RobosenseCalibrationConfiguration configuration{};
  configuration.set_channel_size(1);
  configuration.calibration[0] = ChannelCorrection{10.0F, 1.25F};

  EXPECT_EQ(
    configuration.load_from_file(missing_directory_file.string()),
    Status::INVALID_CALIBRATION_FILE);
  EXPECT_EQ(configuration.save_file(missing_directory_file.string()), Status::CANNOT_SAVE_FILE);
}

TEST(RobosenseCommonTest, CalibrationConfigurationRejectsNanValuesAndResetsAllCorrections)
{
  RobosenseCalibrationConfiguration configuration{};
  configuration.set_channel_size(2);

  ScriptedStream stream({{1, 1.0F, 2.0F}, {2, std::nanf(""), 4.0F}});
  EXPECT_EQ(configuration.load_from_stream(stream), Status::INVALID_CALIBRATION_FILE);

  // A failed load invalidates every channel, including the valid one
  for (size_t i = 0; i < 2; ++i) {
    EXPECT_TRUE(std::isnan(configuration.get_correction(i).elevation));
    EXPECT_TRUE(std::isnan(configuration.get_correction(i).azimuth));
    EXPECT_FALSE(configuration.get_correction(i).has_value());
  }

  // NaN azimuth is rejected as well
  RobosenseCalibrationConfiguration other{};
  other.set_channel_size(1);
  ScriptedStream stream2({{1, 1.0F, std::nanf("")}});
  EXPECT_EQ(other.load_from_stream(stream2), Status::INVALID_CALIBRATION_FILE);
}

TEST(RobosenseCommonTest, CalibrationConfigurationOnlyReportsDuplicatesWhenBothAnglesDiffer)
{
  // Characterization: a repeated laser id is only reported as duplicate when BOTH elevation and
  // azimuth differ from the stored values (the condition uses && where || looks intended).
  // Both loads fail anyway because laser 2 is never given.
  RobosenseCalibrationConfiguration both_differ{};
  both_differ.set_channel_size(2);
  testing::internal::CaptureStdout();
  EXPECT_EQ(
    both_differ.load_from_string(
      "Laser id,Elevation,Azimuth\n"
      "1,1.0,2.0\n"
      "1,3.0,5.0\n"),
    Status::INVALID_CALIBRATION_FILE);
  const auto differing_output = testing::internal::GetCapturedStdout();
  EXPECT_NE(differing_output.find("Duplicate calibration data for laser id: 1"), std::string::npos);
  EXPECT_NE(differing_output.find("Missing calibration data"), std::string::npos);

  RobosenseCalibrationConfiguration one_differs{};
  one_differs.set_channel_size(2);
  testing::internal::CaptureStdout();
  EXPECT_EQ(
    one_differs.load_from_string(
      "Laser id,Elevation,Azimuth\n"
      "1,1.0,2.0\n"
      "1,1.0,5.0\n"),
    Status::INVALID_CALIBRATION_FILE);
  const auto partial_output = testing::internal::GetCapturedStdout();
  EXPECT_EQ(partial_output.find("Duplicate"), std::string::npos);
  EXPECT_NE(partial_output.find("Missing calibration data"), std::string::npos);
}

}  // namespace

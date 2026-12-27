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

#include "nebula_sample_common/sample_calibration_data.hpp"
#include "nebula_sample_common/sample_configuration.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <variant>

namespace nebula::drivers
{
namespace
{

SampleSensorConfiguration make_configuration()
{
  SampleSensorConfiguration config;
  config.connection.host_ip = "192.168.1.10";
  config.connection.sensor_ip = "192.168.1.201";
  config.connection.data_port = 2368;
  config.fov.azimuth.start = 10.5f;
  config.fov.azimuth.end = 350.25f;
  config.fov.elevation.start = -15.f;
  config.fov.elevation.end = 20.f;
  return config;
}

TEST(SampleConfigurationTest, SerializesToTheDocumentedJsonLayout)
{
  const nlohmann::json j = make_configuration();

  EXPECT_EQ(j.at("connection").at("host_ip"), "192.168.1.10");
  EXPECT_EQ(j.at("connection").at("sensor_ip"), "192.168.1.201");
  EXPECT_EQ(j.at("connection").at("data_port"), 2368);
  EXPECT_FLOAT_EQ(j.at("fov").at("azimuth").at("min_deg").get<float>(), 10.5f);
  EXPECT_FLOAT_EQ(j.at("fov").at("azimuth").at("max_deg").get<float>(), 350.25f);
  EXPECT_FLOAT_EQ(j.at("fov").at("elevation").at("min_deg").get<float>(), -15.f);
  EXPECT_FLOAT_EQ(j.at("fov").at("elevation").at("max_deg").get<float>(), 20.f);
  EXPECT_EQ(j.size(), 2u);
  EXPECT_EQ(j.at("fov").size(), 2u);
}

TEST(SampleConfigurationTest, RoundTripsThroughJson)
{
  const auto original = make_configuration();
  const nlohmann::json j = original;
  const auto restored = j.get<SampleSensorConfiguration>();

  EXPECT_EQ(restored.connection.host_ip, original.connection.host_ip);
  EXPECT_EQ(restored.connection.sensor_ip, original.connection.sensor_ip);
  EXPECT_EQ(restored.connection.data_port, original.connection.data_port);
  EXPECT_FLOAT_EQ(restored.fov.azimuth.start, original.fov.azimuth.start);
  EXPECT_FLOAT_EQ(restored.fov.azimuth.end, original.fov.azimuth.end);
  EXPECT_FLOAT_EQ(restored.fov.elevation.start, original.fov.elevation.start);
  EXPECT_FLOAT_EQ(restored.fov.elevation.end, original.fov.elevation.end);
}

TEST(SampleConfigurationTest, ParsesHandWrittenJson)
{
  const auto j = nlohmann::json::parse(R"({
    "connection": {"host_ip": "10.0.0.1", "sensor_ip": "10.0.0.2", "data_port": 9000},
    "fov": {
      "azimuth": {"min_deg": 90.0, "max_deg": 270.0},
      "elevation": {"min_deg": -5.0, "max_deg": 5.0}
    }
  })");
  const auto config = j.get<SampleSensorConfiguration>();

  EXPECT_EQ(config.connection.host_ip, "10.0.0.1");
  EXPECT_EQ(config.connection.sensor_ip, "10.0.0.2");
  EXPECT_EQ(config.connection.data_port, 9000);
  EXPECT_FLOAT_EQ(config.fov.azimuth.start, 90.f);
  EXPECT_FLOAT_EQ(config.fov.azimuth.end, 270.f);
  EXPECT_FLOAT_EQ(config.fov.elevation.start, -5.f);
  EXPECT_FLOAT_EQ(config.fov.elevation.end, 5.f);
  EXPECT_FLOAT_EQ(config.fov.azimuth.extent(), 180.f);
}

TEST(SampleConfigurationTest, RejectsIncompleteJson)
{
  const auto valid = nlohmann::json(make_configuration());

  for (const auto & path :
       {"/connection", "/connection/host_ip", "/connection/sensor_ip", "/connection/data_port",
        "/fov", "/fov/azimuth", "/fov/elevation", "/fov/azimuth/min_deg", "/fov/azimuth/max_deg",
        "/fov/elevation/min_deg", "/fov/elevation/max_deg"}) {
    const nlohmann::json::json_pointer pointer(path);
    auto broken = valid;
    ASSERT_EQ(broken[pointer.parent_pointer()].erase(pointer.back()), 1u) << path;
    EXPECT_THROW(broken.get<SampleSensorConfiguration>(), nlohmann::json::exception) << path;
  }

  // Wrong types are rejected as well
  auto wrong_type = valid;
  wrong_type["connection"]["data_port"] = "not a port";
  EXPECT_THROW(wrong_type.get<SampleSensorConfiguration>(), nlohmann::json::exception);
}

// DISABLED (pins accidental behaviour): the test documents that a value-initialized
// SampleSensorConfiguration has an all-zero field of view. That zero is only the placeholder
// default of the sensor template, and it would filter out every point. The neighbouring connection
// settings (for example ConnectionConfiguration::data_port) have no default member initializers at
// all, so a default-constructed configuration holds uninitialized values. Re-enable together with a
// deliberate default for the configuration, and update the expected values.
TEST(SampleConfigurationTest, DISABLED_DefaultFieldOfViewIsZeroInitialised)
{
  const SampleSensorConfiguration config{};
  EXPECT_FLOAT_EQ(config.fov.azimuth.start, 0.f);
  EXPECT_FLOAT_EQ(config.fov.azimuth.end, 0.f);
  EXPECT_FLOAT_EQ(config.fov.elevation.start, 0.f);
  EXPECT_FLOAT_EQ(config.fov.elevation.end, 0.f);
}

std::filesystem::path temp_path(const std::string & name)
{
  return std::filesystem::temp_directory_path() / (name + "_" + std::to_string(getpid()));
}

TEST(SampleCalibrationDataTest, LoadFailsForMissingFile)
{
  const auto path = temp_path("nebula_sample_missing_calibration") / "calib.yaml";
  const auto result = SampleCalibrationData::load_from_file(path.string());

  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error().code, SampleCalibrationData::ErrorCode::OPEN_FOR_READ_FAILED);
  EXPECT_NE(
    result.error().message.find("Failed to open calibration file: " + path.string()),
    std::string::npos)
    << result.error().message;
  EXPECT_NE(result.error().message.find(" Error: "), std::string::npos);
}

TEST(SampleCalibrationDataTest, LoadSucceedsForExistingFile)
{
  const auto path = temp_path("nebula_sample_calibration.txt");
  std::ofstream(path) << "placeholder";

  const auto result = SampleCalibrationData::load_from_file(path.string());
  EXPECT_TRUE(result.has_value());

  std::filesystem::remove(path);
}

TEST(SampleCalibrationDataTest, SaveCreatesTheFileAndFailsForUnwritablePaths)
{
  const auto path = temp_path("nebula_sample_saved_calibration.txt");
  std::filesystem::remove(path);

  SampleCalibrationData data;
  const auto saved = data.save_to_file(path.string());
  ASSERT_TRUE(saved.has_value());
  EXPECT_TRUE(std::filesystem::exists(path));
  std::filesystem::remove(path);

  const auto bad_path = temp_path("nebula_sample_missing_directory") / "calib.txt";
  const auto failed = data.save_to_file(bad_path.string());
  ASSERT_FALSE(failed.has_value());
  EXPECT_EQ(failed.error().code, SampleCalibrationData::ErrorCode::OPEN_FOR_WRITE_FAILED);
  EXPECT_NE(
    failed.error().message.find(
      "Failed to open calibration file for writing: " + bad_path.string()),
    std::string::npos)
    << failed.error().message;
}

}  // namespace
}  // namespace nebula::drivers

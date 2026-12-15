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

#include "nebula_hesai_common/hesai_common.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

namespace
{

using nebula::drivers::AdvancedFunctionalSafetyConfiguration;
using nebula::drivers::HesaiCalibrationConfiguration;
using nebula::drivers::HesaiCorrection;
using nebula::drivers::HesaiSensorConfiguration;
using nebula::drivers::PtpProfile;
using nebula::drivers::PtpSwitchType;
using nebula::drivers::PtpTransportType;
using nebula::drivers::ReturnMode;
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

void expect_hesai_return_mode_round_trip(
  const SensorModel sensor_model,
  std::initializer_list<std::tuple<std::string_view, int, ReturnMode>> expected_values)
{
  for (const auto & [string_value, int_value, expected_mode] : expected_values) {
    EXPECT_EQ(
      nebula::drivers::return_mode_from_string_hesai(std::string(string_value), sensor_model),
      expected_mode);
    EXPECT_EQ(nebula::drivers::return_mode_from_int_hesai(int_value, sensor_model), expected_mode);
    EXPECT_EQ(nebula::drivers::int_from_return_mode_hesai(expected_mode, sensor_model), int_value);
  }
}

TEST(HesaiCommonTest, PtpProfilesParseCaseInsensitivelyAndStreamExpectedValues)
{
  constexpr std::array<std::tuple<std::string_view, PtpProfile, std::string_view>, 3>
    expected_values{{
      {"1588V2", PtpProfile::IEEE_1588v2, "IEEE_1588v2"},
      {"802.1AS", PtpProfile::IEEE_802_1AS, "IEEE_802.1AS"},
      {"AUTOMOTIVE", PtpProfile::IEEE_802_1AS_AUTO, "IEEE_802.1AS Automotive"},
    }};

  for (const auto & [string_value, expected_profile, streamed_value] : expected_values) {
    EXPECT_EQ(
      nebula::drivers::ptp_profile_from_string(std::string(string_value)), expected_profile);
    EXPECT_EQ(stream_to_string(expected_profile), streamed_value);
  }

  EXPECT_EQ(nebula::drivers::ptp_profile_from_string("unsupported"), PtpProfile::UNKNOWN_PROFILE);
  EXPECT_EQ(stream_to_string(PtpProfile::UNKNOWN_PROFILE), "UNKNOWN");
}

TEST(HesaiCommonTest, PtpTransportTypesParseCaseInsensitivelyAndStreamExpectedValues)
{
  constexpr std::array<std::tuple<std::string_view, PtpTransportType, std::string_view>, 2>
    expected_values{{
      {"UDP", PtpTransportType::UDP_IP, "UDP/IP"},
      {"l2", PtpTransportType::L2, "L2"},
    }};

  for (const auto & [string_value, expected_transport, streamed_value] : expected_values) {
    EXPECT_EQ(
      nebula::drivers::ptp_transport_type_from_string(std::string(string_value)),
      expected_transport);
    EXPECT_EQ(stream_to_string(expected_transport), streamed_value);
  }

  EXPECT_EQ(
    nebula::drivers::ptp_transport_type_from_string("unsupported"),
    PtpTransportType::UNKNOWN_TRANSPORT);
  EXPECT_EQ(stream_to_string(PtpTransportType::UNKNOWN_TRANSPORT), "UNKNOWN");
}

TEST(HesaiCommonTest, PtpSwitchTypesParseCaseInsensitivelyAndStreamExpectedValues)
{
  constexpr std::array<std::tuple<std::string_view, PtpSwitchType, std::string_view>, 2>
    expected_values{{
      {"TSN", PtpSwitchType::TSN, "TSN"},
      {"non_tsn", PtpSwitchType::NON_TSN, "NON_TSN"},
    }};

  for (const auto & [string_value, expected_switch, streamed_value] : expected_values) {
    EXPECT_EQ(
      nebula::drivers::ptp_switch_type_from_string(std::string(string_value)), expected_switch);
    EXPECT_EQ(stream_to_string(expected_switch), streamed_value);
  }

  EXPECT_EQ(
    nebula::drivers::ptp_switch_type_from_string("unsupported"), PtpSwitchType::UNKNOWN_SWITCH);
  EXPECT_EQ(stream_to_string(PtpSwitchType::UNKNOWN_SWITCH), "UNKNOWN");
}

TEST(HesaiCommonTest, ReturnModeConversionsRoundTripForXtFamily)
{
  constexpr SensorModel sensor_model = SensorModel::HESAI_PANDARXT32;

  expect_hesai_return_mode_round_trip(
    sensor_model, {{"Last", 0, ReturnMode::LAST},
                   {"Strongest", 1, ReturnMode::STRONGEST},
                   {"Dual", 2, ReturnMode::DUAL_LAST_STRONGEST},
                   {"First", 3, ReturnMode::FIRST},
                   {"LastFirst", 4, ReturnMode::DUAL_LAST_FIRST},
                   {"FirstStrongest", 5, ReturnMode::DUAL_FIRST_STRONGEST}});

  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("LastStrongest", sensor_model),
    ReturnMode::DUAL_LAST_STRONGEST);
  EXPECT_EQ(nebula::drivers::int_from_return_mode_hesai(ReturnMode::DUAL, sensor_model), 2);
}

TEST(HesaiCommonTest, ReturnModeConversionsRoundTripForQt64Family)
{
  constexpr SensorModel sensor_model = SensorModel::HESAI_PANDARQT64;

  expect_hesai_return_mode_round_trip(
    sensor_model, {{"Last", 0, ReturnMode::LAST},
                   {"Dual", 2, ReturnMode::DUAL_LAST_FIRST},
                   {"First", 3, ReturnMode::FIRST}});

  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("LastFirst", sensor_model),
    ReturnMode::DUAL_LAST_FIRST);
  EXPECT_EQ(nebula::drivers::int_from_return_mode_hesai(ReturnMode::DUAL, sensor_model), 2);
}

TEST(HesaiCommonTest, ReturnModeConversionsRoundTripForLegacyDualFamily)
{
  constexpr SensorModel sensor_model = SensorModel::HESAI_PANDARAT128;

  expect_hesai_return_mode_round_trip(
    sensor_model, {{"Last", 0, ReturnMode::LAST},
                   {"Strongest", 1, ReturnMode::STRONGEST},
                   {"Dual", 2, ReturnMode::DUAL_LAST_STRONGEST}});

  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("LastStrongest", sensor_model),
    ReturnMode::DUAL_LAST_STRONGEST);
  EXPECT_EQ(nebula::drivers::int_from_return_mode_hesai(ReturnMode::DUAL, sensor_model), 2);
}

TEST(HesaiCommonTest, ReturnModeConversionsHandleUnexpectedValues)
{
  constexpr SensorModel xt_sensor_model = SensorModel::HESAI_PANDARXT16;
  constexpr SensorModel at_sensor_model = SensorModel::HESAI_PANDAR64;

  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("last", xt_sensor_model), ReturnMode::UNKNOWN);
  EXPECT_EQ(nebula::drivers::return_mode_from_int_hesai(99, xt_sensor_model), ReturnMode::UNKNOWN);
  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("Strongest", SensorModel::HESAI_PANDARQT64),
    ReturnMode::UNKNOWN);
  EXPECT_EQ(
    nebula::drivers::return_mode_from_int_hesai(1, SensorModel::HESAI_PANDARQT64),
    ReturnMode::UNKNOWN);
  EXPECT_EQ(nebula::drivers::int_from_return_mode_hesai(ReturnMode::UNKNOWN, xt_sensor_model), -1);
  EXPECT_EQ(nebula::drivers::int_from_return_mode_hesai(ReturnMode::FIRST, at_sensor_model), -1);
}

TEST(HesaiCommonTest, ReturnModeConversionsRejectUnsupportedSensorModels)
{
  constexpr SensorModel unsupported_model = SensorModel::VELODYNE_VLP16;

  EXPECT_THROW(
    nebula::drivers::return_mode_from_string_hesai("Last", unsupported_model), std::runtime_error);
  EXPECT_THROW(
    nebula::drivers::return_mode_from_int_hesai(0, unsupported_model), std::runtime_error);
  EXPECT_THROW(
    nebula::drivers::int_from_return_mode_hesai(ReturnMode::LAST, unsupported_model),
    std::runtime_error);
}

TEST(HesaiCommonTest, SupportPredicatesReflectVendorCapabilities)
{
  EXPECT_FALSE(nebula::drivers::supports_lidar_monitor(SensorModel::HESAI_PANDARAT128));
  EXPECT_FALSE(nebula::drivers::supports_lidar_monitor(SensorModel::HESAI_PANDAR40P));
  EXPECT_TRUE(nebula::drivers::supports_lidar_monitor(SensorModel::HESAI_PANDARXT32));

  EXPECT_TRUE(nebula::drivers::supports_functional_safety(SensorModel::HESAI_PANDAR128_E4X));
  EXPECT_TRUE(nebula::drivers::supports_functional_safety(SensorModel::HESAI_PANDARQT128));
  EXPECT_FALSE(nebula::drivers::supports_functional_safety(SensorModel::HESAI_PANDARXT32));

  EXPECT_TRUE(nebula::drivers::supports_packet_loss_detection(SensorModel::HESAI_PANDAR40M));
  EXPECT_TRUE(nebula::drivers::supports_packet_loss_detection(SensorModel::HESAI_PANDAR128_E4X));
  EXPECT_FALSE(nebula::drivers::supports_packet_loss_detection(SensorModel::HESAI_PANDARXT16));

  EXPECT_TRUE(nebula::drivers::supports_blockage_mask(SensorModel::HESAI_PANDAR128_E4X));
  EXPECT_FALSE(nebula::drivers::supports_blockage_mask(SensorModel::HESAI_PANDARQT128));
}

TEST(HesaiCommonTest, CalibrationTypeAndParameterFollowSensorModel)
{
  for (const auto sensor_model : {SensorModel::HESAI_PANDARAT128, SensorModel::HESAI_AT128P}) {
    SCOPED_TRACE(testing::Message() << sensor_model);
    EXPECT_TRUE(nebula::drivers::uses_correction_file(sensor_model));
    EXPECT_EQ(nebula::drivers::calibration_parameter_name(sensor_model), "correction_file");
    EXPECT_NE(
      std::dynamic_pointer_cast<HesaiCorrection>(nebula::drivers::make_calibration(sensor_model)),
      nullptr);
  }

  for (const auto sensor_model :
       {SensorModel::HESAI_PANDAR64, SensorModel::HESAI_PANDAR40P, SensorModel::HESAI_PANDAR40M,
        SensorModel::HESAI_PANDARQT64, SensorModel::HESAI_PANDARQT128,
        SensorModel::HESAI_PANDARXT16, SensorModel::HESAI_PANDARXT32,
        SensorModel::HESAI_PANDARXT32M, SensorModel::HESAI_PANDAR128_E4X}) {
    SCOPED_TRACE(testing::Message() << sensor_model);
    EXPECT_FALSE(nebula::drivers::uses_correction_file(sensor_model));
    EXPECT_EQ(nebula::drivers::calibration_parameter_name(sensor_model), "calibration_file");
    EXPECT_NE(
      std::dynamic_pointer_cast<HesaiCalibrationConfiguration>(
        nebula::drivers::make_calibration(sensor_model)),
      nullptr);
  }
}

TEST(HesaiCommonTest, AdvancedFunctionalSafetyConfigurationStreamingReflectsConfiguredValues)
{
  const AdvancedFunctionalSafetyConfiguration advanced{"/tmp/error-definitions.json", {0x1a, 0x2b}};
  const AdvancedFunctionalSafetyConfiguration no_exemptions{"/tmp/error-definitions.json", {}};

  expect_contains_all(
    stream_to_string(advanced),
    {"advanced", "/tmp/error-definitions.json", "ignored codes: 0x1a, 0x2b"});
  expect_contains_all(
    stream_to_string(no_exemptions), {"advanced", "/tmp/error-definitions.json", "none"});
}

TEST(HesaiCommonTest, DefaultInitializedSensorConfigurationStreamsWithoutCrashing)
{
  const HesaiSensorConfiguration configuration{};
  EXPECT_NO_THROW({
    const auto output = stream_to_string(configuration);
    EXPECT_FALSE(output.empty());
  });
}

TEST(HesaiCommonTest, HesaiSensorConfigurationStreamingReflectsConfiguredValues)
{
  HesaiSensorConfiguration configuration{};
  configuration.sensor_model = SensorModel::HESAI_PANDAR128_E4X;
  configuration.frame_id = "hesai_frame";
  configuration.host_ip = "192.168.1.10";
  configuration.sensor_ip = "192.168.1.201";
  configuration.data_port = 2368;
  configuration.return_mode = ReturnMode::DUAL_LAST_STRONGEST;
  configuration.packet_mtu_size = 1200;
  configuration.min_range = 1.0;
  configuration.max_range = 200.0;
  configuration.use_sensor_time = true;
  configuration.multicast_ip = "239.1.2.3";
  configuration.gnss_port = 10110;
  configuration.udp_socket_receive_buffer_size_bytes = 4096;
  configuration.sync_angle = 123;
  configuration.cut_angle = 45.5;
  configuration.dual_return_distance_threshold = 0.75;
  configuration.calibration_path = "/tmp/hesai.csv";
  configuration.calibration_download_enabled = true;
  configuration.rotation_speed = 1200;
  configuration.cloud_min_angle = 100;
  configuration.cloud_max_angle = 200;
  configuration.ptp_profile = PtpProfile::IEEE_802_1AS_AUTO;
  configuration.ptp_domain = 7;
  configuration.ptp_transport_type = PtpTransportType::UDP_IP;
  configuration.ptp_switch_type = PtpSwitchType::TSN;
  configuration.ptp_lock_threshold = 4;
  configuration.downsample_mask_path = "/tmp/downsample.png";
  configuration.hires_mode = true;
  configuration.blockage_mask_horizontal_bin_size_mdeg = 250;
  configuration.sync_diagnostics_topic = "/sync_diag/graph_updates";
  configuration.functional_safety =
    AdvancedFunctionalSafetyConfiguration{"/tmp/error-definitions.json", {0x1a, 0x2b}};

  const std::string output = stream_to_string(configuration);

  expect_contains_all(
    output, {"Hesai Sensor Configuration:",
             "Sensor Model: Pandar128_E4X_OT",
             "Frame ID: hesai_frame",
             "Host IP: 192.168.1.10",
             "Sensor IP: 192.168.1.201",
             "Data Port: 2368",
             "Return Mode: LastStrongest",
             "MTU: 1200",
             "Use Sensor Time: 1",
             "Multicast: enabled, group: 239.1.2.3",
             "GNSS Port: 10110",
             "UDP Socket Receive Buffer Size: 4096 B",
             "Rotation Speed: 1200",
             "Sync Angle: 123",
             "Cut Angle: 45.5",
             "FoV Start: 100",
             "FoV End: 200",
             "Dual Return Distance Threshold: 0.75",
             "Calibration Path: /tmp/hesai.csv",
             "Calibration Download: enabled",
             "PTP Profile: IEEE_802.1AS Automotive",
             "PTP Domain: 7",
             "PTP Transport Type: UDP/IP",
             "PTP Switch Type: TSN",
             "PTP Lock Threshold: 4",
             "High Resolution Mode: enabled",
             "Downsample Filter: enabled, path: /tmp/downsample.png",
             "Blockage Mask Output: enabled, horizontal bin size: 250 mdeg",
             "Synchronization Diagnostics: enabled, topic: /sync_diag/graph_updates",
             "Functional Safety: advanced",
             "/tmp/error-definitions.json",
             "0x1a, 0x2b"});
}

TEST(HesaiCommonTest, HesaiSensorConfigurationStreamingHandlesDisabledOptionals)
{
  HesaiSensorConfiguration configuration{};
  configuration.sensor_model = SensorModel::HESAI_PANDARXT32;

  const std::string output = stream_to_string(configuration);

  expect_contains_all(
    output, {"Multicast: disabled", "Calibration Download: disabled",
             "High Resolution Mode: disabled", "Downsample Filter: disabled",
             "Blockage Mask Output: disabled", "Synchronization Diagnostics: disabled"});
  EXPECT_EQ(output.find("Functional Safety:"), std::string::npos) << output;
}

TEST(HesaiCommonTest, HesaiSensorConfigurationStreamingFallsBackToBasicFunctionalSafety)
{
  HesaiSensorConfiguration configuration{};
  configuration.sensor_model = SensorModel::HESAI_PANDARQT128;

  const std::string output = stream_to_string(configuration);

  EXPECT_NE(output.find("Functional Safety: basic"), std::string::npos) << output;
}

// ---------------------------------------------------------------------------------------------
// Calibration (CSV) and correction (binary) data
// ---------------------------------------------------------------------------------------------

std::string temp_path(const std::string & name)
{
  return testing::TempDir() + "hesai_common_test_" + name;
}

void append_le(std::vector<uint8_t> & buf, uint32_t value, size_t bytes)
{
  for (size_t i = 0; i < bytes; ++i) {
    buf.push_back(static_cast<uint8_t>((value >> (8 * i)) & 0xff));
  }
}

struct CorrectionLayout
{
  uint8_t version_minor = 5;
  uint8_t channels = 2;
  uint8_t mirrors = 3;
  uint8_t resolution = 1;
  std::vector<uint8_t> prefix{};
};

// Every byte of these values differs from its neighbors and is non-zero, so that a wrong byte
// offset or word size cannot go unnoticed. Version 5 files use 32-bit words, version 3 files
// 16-bit.
uint32_t stride(uint8_t version_minor)
{
  return version_minor == 5 ? 0x01010101u : 0x0101u;
}

uint32_t start_frame_value(uint8_t version_minor, uint32_t m)
{
  return (version_minor == 5 ? 0x11223344u : 0x1122u) + m * stride(version_minor);
}

uint32_t end_frame_value(uint8_t version_minor, uint32_t m)
{
  return (version_minor == 5 ? 0x55667788u : 0x3344u) + m * stride(version_minor);
}

int32_t azimuth_value(uint8_t version_minor, uint32_t c)
{
  return static_cast<int32_t>(
    (version_minor == 5 ? 0x12345678u : 0x5566u) + c * stride(version_minor));
}

int32_t elevation_value(uint8_t version_minor, uint32_t c)
{
  // Negative in version 5 (32-bit words are signed); version 3 reads 16-bit words as unsigned
  return version_minor == 5 ? -static_cast<int32_t>(0x0a0b0c0du + c)
                            : static_cast<int32_t>(0x7788u + c * stride(version_minor));
}

/// @brief A well-formed correction file with the values above, azimuth offsets `idx % 7 - 3` and
/// elevation offsets `idx % 5 - 2`.
std::vector<uint8_t> make_correction(const CorrectionLayout & layout)
{
  const bool v5 = layout.version_minor == 5;
  const size_t word = v5 ? 4 : 2;
  const size_t offsets = v5 ? static_cast<size_t>(layout.channels) * 180 : 36000;
  const uint8_t v = layout.version_minor;

  std::vector<uint8_t> buf = layout.prefix;
  buf.insert(
    buf.end(), {0xee, 0xff, 3, layout.version_minor, layout.channels, layout.mirrors, 1, 1, 2, 3, 4,
                5, 6, 7, 8, layout.resolution});
  for (uint8_t m = 0; m < layout.mirrors; ++m) append_le(buf, start_frame_value(v, m), word);
  for (uint8_t m = 0; m < layout.mirrors; ++m) append_le(buf, end_frame_value(v, m), word);
  for (uint8_t c = 0; c < layout.channels; ++c) {
    append_le(buf, static_cast<uint32_t>(azimuth_value(v, c)), word);
  }
  for (uint8_t c = 0; c < layout.channels; ++c) {
    append_le(buf, static_cast<uint32_t>(elevation_value(v, c)), word);
  }
  for (size_t i = 0; i < offsets; ++i) {
    buf.push_back(static_cast<uint8_t>(static_cast<int>(i % 7) - 3));
  }
  for (size_t i = 0; i < offsets; ++i) {
    buf.push_back(static_cast<uint8_t>(static_cast<int>(i % 5) - 2));
  }
  buf.insert(buf.end(), 32, 0xaa);  // SHA256 trailer
  return buf;
}

TEST(HesaiCalibrationConfigurationTest, LoadsCsvAndShiftsLaserIdsToZeroBased)
{
  HesaiCalibrationConfiguration calibration;
  const std::string csv =
    "Laser id,Elevation,Azimuth\n"
    "1,15.5,-1.25\n"
    "2,-7,3.5\n"
    "64,0.25,0\n";

  EXPECT_EQ(calibration.load_from_string(csv), nebula::Status::OK);

  ASSERT_EQ(calibration.elev_angle_map.size(), 3u);
  EXPECT_FLOAT_EQ(calibration.elev_angle_map.at(0), 15.5f);
  EXPECT_FLOAT_EQ(calibration.azimuth_offset_map.at(0), -1.25f);
  EXPECT_FLOAT_EQ(calibration.elev_angle_map.at(1), -7.f);
  EXPECT_FLOAT_EQ(calibration.azimuth_offset_map.at(1), 3.5f);
  EXPECT_FLOAT_EQ(calibration.elev_angle_map.at(63), 0.25f);
}

TEST(HesaiCalibrationConfigurationTest, SkipsHeaderAndLinesWithTheWrongNumberOfColumns)
{
  HesaiCalibrationConfiguration calibration;
  const std::string csv =
    "Laser id,Elevation,Azimuth\n"  // non-numeric: skipped
    "1,1,1\n"
    "2,2\n"      // too few columns
    "3,3,3,3\n"  // too many columns
    "\n"         // empty line
    "x,4,4\n"    // non-numeric id
    "5,y,5\n"    // non-numeric elevation
    "6,6,6";     // no trailing newline

  EXPECT_EQ(calibration.load_from_string(csv), nebula::Status::OK);

  ASSERT_EQ(calibration.elev_angle_map.size(), 2u);
  EXPECT_TRUE(calibration.elev_angle_map.count(0));
  EXPECT_TRUE(calibration.elev_angle_map.count(5));
  EXPECT_EQ(calibration.azimuth_offset_map.size(), 2u);
}

TEST(HesaiCalibrationConfigurationTest, LaterRowsOverwriteEarlierRowsOfTheSameLaser)
{
  HesaiCalibrationConfiguration calibration;
  EXPECT_EQ(calibration.load_from_string("1,1,1\n1,2,3\n"), nebula::Status::OK);

  ASSERT_EQ(calibration.elev_angle_map.size(), 1u);
  EXPECT_FLOAT_EQ(calibration.elev_angle_map.at(0), 2.f);
  EXPECT_FLOAT_EQ(calibration.azimuth_offset_map.at(0), 3.f);
}

TEST(HesaiCalibrationConfigurationTest, NumbersThatAreOutOfRangeCurrentlyEscapeAsAnException)
{
  // Characterization of the current behaviour, not a statement of what is wanted. The parser skips
  // lines that are not numbers (std::invalid_argument) but not lines whose numbers do not fit
  // (std::out_of_range), so one such line aborts the whole load and the exception reaches the
  // caller.
  HesaiCalibrationConfiguration calibration;

  EXPECT_THROW(calibration.load_from_string("99999999999999999999,1,1\n"), std::out_of_range);
  EXPECT_THROW(calibration.load_from_string("1,1e999,1\n"), std::out_of_range);
  EXPECT_THROW(calibration.load_from_string("1,1,-1e999\n"), std::out_of_range);

  // Lines before the offending one have been stored by then
  HesaiCalibrationConfiguration partial;
  EXPECT_THROW(
    partial.load_from_string("1,1,1\n2,2,2\n99999999999999999999,3,3\n4,4,4\n"), std::out_of_range);
  EXPECT_EQ(partial.elev_angle_map.size(), 2u);
  EXPECT_EQ(partial.elev_angle_map.count(3), 0u);
}

TEST(HesaiCalibrationConfigurationTest, LoadsFromBytes)
{
  HesaiCalibrationConfiguration calibration;
  const std::string csv = "1,10,20\n2,30,40\n";
  EXPECT_EQ(
    calibration.load_from_bytes(std::vector<uint8_t>(csv.begin(), csv.end())), nebula::Status::OK);
  EXPECT_FLOAT_EQ(calibration.elev_angle_map.at(1), 30.f);
  EXPECT_FLOAT_EQ(calibration.azimuth_offset_map.at(1), 40.f);
}

TEST(HesaiCalibrationConfigurationTest, SavedFileCanBeLoadedAgain)
{
  HesaiCalibrationConfiguration original;
  original.elev_angle_map = {{0, 1.5f}, {1, -2.5f}, {9, 8.f}};
  original.azimuth_offset_map = {{0, 0.5f}, {1, -0.25f}, {9, 4.f}};
  const std::string path = temp_path("calibration_round_trip.csv");

  ASSERT_EQ(original.save_to_file(path), nebula::Status::OK);

  HesaiCalibrationConfiguration loaded;
  ASSERT_EQ(loaded.load_from_file(path), nebula::Status::OK);
  EXPECT_EQ(loaded.elev_angle_map, original.elev_angle_map);
  EXPECT_EQ(loaded.azimuth_offset_map, original.azimuth_offset_map);

  // Laser ids are written one-based, after a header line
  std::ifstream ifs(path);
  std::string header, first;
  std::getline(ifs, header);
  std::getline(ifs, first);
  EXPECT_EQ(header, "Laser id,Elevation,Azimuth");
  EXPECT_EQ(first, "1,1.5,0.5");
  std::remove(path.c_str());
}

TEST(HesaiCalibrationConfigurationTest, FileErrorsAreReportedAsStatus)
{
  HesaiCalibrationConfiguration calibration;
  const std::string missing_dir = temp_path("no_such_dir") + "/file.csv";

  EXPECT_EQ(calibration.load_from_file(missing_dir), nebula::Status::INVALID_CALIBRATION_FILE);
  EXPECT_EQ(calibration.save_to_file(missing_dir), nebula::Status::CANNOT_SAVE_FILE);
  EXPECT_EQ(
    calibration.save_file_from_string(missing_dir, "1,1,1\n"), nebula::Status::CANNOT_SAVE_FILE);
  EXPECT_EQ(
    calibration.save_to_file_from_bytes(missing_dir, {'a'}), nebula::Status::CANNOT_SAVE_FILE);
}

TEST(HesaiCalibrationConfigurationTest, SavesRawBytesAndStringsVerbatim)
{
  HesaiCalibrationConfiguration calibration;
  const std::string path = temp_path("calibration_verbatim.csv");

  ASSERT_EQ(
    calibration.save_to_file_from_bytes(path, {'1', ',', '2', ',', '3', '\n'}), nebula::Status::OK);
  ASSERT_EQ(calibration.load_from_file(path), nebula::Status::OK);
  EXPECT_FLOAT_EQ(calibration.elev_angle_map.at(0), 2.f);

  ASSERT_EQ(calibration.save_file_from_string(path, "4,5,6\n"), nebula::Status::OK);
  HesaiCalibrationConfiguration other;
  ASSERT_EQ(other.load_from_file(path), nebula::Status::OK);
  EXPECT_FLOAT_EQ(other.azimuth_offset_map.at(3), 6.f);
  std::remove(path.c_str());
}

TEST(HesaiCalibrationConfigurationTest, FovPaddingWidensTheAzimuthOffsetRangeByOneDegree)
{
  HesaiCalibrationConfiguration calibration;
  calibration.azimuth_offset_map = {{0, -2.f}, {1, 0.5f}, {2, 3.f}};

  const auto [min_padding, max_padding] = calibration.get_fov_padding();

  // The padding is the negated, widened offset range: [-(3 + 1), -(-2 - 1)]
  EXPECT_FLOAT_EQ(min_padding, -4.f);
  EXPECT_FLOAT_EQ(max_padding, 3.f);
}

TEST(HesaiCorrectionTest, ParsesAVersion5FileAndScalesByResolution)
{
  CorrectionLayout layout;
  layout.resolution = 2;
  auto correction = std::make_unique<HesaiCorrection>();
  // Sentinels just past the loaded ranges must be left alone
  correction->startFrame[3] = correction->endFrame[3] = 7;
  correction->azimuth[2] = correction->elevation[2] = 7;
  correction->azimuthOffset[2 * 180] = correction->elevationOffset[2 * 180] = 7;

  EXPECT_EQ(correction->load_from_bytes(make_correction(layout)), nebula::Status::OK);

  EXPECT_EQ(correction->delimiter, 0xeeff);
  EXPECT_EQ(correction->versionMajor, 3);
  EXPECT_EQ(correction->versionMinor, 5);
  EXPECT_EQ(correction->channelNumber, 2);
  EXPECT_EQ(correction->mirrorNumber, 3);
  EXPECT_EQ(correction->frameNumber, 1);
  for (uint8_t i = 0; i < 8; ++i) EXPECT_EQ(correction->frameConfig[i], i + 1);
  EXPECT_EQ(correction->resolution, 2);

  // Frame bounds, angles and offsets are all multiplied by the resolution
  for (uint32_t m = 0; m < 3; ++m) {
    EXPECT_EQ(correction->startFrame[m], start_frame_value(5, m) * 2) << m;
    EXPECT_EQ(correction->endFrame[m], end_frame_value(5, m) * 2) << m;
  }
  for (uint32_t c = 0; c < 2; ++c) {
    EXPECT_EQ(correction->azimuth[c], azimuth_value(5, c) * 2) << c;
    EXPECT_EQ(correction->elevation[c], elevation_value(5, c) * 2) << c;
  }
  for (int i = 0; i < 2 * 180; ++i) {
    EXPECT_EQ(correction->azimuthOffset[i], (i % 7 - 3) * 2) << i;
    EXPECT_EQ(correction->elevationOffset[i], (i % 5 - 2) * 2) << i;
  }

  EXPECT_EQ(correction->startFrame[3], 7u);
  EXPECT_EQ(correction->endFrame[3], 7u);
  EXPECT_EQ(correction->azimuth[2], 7);
  EXPECT_EQ(correction->elevation[2], 7);
  EXPECT_EQ(correction->azimuthOffset[2 * 180], 7);
  EXPECT_EQ(correction->elevationOffset[2 * 180], 7);
}

TEST(HesaiCorrectionTest, SkipsBytesBeforeTheDelimiter)
{
  CorrectionLayout layout;
  layout.prefix = {0x00, 0xee, 0x12, 0xff, 0xee};  // 0xee followed by non-0xff is not a delimiter
  auto correction = std::make_unique<HesaiCorrection>();

  EXPECT_EQ(correction->load_from_bytes(make_correction(layout)), nebula::Status::OK);

  EXPECT_EQ(correction->delimiter, 0xeeff);
  EXPECT_EQ(correction->channelNumber, 2);
  EXPECT_EQ(correction->azimuth[1], azimuth_value(5, 1));
}

TEST(HesaiCorrectionTest, ParsesAVersion3FileWithTwoByteWords)
{
  CorrectionLayout layout;
  layout.version_minor = 3;
  auto correction = std::make_unique<HesaiCorrection>();
  correction->startFrame[3] = correction->endFrame[3] = 7;
  correction->azimuth[2] = correction->elevation[2] = 7;

  EXPECT_EQ(correction->load_from_bytes(make_correction(layout)), nebula::Status::OK);

  EXPECT_EQ(correction->versionMinor, 3);
  for (uint32_t m = 0; m < 3; ++m) {
    EXPECT_EQ(correction->startFrame[m], start_frame_value(3, m)) << m;
    EXPECT_EQ(correction->endFrame[m], end_frame_value(3, m)) << m;
  }
  for (uint32_t c = 0; c < 2; ++c) {
    EXPECT_EQ(correction->azimuth[c], azimuth_value(3, c)) << c;
    // Version 3 reads 16-bit words as unsigned, so there is no sign extension and no scaling
    EXPECT_EQ(correction->elevation[c], elevation_value(3, c)) << c;
  }
  // All 36000 offsets are read in version 3, independent of the channel count
  for (int i : {0, 1, 179, 180, 35998, 35999}) {
    EXPECT_EQ(correction->azimuthOffset[i], static_cast<int8_t>(i % 7 - 3)) << i;
    EXPECT_EQ(correction->elevationOffset[i], static_cast<int8_t>(i % 5 - 2)) << i;
  }
  EXPECT_EQ(correction->startFrame[3], 7u);
  EXPECT_EQ(correction->endFrame[3], 7u);
  EXPECT_EQ(correction->azimuth[2], 7);
  EXPECT_EQ(correction->elevation[2], 7);
}

TEST(HesaiCorrectionTest, UnknownVersionIsAcceptedButLeavesTheDataUntouched)
{
  // Characterization: an unsupported minor version still reports OK. Only the header is parsed.
  CorrectionLayout layout;
  layout.version_minor = 9;
  auto correction = std::make_unique<HesaiCorrection>();

  EXPECT_EQ(correction->load_from_bytes(make_correction(layout)), nebula::Status::OK);

  EXPECT_EQ(correction->versionMinor, 9);
  EXPECT_EQ(correction->channelNumber, 2);
  EXPECT_EQ(correction->azimuth[0], 0);
  EXPECT_EQ(correction->azimuthOffset[0], 0);
}

TEST(HesaiCorrectionTest, LoadsFromFile)
{
  const std::string path = temp_path("correction_load.dat");
  CorrectionLayout layout;
  const auto bytes = make_correction(layout);
  {
    std::ofstream ofs(path, std::ios::binary);
    ofs.write(
      reinterpret_cast<const char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
  }

  auto correction = std::make_unique<HesaiCorrection>();
  EXPECT_EQ(correction->load_from_file(path), nebula::Status::OK);
  EXPECT_EQ(correction->channelNumber, 2);
  EXPECT_EQ(correction->azimuth[1], azimuth_value(5, 1));
  EXPECT_EQ(correction->elevation[1], elevation_value(5, 1));

  EXPECT_EQ(
    correction->load_from_file(temp_path("no_such_dir") + "/x.dat"),
    nebula::Status::INVALID_CALIBRATION_FILE);
  std::remove(path.c_str());
}

TEST(HesaiCorrectionTest, SavingDropsEverythingBeforeTheStartOfPacketByte)
{
  const std::string path = temp_path("correction_save.dat");
  auto correction = std::make_unique<HesaiCorrection>();

  const std::vector<uint8_t> bytes = {0x01, 0x02, 0xee, 0xff, 0x03, 0xee};
  EXPECT_EQ(correction->save_to_file_from_bytes(path, bytes), nebula::Status::OK);

  std::ifstream ifs(path, std::ios::binary);
  const std::vector<uint8_t> saved{std::istreambuf_iterator<char>(ifs), {}};
  EXPECT_EQ(saved, (std::vector<uint8_t>{0xee, 0xff, 0x03, 0xee}));
  std::remove(path.c_str());
}

TEST(HesaiCorrectionTest, SavingWithoutStartOfPacketByteIsRejected)
{
  const std::string path = temp_path("correction_save_invalid.dat");
  auto correction = std::make_unique<HesaiCorrection>();

  EXPECT_EQ(
    correction->save_to_file_from_bytes(path, {0x01, 0x02, 0x03}),
    nebula::Status::INVALID_CALIBRATION_FILE);
  EXPECT_EQ(
    correction->save_to_file_from_bytes(path, {}), nebula::Status::INVALID_CALIBRATION_FILE);
  EXPECT_EQ(
    correction->save_to_file_from_bytes(temp_path("no_such_dir") + "/x.dat", {0xee}),
    nebula::Status::CANNOT_SAVE_FILE);
  std::remove(path.c_str());
}

TEST(HesaiCorrectionTest, InterpolatesOffsetsLinearlyBetweenNeighbouringSteps)
{
  auto correction = std::make_unique<HesaiCorrection>();
  const int step = HesaiCorrection::g_step3;
  EXPECT_EQ(step, 200 * 256);

  // Channel 1 starts at index 180
  correction->azimuthOffset[180] = 10;
  correction->azimuthOffset[181] = 20;
  correction->azimuthOffset[182] = -30;
  correction->elevationOffset[180] = -4;
  correction->elevationOffset[181] = 4;
  correction->elevationOffset[182] = 100;

  EXPECT_EQ(correction->get_azimuth_adjust_v3(1, 0), 10);
  EXPECT_EQ(correction->get_azimuth_adjust_v3(1, step / 2), 15);
  EXPECT_EQ(correction->get_azimuth_adjust_v3(1, step), 20);
  EXPECT_EQ(correction->get_azimuth_adjust_v3(1, step + step / 2), -5);
  EXPECT_EQ(correction->get_azimuth_adjust_v3(1, step / 4), 13);  // 12.5 rounds away from zero

  EXPECT_EQ(correction->get_elevation_adjust_v3(1, 0), -4);
  EXPECT_EQ(correction->get_elevation_adjust_v3(1, step / 2), 0);
  EXPECT_EQ(correction->get_elevation_adjust_v3(1, step), 4);
  EXPECT_EQ(correction->get_elevation_adjust_v3(1, step + step / 2), 52);
}

TEST(HesaiCorrectionTest, FovPaddingIsFixed)
{
  const auto [min_padding, max_padding] = HesaiCorrection{}.get_fov_padding();
  EXPECT_FLOAT_EQ(min_padding, -5.f);
  EXPECT_FLOAT_EQ(max_padding, 5.f);
}

TEST(HesaiCommonTest, ReturnModeConversionsForAt128p)
{
  constexpr SensorModel sensor_model = SensorModel::HESAI_AT128P;

  expect_hesai_return_mode_round_trip(
    sensor_model, {{"Last", 0, ReturnMode::LAST},
                   {"Strongest", 1, ReturnMode::STRONGEST},
                   {"First", 3, ReturnMode::FIRST},
                   {"FirstStrongest", 5, ReturnMode::DUAL_FIRST_STRONGEST}});
  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("Dual", sensor_model),
    ReturnMode::DUAL_LAST_STRONGEST);
  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("LastStrongest", sensor_model),
    ReturnMode::DUAL_LAST_STRONGEST);

  // Names are case-sensitive and the AT128P has no last+first mode
  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("last", sensor_model), ReturnMode::UNKNOWN);
  EXPECT_EQ(
    nebula::drivers::return_mode_from_string_hesai("LastFirst", sensor_model), ReturnMode::UNKNOWN);
  EXPECT_EQ(nebula::drivers::return_mode_from_int_hesai(6, sensor_model), ReturnMode::UNKNOWN);
  EXPECT_EQ(nebula::drivers::return_mode_from_int_hesai(-1, sensor_model), ReturnMode::UNKNOWN);
}

TEST(HesaiCommonTest, UnknownReturnModeNamesAreNotMappedToDualForAnyFamily)
{
  for (const auto sensor_model :
       {SensorModel::HESAI_PANDARAT128, SensorModel::HESAI_PANDAR64, SensorModel::HESAI_PANDAR40P,
        SensorModel::HESAI_AT128P, SensorModel::HESAI_PANDARQT64, SensorModel::HESAI_PANDARXT32,
        SensorModel::HESAI_PANDARQT128}) {
    SCOPED_TRACE(testing::Message() << sensor_model);
    EXPECT_EQ(
      nebula::drivers::return_mode_from_string_hesai("Bogus", sensor_model), ReturnMode::UNKNOWN);
    EXPECT_EQ(
      nebula::drivers::return_mode_from_string_hesai("", sensor_model), ReturnMode::UNKNOWN);
  }
}

TEST(HesaiCommonTest, EveryReturnModeConversionRejectsSensorModelsWithoutHesaiReturnModes)
{
  for (const auto sensor_model :
       {SensorModel::UNKNOWN, SensorModel::HESAI_PANDAR40M, SensorModel::VELODYNE_VLP16}) {
    SCOPED_TRACE(testing::Message() << sensor_model);
    EXPECT_THROW(
      nebula::drivers::return_mode_from_string_hesai("Last", sensor_model), std::runtime_error);
    EXPECT_THROW(nebula::drivers::return_mode_from_int_hesai(0, sensor_model), std::runtime_error);
    EXPECT_THROW(
      nebula::drivers::int_from_return_mode_hesai(ReturnMode::LAST, sensor_model),
      std::runtime_error);
  }
}

}  // namespace

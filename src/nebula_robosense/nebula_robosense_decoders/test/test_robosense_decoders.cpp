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

#include "nebula_robosense_decoders/decoders/angle_corrector_calibration_based.hpp"
#include "nebula_robosense_decoders/decoders/bpearl_v3.hpp"
#include "nebula_robosense_decoders/decoders/bpearl_v4.hpp"
#include "nebula_robosense_decoders/decoders/helios.hpp"
#include "nebula_robosense_decoders/decoders/robosense_decoder.hpp"
#include "nebula_robosense_decoders/decoders/robosense_info_decoder.hpp"
#include "nebula_robosense_decoders/robosense_driver.hpp"
#include "nebula_robosense_decoders/robosense_info_driver.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

// The scan decoder (RobosenseDecoder) does not initialize `last_phase_`, `has_scanned_`,
// `output_scan_timestamp_ns_` and `decode_scan_timestamp_ns_` (suspected bug, see the PR notes).
// Production code allocates it with `new`, so the values are indeterminate there. To make these
// tests deterministic, every heap allocation of this test binary is zero-filled.
// GCC 11+ at -O1 and above cannot see that `operator new` is the replacement that uses calloc and
// reports the matching `free` in `operator delete` as a mismatched allocation.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"
__attribute__((noinline)) void * operator new(std::size_t size)
{
  void * ptr = std::calloc(1, size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}
__attribute__((noinline)) void operator delete(void * ptr) noexcept
{
  std::free(ptr);
}
__attribute__((noinline)) void operator delete(void * ptr, std::size_t) noexcept
{
  std::free(ptr);
}
#pragma GCC diagnostic pop

namespace nebula::drivers
{
namespace
{

class RecordingLogger : public loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string &) override {}
  void error(const std::string & message) override { errors.push_back(message); }
  std::shared_ptr<loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<RecordingLogger>();
  }
  std::vector<std::string> errors;
};

// ---------------------------------------------------------------------------------------------
// Packet building helpers
// ---------------------------------------------------------------------------------------------

constexpr uint32_t kBlocks = 12;
constexpr uint32_t kChannels = 32;

template <typename T>
std::vector<uint8_t> to_bytes(const T & packet)
{
  std::vector<uint8_t> bytes(sizeof(T));
  std::memcpy(bytes.data(), &packet, sizeof(T));
  return bytes;
}

template <typename T>
T zeroed()
{
  T value;
  std::memset(&value, 0, sizeof(T));
  return value;
}

/// Per-sensor constants, derived by hand from the sensor definitions and their offset tables.
template <typename SensorT>
struct Traits;

template <>
struct Traits<Helios>
{
  static constexpr double unit_m = 0.005;
  static constexpr uint16_t raw_below_min = 39;  // 0.195 m < 0.2 m
  static constexpr uint16_t raw_min_ok = 41;     // 0.205 m
  static constexpr uint16_t raw_min_exact = 40;
  static constexpr uint16_t raw_max_exact = 30000;
  static constexpr uint16_t raw_max_ok = 29999;     // 149.995 m
  static constexpr uint16_t raw_above_max = 30001;  // 150.005 m
  // single-return firing offsets in ns, [block][channel]
  static constexpr int t_0_1 = 1570;
  static constexpr int t_0_3 = 4720;
  static constexpr int t_0_5 = 7870;
  static constexpr int t_3_1 = 168240;
  static constexpr int t_5_0 = 277780;
  static constexpr int t_6_0 = 333330;
  static constexpr int t_7_0 = 388890;
  static constexpr int t_11_0 = 611110;
  // dual-return offsets, [block][channel]
  static constexpr int d_0_1 = 1570;
  static constexpr int d_10_0 = 277780;
  static constexpr uint64_t base_ns = 1000ULL * 1000000000ULL;
};

template <>
struct Traits<BpearlV3>
{
  static constexpr double unit_m = 0.005;
  static constexpr uint16_t raw_below_min = 19;  // 0.095 m < 0.1 m
  static constexpr uint16_t raw_min_ok = 21;     // 0.105 m
  static constexpr uint16_t raw_min_exact = 20;
  static constexpr uint16_t raw_max_exact = 6000;
  static constexpr uint16_t raw_max_ok = 5999;     // 29.995 m
  static constexpr uint16_t raw_above_max = 6001;  // 30.005 m
  static constexpr int t_0_1 = 256;
  static constexpr int t_0_3 = 768;
  static constexpr int t_0_5 = 1280;
  static constexpr int t_3_1 = 16912;
  static constexpr int t_5_0 = 27760;
  static constexpr int t_6_0 = 33312;
  static constexpr int t_7_0 = 38864;
  static constexpr int t_11_0 = 61072;
  static constexpr int d_0_1 = 256;
  static constexpr int d_10_0 = 27760;
  static constexpr uint64_t base_ns = 1704067200ULL * 1000000000ULL;  // 2024-01-01T00:00:00Z
};

template <>
struct Traits<BpearlV4>
{
  static constexpr double unit_m = 0.0025;
  static constexpr uint16_t raw_below_min = 39;  // 0.0975 m < 0.1 m
  static constexpr uint16_t raw_min_ok = 41;     // 0.1025 m
  static constexpr uint16_t raw_min_exact = 40;
  static constexpr uint16_t raw_max_exact = 12000;
  static constexpr uint16_t raw_max_ok = 11999;     // 29.9975 m
  static constexpr uint16_t raw_above_max = 12001;  // 30.0025 m
  static constexpr int t_0_1 = 167;
  static constexpr int t_0_3 = 500;
  static constexpr int t_0_5 = 834;
  static constexpr int t_3_1 = 16832;
  static constexpr int t_5_0 = 27775;
  static constexpr int t_6_0 = 33330;
  static constexpr int t_7_0 = 38885;
  static constexpr int t_11_0 = 61105;
  static constexpr int d_0_1 = 167;
  static constexpr int d_10_0 = 27775;
  static constexpr uint64_t base_ns = 1000ULL * 1000000000ULL;
};

/// Sets the packet timestamp to base + `micros` microseconds
template <typename SensorT>
void set_time(typename SensorT::packet_t & packet, uint32_t micros)
{
  if constexpr (std::is_same_v<SensorT, BpearlV3>) {
    packet.header.timestamp.year = 24;
    packet.header.timestamp.month = 1;
    packet.header.timestamp.day = 1;
    packet.header.timestamp.hour = 0;
    packet.header.timestamp.minute = 0;
    packet.header.timestamp.second = 0;
    packet.header.timestamp.millisecond = micros / 1000;
    packet.header.timestamp.microsecond = micros % 1000;
  } else {
    packet.header.timestamp.seconds = 1000;
    packet.header.timestamp.microseconds = micros;
  }
}

template <typename SensorT>
uint64_t time_ns(uint32_t micros)
{
  return Traits<SensorT>::base_ns + static_cast<uint64_t>(micros) * 1000ULL;
}

template <typename SensorT>
typename SensorT::packet_t make_packet(uint32_t micros = 0)
{
  auto packet = zeroed<typename SensorT::packet_t>();
  set_time<SensorT>(packet, micros);
  if constexpr (std::is_same_v<SensorT, Helios>) {
    packet.header.range_resolution = 0;  // 5 mm per unit
  }
  return packet;
}

/// Gives every block an azimuth of `start + 100 * (block / group)`, in 1/100 deg
template <typename PacketT>
void set_azimuths(PacketT & packet, uint16_t start, uint32_t group = 1)
{
  for (uint32_t b = 0; b < kBlocks; ++b) {
    packet.body.blocks[b].azimuth = static_cast<uint16_t>(start + 100 * (b / group));
  }
}

template <typename PacketT>
void set_unit(PacketT & packet, uint32_t block, uint32_t channel, uint16_t raw, uint8_t refl)
{
  packet.body.blocks[block].units[channel].distance = raw;
  packet.body.blocks[block].units[channel].reflectivity = refl;
}

/// Calibration with elevation = channel - 16 deg, azimuth offset 0 except channel 3 (+1 deg)
std::shared_ptr<RobosenseCalibrationConfiguration> make_calibration()
{
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(kChannels);
  for (uint32_t i = 0; i < kChannels; ++i) {
    calibration->calibration[i].elevation = static_cast<float>(i) - 16.f;
    calibration->calibration[i].azimuth = i == 3 ? 1.f : 0.f;
  }
  calibration->create_corrected_channels();
  return calibration;
}

template <typename SensorT>
std::shared_ptr<RobosenseSensorConfiguration> make_config(
  ReturnMode mode = ReturnMode::SINGLE_STRONGEST, double scan_phase = 0.0,
  double dual_return_distance_threshold = 0.1)
{
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->return_mode = mode;
  config->scan_phase = scan_phase;
  config->dual_return_distance_threshold = dual_return_distance_threshold;
  if constexpr (std::is_same_v<SensorT, Helios>) {
    config->sensor_model = SensorModel::ROBOSENSE_HELIOS;
  } else if constexpr (std::is_same_v<SensorT, BpearlV3>) {
    config->sensor_model = SensorModel::ROBOSENSE_BPEARL_V3;
  } else {
    config->sensor_model = SensorModel::ROBOSENSE_BPEARL_V4;
  }
  return config;
}

// ---------------------------------------------------------------------------------------------
// Scan decoder (typed over all sensors)
// ---------------------------------------------------------------------------------------------

template <typename SensorT>
class RobosenseDecoderTest : public ::testing::Test
{
protected:
  using Traits_ = Traits<SensorT>;

  std::unique_ptr<RobosenseDecoder<SensorT>> make_decoder(
    ReturnMode mode = ReturnMode::SINGLE_STRONGEST, double scan_phase = 0.0,
    double dual_return_distance_threshold = 0.1)
  {
    return std::make_unique<RobosenseDecoder<SensorT>>(
      make_config<SensorT>(mode, scan_phase, dual_return_distance_threshold), make_calibration(),
      logger_);
  }

  std::shared_ptr<RecordingLogger> logger_ = std::make_shared<RecordingLogger>();
};

using SensorTypes = ::testing::Types<Helios, BpearlV3, BpearlV4>;

struct SensorNames
{
  template <typename T>
  static std::string GetName(int)
  {
    if constexpr (std::is_same_v<T, Helios>) {
      return "Helios";
    } else if constexpr (std::is_same_v<T, BpearlV3>) {
      return "BpearlV3";
    } else {
      return "BpearlV4";
    }
  }
};

TYPED_TEST_SUITE(RobosenseDecoderTest, SensorTypes, SensorNames);

TYPED_TEST(RobosenseDecoderTest, PointIsConvertedWithCalibratedAnglesAndRawFields)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder();

  auto packet = make_packet<Sensor>();
  set_azimuths(packet, 9000);       // 90 deg
  set_unit(packet, 0, 5, 400, 77);  // elevation -11 deg
  set_unit(packet, 0, 3, 400, 55);  // elevation -13 deg, azimuth offset +1 deg

  EXPECT_EQ(decoder->unpack(to_bytes(packet)), 9000 + 100 * (kBlocks - 1));
  EXPECT_FALSE(decoder->has_scanned());
  EXPECT_TRUE(this->logger_->errors.empty());

  // A scan has not been completed yet, so the output cloud is empty
  EXPECT_TRUE(std::get<0>(decoder->get_pointcloud())->empty());

  // Complete the scan with a wrapping azimuth
  auto next = make_packet<Sensor>(100);
  set_azimuths(next, 100);
  decoder->unpack(to_bytes(next));
  ASSERT_TRUE(decoder->has_scanned());

  const auto [cloud, ts] = decoder->get_pointcloud();
  ASSERT_EQ(cloud->size(), 2u);

  const float dist = static_cast<float>(400 * Traits<Sensor>::unit_m);

  // Points are emitted in channel order: channel 3 first, then 5
  const auto & p3 = (*cloud)[0];
  const float el3 = deg2rad(-13.f);
  const float az3 = deg2rad(90.0) + deg2rad(1.f);
  EXPECT_NEAR(p3.distance, dist, 1e-5);
  EXPECT_EQ(p3.intensity, 55);
  EXPECT_EQ(p3.channel, 3);  // rank of elevation -13 deg among {-16..15}
  EXPECT_NEAR(p3.x, dist * std::cos(el3) * std::cos(az3), 1e-4);
  EXPECT_NEAR(p3.y, -dist * std::cos(el3) * std::sin(az3), 1e-4);
  EXPECT_NEAR(p3.z, dist * std::sin(el3), 1e-4);
  EXPECT_NEAR(p3.azimuth, az3, 1e-5);
  EXPECT_NEAR(p3.elevation, el3, 1e-5);
  EXPECT_EQ(p3.return_type, static_cast<uint8_t>(ReturnType::STRONGEST));

  const auto & p5 = (*cloud)[1];
  const float el5 = deg2rad(-11.f);
  const float az5 = deg2rad(90.0);
  EXPECT_EQ(p5.intensity, 77);
  EXPECT_EQ(p5.channel, 5);
  EXPECT_NEAR(p5.x, dist * std::cos(el5) * std::cos(az5), 1e-4);
  EXPECT_NEAR(p5.y, -dist * std::cos(el5) * std::sin(az5), 1e-4);
  EXPECT_NEAR(p5.z, dist * std::sin(el5), 1e-4);

  // First packet defines the scan timestamp, block 0 point offsets are the table entries
  EXPECT_DOUBLE_EQ(ts, static_cast<double>(time_ns<Sensor>(0)) * 1e-9);
  EXPECT_EQ(p3.time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_0_3));
  EXPECT_EQ(p5.time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_0_5));
}

TYPED_TEST(RobosenseDecoderTest, FiringTimeOffsetsFollowTheSingleReturnTable)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder();

  auto packet = make_packet<Sensor>();
  set_azimuths(packet, 1000);
  set_unit(packet, 0, 1, 400, 1);
  set_unit(packet, 3, 1, 400, 2);
  set_unit(packet, 11, 0, 400, 3);
  decoder->unpack(to_bytes(packet));

  auto next = make_packet<Sensor>(1000);
  set_azimuths(next, 0);
  decoder->unpack(to_bytes(next));
  ASSERT_TRUE(decoder->has_scanned());

  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 3u);
  // Output is ordered by block (blocks 0, 3, 11)
  EXPECT_EQ((*cloud)[0].time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_0_1));
  EXPECT_EQ((*cloud)[1].time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_3_1));
  EXPECT_EQ((*cloud)[2].time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_11_0));
}

TYPED_TEST(RobosenseDecoderTest, PacketTimestampIsRelativeToTheStartOfTheCurrentScan)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder();

  auto first = make_packet<Sensor>(0);
  set_azimuths(first, 1000);
  decoder->unpack(to_bytes(first));

  // Wrap: block 0 of this packet starts the next scan. Its timestamp is the packet time plus the
  // earliest offset of block 0, which is zero for every sensor.
  auto second = make_packet<Sensor>(2000);
  set_azimuths(second, 0);
  decoder->unpack(to_bytes(second));
  ASSERT_TRUE(decoder->has_scanned());
  EXPECT_DOUBLE_EQ(
    std::get<1>(decoder->get_pointcloud()), static_cast<double>(time_ns<Sensor>(0)) * 1e-9);

  // The next packet is 1 ms after the start of the new scan
  auto third = make_packet<Sensor>(3000);
  set_azimuths(third, 1200);
  set_unit(third, 3, 1, 400, 9);
  decoder->unpack(to_bytes(third));
  EXPECT_FALSE(decoder->has_scanned());  // the flag is reset by the next packet

  auto fourth = make_packet<Sensor>(4000);
  set_azimuths(fourth, 0);
  decoder->unpack(to_bytes(fourth));
  ASSERT_TRUE(decoder->has_scanned());
  const auto [cloud, ts] = decoder->get_pointcloud();
  EXPECT_DOUBLE_EQ(ts, static_cast<double>(time_ns<Sensor>(2000)) * 1e-9);
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ((*cloud)[0].time_stamp, 1000000u + Traits<Sensor>::t_3_1);
}

TYPED_TEST(RobosenseDecoderTest, ScanStartingMidPacketUsesEarliestOffsetOfTheRemainingBlocks)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder();

  auto packet = make_packet<Sensor>(500);
  for (uint32_t b = 0; b < kBlocks; ++b) {
    // blocks 0..5 ascend to 35000, blocks 6..11 wrap and start at 100
    packet.body.blocks[b].azimuth = b < 6 ? 34000 + 100 * b : 100 * (b - 5);
  }
  set_unit(packet, 5, 0, 400, 5);
  set_unit(packet, 7, 0, 400, 7);
  decoder->unpack(to_bytes(packet));
  ASSERT_TRUE(decoder->has_scanned());

  const auto [cloud, ts] = decoder->get_pointcloud();
  EXPECT_DOUBLE_EQ(ts, static_cast<double>(time_ns<Sensor>(500)) * 1e-9);
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ((*cloud)[0].intensity, 5);
  EXPECT_EQ((*cloud)[0].time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_5_0));

  // Next scan's start = packet time + earliest offset in blocks 6.. (= table row 6, column 0).
  // The point of block 7 is therefore t_7_0 - t_6_0 after the scan start.
  auto closing = make_packet<Sensor>(900);
  set_azimuths(closing, 0);
  decoder->unpack(to_bytes(closing));
  ASSERT_TRUE(decoder->has_scanned());
  // The remaining point was decoded in the first packet; it is in the cloud of this completed scan
  const auto [cloud2, ts2] = decoder->get_pointcloud();
  EXPECT_DOUBLE_EQ(
    ts2, static_cast<double>(time_ns<Sensor>(500) + static_cast<uint64_t>(Traits<Sensor>::t_6_0)) *
           1e-9);
  ASSERT_EQ(cloud2->size(), 1u);
  EXPECT_EQ((*cloud2)[0].intensity, 7);
  EXPECT_EQ(
    (*cloud2)[0].time_stamp, static_cast<uint32_t>(Traits<Sensor>::t_7_0 - Traits<Sensor>::t_6_0));
}

TYPED_TEST(RobosenseDecoderTest, PointsOutsideTheRangeOfTheSensorAreDiscarded)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder();

  auto packet = make_packet<Sensor>();
  set_azimuths(packet, 1000);
  set_unit(packet, 0, 0, 0, 1);                              // zero distance: no return
  set_unit(packet, 0, 1, Traits<Sensor>::raw_below_min, 2);  // too close
  set_unit(packet, 0, 2, Traits<Sensor>::raw_min_ok, 3);     // just valid
  set_unit(packet, 0, 3, Traits<Sensor>::raw_max_ok, 4);     // just valid
  set_unit(packet, 0, 4, Traits<Sensor>::raw_above_max, 5);  // too far
  set_unit(packet, 0, 5, Traits<Sensor>::raw_min_exact, 6);  // exactly min range: kept
  set_unit(packet, 0, 6, Traits<Sensor>::raw_max_exact, 7);  // exactly max range: kept
  decoder->unpack(to_bytes(packet));

  auto next = make_packet<Sensor>(10);
  set_azimuths(next, 0);
  decoder->unpack(to_bytes(next));
  ASSERT_TRUE(decoder->has_scanned());

  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 4u);
  EXPECT_EQ((*cloud)[0].intensity, 3);
  EXPECT_EQ((*cloud)[1].intensity, 4);
  EXPECT_EQ((*cloud)[2].intensity, 6);
  EXPECT_EQ((*cloud)[3].intensity, 7);
}

TYPED_TEST(RobosenseDecoderTest, ReturnTypeFollowsTheConfiguredSingleReturnMode)
{
  using Sensor = TypeParam;
  const std::vector<std::pair<ReturnMode, ReturnType>> cases = {
    {ReturnMode::SINGLE_FIRST, ReturnType::FIRST},
    {ReturnMode::SINGLE_LAST, ReturnType::LAST},
    {ReturnMode::SINGLE_STRONGEST, ReturnType::STRONGEST},
    {ReturnMode::UNKNOWN, ReturnType::UNKNOWN}};

  for (const auto & [mode, type] : cases) {
    auto decoder = this->make_decoder(mode);
    auto packet = make_packet<Sensor>();
    set_azimuths(packet, 1000);
    set_unit(packet, 0, 0, 400, 1);
    decoder->unpack(to_bytes(packet));
    auto next = make_packet<Sensor>(10);
    set_azimuths(next, 0);
    decoder->unpack(to_bytes(next));
    ASSERT_TRUE(decoder->has_scanned());
    const auto cloud = std::get<0>(decoder->get_pointcloud());
    ASSERT_EQ(cloud->size(), 1u);
    EXPECT_EQ((*cloud)[0].return_type, static_cast<uint8_t>(type));
  }
}

TYPED_TEST(RobosenseDecoderTest, DualReturnKeepsDistinctReturnsAndDropsDuplicatesAndNearPoints)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder(ReturnMode::DUAL);

  auto packet = make_packet<Sensor>();
  set_azimuths(packet, 1000, 2);  // block pairs share an azimuth
  const double unit = Traits<Sensor>::unit_m;
  // ch0: two clearly separated returns -> both kept
  set_unit(packet, 0, 0, 400, 10);
  set_unit(packet, 1, 0, 800, 20);
  // ch1: identical returns -> only the last one is kept and typed IDENTICAL
  set_unit(packet, 0, 1, 400, 10);
  set_unit(packet, 1, 1, 400, 10);
  // ch2: distances 1 raw unit apart (< 0.1 m threshold) -> only the last one is kept
  set_unit(packet, 0, 2, 400, 30);
  set_unit(packet, 1, 2, 401, 31);
  // ch3: second return missing -> the first one is kept, the missing one is not "too close"
  set_unit(packet, 0, 3, 400, 40);
  decoder->unpack(to_bytes(packet));

  auto next = make_packet<Sensor>(10);
  set_azimuths(next, 0, 2);
  decoder->unpack(to_bytes(next));
  ASSERT_TRUE(decoder->has_scanned());

  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 5u);

  EXPECT_EQ((*cloud)[0].intensity, 10);
  EXPECT_NEAR((*cloud)[0].distance, 400 * unit, 1e-5);
  EXPECT_EQ((*cloud)[0].return_type, static_cast<uint8_t>(ReturnType::STRONGEST));
  EXPECT_EQ((*cloud)[0].time_stamp, 0u);

  EXPECT_EQ((*cloud)[1].intensity, 20);
  EXPECT_NEAR((*cloud)[1].distance, 800 * unit, 1e-5);
  EXPECT_EQ((*cloud)[1].return_type, static_cast<uint8_t>(ReturnType::LAST));
  EXPECT_EQ((*cloud)[1].time_stamp, 0u);  // dual table: blocks 0 and 1 fire together

  EXPECT_EQ((*cloud)[2].intensity, 10);
  EXPECT_EQ((*cloud)[2].return_type, static_cast<uint8_t>(ReturnType::IDENTICAL));
  EXPECT_EQ((*cloud)[2].time_stamp, static_cast<uint32_t>(Traits<Sensor>::d_0_1));

  EXPECT_EQ((*cloud)[3].intensity, 31);
  EXPECT_EQ((*cloud)[3].return_type, static_cast<uint8_t>(ReturnType::LAST));

  EXPECT_EQ((*cloud)[4].intensity, 40);
  EXPECT_EQ((*cloud)[4].return_type, static_cast<uint8_t>(ReturnType::STRONGEST));
}

TYPED_TEST(RobosenseDecoderTest, DualReturnScanStartUsesDualOffsetTable)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder(ReturnMode::DUAL);

  auto packet = make_packet<Sensor>(0);
  for (uint32_t b = 0; b < kBlocks; ++b) {
    // pairs 0..4 ascend, pair 5 (blocks 10 and 11) wraps
    packet.body.blocks[b].azimuth = b < 10 ? 34000 + 100 * (b / 2) : 100;
  }
  decoder->unpack(to_bytes(packet));
  ASSERT_TRUE(decoder->has_scanned());
  // The next scan starts at the earliest offset of blocks 10 and 11 in the dual table
  auto closing = make_packet<Sensor>(10);
  set_azimuths(closing, 0, 2);
  decoder->unpack(to_bytes(closing));
  ASSERT_TRUE(decoder->has_scanned());
  EXPECT_DOUBLE_EQ(
    std::get<1>(decoder->get_pointcloud()),
    static_cast<double>(time_ns<Sensor>(0) + static_cast<uint64_t>(Traits<Sensor>::d_10_0)) * 1e-9);
}

TYPED_TEST(RobosenseDecoderTest, DualReturnsExactlyAtTheDistanceThresholdAreBothKept)
{
  using Sensor = TypeParam;
  const float near_distance = static_cast<float>(400 * Traits<Sensor>::unit_m);
  const float far_distance = static_cast<float>(440 * Traits<Sensor>::unit_m);
  const double gap = static_cast<double>(std::fabs(far_distance - near_distance));

  auto run = [&](double threshold) {
    auto decoder = this->make_decoder(ReturnMode::DUAL, 0.0, threshold);
    auto packet = make_packet<Sensor>();
    set_azimuths(packet, 1000, 2);
    set_unit(packet, 0, 0, 400, 1);
    set_unit(packet, 1, 0, 440, 2);
    decoder->unpack(to_bytes(packet));
    auto next = make_packet<Sensor>(10);
    set_azimuths(next, 0, 2);
    decoder->unpack(to_bytes(next));
    return std::get<0>(decoder->get_pointcloud())->size();
  };

  // "below threshold" is strict: a gap equal to the threshold is not too close
  EXPECT_EQ(run(gap), 2u);
  EXPECT_EQ(run(std::nextafter(gap, 0.0)), 2u);
  EXPECT_EQ(run(std::nextafter(gap, 1e9)), 1u);
}

TYPED_TEST(RobosenseDecoderTest, ScanPhaseShiftsTheReportedAzimuth)
{
  using Sensor = TypeParam;

  auto decoder = this->make_decoder(ReturnMode::SINGLE_STRONGEST, 90.0);
  auto packet = make_packet<Sensor>();
  set_azimuths(packet, 9000);
  // (36000 + 9000 + 1100 - 9000) % 36000 = 1100 for the last block
  EXPECT_EQ(decoder->unpack(to_bytes(packet)), 1100);

  // Raw azimuths below the phase wrap around: (36000 + 100 + 1100 - 9000) % 36000 = 28200
  auto decoder2 = this->make_decoder(ReturnMode::SINGLE_STRONGEST, 90.0);
  auto packet2 = make_packet<Sensor>();
  set_azimuths(packet2, 100);
  EXPECT_EQ(decoder2->unpack(to_bytes(packet2)), (36000 + 100 + 1100 - 9000) % 36000);
}

TYPED_TEST(RobosenseDecoderTest, ShortPacketsAreRejectedAndLongerOnesAccepted)
{
  using Sensor = TypeParam;
  auto decoder = this->make_decoder();

  auto bytes = to_bytes(make_packet<Sensor>());
  auto short_bytes = bytes;
  short_bytes.pop_back();
  EXPECT_EQ(decoder->unpack(short_bytes), -1);
  ASSERT_EQ(this->logger_->errors.size(), 1u);
  EXPECT_EQ(
    this->logger_->errors[0], "Packet size mismatch: " + std::to_string(bytes.size() - 1) +
                                " | Expected at least: " + std::to_string(bytes.size()));
  EXPECT_FALSE(decoder->has_scanned());

  EXPECT_EQ(decoder->unpack(std::vector<uint8_t>{}), -1);
  EXPECT_EQ(this->logger_->errors.size(), 2u);

  bytes.insert(bytes.end(), 16, 0xFF);
  EXPECT_EQ(decoder->unpack(bytes), 0);  // all block azimuths are zero
  EXPECT_EQ(this->logger_->errors.size(), 2u);
}

TEST(RobosenseDecoderHeliosTest, UnknownRangeResolutionThrows)
{
  auto logger = std::make_shared<RecordingLogger>();
  auto decoder_ptr =
    std::make_unique<RobosenseDecoder<Helios>>(make_config<Helios>(), make_calibration(), logger);
  auto & decoder = *decoder_ptr;

  auto packet = make_packet<Helios>();
  packet.header.range_resolution = 2;
  set_azimuths(packet, 1000);
  set_unit(packet, 0, 0, 400, 1);
  EXPECT_THROW(decoder.unpack(to_bytes(packet)), std::runtime_error);

  // The 2.5 mm resolution is supported
  auto decoder2_ptr =
    std::make_unique<RobosenseDecoder<Helios>>(make_config<Helios>(), make_calibration(), logger);
  auto & decoder2 = *decoder2_ptr;
  packet.header.range_resolution = 1;
  EXPECT_EQ(decoder2.unpack(to_bytes(packet)), 1000 + 1100);
  auto next = make_packet<Helios>(10);
  set_azimuths(next, 0);
  next.header.range_resolution = 1;
  decoder2.unpack(to_bytes(next));
  ASSERT_TRUE(decoder2.has_scanned());
  const auto cloud = std::get<0>(decoder2.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_NEAR((*cloud)[0].distance, 1.0, 1e-5);
}

// ---------------------------------------------------------------------------------------------
// Packet helper structs
// ---------------------------------------------------------------------------------------------

TEST(RobosensePacketTest, AddressAndVersionStringsAreFormattedFromTheirOctets)
{
  using namespace robosense_packet;  // NOLINT(build/namespaces)

  auto ip = zeroed<IpAddress>();
  ip.first_octet = 192;
  ip.second_octet = 168;
  ip.third_octet = 0;
  ip.fourth_octet = 7;
  EXPECT_EQ(ip.to_string(), "192.168.0.7");

  auto mac = zeroed<MacAddress>();
  mac.first_octet = 0x00;
  mac.second_octet = 0x1a;
  mac.third_octet = 0x2b;
  mac.fourth_octet = 0x3c;
  mac.fifth_octet = 0x4d;
  mac.sixth_octet = 0xff;
  EXPECT_EQ(mac.to_string(), "00:1a:2b:3c:4d:ff");

  auto fw = zeroed<FirmwareVersion>();
  fw.first_octet = 1;
  fw.second_octet = 0x0a;
  fw.third_octet = 0;
  fw.fourth_octet = 0xff;
  fw.fifth_octet = 5;
  EXPECT_EQ(fw.to_string(), "010a00ff05");

  auto serial = zeroed<SerialNumber>();
  serial.first_octet = 0x11;
  serial.second_octet = 0x22;
  serial.third_octet = 0x33;
  serial.fourth_octet = 0x44;
  serial.fifth_octet = 0x05;
  serial.sixth_octet = 0xa6;
  EXPECT_EQ(
    serial.to_string(),
    "11223344"
    "05a6");

  auto hw = zeroed<helios::SensorHwVersion>();
  hw.first_octet = 1;
  hw.second_octet = 0xab;
  hw.third_octet = 3;
  EXPECT_EQ(hw.to_string(), "01ab03");

  auto web = zeroed<helios::WebPageVersion>();
  web.first_octet = 9;
  web.second_octet = 8;
  web.third_octet = 0xc;
  web.fourth_octet = 0xd;
  EXPECT_EQ(web.to_string(), "09080c0d");

  EXPECT_EQ(get_float_value(1234), std::to_string(12.34f));
  EXPECT_EQ(get_float_value(2550), "25.500000");
}

TEST(RobosensePacketTest, ReturnCountAndDistanceUnit)
{
  using namespace robosense_packet;  // NOLINT(build/namespaces)
  EXPECT_EQ(get_n_returns(ReturnMode::DUAL), 2u);
  EXPECT_EQ(get_n_returns(ReturnMode::SINGLE_FIRST), 1u);
  EXPECT_EQ(get_n_returns(ReturnMode::SINGLE_LAST), 1u);
  EXPECT_EQ(get_n_returns(ReturnMode::UNKNOWN), 1u);

  auto helios_packet = zeroed<helios::Packet>();
  helios_packet.header.range_resolution = 0;
  EXPECT_DOUBLE_EQ(get_dis_unit(helios_packet), 0.005);
  helios_packet.header.range_resolution = 1;
  EXPECT_DOUBLE_EQ(get_dis_unit(helios_packet), 0.0025);
  helios_packet.header.range_resolution = 7;
  EXPECT_THROW(get_dis_unit(helios_packet), std::runtime_error);

  EXPECT_DOUBLE_EQ(get_dis_unit(zeroed<bpearl_v3::Packet>()), 0.005);
  EXPECT_DOUBLE_EQ(get_dis_unit(zeroed<bpearl_v4::Packet>()), 0.0025);
}

TEST(RobosensePacketTest, TimestampsConvertToNanoseconds)
{
  auto generic = zeroed<robosense_packet::Timestamp>();
  generic.seconds = 1234;
  generic.microseconds = 567;
  EXPECT_EQ(generic.get_time_in_ns(), 1234ULL * 1000000000ULL + 567ULL * 1000ULL);

  auto v3 = zeroed<robosense_packet::bpearl_v3::Timestamp>();
  v3.year = 25;
  v3.month = 2;
  v3.day = 3;
  v3.hour = 4;
  v3.minute = 5;
  v3.second = 6;
  v3.millisecond = 7;
  v3.microsecond = 8;
  // 2025-02-03T04:05:06Z
  EXPECT_EQ(v3.get_time_in_ns(), 1738555506ULL * 1000000000ULL + 7ULL * 1000000ULL + 8000ULL);
}

TEST(RobosensePacketTest, CalibrationIsReadFromSignedHundredthsOfDegrees)
{
  auto calibration = zeroed<robosense_packet::SensorCalibration>();
  calibration.corrected_vertical_angle.angles[0].sign = 0x00;
  calibration.corrected_vertical_angle.angles[0].angle = 1250;
  calibration.corrected_vertical_angle.angles[1].sign = 0x01;
  calibration.corrected_vertical_angle.angles[1].angle = 250;
  calibration.corrected_horizontal_angle.angles[0].sign = 0x01;
  calibration.corrected_horizontal_angle.angles[0].angle = 75;
  calibration.corrected_horizontal_angle.angles[31].sign = 0x00;
  calibration.corrected_horizontal_angle.angles[31].angle = 3600;

  const auto result = calibration.get_calibration();
  ASSERT_EQ(result.calibration.size(), 32u);
  EXPECT_FLOAT_EQ(result.calibration[0].elevation, 12.5f);
  EXPECT_FLOAT_EQ(result.calibration[0].azimuth, -0.75f);
  EXPECT_FLOAT_EQ(result.calibration[1].elevation, -2.5f);
  EXPECT_FLOAT_EQ(result.calibration[1].azimuth, 0.f);
  EXPECT_FLOAT_EQ(result.calibration[31].azimuth, 36.f);
  EXPECT_FLOAT_EQ(result.calibration[31].elevation, 0.f);
}

// ---------------------------------------------------------------------------------------------
// Angle corrector
// ---------------------------------------------------------------------------------------------

TEST(AngleCorrectorCalibrationBasedTest, ThrowsWithoutCalibration)
{
  // The corrector holds multi-megabyte tables, so it must not live on the stack
  EXPECT_THROW(
    (std::make_unique<AngleCorrectorCalibrationBased<32, 100>>(
      std::shared_ptr<const RobosenseCalibrationConfiguration>{})),
    std::runtime_error);
}

TEST(AngleCorrectorCalibrationBasedTest, ReturnsPrecomputedAnglesAndDetectsWrapAround)
{
  auto calibration = make_calibration();
  auto corrector = std::make_unique<AngleCorrectorCalibrationBased<32, 100>>(calibration);

  const auto data = corrector->get_corrected_angle_data(4500, 3);  // 45 deg + 1 deg offset
  const float az = deg2rad(46.0);
  const float el = deg2rad(-13.f);
  EXPECT_NEAR(data.azimuth_rad, az, 1e-6);
  EXPECT_NEAR(data.elevation_rad, el, 1e-6);
  EXPECT_NEAR(data.sin_azimuth, std::sin(az), 1e-6);
  EXPECT_NEAR(data.cos_azimuth, std::cos(az), 1e-6);
  EXPECT_NEAR(data.sin_elevation, std::sin(el), 1e-6);
  EXPECT_NEAR(data.cos_elevation, std::cos(el), 1e-6);
  EXPECT_EQ(data.corrected_channel_id, 3);

  const auto last = corrector->get_corrected_angle_data(35999, 31);
  EXPECT_NEAR(last.azimuth_rad, deg2rad(359.99), 1e-5);
  EXPECT_EQ(last.corrected_channel_id, 31);

  EXPECT_TRUE(corrector->has_scanned(10, 35990));
  EXPECT_FALSE(corrector->has_scanned(35990, 10));
  EXPECT_FALSE(corrector->has_scanned(10, 10));
}

// ---------------------------------------------------------------------------------------------
// Sensor definitions
// ---------------------------------------------------------------------------------------------

TEST(RobosenseSensorTest, DuplicateDetectionAndReturnTypes)
{
  using Sensor = Helios;
  auto a = zeroed<robosense_packet::Unit>();
  auto b = zeroed<robosense_packet::Unit>();
  auto c = zeroed<robosense_packet::Unit>();
  a.distance = 100;
  a.reflectivity = 5;
  b.distance = 100;
  b.reflectivity = 5;
  c.distance = 100;
  c.reflectivity = 6;  // same distance, different reflectivity
  const std::vector<const robosense_packet::Unit *> same{&a, &b};
  const std::vector<const robosense_packet::Unit *> different{&a, &c};

  EXPECT_TRUE(Sensor::is_duplicate(0, same));
  EXPECT_TRUE(Sensor::is_duplicate(1, same));
  EXPECT_FALSE(Sensor::is_duplicate(0, different));
  EXPECT_FALSE(Sensor::is_duplicate(1, different));
  EXPECT_FALSE(Sensor::is_duplicate(0, {&a}));

  Sensor sensor;
  EXPECT_EQ(sensor.get_return_type(ReturnMode::SINGLE_FIRST, 0, same), ReturnType::IDENTICAL);
  EXPECT_EQ(sensor.get_return_type(ReturnMode::DUAL, 1, same), ReturnType::IDENTICAL);
  EXPECT_EQ(sensor.get_return_type(ReturnMode::DUAL, 0, different), ReturnType::STRONGEST);
  EXPECT_EQ(sensor.get_return_type(ReturnMode::DUAL, 1, different), ReturnType::LAST);
  EXPECT_EQ(sensor.get_return_type(ReturnMode::SINGLE_FIRST, 0, different), ReturnType::FIRST);
  EXPECT_EQ(sensor.get_return_type(ReturnMode::SINGLE_LAST, 0, different), ReturnType::LAST);
  EXPECT_EQ(
    sensor.get_return_type(ReturnMode::SINGLE_STRONGEST, 0, different), ReturnType::STRONGEST);
  EXPECT_EQ(sensor.get_return_type(ReturnMode::UNKNOWN, 0, different), ReturnType::UNKNOWN);
}

template <typename SensorT>
class RobosenseSensorTimingTest : public ::testing::Test
{
};
TYPED_TEST_SUITE(RobosenseSensorTimingTest, SensorTypes, SensorNames);

TYPED_TEST(RobosenseSensorTimingTest, PointTimeOffsetsAndEarliestOffsets)
{
  using Sensor = TypeParam;
  Sensor sensor;
  const auto single = make_config<Sensor>(ReturnMode::SINGLE_LAST);
  const auto dual = make_config<Sensor>(ReturnMode::DUAL);

  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, single), 0);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 1, single), Traits<Sensor>::t_0_1);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(11, 0, single), Traits<Sensor>::t_11_0);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 1, dual), Traits<Sensor>::d_0_1);
  // In dual return mode, blocks 10 and 11 share firing times
  EXPECT_EQ(
    sensor.get_packet_relative_point_time_offset(10, 0, dual),
    sensor.get_packet_relative_point_time_offset(11, 0, dual));
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(11, 0, dual), Traits<Sensor>::d_10_0);

  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(0, single), 0);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(6, single), Traits<Sensor>::t_6_0);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(11, single), Traits<Sensor>::t_11_0);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(10, dual), Traits<Sensor>::d_10_0);
}

// ---------------------------------------------------------------------------------------------
// Info packets
// ---------------------------------------------------------------------------------------------

template <typename T>
void set_ip(T & ip, uint8_t a, uint8_t b, uint8_t c, uint8_t d)
{
  ip.first_octet = a;
  ip.second_octet = b;
  ip.third_octet = c;
  ip.fourth_octet = d;
}

template <typename T>
void set_fw(T & fw, uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint8_t e)
{
  set_ip(fw, a, b, c, d);
  fw.fifth_octet = e;
}

template <typename InfoT>
void set_common_info(InfoT & info)
{
  set_ip(info.ethernet.lidar_ip, 192, 168, 1, 200);
  set_ip(info.ethernet.dest_pc_ip, 192, 168, 1, 102);
  info.ethernet.mac_addr.first_octet = 0x00;
  info.ethernet.mac_addr.second_octet = 0x11;
  info.ethernet.mac_addr.third_octet = 0x22;
  info.ethernet.mac_addr.fourth_octet = 0x33;
  info.ethernet.mac_addr.fifth_octet = 0x44;
  info.ethernet.mac_addr.sixth_octet = 0xaa;
  info.ethernet.lidar_out_msop_port = 6699;
  info.ethernet.pc_dest_msop_port = 6688;
  info.ethernet.lidar_out_difop_port = 7788;
  info.ethernet.pc_dest_difop_port = 7787;
  info.fov_setting.fov_start = 2550;
  info.fov_setting.fov_end = 36000;
  info.phase_lock = 90;
  info.serial_number.first_octet = 0x11;
  info.serial_number.second_octet = 0x22;
  info.serial_number.third_octet = 0x33;
  info.serial_number.fourth_octet = 0x44;
  info.serial_number.fifth_octet = 0x55;
  info.serial_number.sixth_octet = 0x66;
  const std::string gprmc = "$GPRMC,1";
  for (size_t i = 0; i < gprmc.size(); ++i) {
    info.gprmc[i] = static_cast<uint8_t>(gprmc[i]);
  }
  info.sensor_calibration.corrected_vertical_angle.angles[0].angle = 1250;
  info.sensor_calibration.corrected_vertical_angle.angles[1].sign = 1;
  info.sensor_calibration.corrected_vertical_angle.angles[1].angle = 250;
  info.sensor_calibration.corrected_horizontal_angle.angles[2].angle = 300;
}

std::string expected_gprmc()
{
  std::string s(86, '\0');
  s.replace(0, 8, "$GPRMC,1");
  return s;
}

template <typename SensorT>
void expect_common_info(
  const std::map<std::string, std::string> & info, const std::vector<std::string> & extra_keys)
{
  EXPECT_EQ(info.at("lidar_ip"), "192.168.1.200");
  EXPECT_EQ(info.at("dest_pc_ip"), "192.168.1.102");
  EXPECT_EQ(info.at("mac_addr"), "00:11:22:33:44:aa");
  EXPECT_EQ(info.at("lidar_out_msop_port"), "6699");
  EXPECT_EQ(info.at("lidar_out_difop_port"), "7788");
  EXPECT_EQ(info.at("fov_start"), "25.500000");
  EXPECT_EQ(info.at("fov_end"), "360.000000");
  EXPECT_EQ(info.at("phase_lock"), "90");
  EXPECT_EQ(info.at("serial_number"), "112233445566");
  EXPECT_EQ(info.at("gprmc_string"), expected_gprmc());
  (void)extra_keys;
}

template <typename SensorT>
void expect_calibration(const RobosenseCalibrationConfiguration & calibration)
{
  ASSERT_EQ(calibration.calibration.size(), 32u);
  EXPECT_FLOAT_EQ(calibration.calibration[0].elevation, 12.5f);
  EXPECT_FLOAT_EQ(calibration.calibration[1].elevation, -2.5f);
  EXPECT_FLOAT_EQ(calibration.calibration[2].azimuth, 3.f);
  EXPECT_FLOAT_EQ(calibration.calibration[3].azimuth, 0.f);
}

TEST(HeliosInfoTest, SensorInfoIsDecodedFromTheDifopPacket)
{
  auto info = zeroed<robosense_packet::helios::InfoPacket>();
  set_common_info(info);
  info.motor_speed = 600;
  set_fw(info.top_firmware_version, 1, 2, 3, 4, 5);
  set_fw(info.bottom_firmware_version, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e);
  set_fw(info.bottom_software_version, 0xff, 0, 0, 0, 1);
  set_fw(info.motor_firmware_version, 0x10, 0x20, 0x30, 0x40, 0x50);
  info.sensor_hw_version.first_octet = 1;
  info.sensor_hw_version.second_octet = 2;
  info.sensor_hw_version.third_octet = 3;
  set_ip(info.web_page_version, 0xa, 0xb, 0xc, 0xd);
  info.top_backup_crc = 100;
  info.bottom_backup_crc = 200;
  info.software_backup_crc = 300;
  info.webpage_backup_crc = 400;
  set_ip(info.ethernet_gateway, 192, 168, 1, 1);
  set_ip(info.subnet_mask, 255, 255, 255, 0);
  info.zero_angle_offset = 270;
  info.return_mode = 0x05;
  info.time_sync_mode = 0x02;
  info.sync_status = 0x02;
  info.time.seconds = 1000;
  info.time.microseconds = 500;
  info.operating_status.i_dat = 2048;
  info.operating_status.v_dat = 1024;
  info.operating_status.v_dat_12v = 4096;
  info.operating_status.v_dat_5v = 2048;
  info.operating_status.v_dat_2v5 = 4096;
  info.operating_status.v_dat_apd = 4096;
  info.fault_diagnosis.temperature1 = 4096;
  info.fault_diagnosis.temperature2 = 2048;
  info.fault_diagnosis.temperature3 = 4096;
  info.fault_diagnosis.temperature4 = 2048;
  info.fault_diagnosis.temperature5 = 2048;
  info.fault_diagnosis.r_rpm = 600;
  info.fault_diagnosis.lane_up = 3;
  info.fault_diagnosis.lane_up_cnt = 7;
  info.fault_diagnosis.top_status = 9;
  info.fault_diagnosis.gps_status = 0x15;  // bits 0, 2 and 4
  info.code_wheel_status = 1;
  info.pps_trigger_mode = 2;

  Helios sensor;
  const auto map = sensor.get_sensor_info(info);
  expect_common_info<Helios>(map, {});
  EXPECT_EQ(map.at("motor_speed"), "600");
  EXPECT_EQ(map.at("pc_dest_msop_port"), "6688");
  EXPECT_EQ(map.at("pc_dest_difop_port"), "7787");
  EXPECT_EQ(map.at("top_firmware_version"), "0102030405");
  EXPECT_EQ(map.at("bottom_firmware_version"), "0a0b0c0d0e");
  EXPECT_EQ(map.at("bottom_software_version"), "ff00000001");
  EXPECT_EQ(map.at("motor_firmware_version"), "1020304050");
  EXPECT_EQ(map.at("sensor_hw_version"), "010203");
  EXPECT_EQ(map.at("web_page_version"), "0a0b0c0d");
  EXPECT_EQ(map.at("top_backup_crc"), "100");
  EXPECT_EQ(map.at("bottom_backup_crc"), "200");
  EXPECT_EQ(map.at("software_backup_crc"), "300");
  EXPECT_EQ(map.at("webpage_backup_crc"), "400");
  EXPECT_EQ(map.at("ethernet_gateway"), "192.168.1.1");
  EXPECT_EQ(map.at("subnet_mask"), "255.255.255.0");
  EXPECT_EQ(map.at("zero_angle_offset"), "270");
  EXPECT_EQ(map.at("return_mode"), "last");
  EXPECT_EQ(map.at("time_sync_mode"), "p2p");
  EXPECT_EQ(map.at("sync_status"), "ptp_time_sync_successful");
  EXPECT_EQ(map.at("time"), "1000000500000");
  EXPECT_EQ(map.at("i_dat"), "2.500000");
  EXPECT_EQ(map.at("v_dat"), "0.250000");
  EXPECT_EQ(map.at("v_dat_12v"), "24.500000");
  EXPECT_EQ(map.at("v_dat_5v"), "5.500000");
  EXPECT_EQ(map.at("v_dat_2v5"), "10.000000");
  EXPECT_EQ(map.at("v_dat_apd"), "50.850000");
  EXPECT_EQ(map.at("top_board_temp"), "230.825000");
  EXPECT_EQ(map.at("temperature2"), "50.000000");
  EXPECT_EQ(map.at("temperature3"), "150.000000");
  EXPECT_EQ(map.at("temperature4"), "50.000000");
  EXPECT_EQ(map.at("bottom_board_temp"), "-21.162500");
  EXPECT_EQ(map.at("real_time_rot_speed"), "600");
  EXPECT_EQ(map.at("lane_up"), "3");
  EXPECT_EQ(map.at("lane_up_cnt"), "7");
  EXPECT_EQ(map.at("top_status"), "9");
  EXPECT_EQ(map.at("pps_lock"), "valid");
  EXPECT_EQ(map.at("gprmc_lock"), "invalid");
  EXPECT_EQ(map.at("utc_lock"), "synchronized");
  EXPECT_EQ(map.at("gprmc_input_status"), "no_gprmc");
  EXPECT_EQ(map.at("pps_input_status"), "received_pps");
  EXPECT_EQ(map.at("code_wheel_status"), "1");
  EXPECT_EQ(map.at("pps_trigger_mode"), "2");
  EXPECT_EQ(map.size(), 52u);

  // The complementary gps status bits
  info.fault_diagnosis.gps_status = 0x0a;  // bits 1 and 3
  const auto map2 = sensor.get_sensor_info(info);
  EXPECT_EQ(map2.at("pps_lock"), "invalid");
  EXPECT_EQ(map2.at("gprmc_lock"), "valid");
  EXPECT_EQ(map2.at("utc_lock"), "not_synchronized");
  EXPECT_EQ(map2.at("gprmc_input_status"), "received_gprmc");
  EXPECT_EQ(map2.at("pps_input_status"), "no_pps");
}

TEST(HeliosInfoTest, EnumeratedFieldsMapToTheirNames)
{
  Helios sensor;
  auto info = zeroed<robosense_packet::helios::InfoPacket>();

  const std::vector<std::tuple<uint8_t, ReturnMode, std::string>> modes = {
    {0x00, ReturnMode::DUAL, "dual"},
    {0x04, ReturnMode::SINGLE_STRONGEST, "strongest"},
    {0x05, ReturnMode::SINGLE_LAST, "last"},
    {0x06, ReturnMode::SINGLE_FIRST, "first"},
    {0x01, ReturnMode::UNKNOWN, "n/a"}};
  for (const auto & [flag, mode, name] : modes) {
    info.return_mode = flag;
    EXPECT_EQ(sensor.get_return_mode(info), mode);
    EXPECT_EQ(sensor.get_sensor_info(info).at("return_mode"), name);
  }

  const std::vector<std::pair<uint8_t, std::string>> sync_modes = {
    {0, "gps"}, {1, "e2e"}, {2, "p2p"}, {3, "gptp"}, {4, "n/a"}};
  for (const auto & [flag, name] : sync_modes) {
    info.time_sync_mode = flag;
    EXPECT_EQ(sensor.get_sensor_info(info).at("time_sync_mode"), name);
  }

  const std::vector<std::tuple<uint8_t, bool, std::string>> statuses = {
    {0, false, "time_sync_invalid"},
    {1, true, "gps_time_sync_successful"},
    {2, true, "ptp_time_sync_successful"},
    {3, false, "n/a"}};
  for (const auto & [flag, ok, name] : statuses) {
    info.sync_status = flag;
    EXPECT_EQ(sensor.get_sync_status(info), ok);
    EXPECT_EQ(sensor.get_sensor_info(info).at("sync_status"), name);
  }

  set_common_info(info);
  expect_calibration<Helios>(sensor.get_sensor_calibration(info));
}

TEST(BpearlV3InfoTest, SensorInfoIsDecodedFromTheDifopPacket)
{
  auto info = zeroed<robosense_packet::bpearl_v3::InfoPacket>();
  set_common_info(info);
  info.motor_speed = 600;
  info.tcp_msop_port = 5555;
  set_fw(info.top_firmware_version, 1, 2, 3, 4, 5);
  set_fw(info.bottom_firmware_version, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e);
  set_fw(info.bottom_software_version, 0xff, 0, 0, 0, 1);
  set_fw(info.motor_firmware_version, 0x10, 0x20, 0x30, 0x40, 0x50);
  info.reverse_zero_angle_offset = 12;
  info.zero_angle_offset = 270;
  info.return_mode = 0x02;
  info.time_sync_mode = 0x01;
  info.sync_status = 0x01;
  info.time.year = 25;
  info.time.month = 2;
  info.time.day = 3;
  info.time.hour = 4;
  info.time.minute = 5;
  info.time.second = 6;
  info.time.millisecond = 7;
  info.time.microsecond = 8;
  info.operating_status.v_dat_0v5 = 500;
  info.operating_status.v_dat_12v = 1200;
  info.operating_status.v_dat_5v = 501;
  info.operating_status.v_dat_1v25 = 125;
  info.operating_status.v_dat_0v = 0;
  info.operating_status.v_dat_1v = 100;
  info.rotation_direction = 1;
  info.elapsed_time_flag = 4242;
  info.fault_diagnosis.manc_err1 = 11;
  info.fault_diagnosis.manc_err2 = 22;
  info.fault_diagnosis.gps_st = 0x0a;  // bits 1 and 3
  info.fault_diagnosis.temperature1 = 16;
  info.fault_diagnosis.temperature2 = 0;
  info.fault_diagnosis.temperature3 = 0x10;
  info.fault_diagnosis.temperature4 = 0x08;
  info.fault_diagnosis.temperature5 = 0x90;  // > 32768: negative
  info.fault_diagnosis.temperature6 = 0x00;
  info.fault_diagnosis.r_rpm1 = 1;
  info.fault_diagnosis.r_rpm2 = 44;

  BpearlV3 sensor;
  const auto map = sensor.get_sensor_info(info);
  expect_common_info<BpearlV3>(map, {});
  EXPECT_EQ(map.at("motor_speed"), "600");
  EXPECT_EQ(map.at("tcp_msop_port"), "5555");
  EXPECT_EQ(map.at("top_firmware_version"), "0102030405");
  EXPECT_EQ(map.at("bottom_firmware_version"), "0a0b0c0d0e");
  EXPECT_EQ(map.at("bottom_software_version"), "ff00000001");
  EXPECT_EQ(map.at("motor_firmware_version"), "1020304050");
  EXPECT_EQ(map.at("reverse_zero_angle_offset"), "12");
  EXPECT_EQ(map.at("zero_angle_offset"), "270");
  EXPECT_EQ(map.at("return_mode"), "last");
  EXPECT_EQ(map.at("time_sync_mode"), "e2e");
  EXPECT_EQ(map.at("sync_status"), "gps_time_sync_successful");
  EXPECT_EQ(map.at("time"), "1738555506007008000");
  EXPECT_EQ(map.at("v_dat_0v5"), "5.000000");
  EXPECT_EQ(map.at("v_dat_12v"), "12.000000");
  EXPECT_EQ(map.at("v_dat_5v"), std::to_string(5.01f));
  EXPECT_EQ(map.at("v_dat_1v25"), "1.250000");
  EXPECT_EQ(map.at("v_dat_0v"), "0.000000");
  EXPECT_EQ(map.at("v_dat_1v"), "1.000000");
  EXPECT_EQ(map.at("rotation_direction"), "1");
  EXPECT_EQ(map.at("elapsed_time_flag"), "4242");
  EXPECT_EQ(map.at("manc_err1"), "11");
  EXPECT_EQ(map.at("manc_err2"), "22");
  EXPECT_EQ(map.at("pps_lock"), "invalid");
  EXPECT_EQ(map.at("gprmc_lock"), "valid");
  EXPECT_EQ(map.at("utc_lock"), "not_synchronized");
  EXPECT_EQ(map.at("gprmc_input_status"), "received_gprmc");
  EXPECT_EQ(map.at("pps_input_status"), "no_pps");
  EXPECT_EQ(map.at("bottom_board_temp"), "230.825000");
  EXPECT_EQ(map.at("apd_temp"), "32.062500");
  EXPECT_EQ(map.at("top_board_temp"), "-32.000000");
  EXPECT_EQ(map.at("real_time_rot_speed"), "50");
  EXPECT_EQ(map.size(), 41u);

  info.fault_diagnosis.gps_st = 0x15;
  const auto map2 = sensor.get_sensor_info(info);
  EXPECT_EQ(map2.at("pps_lock"), "valid");
  EXPECT_EQ(map2.at("gprmc_lock"), "invalid");
  EXPECT_EQ(map2.at("utc_lock"), "synchronized");
  EXPECT_EQ(map2.at("gprmc_input_status"), "no_gprmc");
  EXPECT_EQ(map2.at("pps_input_status"), "received_pps");

  // Positive APD / top board temperatures; the sign threshold is 32768
  info.fault_diagnosis.temperature3 = 0x80;
  info.fault_diagnosis.temperature4 = 0x00;  // exactly 32768: still positive
  info.fault_diagnosis.temperature5 = 0x10;
  info.fault_diagnosis.temperature6 = 0x08;
  const auto map3 = sensor.get_sensor_info(info);
  EXPECT_EQ(map3.at("apd_temp"), "0.000000");  // (0x8000 & 0x7FF8) / 128
  EXPECT_EQ(map3.at("top_board_temp"), "32.062500");
  info.fault_diagnosis.temperature4 = 0x01;  // 32769: negative
  EXPECT_EQ(sensor.get_sensor_info(info).at("apd_temp"), "-0.000000");

  info.fault_diagnosis.temperature5 = 0x80;
  info.fault_diagnosis.temperature6 = 0x00;  // exactly 32768: still positive
  EXPECT_EQ(sensor.get_sensor_info(info).at("top_board_temp"), "0.000000");
  info.fault_diagnosis.temperature6 = 0x08;  // 32776: negative, (0x8008 & 0x7FF8) / 128 = 0.0625
  EXPECT_EQ(sensor.get_sensor_info(info).at("top_board_temp"), "-0.062500");
}

TEST(BpearlV3InfoTest, EnumeratedFieldsMapToTheirNames)
{
  BpearlV3 sensor;
  auto info = zeroed<robosense_packet::bpearl_v3::InfoPacket>();

  const std::vector<std::tuple<uint8_t, ReturnMode, std::string>> modes = {
    {0x00, ReturnMode::DUAL, "dual"},
    {0x01, ReturnMode::SINGLE_STRONGEST, "strongest"},
    {0x02, ReturnMode::SINGLE_LAST, "last"},
    {0x04, ReturnMode::UNKNOWN, "n/a"}};
  for (const auto & [flag, mode, name] : modes) {
    info.return_mode = flag;
    EXPECT_EQ(sensor.get_return_mode(info), mode);
    EXPECT_EQ(sensor.get_sensor_info(info).at("return_mode"), name);
  }

  const std::vector<std::pair<uint8_t, std::string>> sync_modes = {
    {0, "gps"}, {1, "e2e"}, {2, "p2p"}, {3, "gptp"}, {4, "n/a"}};
  for (const auto & [flag, name] : sync_modes) {
    info.time_sync_mode = flag;
    EXPECT_EQ(sensor.get_sensor_info(info).at("time_sync_mode"), name);
  }

  const std::vector<std::tuple<uint8_t, bool, std::string>> statuses = {
    {0, false, "time_sync_invalid"},
    {1, true, "gps_time_sync_successful"},
    {2, true, "ptp_time_sync_successful"},
    {3, false, "n/a"}};
  for (const auto & [flag, ok, name] : statuses) {
    info.sync_status = flag;
    EXPECT_EQ(sensor.get_sync_status(info), ok);
    EXPECT_EQ(sensor.get_sensor_info(info).at("sync_status"), name);
  }

  set_common_info(info);
  expect_calibration<BpearlV3>(sensor.get_sensor_calibration(info));
}

TEST(BpearlV4InfoTest, SensorInfoIsDecodedFromTheDifopPacket)
{
  auto info = zeroed<robosense_packet::bpearl_v4::InfoPacket>();
  set_common_info(info);
  info.motor_speed_setting = 600;
  info.tcp_msop_port = 5555;
  set_fw(info.mainboard_firmware_version, 1, 2, 3, 4, 5);
  set_fw(info.bottom_firmware_version, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e);
  set_fw(info.app_software_version, 0xff, 0, 0, 0, 1);
  set_fw(info.motor_firmware_version, 0x10, 0x20, 0x30, 0x40, 0x50);
  info.baud_rate = 3;
  info.return_mode = 0x06;
  info.time_sync_mode = 0x03;
  info.time_sync_state = 0x02;
  info.time.seconds = 1000;
  info.time.microseconds = 500;
  info.operating_status.machine_current = 250;
  info.operating_status.machine_voltage = 1200;
  info.rotation_direction = 1;
  info.running_time = 3600;
  info.fault_diagnosis.startup_times = 17;
  info.fault_diagnosis.gps_status = 0x15;
  info.fault_diagnosis.machine_temp = 4550;
  info.fault_diagnosis.phase = 90;
  info.fault_diagnosis.rotation_speed = 600;

  BpearlV4 sensor;
  const auto map = sensor.get_sensor_info(info);
  expect_common_info<BpearlV4>(map, {});
  EXPECT_EQ(map.at("motor_speed"), "600");
  EXPECT_EQ(map.at("tcp_msop_port"), "5555");
  EXPECT_EQ(map.at("mainboard_firmware_version"), "0102030405");
  EXPECT_EQ(map.at("bottom_firmware_version"), "0a0b0c0d0e");
  EXPECT_EQ(map.at("app_software_version"), "ff00000001");
  EXPECT_EQ(map.at("motor_firmware_version"), "1020304050");
  EXPECT_EQ(map.at("baud_rate"), "3");
  EXPECT_EQ(map.at("return_mode"), "first");
  EXPECT_EQ(map.at("time_sync_mode"), "gptp");
  EXPECT_EQ(map.at("time_sync_state"), "ptp_time_sync_successful");
  EXPECT_EQ(map.at("time"), "1000000500000");
  EXPECT_EQ(map.at("machine_current"), "2.500000");
  EXPECT_EQ(map.at("machine_voltage"), "12.000000");
  EXPECT_EQ(map.at("rotation_direction"), "1");
  EXPECT_EQ(map.at("running_time"), "3600");
  EXPECT_EQ(map.at("startup_times"), "17");
  EXPECT_EQ(map.at("pps_lock"), "valid");
  EXPECT_EQ(map.at("gprmc_lock"), "invalid");
  EXPECT_EQ(map.at("utc_lock"), "synchronized");
  EXPECT_EQ(map.at("gprmc_input_status"), "no_gprmc");
  EXPECT_EQ(map.at("pps_input_status"), "received_pps");
  EXPECT_EQ(map.at("machine_temp"), std::to_string(45.5f));
  EXPECT_EQ(map.at("phase"), "90");
  EXPECT_EQ(map.at("rotation_speed"), "600");
  EXPECT_EQ(map.size(), 34u);

  info.fault_diagnosis.gps_status = 0x0a;
  const auto map2 = sensor.get_sensor_info(info);
  EXPECT_EQ(map2.at("pps_lock"), "invalid");
  EXPECT_EQ(map2.at("gprmc_lock"), "valid");
  EXPECT_EQ(map2.at("utc_lock"), "not_synchronized");
  EXPECT_EQ(map2.at("gprmc_input_status"), "received_gprmc");
  EXPECT_EQ(map2.at("pps_input_status"), "no_pps");
}

TEST(BpearlV4InfoTest, EnumeratedFieldsMapToTheirNames)
{
  BpearlV4 sensor;
  auto info = zeroed<robosense_packet::bpearl_v4::InfoPacket>();

  const std::vector<std::tuple<uint8_t, ReturnMode, std::string>> modes = {
    {0x00, ReturnMode::DUAL, "dual"},
    {0x04, ReturnMode::SINGLE_STRONGEST, "strongest"},
    {0x05, ReturnMode::SINGLE_LAST, "last"},
    {0x06, ReturnMode::SINGLE_FIRST, "first"},
    {0x01, ReturnMode::UNKNOWN, "n/a"}};
  for (const auto & [flag, mode, name] : modes) {
    info.return_mode = flag;
    EXPECT_EQ(sensor.get_return_mode(info), mode);
    EXPECT_EQ(sensor.get_sensor_info(info).at("return_mode"), name);
  }

  const std::vector<std::pair<uint8_t, std::string>> sync_modes = {
    {0, "gps"}, {1, "e2e"}, {2, "p2p"}, {3, "gptp"}, {4, "n/a"}};
  for (const auto & [flag, name] : sync_modes) {
    info.time_sync_mode = flag;
    EXPECT_EQ(sensor.get_sensor_info(info).at("time_sync_mode"), name);
  }

  const std::vector<std::tuple<uint8_t, bool, std::string>> statuses = {
    {0, false, "time_sync_invalid"},
    {1, true, "gps_time_sync_successful"},
    {2, true, "ptp_time_sync_successful"},
    {3, false, "n/a"}};
  for (const auto & [flag, ok, name] : statuses) {
    info.time_sync_state = flag;
    EXPECT_EQ(sensor.get_sync_status(info), ok);
    EXPECT_EQ(sensor.get_sensor_info(info).at("time_sync_state"), name);
  }

  set_common_info(info);
  expect_calibration<BpearlV4>(sensor.get_sensor_calibration(info));
}

// ---------------------------------------------------------------------------------------------
// Info decoder and driver
// ---------------------------------------------------------------------------------------------

TEST(RobosenseInfoDecoderTest, ParsesPacketsAndExposesTheirContent)
{
  auto logger = std::make_shared<RecordingLogger>();
  RobosenseInfoDecoder<Helios> decoder(logger);

  auto info = zeroed<robosense_packet::helios::InfoPacket>();
  set_common_info(info);
  info.return_mode = 0x06;
  info.sync_status = 0x01;
  auto bytes = to_bytes(info);

  auto short_bytes = bytes;
  short_bytes.pop_back();
  EXPECT_FALSE(decoder.parse_packet(short_bytes));
  ASSERT_EQ(logger->errors.size(), 1u);
  EXPECT_EQ(
    logger->errors[0], "Packet size mismatch: " + std::to_string(bytes.size() - 1) +
                         " | Expected at least: " + std::to_string(bytes.size()));
  // Nothing was parsed: the decoder still reports its default (all-zero) state
  EXPECT_EQ(decoder.get_return_mode(), ReturnMode::DUAL);
  EXPECT_FALSE(decoder.get_sync_status());

  EXPECT_TRUE(decoder.parse_packet(bytes));
  EXPECT_EQ(decoder.get_return_mode(), ReturnMode::SINGLE_FIRST);
  EXPECT_TRUE(decoder.get_sync_status());
  EXPECT_EQ(decoder.get_sensor_info().at("serial_number"), "112233445566");
  expect_calibration<Helios>(decoder.get_sensor_calibration());

  bytes.insert(bytes.end(), 8, 0);  // longer packets are accepted
  EXPECT_TRUE(decoder.parse_packet(bytes));
  EXPECT_EQ(logger->errors.size(), 1u);
}

TEST(RobosenseInfoDriverTest, SelectsDecoderByModelAndRejectsOthers)
{
  auto logger = std::make_shared<RecordingLogger>();

  const std::vector<std::pair<SensorModel, size_t>> models = {
    {SensorModel::ROBOSENSE_HELIOS, sizeof(robosense_packet::helios::InfoPacket)},
    {SensorModel::ROBOSENSE_BPEARL_V3, sizeof(robosense_packet::bpearl_v3::InfoPacket)},
    {SensorModel::ROBOSENSE_BPEARL_V4, sizeof(robosense_packet::bpearl_v4::InfoPacket)}};
  for (const auto & [model, size] : models) {
    auto config = std::make_shared<RobosenseSensorConfiguration>();
    config->sensor_model = model;
    RobosenseInfoDriver driver(config, logger);
    EXPECT_EQ(driver.get_status(), Status::OK);

    // Packet one byte too short is rejected, a zero-filled packet is accepted
    EXPECT_EQ(driver.decode_info_packet(std::vector<uint8_t>(size - 1, 0)), Status::ERROR_1);
    EXPECT_EQ(driver.decode_info_packet(std::vector<uint8_t>(size, 0)), Status::OK);
    EXPECT_EQ(driver.get_return_mode(), ReturnMode::DUAL);  // flag 0 means dual in all models
    EXPECT_FALSE(driver.get_sync_status());
    EXPECT_FALSE(driver.get_sensor_info().empty());
    EXPECT_EQ(driver.get_sensor_calibration().calibration.size(), 32u);
  }

  auto unknown = std::make_shared<RobosenseSensorConfiguration>();
  unknown->sensor_model = SensorModel::UNKNOWN;
  EXPECT_EQ(RobosenseInfoDriver(unknown, logger).get_status(), Status::INVALID_SENSOR_MODEL);

  auto other = std::make_shared<RobosenseSensorConfiguration>();
  other->sensor_model = SensorModel::HESAI_PANDAR64;
  EXPECT_THROW(RobosenseInfoDriver(other, logger), std::runtime_error);
}

TEST(RobosenseInfoDriverTest, DecodedPacketIsForwardedToAccessors)
{
  auto logger = std::make_shared<RecordingLogger>();
  auto config = make_config<BpearlV4>();
  RobosenseInfoDriver driver(config, logger);

  auto info = zeroed<robosense_packet::bpearl_v4::InfoPacket>();
  set_common_info(info);
  info.return_mode = 0x05;
  info.time_sync_state = 0x02;
  ASSERT_EQ(driver.decode_info_packet(to_bytes(info)), Status::OK);
  EXPECT_EQ(driver.get_return_mode(), ReturnMode::SINGLE_LAST);
  EXPECT_TRUE(driver.get_sync_status());
  EXPECT_EQ(driver.get_sensor_info().at("return_mode"), "last");
  expect_calibration<BpearlV4>(driver.get_sensor_calibration());
}

// ---------------------------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------------------------

TEST(RobosenseDriverTest, SelectsDecoderByModelAndRejectsOthers)
{
  auto logger = std::make_shared<RecordingLogger>();

  for (auto model :
       {SensorModel::ROBOSENSE_HELIOS, SensorModel::ROBOSENSE_BPEARL_V3,
        SensorModel::ROBOSENSE_BPEARL_V4}) {
    auto config = std::make_shared<RobosenseSensorConfiguration>();
    config->sensor_model = model;
    config->return_mode = ReturnMode::SINGLE_STRONGEST;
    RobosenseDriver driver(config, make_calibration(), logger);
    EXPECT_EQ(driver.get_status(), Status::OK);
  }

  auto unknown = std::make_shared<RobosenseSensorConfiguration>();
  unknown->sensor_model = SensorModel::UNKNOWN;
  RobosenseDriver invalid(unknown, make_calibration(), logger);
  EXPECT_EQ(invalid.get_status(), Status::INVALID_SENSOR_MODEL);

  auto other = std::make_shared<RobosenseSensorConfiguration>();
  other->sensor_model = SensorModel::HESAI_PANDAR64;
  EXPECT_THROW(RobosenseDriver(other, make_calibration(), logger), std::runtime_error);
}

TEST(RobosenseDriverTest, ParseCloudPacketReturnsPointCloudOnlyWhenAScanCompletes)
{
  auto logger = std::make_shared<RecordingLogger>();
  RobosenseDriver driver(make_config<Helios>(), make_calibration(), logger);

  auto first = make_packet<Helios>(0);
  set_azimuths(first, 1000);
  set_unit(first, 0, 0, 400, 12);
  const auto [empty_cloud, empty_ts] = driver.parse_cloud_packet(to_bytes(first));
  EXPECT_EQ(empty_cloud, nullptr);
  EXPECT_EQ(empty_ts, 0.0);

  auto second = make_packet<Helios>(100);
  set_azimuths(second, 0);
  const auto [cloud, ts] = driver.parse_cloud_packet(to_bytes(second));
  ASSERT_NE(cloud, nullptr);
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ((*cloud)[0].intensity, 12);
  EXPECT_DOUBLE_EQ(ts, static_cast<double>(time_ns<Helios>(0)) * 1e-9);

  // A malformed packet is dropped by the decoder
  const auto [bad_cloud, bad_ts] = driver.parse_cloud_packet(std::vector<uint8_t>(10, 0));
  (void)bad_ts;
  // Characterization: the decoder keeps `has_scanned_` set after a rejected packet, so the same
  // completed scan is delivered again.
  EXPECT_EQ(bad_cloud, cloud);
}

TEST(RobosenseDriverTest, ParseCloudPacketWithInvalidDriverLogsAndReturnsEmpty)
{
  auto logger = std::make_shared<RecordingLogger>();
  auto config = std::make_shared<RobosenseSensorConfiguration>();
  config->sensor_model = SensorModel::UNKNOWN;
  RobosenseDriver driver(config, make_calibration(), logger);

  const auto [cloud, ts] = driver.parse_cloud_packet(std::vector<uint8_t>(1248, 0));
  EXPECT_EQ(cloud, nullptr);
  EXPECT_EQ(ts, 0.0);
  ASSERT_EQ(logger->errors.size(), 1u);
  EXPECT_EQ(logger->errors[0], "Driver not OK.");
}

TEST(RobosenseDriverTest, SetCalibrationConfigurationIsNotImplemented)
{
  auto logger = std::make_shared<RecordingLogger>();
  RobosenseDriver driver(make_config<Helios>(), make_calibration(), logger);

  CalibrationConfigurationBase calibration;
  calibration.calibration_file = "some_file.csv";
  try {
    driver.set_calibration_configuration(calibration);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(
      std::string(e.what()), "set_calibration_configuration. Not yet implemented (some_file.csv)");
  }
}

}  // namespace
}  // namespace nebula::drivers

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

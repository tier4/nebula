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

#include "nebula_hesai_decoders/decoders/pandar_128e4x.hpp"
#include "nebula_hesai_decoders/decoders/pandar_at128.hpp"
#include "nebula_hesai_decoders/decoders/pandar_qt128.hpp"
#include "nebula_hesai_decoders/decoders/pandar_xt16.hpp"
#include "nebula_hesai_decoders/decoders/pandar_xt32.hpp"
#include "nebula_hesai_decoders/decoders/pandar_xt32m.hpp"
#include "nebula_hesai_decoders/hesai_driver.hpp"

#include <nebula_core_common/loggers/console_logger.hpp>
#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_decoders/point_filters/downsample_mask.hpp>
#include <nebula_hesai_common/hesai_common.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#ifndef _SRC_CALIBRATION_DIR_PATH
static_assert(false, "_SRC_CALIBRATION_DIR_PATH is not defined");
#endif

namespace nebula::drivers
{

namespace rm = hesai_packet::return_mode;

namespace
{

constexpr uint64_t base_seconds = 1735787045;  // 2025-01-02 03:04:05 UTC

std::shared_ptr<loggers::Logger> make_logger()
{
  return std::make_shared<loggers::ConsoleLogger>("test_hesai_driver");
}

struct Scan
{
  std::vector<NebulaPoint> points;
  double timestamp_s;
};

template <typename T, typename = void>
struct HasHeader : std::false_type
{
};
template <typename T>
struct HasHeader<T, std::void_t<decltype(std::declval<T>().header.dis_unit)>> : std::true_type
{
};

template <typename T, typename = void>
struct HasFineAzimuth : std::false_type
{
};
template <typename T>
struct HasFineAzimuth<T, std::void_t<decltype(std::declval<T>().fine_azimuth)>> : std::true_type
{
};

template <typename TailT>
void set_time(TailT & tail, uint64_t seconds, uint32_t microseconds)
{
  if constexpr (std::is_same_v<decltype(tail.date_time), hesai_packet::SecondsSinceEpoch>) {
    for (int i = 0; i < 5; ++i) {
      tail.date_time.seconds[4 - i] = static_cast<uint8_t>(seconds >> (8 * i));
    }
  } else {
    // 2025-01-02 03:04:05 UTC plus whole seconds, kept within one minute for simplicity
    tail.date_time = {125, 1, 2, 3, 4, static_cast<uint8_t>(5 + (seconds - base_seconds))};
  }
  tail.timestamp = microseconds;
}

/// Serialize a (packed, trivially copyable) packet to the bytes the sensor would send
template <typename PacketT>
std::vector<uint8_t> to_bytes(const PacketT & packet)
{
  std::vector<uint8_t> bytes(sizeof(PacketT));
  std::memcpy(bytes.data(), &packet, sizeof(PacketT));
  return bytes;
}

/// A packet with `n_blocks` blocks. All units of block `b` are set to `distance(b, channel)` and
/// `reflectivity`
template <typename SensorT>
typename SensorT::packet_t make_packet(
  uint8_t return_mode, const std::vector<uint32_t> & block_azimuths,
  const std::function<uint16_t(size_t, size_t)> & distance,
  const std::function<uint8_t(size_t, size_t)> & reflectivity = nullptr, uint32_t timestamp_us = 0)
{
  using Packet = typename SensorT::packet_t;
  Packet packet{};
  if constexpr (HasHeader<Packet>::value) {
    packet.header.dis_unit = 4;  // 4 mm
  }
  packet.tail.return_mode = return_mode;
  set_time(packet.tail, base_seconds, timestamp_us);

  for (size_t b = 0; b < Packet::n_blocks; ++b) {
    auto & block = packet.body.blocks[b];
    const uint32_t azimuth = block_azimuths.at(b);
    if constexpr (HasFineAzimuth<std::decay_t<decltype(block)>>::value) {
      block.azimuth = static_cast<uint16_t>(azimuth >> 8);
      block.fine_azimuth = static_cast<uint8_t>(azimuth & 0xFF);
    } else {
      block.azimuth = static_cast<uint16_t>(azimuth);
    }
    for (size_t c = 0; c < Packet::n_channels; ++c) {
      block.units[c].distance = distance(b, c);
      block.units[c].reflectivity = reflectivity ? reflectivity(b, c) : 50;
    }
  }
  return packet;
}

HesaiSensorConfiguration make_config(SensorModel model)
{
  HesaiSensorConfiguration config{};
  config.sensor_model = model;
  config.min_range = 0.3;
  config.max_range = 300.0;
  config.dual_return_distance_threshold = 0.1;
  config.rotation_speed = 600;
  config.cloud_min_angle = 0;
  config.cloud_max_angle = 360;
  config.cut_angle = 0.0;
  return config;
}

std::string calibration_file(SensorModel model)
{
  switch (model) {
    case SensorModel::HESAI_PANDARQT128:
      return "PandarQT128.csv";
    case SensorModel::HESAI_PANDAR128_E4X:
      return "Pandar128E4X.csv";
    case SensorModel::HESAI_PANDARXT16:
      return "PandarXT16.csv";
    case SensorModel::HESAI_PANDARXT32:
      return "PandarXT32.csv";
    case SensorModel::HESAI_PANDARXT32M:
      return "PandarXT32M.csv";
    case SensorModel::HESAI_PANDARAT128:
      return "PandarAT128.dat";
    case SensorModel::HESAI_AT128P:
      return "AT128P.dat";
    default:
      throw std::invalid_argument("no calibration file");
  }
}

std::shared_ptr<HesaiCalibrationConfigurationBase> load_calibration(SensorModel model)
{
  auto calibration = make_calibration(model);
  const auto status =
    calibration->load_from_file(std::string(_SRC_CALIBRATION_DIR_PATH) + calibration_file(model));
  EXPECT_EQ(status, Status::OK);
  return calibration;
}

/// A driver for one sensor model that records everything it produces
struct Rig
{
  explicit Rig(
    HesaiSensorConfiguration config,
    std::shared_ptr<point_filters::BlockageMaskPlugin> blockage_plugin = nullptr)
  : config_(std::make_shared<HesaiSensorConfiguration>(std::move(config)))
  {
    driver = std::make_unique<HesaiDriver>(
      config_, load_calibration(config_->sensor_model), make_logger(),
      [this](const NebulaPointCloudPtr & cloud, double timestamp_s) {
        scans.push_back({std::vector<NebulaPoint>(cloud->begin(), cloud->end()), timestamp_s});
      },
      [this] { ++n_alive; }, [this](bool stuck) { stuck_calls.push_back(stuck); },
      [this](FunctionalSafetySeverity severity, FunctionalSafetyErrorCodes codes) {
        statuses.emplace_back(severity, std::vector<uint16_t>(codes.begin(), codes.end()));
      },
      [this](uint64_t n_lost) { lost.push_back(n_lost); }, std::move(blockage_plugin));
  }

  PacketDecodeResult feed(const std::vector<uint8_t> & bytes)
  {
    return driver->parse_cloud_packet(bytes);
  }

  template <typename PacketT>
  PacketDecodeResult feed(const PacketT & packet)
  {
    return driver->parse_cloud_packet(to_bytes(packet));
  }

  std::shared_ptr<HesaiSensorConfiguration> config_;
  std::unique_ptr<HesaiDriver> driver;
  std::vector<Scan> scans;
  int n_alive{0};
  std::vector<bool> stuck_calls;
  std::vector<std::pair<FunctionalSafetySeverity, std::vector<uint16_t>>> statuses;
  std::vector<uint64_t> lost;
};

uint16_t constant_distance(size_t, size_t)
{
  return 1000;  // 4 m
}

/// Independent model of what the decoder has to output for a stream of synthetic packets of a
/// sensor that uses a calibration file.
///
/// Group `g` of the stream (a group is the set of blocks that make up one set of returns) has the
/// raw azimuth `g * step` without wrap-around. Each channel's spatial azimuth is the group's
/// azimuth plus the channel's calibration offset. A point belongs to scan `floor(spatial azimuth /
/// 360 deg)`.
struct Model
{
  explicit Model(const std::shared_ptr<HesaiCalibrationConfigurationBase> & calibration)
  : calibration_(std::dynamic_pointer_cast<HesaiCalibrationConfiguration>(calibration))
  {
  }

  [[nodiscard]] double offset_deg(size_t channel) const
  {
    return calibration_->azimuth_offset_map.at(channel);
  }
  [[nodiscard]] double elevation_deg(size_t channel) const
  {
    return calibration_->elev_angle_map.at(channel);
  }
  [[nodiscard]] double spatial_azimuth_deg(double group_azimuth_deg, size_t channel) const
  {
    return group_azimuth_deg + offset_deg(channel);
  }
  [[nodiscard]] int scan_index(double group_azimuth_deg, size_t channel) const
  {
    return static_cast<int>(std::floor(spatial_azimuth_deg(group_azimuth_deg, channel) / 360.));
  }

  std::shared_ptr<HesaiCalibrationConfiguration> calibration_;
};

constexpr double group_step_deg = 5.0;
/// The first group is slightly after 0 deg to keep channels with an offset of exactly zero away
/// from the cut
constexpr double group_start_deg = 0.05;
/// One revolution plus enough groups for all channels (offsets are within +-15 deg) to pass the cut
constexpr int n_groups_per_revolution = 72 + 5;

constexpr double group_azimuth_deg(int group)
{
  return group_start_deg + group * group_step_deg;
}

/// Feeds one revolution of single-return packets (or dual/triple depending on `return_mode`) to the
/// rig. Returns the packets in the order they were sent.
template <typename SensorT>
std::vector<typename SensorT::packet_t> feed_revolution(
  Rig & rig, uint8_t return_mode, const std::function<uint16_t(size_t, size_t)> & distance,
  const std::function<uint8_t(size_t, size_t)> & reflectivity = nullptr)
{
  using Packet = typename SensorT::packet_t;
  const size_t n_returns = hesai_packet::get_n_returns(return_mode);
  const size_t groups_per_packet = Packet::n_blocks / n_returns;

  std::vector<Packet> packets;
  for (int g = 0; g < n_groups_per_revolution; g += groups_per_packet) {
    std::vector<uint32_t> azimuths;
    for (size_t b = 0; b < Packet::n_blocks; ++b) {
      azimuths.push_back(
        static_cast<uint32_t>(
          std::lround(group_azimuth_deg(g + static_cast<int>(b / n_returns)) * 100) % 36000));
    }
    packets.push_back(
      make_packet<SensorT>(
        return_mode, azimuths, distance, reflectivity,
        static_cast<uint32_t>(packets.size()) * 1000));
    auto result = rig.feed(packets.back());
    EXPECT_TRUE(result.metadata_or_error.has_value());
  }
  return packets;
}

template <typename SensorT>
void expect_scans_match_model(
  const Rig & rig, const Model & model, size_t n_returns, size_t valid_returns_per_group,
  const std::vector<typename SensorT::packet_t> & packets)
{
  using Packet = typename SensorT::packet_t;
  const size_t groups_per_packet = Packet::n_blocks / n_returns;

  // Number of points the model predicts for each scan index
  std::map<int, size_t> expected_counts;
  for (int g = 0; g < n_groups_per_revolution; ++g) {
    for (size_t c = 0; c < Packet::n_channels; ++c) {
      expected_counts[model.scan_index(group_azimuth_deg(g), c)] += valid_returns_per_group;
    }
  }

  // The last scan is not complete and thus not emitted
  const int first_index = expected_counts.begin()->first;
  const int last_index = expected_counts.rbegin()->first;
  ASSERT_EQ(rig.scans.size(), static_cast<size_t>(last_index - first_index));

  SensorT sensor;
  for (size_t i = 0; i < rig.scans.size(); ++i) {
    const int index = first_index + static_cast<int>(i);
    const auto & scan = rig.scans[i];
    SCOPED_TRACE("scan index " + std::to_string(index));
    EXPECT_EQ(scan.points.size(), expected_counts[index]);

    // The scan timestamp is the time of the earliest point of the first block that has a point in
    // the scan
    std::optional<uint64_t> expected_timestamp_ns;
    for (int g = 0; g < n_groups_per_revolution && !expected_timestamp_ns; ++g) {
      bool has_point = false;
      for (size_t c = 0; c < Packet::n_channels; ++c) {
        has_point = has_point || model.scan_index(group_azimuth_deg(g), c) == index;
      }
      if (has_point) {
        const auto & packet = packets.at(g / groups_per_packet);
        const size_t start_block = (g % groups_per_packet) * n_returns;
        expected_timestamp_ns =
          hesai_packet::get_timestamp_ns(packet) +
          sensor.get_earliest_point_time_offset_for_block(start_block, packet);
      }
    }
    ASSERT_TRUE(expected_timestamp_ns.has_value());
    EXPECT_NEAR(scan.timestamp_s, static_cast<double>(*expected_timestamp_ns) * 1e-9, 1e-6);

    for (const auto & point : scan.points) {
      const size_t c = point.channel;
      ASSERT_LT(c, Packet::n_channels);

      // The point lies on the sphere that the calibration describes
      const double elevation = model.elevation_deg(c) * M_PI / 180.;
      EXPECT_NEAR(point.elevation, elevation, 1e-5);
      EXPECT_NEAR(point.z, point.distance * std::sin(elevation), 2e-5);
      const double xy = point.distance * std::cos(elevation);
      EXPECT_NEAR(std::hypot(point.x, point.y), xy, 2e-5);
      EXPECT_NEAR(point.x, xy * std::sin(point.azimuth), 2e-5);
      EXPECT_NEAR(point.y, xy * std::cos(point.azimuth), 2e-5);

      // Its azimuth is one of the channel's block azimuths, shifted by the channel's offset
      bool found = false;
      for (int g = 0; g < n_groups_per_revolution && !found; ++g) {
        double expected =
          std::fmod(model.spatial_azimuth_deg(group_azimuth_deg(g), c) + 720., 360.);
        double diff = std::abs(expected * M_PI / 180. - point.azimuth);
        bool matches = diff < 2e-4 || std::abs(diff - 2 * M_PI) < 2e-4;
        found = matches && model.scan_index(group_azimuth_deg(g), c) == index;
        if (found) {
          // The point time is relative to the scan timestamp and includes the packet time and the
          // firing time offset of the block and channel. Dual return points are in any block of
          // the group.
          const auto & packet = packets.at(g / groups_per_packet);
          const size_t first_block = (g % groups_per_packet) * n_returns;
          const auto packet_to_scan_ns =
            static_cast<uint32_t>(hesai_packet::get_timestamp_ns(packet) - *expected_timestamp_ns);
          bool time_matches = false;
          for (size_t r = 0; r < n_returns; ++r) {
            const auto offset =
              sensor.get_packet_relative_point_time_offset(first_block + r, c, packet);
            time_matches =
              time_matches || point.time_stamp == packet_to_scan_ns + static_cast<uint32_t>(offset);
          }
          EXPECT_TRUE(time_matches)
            << "channel " << c << " group " << g << " time_stamp " << point.time_stamp;
        }
      }
      EXPECT_TRUE(found) << "channel " << c << " azimuth " << point.azimuth;
    }
  }
}

}  // namespace

template <typename SensorT>
void check_single_return_stream(SensorModel model_name)
{
  SCOPED_TRACE(sensor_model_to_string(model_name));
  Rig rig(make_config(model_name));
  Model model(load_calibration(model_name));
  const auto packets = feed_revolution<SensorT>(rig, rm::SINGLE_FIRST, constant_distance);
  expect_scans_match_model<SensorT>(rig, model, 1, 1, packets);

  for (const auto & scan : rig.scans) {
    for (const auto & point : scan.points) {
      EXPECT_FLOAT_EQ(point.distance, 4.0f);
      EXPECT_EQ(point.intensity, 50);
      EXPECT_EQ(point.return_type, static_cast<uint8_t>(ReturnType::FIRST));
    }
  }
}

TEST(HesaiDriverDecoding, QT128SingleReturn)
{
  check_single_return_stream<PandarQT128>(SensorModel::HESAI_PANDARQT128);
}

TEST(HesaiDriverDecoding, OT128SingleReturn)
{
  check_single_return_stream<Pandar128E4X>(SensorModel::HESAI_PANDAR128_E4X);
}

TEST(HesaiDriverDecoding, XT16SingleReturn)
{
  check_single_return_stream<PandarXT16>(SensorModel::HESAI_PANDARXT16);
}

TEST(HesaiDriverDecoding, XT32SingleReturn)
{
  check_single_return_stream<PandarXT32>(SensorModel::HESAI_PANDARXT32);
}

TEST(HesaiDriverDecoding, XT32MSingleReturn)
{
  check_single_return_stream<PandarXT32M>(SensorModel::HESAI_PANDARXT32M);
}

// ////////////////////////////////////////////////////////////////////////////
// Multiple returns
// ////////////////////////////////////////////////////////////////////////////

namespace
{

/// The number of groups of the stream that fall into scan `index` for `channel`
size_t groups_in_scan(const Model & model, size_t channel, int index)
{
  size_t n = 0;
  for (int g = 0; g < n_groups_per_revolution; ++g) {
    n += model.scan_index(group_azimuth_deg(g), channel) == index ? 1 : 0;
  }
  return n;
}

/// The points of each channel in the scan, in the order they were output
std::map<size_t, std::vector<NebulaPoint>> points_by_channel(const Scan & scan)
{
  std::map<size_t, std::vector<NebulaPoint>> result;
  for (const auto & point : scan.points) {
    result[point.channel].push_back(point);
  }
  return result;
}

std::set<uint8_t> return_types(const std::vector<NebulaPoint> & points)
{
  std::set<uint8_t> types;
  for (const auto & point : points) {
    types.insert(point.return_type);
  }
  return types;
}

constexpr uint8_t type_last = static_cast<uint8_t>(ReturnType::LAST);
constexpr uint8_t type_first = static_cast<uint8_t>(ReturnType::FIRST);
constexpr uint8_t type_strongest = static_cast<uint8_t>(ReturnType::STRONGEST);
constexpr uint8_t type_identical = static_cast<uint8_t>(ReturnType::IDENTICAL);
constexpr uint8_t type_last_strongest = static_cast<uint8_t>(ReturnType::LAST_STRONGEST);
constexpr uint8_t type_second_strongest = static_cast<uint8_t>(ReturnType::SECONDSTRONGEST);

uint16_t dual_distance(size_t block, size_t channel)
{
  switch (channel) {
    case 0:
      return block == 0 ? 1000 : 2000;  // far apart
    case 1:
      return 1500;  // identical
    case 2:
      return block == 0 ? 1000 : 1010;  // 4 cm apart, closer than the 10 cm threshold
    case 3:
      return block == 0 ? 1000 : 0;  // second return missing
    case 4:
      return block == 0 ? 0 : 1000;  // first return missing
    case 5:
      return block == 0 ? 1000 : 1020;  // 8 cm apart
    case 7:
      return block == 0 ? 1000 : 1030;  // 12 cm apart, farther than the threshold
    default:
      return 1000;
  }
}

uint8_t dual_reflectivity(size_t block, size_t channel)
{
  if (channel == 0) return block == 0 ? 50 : 90;
  if (channel == 7) return block == 0 ? 90 : 50;
  return 50;
}

/// Expected number of points that the dual return pattern above keeps per group and channel
size_t dual_kept_points(size_t channel)
{
  switch (channel) {
    case 0:
    case 7:
      return 2;
    case 1:  // only the last of identical points
    case 2:  // only the last of points that are too close
    case 3:
    case 4:
    case 5:
      return 1;
    default:  // identical distance and reflectivity in both blocks: only the last
      return 1;
  }
}

/// The expected return types of the channels of the dual return pattern
struct DualTypes
{
  std::set<uint8_t> channel0;
  uint8_t channel2;  // the second return, as the first one is dropped for being too close
  uint8_t channel3;  // the first return, as the second one is missing
  uint8_t channel4;  // the second return, as the first one is missing
  uint8_t channel5;
  std::set<uint8_t> channel7;
};

template <typename SensorT>
void check_dual_return_stream(SensorModel model_name, uint8_t return_mode, const DualTypes & types)
{
  SCOPED_TRACE(sensor_model_to_string(model_name));
  Rig rig(make_config(model_name));
  Model model(load_calibration(model_name));
  const auto packets = feed_revolution<SensorT>(rig, return_mode, dual_distance, dual_reflectivity);
  ASSERT_FALSE(rig.scans.empty());

  int first_index = model.scan_index(group_azimuth_deg(0), 0);
  for (size_t c = 0; c < SensorT::packet_t::n_channels; ++c) {
    first_index = std::min(first_index, model.scan_index(group_azimuth_deg(0), c));
  }

  for (size_t i = 0; i < rig.scans.size(); ++i) {
    SCOPED_TRACE("scan " + std::to_string(i));
    const int index = first_index + static_cast<int>(i);
    const auto by_channel = points_by_channel(rig.scans[i]);
    for (size_t c = 0; c < 8; ++c) {
      const size_t groups = groups_in_scan(model, c, index);
      const auto it = by_channel.find(c);
      const size_t n_points = it == by_channel.end() ? 0 : it->second.size();
      EXPECT_EQ(n_points, groups * dual_kept_points(c)) << "channel " << c;
    }
  }
  (void)packets;

  // Check the return types of the first emitted scan that has all of the channels
  const auto & scan = rig.scans.back();
  const auto by_channel = points_by_channel(scan);
  EXPECT_EQ(return_types(by_channel.at(0)), types.channel0);
  EXPECT_EQ(return_types(by_channel.at(1)), (std::set<uint8_t>{type_identical}));
  EXPECT_EQ(return_types(by_channel.at(2)), (std::set<uint8_t>{types.channel2}));
  EXPECT_EQ(return_types(by_channel.at(3)), (std::set<uint8_t>{types.channel3}));
  EXPECT_EQ(return_types(by_channel.at(4)), (std::set<uint8_t>{types.channel4}));
  EXPECT_EQ(return_types(by_channel.at(5)), (std::set<uint8_t>{types.channel5}));
  EXPECT_EQ(return_types(by_channel.at(7)), types.channel7);

  // The surviving point of a pair that is too close is the last one (4.04 m)
  for (const auto & point : by_channel.at(2)) {
    EXPECT_NEAR(point.distance, 4.04, 1e-4);
  }
  for (const auto & point : by_channel.at(3)) {
    EXPECT_NEAR(point.distance, 4.0, 1e-4);
  }
  for (const auto & point : by_channel.at(5)) {
    EXPECT_NEAR(point.distance, 4.08, 1e-4);
  }
  for (const auto & point : by_channel.at(1)) {
    EXPECT_NEAR(point.distance, 6.0, 1e-4);
  }
}

}  // namespace

TEST(HesaiDriverDecoding, QT128DualReturn)
{
  check_dual_return_stream<PandarQT128>(
    SensorModel::HESAI_PANDARQT128, rm::DUAL_LAST_STRONGEST,
    {{type_last, type_strongest},
     type_strongest,
     type_last_strongest,
     type_strongest,
     type_strongest,
     {type_last_strongest, type_second_strongest}});
}

TEST(HesaiDriverDecoding, OT128DualReturnStoresLastReturnFirst)
{
  // The OT128 stores the last return before the first return, so the return types are flipped
  check_dual_return_stream<Pandar128E4X>(
    SensorModel::HESAI_PANDAR128_E4X, rm::DUAL_FIRST_LAST,
    {{type_last, type_first},
     type_first,
     type_last,
     type_first,
     type_first,
     {type_last, type_first}});
}

TEST(HesaiDriverDecoding, XT32MTripleReturn)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARXT32M));
  Model model(load_calibration(SensorModel::HESAI_PANDARXT32M));

  // Channel 0: three different returns, the strongest one is the last one in the packet.
  // Channel 1: three identical returns.
  auto distance = [](size_t block, size_t channel) -> uint16_t {
    if (channel == 0) return std::array<uint16_t, 3>{1000, 3000, 2000}[block % 3];
    return 1500;
  };
  auto reflectivity = [](size_t block, size_t channel) -> uint8_t {
    if (channel == 0) return std::array<uint8_t, 3>{10, 20, 90}[block % 3];
    return 50;
  };
  feed_revolution<PandarXT32M>(rig, rm::TRIPLE_FIRST_LAST_STRONGEST, distance, reflectivity);
  ASSERT_FALSE(rig.scans.empty());

  int first_index = 0;
  for (size_t c = 0; c < 32; ++c) {
    first_index = std::min(first_index, model.scan_index(group_azimuth_deg(0), c));
  }
  for (size_t i = 0; i < rig.scans.size(); ++i) {
    const auto by_channel = points_by_channel(rig.scans[i]);
    const int index = first_index + static_cast<int>(i);
    const size_t groups0 = groups_in_scan(model, 0, index);
    const size_t groups1 = groups_in_scan(model, 1, index);
    EXPECT_EQ(by_channel.count(0) ? by_channel.at(0).size() : 0U, 3 * groups0);
    EXPECT_EQ(by_channel.count(1) ? by_channel.at(1).size() : 0U, groups1);
  }

  const auto by_channel = points_by_channel(rig.scans.back());
  EXPECT_EQ(
    return_types(by_channel.at(0)), (std::set<uint8_t>{type_first, type_last, type_strongest}));
  EXPECT_EQ(return_types(by_channel.at(1)), (std::set<uint8_t>{type_identical}));
  // Of the identical returns, only the last one is kept, which is block 2
  for (const auto & point : by_channel.at(1)) {
    EXPECT_NEAR(point.distance, 1500 * 0.004, 1e-4);
  }
  // The points of channel 0 are in the order of the blocks
  const auto & ch0 = by_channel.at(0);
  ASSERT_GE(ch0.size(), 3U);
  EXPECT_NEAR(ch0[0].distance, 4.0, 1e-4);
  EXPECT_NEAR(ch0[1].distance, 12.0, 1e-4);
  EXPECT_NEAR(ch0[2].distance, 8.0, 1e-4);
  EXPECT_EQ(ch0[0].return_type, type_first);
  EXPECT_EQ(ch0[1].return_type, type_last);
  EXPECT_EQ(ch0[2].return_type, type_strongest);
}

// ////////////////////////////////////////////////////////////////////////////
// Range filters
// ////////////////////////////////////////////////////////////////////////////

namespace
{

uint16_t range_test_distance(size_t /* block */, size_t channel)
{
  switch (channel) {
    case 0:
      return 0;  // no return
    case 1:
      return 12;  // 0.048 m, below the sensor's minimum range of 0.05 m
    case 2:
      return 74;  // 0.296 m, below the configured minimum range of 0.3 m
    case 3:
      return 12501;  // 50.004 m, above the sensor's maximum range of 50 m
    case 4:
      return 12499;  // 49.996 m
    case 5:
      return 2502;  // 10.008 m
    case 6:
      return 2499;  // 9.996 m
    default:
      return 1000;
  }
}

std::set<size_t> channels_with_points(const Rig & rig)
{
  std::set<size_t> channels;
  for (const auto & scan : rig.scans) {
    for (const auto & point : scan.points) {
      channels.insert(point.channel);
    }
  }
  return channels;
}

}  // namespace

TEST(HesaiDriverFilters, SensorAndConfiguredRangeAreApplied)
{
  {
    auto config = make_config(SensorModel::HESAI_PANDARQT128);
    config.max_range = 300.0;
    Rig rig(config);
    feed_revolution<PandarQT128>(rig, rm::SINGLE_FIRST, range_test_distance);
    const auto channels = channels_with_points(rig);
    for (const size_t dropped : {0, 1, 2, 3}) {
      EXPECT_EQ(channels.count(dropped), 0U) << "channel " << dropped;
    }
    for (const size_t kept : {4, 5, 6, 7, 127}) {
      EXPECT_EQ(channels.count(kept), 1U) << "channel " << kept;
    }
  }

  {
    auto config = make_config(SensorModel::HESAI_PANDARQT128);
    config.max_range = 10.0;
    Rig rig(config);
    feed_revolution<PandarQT128>(rig, rm::SINGLE_FIRST, range_test_distance);
    const auto channels = channels_with_points(rig);
    for (const size_t dropped : {0, 1, 2, 3, 4, 5}) {
      EXPECT_EQ(channels.count(dropped), 0U) << "channel " << dropped;
    }
    for (const size_t kept : {6, 7, 127}) {
      EXPECT_EQ(channels.count(kept), 1U) << "channel " << kept;
    }
  }
}

TEST(HesaiDriverFilters, ZeroDistanceUnitYieldsNoPoints)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  for (int i = 0; i < n_groups_per_revolution; i += 2) {
    auto packet = make_packet<PandarQT128>(
      rm::SINGLE_FIRST,
      {static_cast<uint32_t>(group_azimuth_deg(i) * 100),
       static_cast<uint32_t>(group_azimuth_deg(i + 1) * 100)},
      constant_distance);
    packet.header.dis_unit = 0;
    ASSERT_TRUE(rig.feed(packet).metadata_or_error.has_value());
  }
  EXPECT_FALSE(rig.scans.empty());
  EXPECT_EQ(channels_with_points(rig).size(), 0U);
}

TEST(HesaiDriverFilters, FieldOfViewLimitsThePoints)
{
  auto config = make_config(SensorModel::HESAI_PANDARQT128);
  config.cloud_min_angle = 90;
  config.cloud_max_angle = 180;
  config.cut_angle = 180;
  Rig rig(config);

  // Two revolutions
  for (int rev = 0; rev < 2; ++rev) {
    for (int g = 0; g < 72; g += 2) {
      auto packet = make_packet<PandarQT128>(
        rm::SINGLE_FIRST,
        {static_cast<uint32_t>((g * 5 * 100) % 36000),
         static_cast<uint32_t>(((g + 1) * 5 * 100) % 36000)},
        constant_distance, nullptr, (rev * 36 + g / 2) * 1000);
      ASSERT_TRUE(rig.feed(packet).metadata_or_error.has_value());
    }
  }

  ASSERT_FALSE(rig.scans.empty());
  size_t n_points = 0;
  for (const auto & scan : rig.scans) {
    for (const auto & point : scan.points) {
      ++n_points;
      EXPECT_GE(point.azimuth, deg2rad(90.) - 1e-4);
      EXPECT_LE(point.azimuth, deg2rad(180.) + 1e-4);
    }
  }
  EXPECT_GT(n_points, 0U);
}

// ////////////////////////////////////////////////////////////////////////////
// Invalid packets
// ////////////////////////////////////////////////////////////////////////////

namespace
{

template <typename SensorT>
std::vector<uint8_t> valid_bytes(uint8_t return_mode = rm::SINGLE_FIRST)
{
  using Packet = typename SensorT::packet_t;
  std::vector<uint32_t> azimuths(Packet::n_blocks, 1000);
  return to_bytes(make_packet<SensorT>(return_mode, azimuths, constant_distance));
}

DecodeError error_of(const PacketDecodeResult & result)
{
  EXPECT_FALSE(result.metadata_or_error.has_value());
  return result.metadata_or_error.error();
}

}  // namespace

TEST(HesaiDriverInvalidPackets, EmptyAndTruncatedPacketsAreRejected)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  EXPECT_EQ(error_of(rig.feed(std::vector<uint8_t>{})), DecodeError::PACKET_PARSE_FAILED);
  EXPECT_EQ(error_of(rig.feed(std::vector<uint8_t>{0xEE})), DecodeError::PACKET_PARSE_FAILED);

  auto bytes = valid_bytes<PandarQT128>();
  ASSERT_EQ(bytes.size(), sizeof(PandarQT128::packet_t));
  for (const size_t size : {size_t{1}, size_t{12}, bytes.size() / 2, bytes.size() - 1}) {
    SCOPED_TRACE(size);
    std::vector<uint8_t> truncated(bytes.begin(), bytes.begin() + size);
    EXPECT_EQ(error_of(rig.feed(truncated)), DecodeError::PACKET_PARSE_FAILED);
  }

  // A truncated packet does not touch the callbacks
  EXPECT_EQ(rig.n_alive, 0);
  EXPECT_TRUE(rig.scans.empty());

  // Exactly the expected size is fine
  EXPECT_TRUE(rig.feed(bytes).metadata_or_error.has_value());
}

TEST(HesaiDriverInvalidPackets, TruncatedPacketsAreRejectedForAllSensors)
{
  {
    Rig rig(make_config(SensorModel::HESAI_PANDAR128_E4X));
    auto bytes = valid_bytes<Pandar128E4X>();
    bytes.pop_back();
    EXPECT_EQ(error_of(rig.feed(bytes)), DecodeError::PACKET_PARSE_FAILED);
  }
  {
    Rig rig(make_config(SensorModel::HESAI_PANDARXT16));
    auto bytes = valid_bytes<PandarXT16>();
    bytes.pop_back();
    EXPECT_EQ(error_of(rig.feed(bytes)), DecodeError::PACKET_PARSE_FAILED);
  }
  {
    Rig rig(make_config(SensorModel::HESAI_PANDARXT32));
    auto bytes = valid_bytes<PandarXT32>();
    bytes.pop_back();
    EXPECT_EQ(error_of(rig.feed(bytes)), DecodeError::PACKET_PARSE_FAILED);
  }
  {
    Rig rig(make_config(SensorModel::HESAI_PANDARXT32M));
    auto bytes = valid_bytes<PandarXT32M>();
    bytes.pop_back();
    EXPECT_EQ(error_of(rig.feed(bytes)), DecodeError::PACKET_PARSE_FAILED);
  }
}

TEST(HesaiDriverInvalidPackets, FaultMessagesAreIgnored)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));

  // Fault messages (SOP 0xCDDC) are shorter than point cloud packets and are ignored, whatever
  // follows
  EXPECT_EQ(error_of(rig.feed(std::vector<uint8_t>{0xCD, 0xDC})), DecodeError::PACKET_IGNORED);
  EXPECT_EQ(
    error_of(rig.feed(std::vector<uint8_t>{0xCD, 0xDC, 1, 2, 3, 4, 5, 6, 7, 8})),
    DecodeError::PACKET_IGNORED);
  auto long_fault = valid_bytes<PandarQT128>();
  long_fault[0] = 0xCD;
  long_fault[1] = 0xDC;
  EXPECT_EQ(error_of(rig.feed(long_fault)), DecodeError::PACKET_IGNORED);

  // Only the exact SOP counts, in the exact byte order
  EXPECT_EQ(error_of(rig.feed(std::vector<uint8_t>{0xCD})), DecodeError::PACKET_PARSE_FAILED);
  EXPECT_EQ(error_of(rig.feed(std::vector<uint8_t>{0xDC, 0xCD})), DecodeError::PACKET_PARSE_FAILED);
  EXPECT_EQ(
    error_of(rig.feed(std::vector<uint8_t>{0xCD, 0xDD, 1, 2})), DecodeError::PACKET_PARSE_FAILED);

  // Ignored packets do not reach the functional safety decoder
  EXPECT_EQ(rig.n_alive, 0);
}

TEST(HesaiDriverInvalidPackets, TrailingBytesAreAccepted)
{
  // Packets can carry optional trailing fields, such as a 32 byte cyber security trailer
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  auto bytes = valid_bytes<PandarQT128>();
  bytes.resize(bytes.size() + 32, 0xAB);
  const auto result = rig.feed(bytes);
  ASSERT_TRUE(result.metadata_or_error.has_value());
  EXPECT_EQ(result.metadata_or_error.value().packet_timestamp_ns, base_seconds * 1'000'000'000ULL);
}

TEST(HesaiDriverInvalidPackets, StartOfPacketMarkerIsNotChecked)
{
  // Characterization: the decoder does not look at the SOP of the header. Any packet of the
  // expected size is decoded.
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  auto packet = make_packet<PandarQT128>(rm::SINGLE_FIRST, {1000, 1000}, constant_distance);
  packet.header.sop = 0x1234;
  EXPECT_TRUE(rig.feed(packet).metadata_or_error.has_value());
}

TEST(HesaiDriverInvalidPackets, UnknownReturnModeThrows)
{
  // Characterization: a packet with a return mode that does not exist makes `unpack` throw
  // instead of returning an error, for every sensor
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  for (const uint8_t invalid : {0x00, 0x32, 0x3f, 0xff}) {
    SCOPED_TRACE(static_cast<int>(invalid));
    EXPECT_THROW(rig.feed(valid_bytes<PandarQT128>(invalid)), std::runtime_error);
  }

  // The decoder is still usable afterwards
  EXPECT_TRUE(rig.feed(valid_bytes<PandarQT128>()).metadata_or_error.has_value());

  Rig ot128(make_config(SensorModel::HESAI_PANDAR128_E4X));
  EXPECT_THROW(ot128.feed(valid_bytes<Pandar128E4X>(0x40)), std::runtime_error);
  Rig xt32(make_config(SensorModel::HESAI_PANDARXT32));
  EXPECT_THROW(xt32.feed(valid_bytes<PandarXT32>(0x40)), std::runtime_error);
}

TEST(HesaiDriverInvalidPackets, DecodeResultCarriesMetadata)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  auto packet = make_packet<PandarQT128>(rm::SINGLE_FIRST, {1000, 1000}, constant_distance);
  packet.tail.timestamp = 123456;
  const auto result = rig.feed(packet);
  ASSERT_TRUE(result.metadata_or_error.has_value());
  EXPECT_EQ(
    result.metadata_or_error.value().packet_timestamp_ns,
    base_seconds * 1'000'000'000ULL + 123'456'000ULL);
  EXPECT_FALSE(result.metadata_or_error.value().did_scan_complete);
}

TEST(HesaiDriverInvalidPackets, DidScanCompleteIsReportedForThePacketThatCompletesTheScan)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  std::vector<bool> completed;
  for (int g = 0; g < n_groups_per_revolution; g += 2) {
    auto packet = make_packet<PandarQT128>(
      rm::SINGLE_FIRST,
      {static_cast<uint32_t>(group_azimuth_deg(g) * 100) % 36000,
       static_cast<uint32_t>(group_azimuth_deg(g + 1) * 100) % 36000},
      constant_distance);
    const auto result = rig.feed(packet);
    ASSERT_TRUE(result.metadata_or_error.has_value());
    completed.push_back(result.metadata_or_error.value().did_scan_complete);
  }
  EXPECT_EQ(
    static_cast<size_t>(std::count(completed.begin(), completed.end(), true)), rig.scans.size());
  EXPECT_FALSE(rig.scans.empty());
}

// ////////////////////////////////////////////////////////////////////////////
// Functional safety, packet loss, driver setup
// ////////////////////////////////////////////////////////////////////////////

namespace
{

template <typename SensorT>
void check_callbacks(SensorModel model)
{
  SCOPED_TRACE(sensor_model_to_string(model));
  using Packet = typename SensorT::packet_t;
  Rig rig(make_config(model));

  auto send = [&](uint32_t sequence, uint8_t lidar_state, uint32_t timestamp_us) {
    auto packet = make_packet<SensorT>(
      rm::SINGLE_FIRST, std::vector<uint32_t>(Packet::n_blocks, 1000), constant_distance, nullptr,
      timestamp_us);
    packet.tail.udp_sequence = sequence;
    packet.fs.bitfield1 = static_cast<uint8_t>(lidar_state << 5);
    return rig.feed(packet);
  };

  // The first packet only primes the decoders
  send(100, 4, 0);
  rig.statuses.clear();
  rig.stuck_calls.clear();
  rig.lost.clear();
  rig.n_alive = 0;

  send(101, 1, 1000);  // changed: OK
  send(102, 1, 2000);  // unchanged
  send(105, 3, 3000);  // changed: WARNING, 2 packets lost

  EXPECT_EQ(rig.n_alive, 3);
  EXPECT_EQ(rig.lost, (std::vector<uint64_t>{2}));
  ASSERT_EQ(rig.statuses.size(), 2U);
  EXPECT_EQ(rig.statuses[0].first, FunctionalSafetySeverity::OK);
  EXPECT_TRUE(rig.statuses[0].second.empty());
  EXPECT_EQ(rig.statuses[1].first, FunctionalSafetySeverity::WARNING);
  EXPECT_EQ(rig.stuck_calls, (std::vector<bool>{false, false, false}));

  // Not changing for longer than a scan period (100 ms at 600 rpm) is reported as stuck
  send(106, 3, 200'000);
  ASSERT_EQ(rig.stuck_calls.size(), 4U);
  EXPECT_TRUE(rig.stuck_calls.back());
}

}  // namespace

TEST(HesaiDriverCallbacks, QT128ReportsFunctionalSafetyAndPacketLoss)
{
  check_callbacks<PandarQT128>(SensorModel::HESAI_PANDARQT128);
}

TEST(HesaiDriverCallbacks, OT128ReportsFunctionalSafetyAndPacketLoss)
{
  check_callbacks<Pandar128E4X>(SensorModel::HESAI_PANDAR128_E4X);
}

TEST(HesaiDriverCallbacks, SensorsWithoutFunctionalSafetyDoNotCallTheCallbacks)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARXT32));
  for (int i = 0; i < 3; ++i) {
    ASSERT_TRUE(rig.feed(valid_bytes<PandarXT32>()).metadata_or_error.has_value());
  }
  EXPECT_EQ(rig.n_alive, 0);
  EXPECT_TRUE(rig.stuck_calls.empty());
  EXPECT_TRUE(rig.statuses.empty());
  EXPECT_TRUE(rig.lost.empty());
}

TEST(HesaiDriverSetup, UnknownSensorModelThrows)
{
  auto config = std::make_shared<HesaiSensorConfiguration>(make_config(SensorModel::UNKNOWN));
  try {
    HesaiDriver driver(
      config, make_calibration(SensorModel::UNKNOWN), make_logger(), [](const auto &, double) {});
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Invalid sensor model.");
  }
}

TEST(HesaiDriverSetup, UnsupportedSensorModelThrows)
{
  auto config =
    std::make_shared<HesaiSensorConfiguration>(make_config(SensorModel::VELODYNE_VLP16));
  try {
    HesaiDriver driver(
      config, make_calibration(SensorModel::VELODYNE_VLP16), make_logger(),
      [](const auto &, double) {});
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Driver not Implemented for selected sensor.");
  }
}

TEST(HesaiDriverSetup, CalibrationOfTheWrongTypeIsRejected)
{
  // Calibration-based sensors need a calibration (csv), AT128 needs a correction (dat)
  auto config =
    std::make_shared<HesaiSensorConfiguration>(make_config(SensorModel::HESAI_PANDARQT128));
  try {
    HesaiDriver driver(
      config, load_calibration(SensorModel::HESAI_PANDARAT128), make_logger(),
      [](const auto &, double) {});
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(
      e.what(), "Cannot instantiate AngleCorrectorCalibrationBased without calibration data");
  }

  auto at_config =
    std::make_shared<HesaiSensorConfiguration>(make_config(SensorModel::HESAI_PANDARAT128));
  try {
    HesaiDriver driver(
      at_config, load_calibration(SensorModel::HESAI_PANDARQT128), make_logger(),
      [](const auto &, double) {});
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(
      e.what(), "Cannot instantiate AngleCorrectorCorrectionBased without correction data");
  }
}

TEST(HesaiDriverSetup, StatusAndSettersOfAValidDriver)
{
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  EXPECT_EQ(rig.driver->get_status(), Status::OK);

  // Replacing the callback redirects the output
  std::vector<size_t> sizes;
  rig.driver->set_pointcloud_callback(
    [&sizes](const NebulaPointCloudPtr & cloud, double) { sizes.push_back(cloud->size()); });
  feed_revolution<PandarQT128>(rig, rm::SINGLE_FIRST, constant_distance);
  EXPECT_TRUE(rig.scans.empty());
  EXPECT_EQ(sizes.size(), 2U);

  // Changing the calibration at run time is not implemented
  HesaiCalibrationConfiguration other;
  try {
    rig.driver->set_calibration_configuration(other);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_NE(std::string(e.what()).find("Not yet implemented"), std::string::npos);
  }
}

// ////////////////////////////////////////////////////////////////////////////
// Downsample mask
// ////////////////////////////////////////////////////////////////////////////

namespace
{

class TempDir
{
public:
  TempDir()
  {
    path_ = std::filesystem::temp_directory_path() /
            ("nebula_test_hesai_driver_" + std::to_string(::getpid()));
    std::filesystem::create_directories(path_);
  }
  ~TempDir() { std::filesystem::remove_all(path_); }
  [[nodiscard]] const std::filesystem::path & path() const { return path_; }

private:
  std::filesystem::path path_;
};

std::filesystem::path write_mask(
  const std::filesystem::path & path, size_t width, size_t height, uint8_t value)
{
  point_filters::impl::GrayscaleImage mask(width, height);
  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      mask.set_pixel(x, y, value);
    }
  }
  mask.write(path);
  return path;
}

}  // namespace

TEST(HesaiDriverDownsampleMask, WhiteMaskKeepsAllPointsAndBlackMaskDropsAllPoints)
{
  TempDir dir;
  const size_t width =
    PandarQT128::fov_mdeg.azimuth.extent() / PandarQT128::peak_resolution_mdeg.azimuth;
  const auto white = write_mask(dir.path() / "white.png", width, 128, 255);
  const auto black = write_mask(dir.path() / "black.png", width, 128, 0);

  Model model(load_calibration(SensorModel::HESAI_PANDARQT128));

  size_t unfiltered = 0;
  size_t in_last_half_pixel = 0;
  {
    Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
    feed_revolution<PandarQT128>(rig, rm::SINGLE_FIRST, constant_distance);
    for (const auto & scan : rig.scans) {
      unfiltered += scan.points.size();
      for (const auto & point : scan.points) {
        // See below
        in_last_half_pixel += point.azimuth >= 2 * M_PI * (width - 0.5) / width ? 1 : 0;
      }
    }
  }
  ASSERT_GT(unfiltered, 0U);
  ASSERT_GT(in_last_half_pixel, 0U);

  {
    auto config = make_config(SensorModel::HESAI_PANDARQT128);
    config.downsample_mask_path = white.string();
    Rig rig(config);
    feed_revolution<PandarQT128>(rig, rm::SINGLE_FIRST, constant_distance);
    size_t n = 0;
    for (const auto & scan : rig.scans) n += scan.points.size();
    // Characterization: the mask column of a point is `round(azimuth / extent * width)`, so points
    // in the last half pixel of the FoV (here: from 359.8 deg) get the out-of-range column `width`
    // and are excluded even though the mask is completely white.
    EXPECT_EQ(n, unfiltered - in_last_half_pixel);

    // The decoder writes the dithered mask next to the original one
    EXPECT_TRUE(std::filesystem::exists(dir.path() / "white_dithered.png"));
  }

  {
    auto config = make_config(SensorModel::HESAI_PANDARQT128);
    config.downsample_mask_path = black.string();
    Rig rig(config);
    feed_revolution<PandarQT128>(rig, rm::SINGLE_FIRST, constant_distance);
    EXPECT_FALSE(rig.scans.empty());
    for (const auto & scan : rig.scans) {
      EXPECT_TRUE(scan.points.empty());
    }
  }
}

TEST(HesaiDriverDownsampleMask, MaskOfTheWrongSizeIsRejected)
{
  TempDir dir;
  const auto mask = write_mask(dir.path() / "small.png", 10, 10, 255);
  auto config = make_config(SensorModel::HESAI_PANDARQT128);
  config.downsample_mask_path = mask.string();
  EXPECT_THROW(Rig rig(config), std::runtime_error);

  config.downsample_mask_path = (dir.path() / "missing.png").string();
  EXPECT_THROW(Rig rig(config), std::runtime_error);
}

// ////////////////////////////////////////////////////////////////////////////
// Blockage mask
// ////////////////////////////////////////////////////////////////////////////

TEST(HesaiDriverBlockageMask, OutputsOneMaskPerScanWithTheTooCloseReturns)
{
  constexpr uint32_t bin_width_mdeg = 10'000;
  auto plugin = std::make_shared<point_filters::BlockageMaskPlugin>(bin_width_mdeg);

  struct MaskRecord
  {
    size_t width;
    size_t height;
    std::vector<uint8_t> data;
    double timestamp_s;
  };
  std::vector<MaskRecord> masks;
  plugin->set_callback([&masks](const point_filters::BlockageMask & mask, double timestamp_s) {
    masks.push_back({mask.get_width(), mask.get_height(), mask.get_mask(), timestamp_s});
  });

  Rig rig(make_config(SensorModel::HESAI_PANDAR128_E4X), plugin);
  Model model(load_calibration(SensorModel::HESAI_PANDAR128_E4X));

  // Raw distance 1 is the "too close" code, i.e. a blockage. Channels 64+ see 4 m.
  auto distance = [](size_t, size_t channel) -> uint16_t { return channel < 64 ? 1 : 1000; };
  feed_revolution<Pandar128E4X>(rig, rm::SINGLE_FIRST, distance);

  ASSERT_FALSE(rig.scans.empty());
  ASSERT_EQ(masks.size(), rig.scans.size());

  int first_index = 0;
  for (size_t c = 0; c < 128; ++c) {
    first_index = std::min(first_index, model.scan_index(group_azimuth_deg(0), c));
  }

  for (size_t i = 0; i < masks.size(); ++i) {
    SCOPED_TRACE("scan " + std::to_string(i));
    const auto & mask = masks[i];
    EXPECT_EQ(mask.timestamp_s, rig.scans[i].timestamp_s);
    EXPECT_EQ(mask.width, 36U);  // 360 deg / 10 deg
    EXPECT_EQ(mask.height, 128U);
    ASSERT_EQ(mask.data.size(), mask.width * mask.height);

    // Every too-close return increments a bin of its channel. Valid returns and sky do not.
    for (size_t c = 0; c < 128; ++c) {
      size_t row_sum = 0;
      for (size_t x = 0; x < mask.width; ++x) {
        row_sum += mask.data[c * mask.width + x];
      }
      const size_t expected =
        c < 64 ? groups_in_scan(model, c, first_index + static_cast<int>(i)) : 0;
      EXPECT_EQ(row_sum, expected) << "channel " << c;
    }

    // Too-close returns are never points
    for (const auto & point : rig.scans[i].points) {
      EXPECT_GE(point.channel, 64U);
    }
  }
}

TEST(HesaiDriverBlockageMask, ScanThatStartedOutsideTheFieldOfViewIsDropped)
{
  auto plugin = std::make_shared<point_filters::BlockageMaskPlugin>(10'000);
  std::vector<uint32_t> mask_sums;
  plugin->set_callback([&mask_sums](const point_filters::BlockageMask & mask, double) {
    uint32_t sum = 0;
    for (const auto v : mask.get_mask()) sum += v;
    mask_sums.push_back(sum);
  });

  auto config = make_config(SensorModel::HESAI_PANDAR128_E4X);
  config.cloud_min_angle = 90;
  config.cloud_max_angle = 180;
  config.cut_angle = 135;
  Rig rig(config, plugin);

  // Start at 20 deg, i.e. outside of the field of view, and rotate for more than two revolutions.
  // Channels below 64 see a blockage, the others see a point at 4 m.
  size_t n_completed = 0;
  for (int g = 0; g < 160; g += 2) {
    auto packet = make_packet<Pandar128E4X>(
      rm::SINGLE_FIRST,
      {static_cast<uint32_t>((2000 + g * 500) % 36000),
       static_cast<uint32_t>((2000 + (g + 1) * 500) % 36000)},
      [](size_t, size_t channel) -> uint16_t { return channel < 64 ? 1 : 1000; }, nullptr,
      static_cast<uint32_t>(g) * 1000);
    const auto result = rig.feed(packet);
    ASSERT_TRUE(result.metadata_or_error.has_value());
    n_completed += result.metadata_or_error.value().did_scan_complete ? 1 : 0;
  }

  // The first scan was initialized outside of the FoV and never got a timestamp. It is completed
  // at the first cut, but neither published nor passed to the blockage mask callback.
  ASSERT_GE(n_completed, 2U);
  EXPECT_EQ(rig.scans.size(), n_completed - 1);
  ASSERT_EQ(mask_sums.size(), rig.scans.size());
  for (const auto & scan : rig.scans) {
    EXPECT_GT(scan.timestamp_s, 0.0);
    EXPECT_FALSE(scan.points.empty());
    for (const auto & point : scan.points) {
      EXPECT_GE(point.azimuth, deg2rad(90.) - 1e-4);
      EXPECT_LE(point.azimuth, deg2rad(180.) + 1e-4);
    }
  }

  // The dropped scan does not leak its blockage counts into the next mask: each mask only has
  // counts of the 64 blocked channels within the FoV for one scan. A leak would make the first
  // mask larger than the second one.
  for (const auto sum : mask_sums) {
    EXPECT_GT(sum, 0U);
  }
  EXPECT_EQ(mask_sums.front(), mask_sums.back());
}

// ////////////////////////////////////////////////////////////////////////////
// AT128 and AT128P (correction-based)
// ////////////////////////////////////////////////////////////////////////////

namespace
{

/// Feed `n_sweeps` sweeps of the AT128's mirror, each with raw (encoder) azimuth increasing within
/// the first field
template <typename SensorT>
void feed_at_sweeps(
  Rig & rig, const HesaiCorrection & correction, int n_sweeps, uint8_t return_mode,
  const std::function<uint16_t(size_t, size_t)> & distance,
  const std::function<uint8_t(size_t, size_t)> & reflectivity = nullptr)
{
  using Packet = typename SensorT::packet_t;
  // Encoder angles from 10 deg to 80 deg after the start of the first field, which map to spatial
  // azimuths from 20 deg to 160 deg (the corrector asserts a range of 10 deg to 170 deg)
  const uint32_t start = correction.startFrame[0];
  uint32_t timestamp_us = 0;
  for (int sweep = 0; sweep < n_sweeps; ++sweep) {
    for (int step = 0; step <= 280; ++step) {
      const uint32_t raw = start + static_cast<uint32_t>((10.0 + step * 0.25) * 25600);
      // Blocks of the same return group share their azimuth, others are slightly apart
      const size_t n_returns = hesai_packet::get_n_returns(return_mode);
      std::vector<uint32_t> azimuths;
      for (size_t b = 0; b < Packet::n_blocks; ++b) {
        azimuths.push_back(raw + static_cast<uint32_t>(b / n_returns) * 2560);
      }
      auto packet =
        make_packet<SensorT>(return_mode, azimuths, distance, reflectivity, timestamp_us);
      timestamp_us += 1000;
      ASSERT_TRUE(rig.feed(packet).metadata_or_error.has_value());
    }
  }
}

HesaiSensorConfiguration make_at_config(SensorModel model)
{
  auto config = make_config(model);
  config.cloud_min_angle = 30;
  config.cloud_max_angle = 150;
  config.cut_angle = 150;
  config.rotation_speed = 200;
  return config;
}

}  // namespace

TEST(HesaiDriverAT128, DecodesPointsInsideTheFieldOfView)
{
  Rig rig(make_at_config(SensorModel::HESAI_PANDARAT128));
  const auto correction =
    std::dynamic_pointer_cast<HesaiCorrection>(load_calibration(SensorModel::HESAI_PANDARAT128));
  ASSERT_EQ(correction->frameNumber, 3);

  feed_at_sweeps<PandarAT128>(rig, *correction, 3, rm::SINGLE_LAST, [](size_t, size_t) -> uint16_t {
    return 2500;  // 10 m
  });

  ASSERT_GE(rig.scans.size(), 2U);
  for (const auto & scan : rig.scans) {
    EXPECT_FALSE(scan.points.empty());
    for (const auto & point : scan.points) {
      EXPECT_GE(point.azimuth, deg2rad(30.) - 1e-4);
      EXPECT_LE(point.azimuth, deg2rad(150.) + 1e-4);
      EXPECT_NEAR(point.distance, 10.0, 1e-4);
      EXPECT_EQ(point.return_type, static_cast<uint8_t>(ReturnType::LAST));

      const double xy = point.distance * std::cos(point.elevation);
      EXPECT_NEAR(point.x, xy * std::sin(point.azimuth), 1e-3);
      EXPECT_NEAR(point.y, xy * std::cos(point.azimuth), 1e-3);
      EXPECT_NEAR(point.z, point.distance * std::sin(point.elevation), 1e-3);
    }
  }
}

TEST(HesaiDriverAT128, AT128PHasAWiderRangeThanAT128)
{
  // Channel 0 sees 0.8 m (below the AT128's range, within the AT128P's), channel 1 sees 200 m
  // (beyond the AT128's range, within the AT128P's)
  auto distance = [](size_t, size_t channel) -> uint16_t {
    if (channel == 0) return 200;
    if (channel == 1) return 50000;
    return 2500;
  };

  auto channels_of = [&](SensorModel model) {
    Rig rig(make_at_config(model));
    const auto correction = std::dynamic_pointer_cast<HesaiCorrection>(load_calibration(model));
    if (model == SensorModel::HESAI_PANDARAT128) {
      feed_at_sweeps<PandarAT128>(rig, *correction, 3, rm::SINGLE_LAST, distance);
    } else {
      feed_at_sweeps<PandarAT128P>(rig, *correction, 3, rm::SINGLE_LAST, distance);
    }
    EXPECT_FALSE(rig.scans.empty());
    return channels_with_points(rig);
  };

  const auto at128 = channels_of(SensorModel::HESAI_PANDARAT128);
  EXPECT_EQ(at128.count(0), 0U);
  EXPECT_EQ(at128.count(1), 0U);
  EXPECT_EQ(at128.count(2), 1U);

  const auto at128p = channels_of(SensorModel::HESAI_AT128P);
  EXPECT_EQ(at128p.count(0), 1U);
  EXPECT_EQ(at128p.count(1), 1U);
  EXPECT_EQ(at128p.count(2), 1U);
}

TEST(HesaiDriverAT128, AT128PStoresStrongestBeforeFirstInStrongestFirstMode)
{
  Rig rig(make_at_config(SensorModel::HESAI_AT128P));
  const auto correction =
    std::dynamic_pointer_cast<HesaiCorrection>(load_calibration(SensorModel::HESAI_AT128P));

  // Channel 0: block 0 is strongest (and farther), block 1 is the first return
  auto distance = [](size_t block, size_t channel) -> uint16_t {
    if (channel == 0) return block == 0 ? 3000 : 1000;
    return 2500;
  };
  auto reflectivity = [](size_t block, size_t channel) -> uint8_t {
    if (channel == 0) return block == 0 ? 90 : 20;
    return 50;
  };
  feed_at_sweeps<PandarAT128P>(
    rig, *correction, 3, rm::DUAL_FIRST_STRONGEST, distance, reflectivity);
  ASSERT_FALSE(rig.scans.empty());

  const auto ch0 = points_by_channel(rig.scans.front()).at(0);
  ASSERT_GE(ch0.size(), 2U);
  EXPECT_EQ(
    return_types(ch0),
    (std::set<uint8_t>{
      static_cast<uint8_t>(ReturnType::STRONGEST), static_cast<uint8_t>(ReturnType::FIRST)}));
  // Points are output in block order: the strongest (12 m) first, then the first return (4 m)
  EXPECT_EQ(ch0[0].return_type, static_cast<uint8_t>(ReturnType::STRONGEST));
  EXPECT_NEAR(ch0[0].distance, 12.0, 1e-3);
  EXPECT_EQ(ch0[1].return_type, static_cast<uint8_t>(ReturnType::FIRST));
  EXPECT_NEAR(ch0[1].distance, 4.0, 1e-3);
}

TEST(HesaiDriverAT128, TruncatedPacketsAreRejected)
{
  Rig rig(make_at_config(SensorModel::HESAI_PANDARAT128));
  auto bytes = valid_bytes<PandarAT128>();
  bytes.pop_back();
  EXPECT_EQ(error_of(rig.feed(bytes)), DecodeError::PACKET_PARSE_FAILED);
}

TEST(HesaiDriverInvalidPackets, RepeatedBlockAzimuthCompletesAScanForEveryPacket)
{
  // Characterization: if consecutive blocks have exactly the same azimuth (e.g. a stalled motor),
  // the scan cutter takes it for a full revolution and completes a scan with every block.
  Rig rig(make_config(SensorModel::HESAI_PANDARQT128));
  std::vector<bool> completed;
  for (int i = 0; i < 5; ++i) {
    const auto result =
      rig.feed(make_packet<PandarQT128>(rm::SINGLE_FIRST, {10000, 10000}, constant_distance));
    ASSERT_TRUE(result.metadata_or_error.has_value());
    completed.push_back(result.metadata_or_error.value().did_scan_complete);
  }
  EXPECT_EQ(completed, (std::vector<bool>(5, true)));
}

namespace
{
/// QT128 packets of one revolution with the given distance unit (in mm) and per-block raw
/// distances. Returns the number of points in all emitted scans.
size_t count_qt128_points(
  const HesaiSensorConfiguration & config, uint8_t dis_unit_mm, uint8_t return_mode,
  const std::function<uint16_t(size_t, size_t)> & distance)
{
  Rig rig(config);
  const size_t n_returns = hesai_packet::get_n_returns(return_mode);
  const size_t groups_per_packet = PandarQT128::packet_t::n_blocks / n_returns;
  for (int g = 0; g < n_groups_per_revolution; g += static_cast<int>(groups_per_packet)) {
    std::vector<uint32_t> azimuths;
    for (size_t b = 0; b < PandarQT128::packet_t::n_blocks; ++b) {
      azimuths.push_back(
        static_cast<uint32_t>(
          std::lround(group_azimuth_deg(g + static_cast<int>(b / n_returns)) * 100) % 36000));
    }
    auto packet = make_packet<PandarQT128>(return_mode, azimuths, distance);
    packet.header.dis_unit = dis_unit_mm;
    EXPECT_TRUE(rig.feed(packet).metadata_or_error.has_value());
  }
  size_t n = 0;
  for (const auto & scan : rig.scans) n += scan.points.size();
  return n;
}
}  // namespace

TEST(HesaiDriverFilters, ConfiguredRangeLimitsAreInclusive)
{
  const auto at = [](uint16_t raw) { return [raw](size_t, size_t) -> uint16_t { return raw; }; };
  auto config = make_config(SensorModel::HESAI_PANDARQT128);
  // 500 raw units of 4 mm are exactly 2 m
  config.min_range = 2.0;
  config.max_range = 2.0;
  const size_t on_the_limit = count_qt128_points(config, 4, rm::SINGLE_FIRST, at(500));
  EXPECT_GT(on_the_limit, 0U);
  EXPECT_EQ(count_qt128_points(config, 4, rm::SINGLE_FIRST, at(499)), 0U);
  EXPECT_EQ(count_qt128_points(config, 4, rm::SINGLE_FIRST, at(501)), 0U);
}

TEST(HesaiDriverFilters, SensorRangeLimitsAreInclusive)
{
  const auto at = [](uint16_t raw) { return [raw](size_t, size_t) -> uint16_t { return raw; }; };
  auto config = make_config(SensorModel::HESAI_PANDARQT128);
  config.min_range = 0.0;
  config.max_range = 300.0;

  // The QT128 range is 0.05 m to 50 m
  ASSERT_EQ(static_cast<float>(12500 * (4 / 1000.)), PandarQT128::max_range);
  EXPECT_GT(count_qt128_points(config, 4, rm::SINGLE_FIRST, at(12500)), 0U);
  EXPECT_EQ(count_qt128_points(config, 4, rm::SINGLE_FIRST, at(12501)), 0U);

  // 10 raw units of 5 mm
  ASSERT_EQ(static_cast<float>(10 * (5 / 1000.)), PandarQT128::min_range);
  EXPECT_GT(count_qt128_points(config, 5, rm::SINGLE_FIRST, at(10)), 0U);
  EXPECT_EQ(count_qt128_points(config, 5, rm::SINGLE_FIRST, at(9)), 0U);
}

TEST(HesaiDriverFilters, DualReturnsAtExactlyTheThresholdDistanceAreBothKept)
{
  const auto distance = [](size_t block, size_t) -> uint16_t { return block == 0 ? 1000 : 1100; };
  const float exact =
    std::fabs(static_cast<float>(1100 * 0.004) - static_cast<float>(1000 * 0.004));

  auto config = make_config(SensorModel::HESAI_PANDARQT128);
  config.dual_return_distance_threshold = static_cast<double>(exact);
  const size_t both = count_qt128_points(config, 4, rm::DUAL_LAST_STRONGEST, distance);

  // Just above the difference, the returns count as too close and only the last one is kept
  config.dual_return_distance_threshold = std::nextafter(static_cast<double>(exact), 1.0);
  const size_t last_only = count_qt128_points(config, 4, rm::DUAL_LAST_STRONGEST, distance);

  EXPECT_GT(last_only, 0U);
  EXPECT_EQ(both, 2 * last_only);
}

TEST(HesaiDriverAT128, StrongestFirstClassificationOfEqualReturns)
{
  Rig rig(make_at_config(SensorModel::HESAI_AT128P));
  const auto correction =
    std::dynamic_pointer_cast<HesaiCorrection>(load_calibration(SensorModel::HESAI_AT128P));

  // Channel 0: identical returns. Channel 1: same distance, different reflectivity.
  // Channel 2: different distance, same reflectivity. Channel 3: both differ.
  auto distance = [](size_t block, size_t channel) -> uint16_t {
    switch (channel) {
      case 0:
      case 1:
        return 2500;
      case 2:
      case 3:
        return block == 0 ? 3000 : 1000;
      default:
        return 2500;
    }
  };
  auto reflectivity = [](size_t block, size_t channel) -> uint8_t {
    switch (channel) {
      case 1:
      case 3:
        return block == 0 ? 90 : 20;
      default:
        return 50;
    }
  };
  feed_at_sweeps<PandarAT128P>(
    rig, *correction, 3, rm::DUAL_FIRST_STRONGEST, distance, reflectivity);
  ASSERT_FALSE(rig.scans.empty());
  const auto by_channel = points_by_channel(rig.scans.front());

  const auto type = [](ReturnType t) { return static_cast<uint8_t>(t); };
  // Identical returns are reported once
  EXPECT_EQ(return_types(by_channel.at(0)), (std::set<uint8_t>{type(ReturnType::IDENTICAL)}));
  // Same distance: the first one is too close to the last one and dropped
  EXPECT_EQ(return_types(by_channel.at(1)), (std::set<uint8_t>{type(ReturnType::FIRST)}));
  // Equal reflectivity counts as strongest for both
  EXPECT_EQ(
    return_types(by_channel.at(2)),
    (std::set<uint8_t>{type(ReturnType::STRONGEST), type(ReturnType::FIRST_STRONGEST)}));
  EXPECT_EQ(
    return_types(by_channel.at(3)),
    (std::set<uint8_t>{type(ReturnType::STRONGEST), type(ReturnType::FIRST)}));
}

}  // namespace nebula::drivers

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

// cspell:ignore SEYREF

// Replays packets whose points were computed by the vendor SDK's own
// conversion (tests/data/sdk_reference.bin, produced by
// tests/sdk_reference/generate_sdk_reference.cpp) and requires the Nebula
// decoder to place every point where the SDK does.

#include "sdk_reference/synthetic_angle_tables.hpp"

#include <nebula_seyond_decoders/seyond_decoder.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifndef SEYOND_SDK_REFERENCE_FIXTURE
#error "SEYOND_SDK_REFERENCE_FIXTURE must name the reference fixture"
#endif

namespace nebula::drivers
{
namespace
{
using sdk_reference::TableKind;

struct ReferencePoint
{
  float x, y, z, radius;
  uint16_t scan_id;
  uint8_t channel;
  uint8_t multi_return;
};

struct ReferenceCase
{
  std::string name;
  std::string model;
  TableKind table{TableKind::NONE};
  std::vector<uint8_t> packet;
  std::vector<ReferencePoint> points;
};

struct Fixture
{
  std::map<TableKind, uint64_t> table_fingerprints;
  std::vector<ReferenceCase> cases;
};

class Reader
{
public:
  explicit Reader(std::vector<uint8_t> bytes) : bytes_(std::move(bytes)) {}

  template <typename T>
  T get()
  {
    T value{};
    take(&value, sizeof(value));
    return value;
  }

  std::string get_string()
  {
    std::string value(get<uint8_t>(), '\0');
    take(value.data(), value.size());
    return value;
  }

  std::vector<uint8_t> get_bytes(size_t size)
  {
    std::vector<uint8_t> value(size);
    take(value.data(), size);
    return value;
  }

  bool exhausted() const { return offset_ == bytes_.size(); }

private:
  void take(void * destination, size_t size)
  {
    if (size > bytes_.size() - offset_) throw std::runtime_error("truncated reference fixture");
    std::memcpy(destination, bytes_.data() + offset_, size);
    offset_ += size;
  }

  std::vector<uint8_t> bytes_;
  size_t offset_{0};
};

const Fixture & fixture()
{
  static const Fixture loaded = [] {
    std::ifstream file(SEYOND_SDK_REFERENCE_FIXTURE, std::ios::binary);
    if (!file) throw std::runtime_error("missing reference fixture");
    Reader reader{
      std::vector<uint8_t>{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}}};
    const auto magic = reader.get_bytes(8);
    if (std::string(magic.begin(), magic.end()) != "SEYREF01") {
      throw std::runtime_error("unexpected reference fixture format");
    }
    Fixture result;
    for (auto tables = reader.get<uint32_t>(); tables > 0; --tables) {
      const auto kind = static_cast<TableKind>(reader.get<uint8_t>());
      result.table_fingerprints[kind] = reader.get<uint64_t>();
    }
    for (auto count = reader.get<uint32_t>(); count > 0; --count) {
      ReferenceCase entry;
      entry.name = reader.get_string();
      entry.model = reader.get_string();
      entry.table = static_cast<TableKind>(reader.get<uint8_t>());
      entry.packet = reader.get_bytes(reader.get<uint32_t>());
      for (auto points = reader.get<uint32_t>(); points > 0; --points) {
        ReferencePoint point{};
        point.x = reader.get<float>();
        point.y = reader.get<float>();
        point.z = reader.get<float>();
        point.radius = reader.get<float>();
        point.scan_id = reader.get<uint16_t>();
        point.channel = reader.get<uint8_t>();
        point.multi_return = reader.get<uint8_t>();
        entry.points.push_back(point);
      }
      result.cases.push_back(std::move(entry));
    }
    if (!reader.exhausted()) throw std::runtime_error("trailing bytes in reference fixture");
    return result;
  }();
  return loaded;
}

struct Located
{
  double x, y, z;
  uint16_t channel;
  double range() const { return std::sqrt(x * x + y * y + z * z); }
};

std::vector<Located> sorted_by_range(std::vector<Located> points)
{
  std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) {
    return a.range() < b.range();
  });
  return points;
}

// Same-precision trigonometry gives sub-millimeter agreement; anything wrong in
// an angle, table index or correction moves points by far more than this.
constexpr double tolerance_m = 1e-3;

TEST(SeyondSdkReference, SyntheticTablesMatchThoseTheReferenceWasBuiltWith)
{
  ASSERT_FALSE(fixture().table_fingerprints.empty());
  for (const auto & [kind, expected] : fixture().table_fingerprints) {
    EXPECT_EQ(sdk_reference::fingerprint(sdk_reference::make_table(kind)), expected)
      << "table kind " << static_cast<int>(kind);
  }
}

TEST(SeyondSdkReference, CoversEveryModel)
{
  std::map<std::string, size_t> cases_per_model;
  for (const auto & entry : fixture().cases) ++cases_per_model[entry.model];
  for (const char * model : {"FalconK", "RobinW", "RobinE1X", "HummingbirdD1"}) {
    EXPECT_GT(cases_per_model[model], 0U) << model;
  }
}

class SeyondSdkReferenceCase : public ::testing::TestWithParam<size_t>
{
};

TEST_P(SeyondSdkReferenceCase, DecoderPlacesEveryPointWhereTheSdkDoes)
{
  const auto & entry = fixture().cases.at(GetParam());
  SCOPED_TRACE(entry.name);
  ASSERT_FALSE(entry.points.empty());

  SeyondSensorConfiguration config{};
  config.sensor_model = seyond_sensor_model_from_string(entry.model);
  SeyondCalibrationData calibration{};
  if (entry.table != TableKind::NONE) {
    calibration.angle_hv_table = sdk_reference::make_table(entry.table);
  }

  NebulaPointCloudPtr cloud;
  SeyondDecoder decoder(config, [&](auto points, auto) { cloud = points; }, calibration);
  const auto result = decoder.unpack(entry.packet);
  EXPECT_EQ(decoder.telemetry().invalid_packets.load(), 0U);
  EXPECT_EQ(decoder.telemetry().unsupported_packets.load(), 0U);
  EXPECT_EQ(decoder.telemetry().missing_calibration_packets.load(), 0U);
  ASSERT_TRUE(result.scan_complete);
  ASSERT_TRUE(cloud);

  // The SDK reports (up, right, forward); Nebula publishes (forward, left, up).
  std::vector<Located> expected;
  for (const auto & point : entry.points) {
    expected.push_back({point.z, -point.y, point.x, point.scan_id});
  }
  std::vector<Located> actual;
  for (const auto & point : *cloud) {
    actual.push_back({point.x, point.y, point.z, point.channel});
  }
  ASSERT_EQ(actual.size(), expected.size());

  // Radii are unique and 0.3 m apart, so ordering by range pairs the points.
  expected = sorted_by_range(expected);
  actual = sorted_by_range(actual);
  // The SDK leaves the line index unset for Hummingbird points.
  const bool compare_channels = entry.model != "HummingbirdD1";
  size_t mismatches = 0;
  for (size_t i = 0; i < expected.size(); ++i) {
    const auto & want = expected[i];
    const auto & got = actual[i];
    const bool position_matches = std::abs(want.x - got.x) <= tolerance_m &&
                                  std::abs(want.y - got.y) <= tolerance_m &&
                                  std::abs(want.z - got.z) <= tolerance_m;
    const bool channel_matches = !compare_channels || want.channel == got.channel;
    if ((!position_matches || !channel_matches) && ++mismatches <= 5) {
      ADD_FAILURE() << "point " << i << ": SDK (" << want.x << ", " << want.y << ", " << want.z
                    << ") line " << want.channel << ", Nebula (" << got.x << ", " << got.y << ", "
                    << got.z << ") line " << got.channel;
    }
  }
  EXPECT_EQ(mismatches, 0U) << "of " << expected.size() << " points";
}

std::string case_name(const ::testing::TestParamInfo<size_t> & info)
{
  return fixture().cases.at(info.param).name;
}

std::vector<size_t> case_indices()
{
  std::vector<size_t> indices(fixture().cases.size());
  for (size_t i = 0; i < indices.size(); ++i) indices[i] = i;
  return indices;
}

INSTANTIATE_TEST_SUITE_P(
  VendorConversion, SeyondSdkReferenceCase, ::testing::ValuesIn(case_indices()), case_name);

}  // namespace
}  // namespace nebula::drivers

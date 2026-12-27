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

#include "nebula_sample_decoders/sample_decoder.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace nebula::drivers
{
namespace
{

struct ScanRecord
{
  NebulaPointCloudPtr cloud;
  double timestamp_s;
};

class SampleDecoderTest : public ::testing::Test
{
protected:
  SampleDecoder make_decoder()
  {
    return SampleDecoder(
      FieldOfView<float, Degrees>{},
      [this](const NebulaPointCloudPtr & cloud, double ts) { scans.push_back({cloud, ts}); });
  }

  std::vector<ScanRecord> scans;
  const std::vector<uint8_t> packet{1, 2, 3};
};

TEST(SampleDecoderErrorTest, ErrorsHaveDescriptiveMessages)
{
  EXPECT_STREQ(to_cstr(DecodeError::PACKET_FORMAT_INVALID), "packet format invalid");
  EXPECT_STREQ(to_cstr(DecodeError::CALLBACK_NOT_SET), "pointcloud callback is not set");
  EXPECT_STREQ(to_cstr(DecodeError::EMPTY_PACKET), "packet is empty");
  EXPECT_STREQ(to_cstr(static_cast<DecodeError>(200)), "unknown decode error");
}

TEST_F(SampleDecoderTest, FailsWithoutCallback)
{
  SampleDecoder decoder(FieldOfView<float, Degrees>{}, nullptr);

  const auto result = decoder.unpack(packet);
  ASSERT_FALSE(result.metadata_or_error.has_value());
  EXPECT_EQ(result.metadata_or_error.error(), DecodeError::CALLBACK_NOT_SET);
  EXPECT_EQ(result.performance_counters.callback_time_ns, 0u);

  // The callback check takes precedence over the empty packet check
  const auto empty_result = decoder.unpack({});
  ASSERT_FALSE(empty_result.metadata_or_error.has_value());
  EXPECT_EQ(empty_result.metadata_or_error.error(), DecodeError::CALLBACK_NOT_SET);
}

TEST_F(SampleDecoderTest, RejectsEmptyPackets)
{
  auto decoder = make_decoder();

  const auto result = decoder.unpack({});
  ASSERT_FALSE(result.metadata_or_error.has_value());
  EXPECT_EQ(result.metadata_or_error.error(), DecodeError::EMPTY_PACKET);
  EXPECT_TRUE(scans.empty());

  // Empty packets are not counted: the first scan still needs ten valid ones
  for (int i = 0; i < 9; ++i) {
    ASSERT_TRUE(decoder.unpack(packet).metadata_or_error.has_value());
  }
  EXPECT_TRUE(scans.empty());
  ASSERT_TRUE(decoder.unpack(packet).metadata_or_error.has_value());
  EXPECT_EQ(scans.size(), 1u);
}

TEST_F(SampleDecoderTest, CompletesAScanEveryTenPackets)
{
  auto decoder = make_decoder();

  const auto before_ns =
    static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count());

  for (int scan = 1; scan <= 3; ++scan) {
    for (int i = 1; i <= 10; ++i) {
      const auto result = decoder.unpack(packet);
      ASSERT_TRUE(result.metadata_or_error.has_value());
      const auto & metadata = result.metadata_or_error.value();
      EXPECT_EQ(metadata.did_scan_complete, i == 10) << "scan " << scan << " packet " << i;
      EXPECT_GE(metadata.packet_timestamp_ns, before_ns);
      if (i == 10) {
        EXPECT_EQ(scans.size(), static_cast<size_t>(scan));
      } else {
        EXPECT_EQ(scans.size(), static_cast<size_t>(scan - 1));
        EXPECT_EQ(result.performance_counters.callback_time_ns, 0u);
      }
    }
  }

  // The scan timestamp is the packet timestamp in seconds, and every scan gets its own cloud
  ASSERT_EQ(scans.size(), 3u);
  EXPECT_NE(scans[0].cloud, nullptr);
  EXPECT_NE(scans[0].cloud, scans[1].cloud);
  EXPECT_NE(scans[1].cloud, scans[2].cloud);
  EXPECT_GE(scans[0].timestamp_s, static_cast<double>(before_ns) * 1e-9);
  EXPECT_LE(scans[0].timestamp_s, scans[1].timestamp_s);
  EXPECT_LE(scans[1].timestamp_s, scans[2].timestamp_s);
}

// DISABLED (fragile): the test asserts on measured elapsed time: the decode time must be non-zero
// and not shorter than the callback time. That depends on the clock resolution and on scheduling,
// so it can fail on a fast or busy machine. Re-enable once the decoder takes an injectable clock.
TEST_F(SampleDecoderTest, DISABLED_CompletedScanReportsTimingCounters)
{
  auto decoder = make_decoder();
  for (int i = 1; i <= 10; ++i) {
    const auto result = decoder.unpack(packet);
    ASSERT_TRUE(result.metadata_or_error.has_value());
    if (i == 10) {
      EXPECT_GT(result.performance_counters.decode_time_ns, 0u);
      EXPECT_GE(
        result.performance_counters.decode_time_ns, result.performance_counters.callback_time_ns);
    }
  }
}

TEST_F(SampleDecoderTest, CallbackCanBeReplacedAndSetLater)
{
  SampleDecoder decoder(FieldOfView<float, Degrees>{}, nullptr);
  ASSERT_FALSE(decoder.unpack(packet).metadata_or_error.has_value());

  decoder.set_pointcloud_callback(
    [this](const NebulaPointCloudPtr & cloud, double ts) { scans.push_back({cloud, ts}); });
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(decoder.unpack(packet).metadata_or_error.has_value());
  }
  EXPECT_EQ(scans.size(), 1u);

  int replacement_calls = 0;
  decoder.set_pointcloud_callback(
    [&](const NebulaPointCloudPtr &, double) { ++replacement_calls; });
  for (int i = 0; i < 10; ++i) {
    ASSERT_TRUE(decoder.unpack(packet).metadata_or_error.has_value());
  }
  EXPECT_EQ(replacement_calls, 1);
  EXPECT_EQ(scans.size(), 1u);
}

}  // namespace
}  // namespace nebula::drivers

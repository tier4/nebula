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

#include <nebula_seyond_decoders/packet_validation.hpp>
#include <nebula_seyond_decoders/seyond_decoder.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <tuple>
#include <type_traits>
#include <vector>

namespace nebula::drivers
{
namespace
{
enum class Layout { Falcon, RobinW, RobinWCompact, RobinE1XCompact, Hummingbird };

class SeyondFrameAssembly : public ::testing::TestWithParam<std::tuple<Layout, bool>>
{
protected:
  void SetUp() override
  {
    const auto layout = std::get<0>(GetParam());
    config_.sensor_model = layout == Layout::Falcon ? SeyondSensorModel::FALCON_K
                           : layout == Layout::RobinW || layout == Layout::RobinWCompact
                             ? SeyondSensorModel::ROBIN_W
                           : layout == Layout::RobinE1XCompact ? SeyondSensorModel::ROBIN_E1X
                                                               : SeyondSensorModel::HUMMINGBIRD_D1;
    config_.use_sensor_time = std::get<1>(GetParam());
    SeyondCalibrationData calibration;
    // The largest required compact table (RobinE1X); all nominal angles are zero.
    calibration.angle_hv_table.resize(10 + 4 * 65 * 24 * 8 * 4);
    decoder_ = std::make_unique<SeyondDecoder>(
      config_,
      [&](auto points, auto stamp) {
        clouds_.push_back(points);
        stamps_.push_back(stamp);
      },
      calibration);
  }

  template <typename Header, typename Block>
  std::vector<uint8_t> packet(
    uint8_t type, uint64_t frame, uint16_t sequence, bool first, bool last, uint64_t timestamp_ns)
  {
    Header header{};
    header.common.magic_number = 0x176a;
    header.common.major_version =
      std::is_same_v<Header, SeyondFalconDataPacket> ? 1 : 4;  // short header is protocol 1
    header.common.size = sizeof(header) + sizeof(Block);
    header.common.ts_start_us = static_cast<double>(timestamp_ns) / 1000;
    header.idx = frame;
    header.sub_seq = sequence;
    header.type = type;
    header.item_number = 1;
    header.item_size = sizeof(Block);
    header.multi_return_mode = 1;
    header.is_first_sub_frame = first;
    header.is_last_sub_frame = last;
    Block block{};
    block.header.ts_10us = 3;
    block.points[0].radius = 400;
    std::vector<uint8_t> bytes(header.common.size);
    std::memcpy(bytes.data(), &header, sizeof(header));
    std::memcpy(bytes.data() + sizeof(header), &block, sizeof(block));
    const auto crc = seyond_packet_checksum(bytes.data(), bytes.size());
    std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
    return bytes;
  }

  SeyondPacketDecodeResult feed(
    uint64_t frame, uint16_t sequence, bool first, bool last, uint64_t timestamp_ns)
  {
    std::vector<uint8_t> bytes;
    switch (std::get<0>(GetParam())) {
      case Layout::Falcon:
        bytes = packet<SeyondFalconDataPacket, SeyondBlock>(
          1, frame, sequence, first, last, timestamp_ns);
        break;
      case Layout::RobinW:
        bytes =
          packet<SeyondDataPacket, SeyondEnBlock>(7, frame, sequence, first, last, timestamp_ns);
        break;
      default:
        const auto type = std::get<0>(GetParam()) == Layout::RobinWCompact     ? 13
                          : std::get<0>(GetParam()) == Layout::RobinE1XCompact ? 16
                                                                               : 22;
        bytes =
          packet<SeyondDataPacket, SeyondCoBlock>(type, frame, sequence, first, last, timestamp_ns);
    }
    return decoder_->unpack(bytes, timestamp_ns + 5000000000ULL);
  }

  uint64_t expected_origin(uint64_t sensor) const
  {
    return config_.use_sensor_time ? sensor : sensor + 5000000000ULL;
  }

  SeyondSensorConfiguration config_;
  std::unique_ptr<SeyondDecoder> decoder_;
  std::vector<NebulaPointCloudPtr> clouds_;
  std::vector<uint64_t> stamps_;
};

TEST_P(SeyondFrameAssembly, AccumulatesPacketsUntilLastAndRetainsCompletedCloud)
{
  EXPECT_FALSE(feed(41, 0, true, false, 1000000000).scan_complete);
  EXPECT_FALSE(feed(41, 1, false, false, 1001000000).scan_complete);
  EXPECT_TRUE(clouds_.empty());
  EXPECT_TRUE(feed(41, 2, false, true, 1002000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 1U);
  ASSERT_EQ(clouds_[0]->size(), 3U);
  EXPECT_EQ(stamps_[0], expected_origin(1000000000));
  for (size_t i = 0; i < 3; ++i) EXPECT_EQ((*clouds_[0])[i].time_stamp, 30000U + i * 1000000U);
  EXPECT_TRUE(feed(42, 0, true, true, 1100000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_NE(clouds_[0].get(), clouds_[1].get());
  EXPECT_EQ(clouds_[0]->size(), 3U);
  EXPECT_EQ(clouds_[1]->size(), 1U);
  EXPECT_EQ(stamps_[1], expected_origin(1100000000));
}

TEST_P(SeyondFrameAssembly, EarlierPacketMovesTheOriginWithoutShiftingBufferedPoints)
{
  // A reordered packet starts before the buffered one; every point keeps its time.
  EXPECT_FALSE(feed(41, 1, false, false, 1001000000).scan_complete);
  EXPECT_FALSE(feed(41, 0, true, false, 1000000000).scan_complete);
  EXPECT_TRUE(feed(41, 2, false, true, 1002000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 1U);
  ASSERT_EQ(clouds_[0]->size(), 3U);
  EXPECT_EQ(stamps_[0], expected_origin(1000000000));
  EXPECT_EQ((*clouds_[0])[0].time_stamp, 1030000U);
  EXPECT_EQ((*clouds_[0])[1].time_stamp, 30000U);
  EXPECT_EQ((*clouds_[0])[2].time_stamp, 2030000U);
}

TEST_P(SeyondFrameAssembly, MessagesDoNotFlushOrRebaseTheCurrentFrame)
{
  EXPECT_FALSE(feed(41, 1, true, false, 1000000000).scan_complete);
  for (uint8_t type : {2, 3}) {
    const auto message =
      packet<SeyondDataPacket, SeyondEnBlock>(type, 999, 400, true, true, 2000000000);
    EXPECT_FALSE(decoder_->unpack(message, 7000000000).scan_complete);
    EXPECT_TRUE(clouds_.empty());
  }
  EXPECT_TRUE(feed(41, 2, false, true, 1001000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 1U);
  ASSERT_EQ(clouds_[0]->size(), 2U);
  EXPECT_EQ(stamps_[0], expected_origin(1000000000));
  EXPECT_EQ((*clouds_[0])[0].time_stamp, 30000U);
  EXPECT_EQ((*clouds_[0])[1].time_stamp, 1030000U);
  EXPECT_EQ(decoder_->telemetry().ignored_packets.load(), 2U);
  EXPECT_EQ(decoder_->telemetry().sequence_gaps.load(), 0U);
}

TEST_P(SeyondFrameAssembly, FrameIndexChangeFlushesPreviousAndKeepsNewPacket)
{
  // Join mid-frame, then lose its last packet. A new index flushes that frame once.
  EXPECT_FALSE(feed(41, 3, false, false, 1000000000).scan_complete);
  EXPECT_FALSE(feed(41, 4, false, false, 1001000000).scan_complete);
  EXPECT_TRUE(feed(42, 0, true, false, 1100000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 1U);
  EXPECT_EQ(clouds_[0]->size(), 2U);
  EXPECT_EQ(stamps_[0], expected_origin(1000000000));
  EXPECT_TRUE(feed(42, 1, false, true, 1101000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 2U);
  ASSERT_EQ(clouds_[1]->size(), 2U);
  EXPECT_EQ(stamps_[1], expected_origin(1100000000));
  EXPECT_EQ((*clouds_[1])[0].time_stamp, 30000U);
  EXPECT_EQ((*clouds_[1])[1].time_stamp, 1030000U);
}

TEST_P(SeyondFrameAssembly, NewCompletePacketCanPublishBothPreviousAndCurrentFrame)
{
  EXPECT_FALSE(feed(41, 0, true, false, 1000000000).scan_complete);
  EXPECT_TRUE(feed(42, 0, true, true, 1100000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 2U);
  EXPECT_EQ(clouds_[0]->size(), 1U);
  EXPECT_EQ(clouds_[1]->size(), 1U);
  EXPECT_EQ(stamps_[0], expected_origin(1000000000));
  EXPECT_EQ(stamps_[1], expected_origin(1100000000));
}

TEST_P(SeyondFrameAssembly, ZeroTimestampIsAValidFrameOrigin)
{
  EXPECT_FALSE(feed(41, 0, true, false, 0).scan_complete);
  EXPECT_TRUE(feed(41, 1, false, true, 1000000).scan_complete);
  ASSERT_EQ(clouds_.size(), 1U);
  ASSERT_EQ(clouds_[0]->size(), 2U);
  EXPECT_EQ(stamps_[0], expected_origin(0));
  EXPECT_EQ((*clouds_[0])[0].time_stamp, 30000U);
  EXPECT_EQ((*clouds_[0])[1].time_stamp, 1030000U);
}

TEST(SeyondFrameBounds, DropsOversizedFrameUntilNextIndexAndRecovers)
{
  SeyondSensorConfiguration config;
  config.sensor_model = SeyondSensorModel::ROBIN_W;
  std::vector<NebulaPointCloudPtr> clouds;
  SeyondDecoder decoder(config, [&](auto cloud, auto) { clouds.push_back(cloud); }, {}, 8);
  auto feed = [&](uint64_t frame, bool last) {
    SeyondDataPacket header{};
    header.common.magic_number = 0x176a;
    header.common.major_version = 4;
    header.common.size = sizeof(header) + sizeof(SeyondEnBlock);
    header.common.ts_start_us = 1000000;
    header.idx = frame;
    header.type = 7;
    header.item_number = 1;
    header.item_size = sizeof(SeyondEnBlock);
    header.multi_return_mode = 1;
    header.is_last_sub_frame = last;
    SeyondEnBlock block{};
    for (auto & point : block.points) point.radius = 400;
    std::vector<uint8_t> bytes(header.common.size);
    std::memcpy(bytes.data(), &header, sizeof(header));
    std::memcpy(bytes.data() + sizeof(header), &block, sizeof(block));
    const auto crc = seyond_packet_checksum(bytes.data(), bytes.size());
    std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
    return decoder.unpack(bytes);
  };
  EXPECT_EQ(feed(1, false).points_unpacked, 4U);
  EXPECT_EQ(feed(1, false).points_unpacked, 4U);
  for (int i = 0; i < 20; ++i) EXPECT_EQ(feed(1, false).points_unpacked, 0U);
  EXPECT_FALSE(feed(1, true).scan_complete);
  EXPECT_TRUE(clouds.empty());
  EXPECT_EQ(decoder.telemetry().discarded_scans.load(), 1U);
  EXPECT_TRUE(feed(2, true).scan_complete);
  ASSERT_EQ(clouds.size(), 1U);
  EXPECT_EQ(clouds[0]->size(), 4U);
  EXPECT_THROW(SeyondDecoder(config, [](auto, auto) {}, {}, 0), std::invalid_argument);
}

INSTANTIATE_TEST_SUITE_P(
  AllLayoutsAndTimestampSources, SeyondFrameAssembly,
  ::testing::Combine(
    ::testing::Values(
      Layout::Falcon, Layout::RobinW, Layout::RobinWCompact, Layout::RobinE1XCompact,
      Layout::Hummingbird),
    ::testing::Bool()));
}  // namespace
}  // namespace nebula::drivers

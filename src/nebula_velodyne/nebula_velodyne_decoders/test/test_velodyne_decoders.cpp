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

#include "nebula_velodyne_decoders/decoders/vlp16_decoder.hpp"
#include "nebula_velodyne_decoders/decoders/vlp32_decoder.hpp"
#include "nebula_velodyne_decoders/decoders/vls128_decoder.hpp"
#include "nebula_velodyne_decoders/velodyne_driver.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

// The decoders do not initialize `max_pts_`, which they pass to `reserve()` (suspected bug, see the
// PR notes), so its value is indeterminate. To make these tests deterministic, every heap
// allocation of this test binary is zero-filled, and the decoders under test are always created on
// the heap. GCC 11+ at -O1 and above cannot see that `operator new` is the replacement that uses
// calloc and reports the matching `free` in `operator delete` as a mismatched allocation.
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

constexpr double k_pi = 3.14159265358979323846;
constexpr uint16_t k_bank_1 = 0xeeff;
constexpr uint16_t k_bank_2 = 0xddff;
constexpr uint16_t k_bank_3 = 0xccff;
constexpr uint16_t k_bank_4 = 0xbbff;
constexpr uint8_t k_mode_strongest = 55;
constexpr uint8_t k_mode_last = 56;
constexpr uint8_t k_mode_dual = 57;

class RecordingLogger : public loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string & m) override { warnings.push_back(m); }
  void error(const std::string & m) override { errors.push_back(m); }
  std::shared_ptr<loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<RecordingLogger>();
  }
  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

/// Calibration without any correction: unit cosine, zero sine, ring == laser index.
std::shared_ptr<VelodyneCalibrationConfiguration> make_calibration()
{
  auto calibration = std::make_shared<VelodyneCalibrationConfiguration>();
  calibration->velodyne_calibration.laser_corrections.resize(128);
  int ring = 0;
  for (auto & c : calibration->velodyne_calibration.laser_corrections) {
    c = VelodyneLaserCorrection{};
    c.cos_vert_correction = 1.f;
    c.sin_vert_correction = 0.f;
    c.cos_rot_correction = 1.f;
    c.max_intensity = 255;
    c.min_intensity = 0;
    c.laser_ring = ring++;
  }
  return calibration;
}

std::shared_ptr<VelodyneSensorConfiguration> make_sensor(SensorModel model, ReturnMode mode)
{
  auto sensor = std::make_shared<VelodyneSensorConfiguration>();
  sensor->sensor_model = model;
  sensor->return_mode = mode;
  sensor->min_range = 0.3;
  sensor->max_range = 100.0;
  sensor->scan_phase = 180.0;
  sensor->cloud_min_angle = 0;
  sensor->cloud_max_angle = 360;
  sensor->frame_id = "velodyne";
  return sensor;
}

/// Builds a raw 1206 byte data packet.
class Packet
{
public:
  explicit Packet(uint8_t return_mode = k_mode_strongest, uint16_t header = k_bank_1)
  : bytes_(g_packet_size, 0)
  {
    for (int b = 0; b < g_blocks_per_packet; ++b) {
      set_block(b, header, 0);
    }
    bytes_[1204] = return_mode;
  }

  Packet & set_block(int block, uint16_t header, uint16_t rotation)
  {
    put16(block * g_size_block, header);
    put16(block * g_size_block + 2, rotation);
    return *this;
  }
  Packet & set_all_rotations(uint16_t rotation)
  {
    for (int b = 0; b < g_blocks_per_packet; ++b) {
      put16(b * g_size_block + 2, rotation);
    }
    return *this;
  }
  /// @param channel index into the 32 three-byte entries of the block
  /// @param raw_distance distance in sensor units
  Packet & set_return(int block, int channel, uint16_t raw_distance, uint8_t intensity)
  {
    const int offset = block * g_size_block + 4 + channel * 3;
    put16(offset, raw_distance);
    bytes_[offset + 2] = intensity;
    return *this;
  }
  const std::vector<uint8_t> & bytes() const { return bytes_; }
  std::vector<uint8_t> & bytes() { return bytes_; }

private:
  void put16(int offset, uint16_t v)
  {
    bytes_[offset] = v & 0xff;
    bytes_[offset + 1] = v >> 8;
  }
  std::vector<uint8_t> bytes_;
};

const NebulaPoint & point_at(const NebulaPointCloudPtr & cloud, size_t i)
{
  return cloud->at(i);
}

float rad(double degrees)
{
  return static_cast<float>(degrees * k_pi / 180.0);
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Behaviour shared by all three decoders
// ---------------------------------------------------------------------------------------------

template <typename DecoderT>
struct DecoderTraits;

template <>
struct DecoderTraits<vlp16::Vlp16Decoder>
{
  static constexpr SensorModel model = SensorModel::VELODYNE_VLP16;
  static constexpr int points_per_packet = 384;
};
template <>
struct DecoderTraits<vlp32::Vlp32Decoder>
{
  static constexpr SensorModel model = SensorModel::VELODYNE_VLP32;
  static constexpr int points_per_packet = 384;
};
template <>
struct DecoderTraits<vls128::Vls128Decoder>
{
  static constexpr SensorModel model = SensorModel::VELODYNE_VLS128;
  static constexpr int points_per_packet = 384;
};

template <typename DecoderT>
class CommonDecoderTest : public ::testing::Test
{
protected:
  using Traits = DecoderTraits<DecoderT>;

  void SetUp() override
  {
    calibration_ = make_calibration();
    sensor_ = make_sensor(Traits::model, ReturnMode::SINGLE_STRONGEST);
    // get_pointcloud() moves the points of the first quarter turn after the scan phase to the
    // next scan; with phase 180 deg the azimuths 0..180 deg used below are never affected.
    sensor_->scan_phase = 180.0;
  }

  std::unique_ptr<DecoderT> make_decoder() const
  {
    return std::make_unique<DecoderT>(
      std::const_pointer_cast<const VelodyneSensorConfiguration>(sensor_),
      std::const_pointer_cast<const VelodyneCalibrationConfiguration>(calibration_));
  }

  std::shared_ptr<VelodyneCalibrationConfiguration> calibration_;
  std::shared_ptr<VelodyneSensorConfiguration> sensor_;
};

using DecoderTypes =
  ::testing::Types<vlp16::Vlp16Decoder, vlp32::Vlp32Decoder, vls128::Vls128Decoder>;
TYPED_TEST_SUITE(CommonDecoderTest, DecoderTypes);

TYPED_TEST(CommonDecoderTest, PointsPerPacketIsBlocksTimesPointsPerBlock)
{
  EXPECT_EQ(this->make_decoder()->points_per_packet(), TestFixture::Traits::points_per_packet);
}

TYPED_TEST(CommonDecoderTest, ParsePacketOfMessageTypeIsNotImplemented)
{
  auto decoder = this->make_decoder();
  velodyne_msgs::msg::VelodynePacket message;
  VelodyneScanDecoder & base = *decoder;
  EXPECT_FALSE(base.parse_packet(message));
}

TYPED_TEST(CommonDecoderTest, PacketsOfWrongSizeAreRejectedWithoutDecoding)
{
  auto decoder = this->make_decoder();
  Packet packet;
  packet.set_return(0, 0, 1000, 10);

  for (const size_t size : {size_t{0}, size_t{1}, size_t{1205}, size_t{1207}, size_t{2412}}) {
    std::vector<uint8_t> bytes = packet.bytes();
    bytes.resize(size, 0);
    EXPECT_EQ(decoder->unpack(bytes, 1.0), PacketDecodeStatus::INVALID_PACKET_SIZE) << size;
  }
  EXPECT_TRUE(std::get<0>(decoder->get_pointcloud())->empty());
  EXPECT_FALSE(decoder->has_scanned());
}

TYPED_TEST(CommonDecoderTest, SinglePointIsDecodedToRosCoordinates)
{
  auto decoder = this->make_decoder();
  // azimuth 90 deg, 2.0 m (raw 1000 * 2 mm for the 16 and 32 channel models, 4 mm for VLS-128)
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_return(0, 0, raw, 77);

  EXPECT_EQ(decoder->unpack(packet.bytes(), 5.0), PacketDecodeStatus::OK);

  const auto [cloud, timestamp] = decoder->get_pointcloud();
  EXPECT_DOUBLE_EQ(timestamp, 5.0);
  ASSERT_EQ(cloud->size(), 1u);
  const auto & p = point_at(cloud, 0);
  EXPECT_NEAR(p.x, 0.f, 1e-5);
  EXPECT_NEAR(p.y, -2.f, 1e-5);
  EXPECT_NEAR(p.z, 0.f, 1e-5);
  EXPECT_NEAR(p.distance, 2.f, 1e-5);
  EXPECT_EQ(p.intensity, 77);
  EXPECT_EQ(p.channel, 0u);
  EXPECT_EQ(p.return_type, static_cast<uint8_t>(ReturnType::STRONGEST));
  EXPECT_NEAR(p.azimuth, rad(90.0), 1e-5);
  EXPECT_NEAR(p.elevation, 0.f, 1e-6);
  EXPECT_EQ(p.time_stamp, 0u);
}

TYPED_TEST(CommonDecoderTest, ReturnTypeFollowsReturnModeByteOfPacket)
{
  struct Case
  {
    uint8_t mode;
    ReturnType expected;
  };
  const std::vector<Case> cases = {
    {k_mode_strongest, ReturnType::STRONGEST},
    {k_mode_last, ReturnType::LAST},
    {0, ReturnType::UNKNOWN},
    {58, ReturnType::UNKNOWN}};
  for (const auto & c : cases) {
    auto decoder = this->make_decoder();
    Packet packet(c.mode);
    packet.set_all_rotations(100).set_return(0, 3, 600, 5);
    ASSERT_EQ(decoder->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
    const auto cloud = std::get<0>(decoder->get_pointcloud());
    ASSERT_EQ(cloud->size(), 1u) << static_cast<int>(c.mode);
    EXPECT_EQ(point_at(cloud, 0).return_type, static_cast<uint8_t>(c.expected))
      << static_cast<int>(c.mode);
  }
}

TYPED_TEST(CommonDecoderTest, PointsWithoutReturnOrOutsideTheRangeAreDropped)
{
  this->sensor_->min_range = 1.0;
  this->sensor_->max_range = 50.0;
  auto decoder = this->make_decoder();
  // 0.002 m resolution for VLP-16/32, 0.004 m for VLS-128
  const double res = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 0.004 : 0.002;
  auto raw = [&](double meters) { return static_cast<uint16_t>(std::round(meters / res)); };

  Packet packet(k_mode_strongest);
  packet.set_all_rotations(100)
    .set_return(0, 0, 0, 10)            // no return
    .set_return(0, 1, raw(0.9), 11)     // below min range
    .set_return(0, 2, raw(1.1), 12)     // inside
    .set_return(0, 3, raw(49.9), 13)    // inside
    .set_return(0, 4, raw(50.1), 14)    // above max range
    .set_return(0, 5, raw(100.0), 15);  // far above
  ASSERT_EQ(decoder->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);

  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 12);
  EXPECT_NEAR(point_at(cloud, 0).distance, 1.1f, 0.003);
  EXPECT_EQ(point_at(cloud, 1).intensity, 13);
  EXPECT_NEAR(point_at(cloud, 1).distance, 49.9f, 0.003);
}

TYPED_TEST(CommonDecoderTest, DistanceCorrectionIsAddedToNonZeroDistances)
{
  this->calibration_->velodyne_calibration.laser_corrections[0].dist_correction = 0.5f;
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(100).set_return(0, 0, raw, 1);
  ASSERT_EQ(decoder->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_NEAR(point_at(cloud, 0).distance, 2.5f, 1e-5);
}

TYPED_TEST(CommonDecoderTest, VerticalCorrectionSetsElevationAndHeight)
{
  auto & laser = this->calibration_->velodyne_calibration.laser_corrections[2];
  laser.cos_vert_correction = std::cos(rad(30.0));
  laser.sin_vert_correction = 0.5f;
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 1000 : 2000;  // 4 m
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(0).set_return(0, 2, raw, 1);
  ASSERT_EQ(decoder->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  const auto & p = point_at(cloud, 0);
  // azimuth 0: x forward in the horizontal plane distance, y = 0
  EXPECT_NEAR(p.x, 4.0 * std::cos(rad(30.0)), 1e-4);
  EXPECT_NEAR(p.y, 0.f, 1e-4);
  EXPECT_NEAR(p.z, 2.0, 1e-4);
  EXPECT_NEAR(p.elevation, 0.5f, 1e-6);
  EXPECT_EQ(p.channel, 2u);
}

TYPED_TEST(CommonDecoderTest, FovWithMinBelowMaxKeepsOnlyAzimuthsInsideIt)
{
  this->sensor_->cloud_min_angle = 90;
  this->sensor_->cloud_max_angle = 180;
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  // one packet per azimuth so that the interpolation between blocks is zero
  const std::vector<std::pair<uint16_t, bool>> cases = {
    {8999, false}, {9000, true}, {13500, true}, {18000, true}, {18001, false}, {0, false}};
  for (const auto & [azimuth, kept] : cases) {
    Packet packet(k_mode_strongest);
    packet.set_all_rotations(azimuth).set_return(0, 0, raw, 1);
    this->sensor_->scan_phase = std::fmod(azimuth / 100.0 + 180.0, 360.0);
    auto fresh = this->make_decoder();
    ASSERT_EQ(fresh->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
    EXPECT_EQ(std::get<0>(fresh->get_pointcloud())->size(), kept ? 1u : 0u) << azimuth;
  }
}

TYPED_TEST(CommonDecoderTest, FovWithMinAboveMaxWrapsAroundNorth)
{
  this->sensor_->cloud_min_angle = 270;
  this->sensor_->cloud_max_angle = 90;
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  const std::vector<std::pair<uint16_t, bool>> cases = {
    {0, true},      {9000, true},  {9100, false}, {18000, false},
    {26999, false}, {27000, true}, {35999, true}};
  for (const auto & [azimuth, kept] : cases) {
    Packet packet(k_mode_strongest);
    packet.set_all_rotations(azimuth).set_return(0, 0, raw, 1);
    this->sensor_->scan_phase = std::fmod(azimuth / 100.0 + 180.0, 360.0);
    auto fresh = this->make_decoder();
    ASSERT_EQ(fresh->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
    EXPECT_EQ(std::get<0>(fresh->get_pointcloud())->size(), kept ? 1u : 0u) << azimuth;
  }
}

TYPED_TEST(CommonDecoderTest, RotationCorrectionShiftsAzimuth)
{
  // 0.1 rad = 572.96 units of 0.01 deg => 9000 - 573 = 8427 (rounded)
  this->calibration_->velodyne_calibration.laser_corrections[0].rot_correction = 0.1f;
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_return(0, 0, raw, 1);
  ASSERT_EQ(decoder->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  const auto & p = point_at(cloud, 0);
  const double az = rad(84.27);
  EXPECT_NEAR(p.x, 2.0 * std::cos(az), 1e-4);
  EXPECT_NEAR(p.y, -2.0 * std::sin(az), 1e-4);
  if constexpr (!std::is_same_v<TypeParam, vlp32::Vlp32Decoder>) {
    // The VLP-16/VLS-128 report the corrected azimuth, the VLP-32 the raw block azimuth.
    EXPECT_NEAR(p.azimuth, az, 1e-5);
  } else {
    EXPECT_NEAR(p.azimuth, rad(90.0), 1e-5);
  }
}

TYPED_TEST(CommonDecoderTest, NegativeCorrectedAzimuthWrapsAround)
{
  // rot_correction of +0.1 rad at azimuth 100 (1 deg): 100 - 573 < 0 => +36000 => 35527
  this->calibration_->velodyne_calibration.laser_corrections[0].rot_correction = 0.1f;
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(100).set_return(0, 0, raw, 1);
  ASSERT_EQ(decoder->unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  const double az = rad(355.27);
  EXPECT_NEAR(point_at(cloud, 0).x, 2.0 * std::cos(az), 1e-4);
  EXPECT_NEAR(point_at(cloud, 0).y, -2.0 * std::sin(az), 1e-4);
}

TYPED_TEST(CommonDecoderTest, ScanTimestampIsTakenFromFirstPacketAndPointsAreRelative)
{
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(100).set_return(0, 0, raw, 1);
  ASSERT_EQ(decoder->unpack(packet.bytes(), 12.5), PacketDecodeStatus::OK);
  ASSERT_EQ(decoder->unpack(packet.bytes(), 12.5 + 0.002), PacketDecodeStatus::OK);

  const auto [cloud, timestamp] = decoder->get_pointcloud();
  EXPECT_DOUBLE_EQ(timestamp, 12.5);
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(point_at(cloud, 0).time_stamp, 0u);
  // the VLS-128 timing table starts 8.7 us before the packet time
  const double model_offset_ns = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? -8700.0 : 0.0;
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 2e6 + model_offset_ns, 5.0);
}

// The scan cutting at get_pointcloud() is tested for the decoders that implement it (see
// Vlp32Decoder.GetPointcloudNeverMovesPointsToOverflow for the one that does not).
template <typename DecoderT>
class OverflowDecoderTest : public CommonDecoderTest<DecoderT>
{
protected:
  void SetUp() override
  {
    CommonDecoderTest<DecoderT>::SetUp();
    this->sensor_->scan_phase = 0.0;
    raw_ = std::is_same_v<DecoderT, vls128::Vls128Decoder> ? 500 : 1000;
  }

  Packet packet_at(uint16_t azimuth, uint8_t intensity) const
  {
    Packet packet(k_mode_strongest);
    packet.set_all_rotations(azimuth).set_return(0, 0, raw_, intensity);
    return packet;
  }

  uint16_t raw_{};
};

using OverflowDecoderTypes = ::testing::Types<vlp16::Vlp16Decoder, vls128::Vls128Decoder>;
TYPED_TEST_SUITE(OverflowDecoderTest, OverflowDecoderTypes);

TYPED_TEST(OverflowDecoderTest, ScanCompletesWhenAzimuthWrapsAroundAndOverflowIsCarriedOver)
{
  auto decoder = this->make_decoder();

  EXPECT_EQ(decoder->unpack(this->packet_at(30000, 1).bytes(), 10.00), PacketDecodeStatus::OK);
  EXPECT_FALSE(decoder->has_scanned());  // first packet of a scan never completes it
  EXPECT_EQ(decoder->unpack(this->packet_at(35000, 2).bytes(), 10.01), PacketDecodeStatus::OK);
  EXPECT_FALSE(decoder->has_scanned());
  // azimuth wrapped: this packet completes the scan, its point (1 deg) belongs to the next one
  EXPECT_EQ(decoder->unpack(this->packet_at(100, 3).bytes(), 10.02), PacketDecodeStatus::OK);
  EXPECT_TRUE(decoder->has_scanned());

  {
    const auto [cloud, timestamp] = decoder->get_pointcloud();
    EXPECT_DOUBLE_EQ(timestamp, 10.00);
    ASSERT_EQ(cloud->size(), 2u);
    EXPECT_EQ(point_at(cloud, 0).intensity, 1);
    EXPECT_EQ(point_at(cloud, 1).intensity, 2);
  }

  // The next packet starts a new scan which receives the carried over point first.
  EXPECT_EQ(decoder->unpack(this->packet_at(15000, 4).bytes(), 10.03), PacketDecodeStatus::OK);
  EXPECT_FALSE(decoder->has_scanned());
  const auto [cloud, timestamp] = decoder->get_pointcloud();
  // the scan starts at the time of the packet the carried over point came from
  EXPECT_NEAR(timestamp, 10.02, 1e-9);
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 3);
  EXPECT_EQ(point_at(cloud, 0).time_stamp, 0u);
  EXPECT_EQ(point_at(cloud, 1).intensity, 4);
  const double model_offset_ns = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? -8700.0 : 0.0;
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 1e7 + model_offset_ns, 5.0);
}

TYPED_TEST(OverflowDecoderTest, OverflowIsDroppedWhenPacketsWereLostInBetween)
{
  auto decoder = this->make_decoder();
  decoder->unpack(this->packet_at(30000, 1).bytes(), 10.00);
  decoder->unpack(this->packet_at(35000, 2).bytes(), 10.01);
  decoder->unpack(this->packet_at(100, 3).bytes(), 10.02);
  ASSERT_TRUE(decoder->has_scanned());
  ASSERT_EQ(std::get<0>(decoder->get_pointcloud())->size(), 2u);

  // 0.18 s after the overflow point: more than the 50 ms allowed, the overflow is dropped
  decoder->unpack(this->packet_at(15000, 5).bytes(), 10.20);
  const auto [cloud, timestamp] = decoder->get_pointcloud();
  EXPECT_NEAR(timestamp, 10.20, 1e-9);
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 5);
}

TYPED_TEST(OverflowDecoderTest, OverflowPointsAreCarriedOverInTheirOriginalOrder)
{
  auto decoder = this->make_decoder();
  Packet third(k_mode_strongest);
  third.set_all_rotations(100).set_return(0, 0, this->raw_, 3).set_return(0, 1, this->raw_, 4);
  decoder->unpack(this->packet_at(30000, 1).bytes(), 1.00);
  decoder->unpack(this->packet_at(35000, 2).bytes(), 1.01);
  decoder->unpack(third.bytes(), 1.02);
  ASSERT_TRUE(decoder->has_scanned());
  ASSERT_EQ(std::get<0>(decoder->get_pointcloud())->size(), 2u);

  decoder->unpack(this->packet_at(15000, 6).bytes(), 1.03);
  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 3u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 3);
  EXPECT_EQ(point_at(cloud, 1).intensity, 4);
  EXPECT_EQ(point_at(cloud, 2).intensity, 6);
}

TYPED_TEST(OverflowDecoderTest, ScanContainingOnlyNextScanPointsIsEmptied)
{
  auto decoder = this->make_decoder();
  decoder->unpack(this->packet_at(100, 1).bytes(), 1.0);
  EXPECT_TRUE(std::get<0>(decoder->get_pointcloud())->empty());
  // a second call finds an empty scan and must not fail
  EXPECT_TRUE(std::get<0>(decoder->get_pointcloud())->empty());
}

TYPED_TEST(OverflowDecoderTest, CutRespectsScanPhase)
{
  this->sensor_->scan_phase = 200.0;  // zone to cut: [200, 290) deg
  auto decoder = this->make_decoder();
  Packet packet(k_mode_strongest);
  packet
    .set_all_rotations(19000)  // 190 deg: before the phase, kept
    .set_return(0, 0, this->raw_, 1);
  decoder->unpack(packet.bytes(), 1.0);
  Packet in_zone(k_mode_strongest);
  in_zone.set_all_rotations(21000).set_return(0, 0, this->raw_, 2);  // 210 deg: cut
  decoder->unpack(in_zone.bytes(), 1.01);
  const auto cloud = std::get<0>(decoder->get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 1);
}
TYPED_TEST(CommonDecoderTest, ScanCompletionRespectsScanPhase)
{
  this->sensor_->scan_phase = 180.0;
  auto decoder = this->make_decoder();
  Packet a(k_mode_strongest), b(k_mode_strongest), c(k_mode_strongest);
  a.set_all_rotations(17000);
  b.set_all_rotations(17900);
  c.set_all_rotations(18100);  // crosses the 180 deg phase boundary
  decoder->unpack(a.bytes(), 1.0);
  decoder->unpack(b.bytes(), 1.01);
  EXPECT_FALSE(decoder->has_scanned());
  decoder->unpack(c.bytes(), 1.02);
  EXPECT_TRUE(decoder->has_scanned());
}

TYPED_TEST(CommonDecoderTest, ScanCompletesWithinPacketWhenAzimuthWrapsInsidePacket)
{
  auto decoder = this->make_decoder();
  Packet a(k_mode_strongest), b(k_mode_strongest);
  a.set_all_rotations(1000);
  b.set_all_rotations(1000);
  b.set_block(0, k_bank_1, 35900);  // first azimuth 359 deg, last azimuth 10 deg
  decoder->unpack(a.bytes(), 1.0);
  decoder->unpack(b.bytes(), 1.01);
  EXPECT_TRUE(decoder->has_scanned());
}

TYPED_TEST(CommonDecoderTest, ResetPointcloudWithoutOverflowClearsScan)
{
  auto decoder = this->make_decoder();
  const uint16_t raw = std::is_same_v<TypeParam, vls128::Vls128Decoder> ? 500 : 1000;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(100).set_return(0, 0, raw, 1);
  decoder->unpack(packet.bytes(), 1.0);
  ASSERT_EQ(std::get<0>(decoder->get_pointcloud())->size(), 1u);

  decoder->reset_pointcloud(2.0);
  const auto [cloud, timestamp] = decoder->get_pointcloud();
  EXPECT_TRUE(cloud->empty());
  EXPECT_DOUBLE_EQ(timestamp, -1.0);
}

// ---------------------------------------------------------------------------------------------
// Dual return, all decoders
// ---------------------------------------------------------------------------------------------

/// Pairs of blocks (0,1), (2,3), ... hold the two returns of one firing.
/// Channels 0-2 carry different distances (block 0 near, block 1 far) with different intensity
/// relations, channel 3 identical returns, channel 4 only block 0, channel 5 only block 1.
Packet make_dual_packet(uint16_t header)
{
  Packet packet(k_mode_dual, header);
  packet.set_all_rotations(9000);
  packet.set_return(0, 0, 1000, 80).set_return(1, 0, 2000, 50);  // near is stronger
  packet.set_return(0, 1, 1000, 60).set_return(1, 1, 2000, 60);  // equal intensity
  packet.set_return(0, 2, 1000, 50).set_return(1, 2, 2000, 80);  // far is stronger
  packet.set_return(0, 3, 1000, 70).set_return(1, 3, 1000, 70);  // identical
  packet.set_return(0, 4, 1000, 70);                             // second return missing
  packet.set_return(1, 5, 1000, 70);                             // first return missing
  return packet;
}

TEST(Vlp32DualReturn, ReturnTypesAndSkippedDuplicates)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  ASSERT_EQ(decoder.unpack(make_dual_packet(k_bank_1).bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());

  // block 0: channels 0,1,2,3,4 ; block 1: channels 0,1,2,5 (3 is a duplicate, 4 has no return)
  ASSERT_EQ(cloud->size(), 9u);
  const std::vector<std::pair<uint32_t, ReturnType>> expected = {
    {0, ReturnType::FIRST_STRONGEST}, {1, ReturnType::FIRST_WEAK},     {2, ReturnType::FIRST_WEAK},
    {3, ReturnType::IDENTICAL},       {4, ReturnType::IDENTICAL},      {0, ReturnType::LAST_WEAK},
    {1, ReturnType::LAST_STRONGEST},  {2, ReturnType::LAST_STRONGEST}, {5, ReturnType::IDENTICAL}};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(point_at(cloud, i).channel, expected[i].first) << i;
    EXPECT_EQ(point_at(cloud, i).return_type, static_cast<uint8_t>(expected[i].second)) << i;
  }
  // block 0 and block 1 have the same azimuth: same position for the same channel
  EXPECT_NEAR(point_at(cloud, 0).distance, 2.0f, 1e-5);
  EXPECT_NEAR(point_at(cloud, 5).distance, 4.0f, 1e-5);
}

TEST(Vls128DualReturn, ReturnTypesAndSkippedDuplicates)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLS128, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vls128::Vls128Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  ASSERT_EQ(decoder.unpack(make_dual_packet(k_bank_1).bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());

  ASSERT_EQ(cloud->size(), 9u);
  const std::vector<std::pair<uint32_t, ReturnType>> expected = {
    {0, ReturnType::FIRST_STRONGEST}, {1, ReturnType::FIRST_WEAK},     {2, ReturnType::FIRST_WEAK},
    {3, ReturnType::IDENTICAL},       {4, ReturnType::IDENTICAL},      {0, ReturnType::LAST_WEAK},
    {1, ReturnType::LAST_STRONGEST},  {2, ReturnType::LAST_STRONGEST}, {5, ReturnType::IDENTICAL}};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(point_at(cloud, i).channel, expected[i].first) << i;
    EXPECT_EQ(point_at(cloud, i).return_type, static_cast<uint8_t>(expected[i].second)) << i;
  }
  EXPECT_NEAR(point_at(cloud, 0).distance, 4.0f, 1e-5);  // 0.004 m per unit
}

TEST(Vls128DualReturn, OnlyEightBlocksAreDecodedInDualMode)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLS128, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vls128::Vls128Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_dual, k_bank_1);
  packet.set_all_rotations(9000);
  for (int b = 0; b < 12; ++b) {
    packet.set_return(b, 0, 1000 + b * 100, 1);
  }
  // blocks 8..11 carry a bad header but must not be looked at in dual mode
  for (int b = 8; b < 12; ++b) {
    packet.set_block(b, 0x1234, 9000);
  }
  EXPECT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  // 4 pairs, the odd block of a pair is "identical" only if distances equal (they are not)
  EXPECT_EQ(std::get<0>(decoder.get_pointcloud())->size(), 8u);
}

TEST(Vlp16DualReturn, ReturnTypesAndSkippedDuplicates)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP16, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vlp16::Vlp16Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  ASSERT_EQ(decoder.unpack(make_dual_packet(k_bank_1).bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());

  ASSERT_EQ(cloud->size(), 9u);
  // Characterization of the current behaviour: the VLP-16 decoder classifies the NEARER return of
  // a pair as "last" and the farther one as "first" (`first = current > other`), which is the
  // opposite of the VLP-32 and VLS-128 decoders (`first = other >= current`). This looks like a
  // bug but is kept as is here.
  const std::vector<std::pair<uint32_t, ReturnType>> expected = {
    {0, ReturnType::LAST_STRONGEST}, {1, ReturnType::LAST_STRONGEST},  {2, ReturnType::LAST_WEAK},
    {3, ReturnType::IDENTICAL},      {4, ReturnType::IDENTICAL},       {0, ReturnType::FIRST_WEAK},
    {1, ReturnType::FIRST_WEAK},     {2, ReturnType::FIRST_STRONGEST}, {5, ReturnType::IDENTICAL}};
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_EQ(point_at(cloud, i).channel, expected[i].first) << i;
    EXPECT_EQ(point_at(cloud, i).return_type, static_cast<uint8_t>(expected[i].second)) << i;
  }
}

TEST(Vls128DualReturn, SecondBlockOfAPairUsesTheAzimuthOfTheFollowingPair)
{
  // Characterization (suspected bug): in dual return mode both blocks of a pair carry the same
  // azimuth, but the loop visits every block and takes the "current" azimuth of every block but
  // the first from the lookahead of the previous block, which skips two blocks ahead. The
  // second block of a pair therefore gets the azimuth of the next pair.
  auto sensor = make_sensor(SensorModel::VELODYNE_VLS128, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vls128::Vls128Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_dual, k_bank_1);
  packet.set_all_rotations(9000);
  packet.set_block(2, k_bank_1, 9500).set_block(3, k_bank_1, 9500);
  packet.set_block(4, k_bank_1, 10000).set_block(5, k_bank_1, 10000);
  packet.set_block(6, k_bank_1, 10500).set_block(7, k_bank_1, 10500);
  packet.set_return(0, 0, 500, 1).set_return(1, 0, 600, 2);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_NEAR(point_at(cloud, 0).azimuth, rad(90.0), 1e-5);
  EXPECT_NEAR(point_at(cloud, 1).azimuth, rad(95.0), 1e-5);  // expected 90 deg
}

// ---------------------------------------------------------------------------------------------
// VLP-16 specifics
// ---------------------------------------------------------------------------------------------

TEST(Vlp16Decoder, UnknownBlockHeaderSkipsTheRestOfThePacketButKeepsEarlierBlocks)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP16, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp16::Vlp16Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000);
  packet.set_return(0, 0, 1000, 1).set_return(1, 0, 1000, 2).set_return(2, 0, 1000, 3);
  packet.set_block(1, k_bank_2, 9000);  // lower bank is not valid for the VLP-16

  EXPECT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::INVALID_BLOCK_HEADER);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 1);
}

TEST(Vlp16Decoder, FiringsAndChannelsHaveDocumentedTimeAndAzimuthOffsets)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP16, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp16::Vlp16Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000);
  packet.set_block(1, k_bank_1, 9100);  // block 0 turns by 1 deg before block 1 starts
  // block 0: firing 0 channel 0 (index 0), firing 1 channel 0 (index 16)
  packet.set_return(0, 0, 1000, 1).set_return(0, 16, 1000, 2);
  // block 3: firing 1 channel 5 (index 21)
  packet.set_return(3, 21, 1000, 3);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 7.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 3u);

  // firing 1 happens 55.296 us of 110.592 us into the block: half of the 100 units of azimuth
  EXPECT_NEAR(point_at(cloud, 0).azimuth, rad(90.0), 1e-5);
  EXPECT_NEAR(point_at(cloud, 1).azimuth, rad(90.5), 1e-5);
  EXPECT_EQ(point_at(cloud, 0).time_stamp, 0u);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 55296.0, 2.0);
  // block 3, firing 1, channel 5: ((3 * 2 + 1) * 55.296 + 5 * 2.304) us
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 2).time_stamp), 398592.0, 2.0);
  // the last-but-one block has the same azimuth as the packet, so no shift
  EXPECT_NEAR(point_at(cloud, 2).azimuth, rad(90.0), 1e-5);
}

TEST(Vlp16Decoder, ChannelOffsetShiftsAzimuthWithinFiring)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP16, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp16::Vlp16Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_block(1, k_bank_1, 9400);
  packet.set_return(0, 8, 1000, 1);  // channel 8: 8 * 2.304 us = 18.432 us => 1/6 of 400 units
  ASSERT_EQ(decoder.unpack(packet.bytes(), 7.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_NEAR(point_at(cloud, 0).azimuth, rad(90.0 + 400.0 * 18.432 / 110.592 / 100.0), 2e-4);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 0).time_stamp), 18432.0, 2.0);
}

TEST(Vlp16Decoder, FovIsAlsoCheckedAfterTheTimingCorrectionOfTheAzimuth)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP16, ReturnMode::SINGLE_STRONGEST);
  sensor->cloud_min_angle = 0;
  sensor->cloud_max_angle = 90;
  const auto decoder_on_heap = std::make_unique<vlp16::Vlp16Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(8990).set_block(1, k_bank_1, 9190);
  packet.set_return(0, 0, 1000, 1);   // firing 0: 8990
  packet.set_return(0, 16, 1000, 2);  // firing 1: 8990 + 100 = 9090 > 9000
  ASSERT_EQ(decoder.unpack(packet.bytes(), 7.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 1);
}

TEST(Vlp16Decoder, DualModeTimingSharesTheFiringCycleOfBothReturns)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP16, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vlp16::Vlp16Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_dual);
  packet.set_all_rotations(9000);
  // block 2 and 3 are one pair: timing index is (2 - 0) + firing
  packet.set_return(2, 0, 1000, 1).set_return(3, 0, 1500, 2);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 3.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 0).time_stamp), 2 * 55296.0, 2.0);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 2 * 55296.0, 2.0);
}

// ---------------------------------------------------------------------------------------------
// VLP-32 specifics
// ---------------------------------------------------------------------------------------------

TEST(Vlp32Decoder, GetPointcloudNeverMovesPointsToOverflow)
{
  // Characterization (suspected bug): the VLP-16 and VLS-128 cut the points of the first quarter
  // turn after the scan phase from the scan when it is read. The VLP-32 computes
  // `2 * pi + azimuth - phase` without wrapping it into [0, 2 * pi), so with the usual phases the
  // value is never below pi / 2 and nothing is ever cut.
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  sensor->scan_phase = 0.0;
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet first(k_mode_strongest), second(k_mode_strongest), third(k_mode_strongest);
  first.set_all_rotations(30000).set_return(0, 0, 1000, 1);
  second.set_all_rotations(35000).set_return(0, 0, 1000, 2);
  third.set_all_rotations(100).set_return(0, 0, 1000, 3);  // 1 deg, belongs to the next scan
  decoder.unpack(first.bytes(), 10.00);
  decoder.unpack(second.bytes(), 10.01);
  decoder.unpack(third.bytes(), 10.02);
  ASSERT_TRUE(decoder.has_scanned());
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 3u);
  EXPECT_EQ(point_at(cloud, 2).intensity, 3);
}

TEST(Vlp32Decoder, GetPointcloudCutsPointsOnlyWhenPhaseIsAboveThreeQuarterTurns)
{
  // Characterization: with phase 300 deg the formula cuts points with azimuth < 30 deg.
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  sensor->scan_phase = 300.0;
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet kept(k_mode_strongest), cut(k_mode_strongest);
  kept.set_all_rotations(9000).set_return(0, 0, 1000, 1);
  cut.set_all_rotations(1000).set_return(0, 0, 1000, 2);
  decoder.unpack(kept.bytes(), 1.0);
  decoder.unpack(cut.bytes(), 1.01);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 1);
}

class Vlp32OverflowTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
    sensor->scan_phase = 300.0;  // points below 30 deg are cut, see the test above
    decoder_ = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  }

  void feed(uint16_t azimuth, uint8_t intensity, double seconds)
  {
    Packet packet(k_mode_strongest);
    packet.set_all_rotations(azimuth).set_return(0, 0, 1000, intensity);
    ASSERT_EQ(decoder_->unpack(packet.bytes(), seconds), PacketDecodeStatus::OK);
  }

  std::unique_ptr<vlp32::Vlp32Decoder> decoder_;
};

TEST_F(Vlp32OverflowTest, OverflowPointIsCarriedIntoTheNextScan)
{
  feed(28000, 1, 10.00);
  feed(1000, 2, 10.02);  // azimuth phased below the previous one: scan complete
  ASSERT_TRUE(decoder_->has_scanned());
  {
    const auto cloud = std::get<0>(decoder_->get_pointcloud());
    ASSERT_EQ(cloud->size(), 1u);
    EXPECT_EQ(point_at(cloud, 0).intensity, 1);
  }
  feed(5000, 3, 10.03);
  const auto [cloud, timestamp] = decoder_->get_pointcloud();
  EXPECT_NEAR(timestamp, 10.02, 1e-9);
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 2);
  EXPECT_EQ(point_at(cloud, 0).time_stamp, 0u);
  EXPECT_EQ(point_at(cloud, 1).intensity, 3);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 1e7, 5.0);
}

TEST_F(Vlp32OverflowTest, OverflowPointIsDroppedAfterAPacketGap)
{
  feed(28000, 1, 10.00);
  feed(1000, 2, 10.02);
  ASSERT_TRUE(decoder_->has_scanned());
  ASSERT_EQ(std::get<0>(decoder_->get_pointcloud())->size(), 1u);
  feed(5000, 3, 10.20);
  const auto [cloud, timestamp] = decoder_->get_pointcloud();
  EXPECT_NEAR(timestamp, 10.20, 1e-9);
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 3);
}

TEST(Vlp32Decoder, LowerBankLasersUseCalibrationIndicesFrom32)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000);
  packet.set_block(1, k_bank_2, 9000);
  packet.set_return(0, 4, 1000, 1).set_return(1, 4, 1000, 2);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(point_at(cloud, 0).channel, 4u);
  EXPECT_EQ(point_at(cloud, 1).channel, 36u);
}

TEST(Vlp32Decoder, UnknownBlockHeaderIsTreatedAsUpperBank)
{
  // Characterization: unlike the VLP-16 and VLS-128, the VLP-32 decoder never reports
  // INVALID_BLOCK_HEADER; any header other than the lower bank is decoded as upper bank.
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_block(0, 0x1234, 9000).set_return(0, 7, 1000, 1);
  EXPECT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).channel, 7u);
}

TEST(Vlp32Decoder, ChannelsAreTimedInPairsAndAzimuthInterpolated)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_block(1, k_bank_1, 9552);
  // block 0 channel 10 and 11 fire together, block 2 channel 10 is the third firing cycle
  packet.set_return(0, 10, 1000, 1).set_return(0, 11, 1000, 2).set_return(2, 10, 1000, 3);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 2.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 3u);
  // 5 * 2.304 us
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 0).time_stamp), 11520.0, 2.0);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 11520.0, 2.0);
  // 2 * 55.296 us + 5 * 2.304 us
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 2).time_stamp), 122112.0, 2.0);
  // azimuth of channel j in block 0: 9000 + 552 * 2.304 / 55.296 * j; x/y use it
  const double az = rad(90.0 + 552.0 * 2.304 / 55.296 * 10.0 / 100.0);
  EXPECT_NEAR(point_at(cloud, 0).x, 2.0 * std::cos(az), 2e-3);
  EXPECT_NEAR(point_at(cloud, 0).y, -2.0 * std::sin(az), 2e-3);
}

TEST(Vlp32Decoder, DualModeTimingUsesOneFiringCyclePerPair)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::DUAL);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_dual);
  packet.set_all_rotations(9000).set_return(4, 0, 1000, 1).set_return(5, 0, 1500, 2);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 2.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 0).time_stamp), 2 * 55296.0, 2.0);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 2 * 55296.0, 2.0);
}

TEST(Vlp32Decoder, IntensityIsClampedToCalibratedRange)
{
  auto calibration = make_calibration();
  calibration->velodyne_calibration.laser_corrections[1].min_intensity = 20;
  calibration->velodyne_calibration.laser_corrections[2].max_intensity = 100;
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, calibration);
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000);
  packet.set_return(0, 0, 1000, 55).set_return(0, 1, 1000, 5).set_return(0, 2, 1000, 250);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 2.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 3u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 55);
  EXPECT_EQ(point_at(cloud, 1).intensity, 20);
  EXPECT_EQ(point_at(cloud, 2).intensity, 100);
}

TEST(Vlp32Decoder, FocalCorrectionAdjustsIntensity)
{
  auto calibration = make_calibration();
  auto & laser = calibration->velodyne_calibration.laser_corrections[0];
  laser.focal_distance = 0.f;
  laser.focal_slope = 0.5f;
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, calibration);
  Packet packet(k_mode_strongest);
  // raw 65535 (130 m is out of range) -> use a range filter that accepts it
  sensor->max_range = 200.0;
  const auto far_decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, calibration);
  auto & far_decoder = *far_decoder_on_heap;
  packet.set_all_rotations(9000).set_return(0, 0, 65535, 10);
  ASSERT_EQ(far_decoder.unpack(packet.bytes(), 2.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(far_decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  // focal_offset = 256 * (1 - 0/13100)^2 = 256; sqr = (1 - 65535/65535)^2 = 0
  // intensity = 10 + 0.5 * |256 - 0| = 138
  EXPECT_EQ(point_at(cloud, 0).intensity, 138);
}

TEST(Vlp32Decoder, TwoPointCorrectionAdjustsXAndYDistanceSeparately)
{
  auto calibration = make_calibration();
  auto & laser = calibration->velodyne_calibration.laser_corrections[0];
  laser.two_pt_correction_available = true;
  laser.dist_correction = 0.f;
  laser.dist_correction_x = 0.2f;
  laser.dist_correction_y = 0.1f;
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, calibration);
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_return(0, 0, 2500, 1);  // 5.0 m at azimuth 90 deg
  ASSERT_EQ(decoder.unpack(packet.bytes(), 2.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  // xx = 5, yy ~ 0:
  //   corr_x = (0 - 0.2) * (5 - 2.4) / (25.04 - 2.4) + 0.2 - 0 = 0.17703
  //   corr_y = (0 - 0.1) * (0 - 1.93) / (25.04 - 1.93) + 0.1 - 0 = 0.10835
  // ROS x = distance_y * cos(az) ~ 0, ROS y = -distance_x * sin(az)
  EXPECT_NEAR(point_at(cloud, 0).x, 0.0, 1e-3);
  EXPECT_NEAR(point_at(cloud, 0).y, -5.17703, 1e-3);
  EXPECT_NEAR(point_at(cloud, 0).z, 0.0, 1e-3);
}

TEST(Vlp32Decoder, HorizontalAndVerticalOffsetsMoveThePoint)
{
  auto calibration = make_calibration();
  auto & laser = calibration->velodyne_calibration.laser_corrections[0];
  laser.horiz_offset_correction = 0.1f;
  laser.vert_offset_correction = 0.2f;
  auto sensor = make_sensor(SensorModel::VELODYNE_VLP32, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vlp32::Vlp32Decoder>(sensor, calibration);
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_return(0, 0, 2500, 1);  // 5 m, azimuth 90 deg, flat
  ASSERT_EQ(decoder.unpack(packet.bytes(), 2.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  // sin(az) = 1, cos(az) = 0, sin_vert = 0, cos_vert = 1:
  //   x_velodyne = 5 * 1 - 0.1 * 0 = 5, y_velodyne = 5 * 0 + 0.1 * 1 = 0.1, z = 0.2
  EXPECT_NEAR(point_at(cloud, 0).x, 0.1, 1e-4);
  EXPECT_NEAR(point_at(cloud, 0).y, -5.0, 1e-4);
  EXPECT_NEAR(point_at(cloud, 0).z, 0.2, 1e-4);
}

// ---------------------------------------------------------------------------------------------
// VLS-128 specifics
// ---------------------------------------------------------------------------------------------

TEST(Vls128Decoder, BanksSelectLaserIndexAndTiming)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLS128, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vls128::Vls128Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000);
  packet.set_block(0, k_bank_1, 9000)
    .set_block(1, k_bank_2, 9000)
    .set_block(2, k_bank_3, 9000)
    .set_block(3, k_bank_4, 9000);
  for (int b = 0; b < 4; ++b) {
    packet.set_return(b, 0, 500, static_cast<uint8_t>(b + 1));
  }
  // block 4 is the second firing sequence, 53.3 us after the first, minus a 8.7 us offset
  packet.set_return(4, 0, 500, 9);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 5u);
  EXPECT_EQ(point_at(cloud, 0).channel, 0u);
  EXPECT_EQ(point_at(cloud, 1).channel, 32u);
  EXPECT_EQ(point_at(cloud, 2).channel, 64u);
  EXPECT_EQ(point_at(cloud, 3).channel, 96u);
  EXPECT_EQ(point_at(cloud, 4).channel, 0u);
  // the first sequence is before the packet time (negative offsets are clamped to 0),
  // laser 0 of block 4: 53.3 - 8.7 us
  EXPECT_EQ(point_at(cloud, 0).time_stamp, 0u);
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 4).time_stamp), 44600.0, 2.0);
  // lasers 64 and above are in the second half of the firing sequence: laser 64 => group 8 + 1
  // 2.665 us * 9 - 8.7 us is positive: 15.285 us
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 2).time_stamp), 15285.0, 2.0);
  // laser 32 => group 4: 2.665 * 4 - 8.7 = 1.96 us
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 1).time_stamp), 1960.0, 2.0);
  // laser 96 => group 12 + 1: 2.665 * 13 - 8.7 = 25.945 us
  EXPECT_NEAR(static_cast<double>(point_at(cloud, 3).time_stamp), 25945.0, 2.0);
}

TEST(Vls128Decoder, UnknownBlockHeaderSkipsTheRestOfThePacket)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLS128, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vls128::Vls128Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000);
  packet.set_return(0, 0, 500, 1).set_return(1, 0, 500, 2).set_return(2, 0, 500, 3);
  packet.set_block(1, 0x1234, 9000);
  EXPECT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::INVALID_BLOCK_HEADER);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 1);
}

TEST(Vls128Decoder, LaserFiringOrderShiftsAzimuth)
{
  auto sensor = make_sensor(SensorModel::VELODYNE_VLS128, ReturnMode::SINGLE_STRONGEST);
  const auto decoder_on_heap = std::make_unique<vls128::Vls128Decoder>(sensor, make_calibration());
  auto & decoder = *decoder_on_heap;
  Packet packet(k_mode_strongest);
  packet.set_all_rotations(9000).set_block(1, k_bank_1, 9500);
  // laser 16 fires in group 2: offset (2.665 / 53.3) * (2 + 0) of the 500 units block step
  packet.set_return(0, 16, 500, 1);
  ASSERT_EQ(decoder.unpack(packet.bytes(), 1.0), PacketDecodeStatus::OK);
  const auto cloud = std::get<0>(decoder.get_pointcloud());
  ASSERT_EQ(cloud->size(), 1u);
  EXPECT_NEAR(point_at(cloud, 0).azimuth, rad(90.0 + 500.0 * 0.05 * 2.0 / 100.0), 2e-4);
}

// ---------------------------------------------------------------------------------------------
// VelodyneDriver
// ---------------------------------------------------------------------------------------------

class VelodyneDriverTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<RecordingLogger>();
    calibration_ = make_calibration();
  }

  VelodyneDriver make_driver(SensorModel model, ReturnMode mode = ReturnMode::SINGLE_STRONGEST)
  {
    auto sensor = make_sensor(model, mode);
    sensor->scan_phase = 0.0;
    return VelodyneDriver(sensor, calibration_, logger_);
  }

  std::shared_ptr<RecordingLogger> logger_;
  std::shared_ptr<VelodyneCalibrationConfiguration> calibration_;
};

TEST_F(VelodyneDriverTest, SupportedModelsGetADecoder)
{
  for (const auto model :
       {SensorModel::VELODYNE_VLP16, SensorModel::VELODYNE_VLP32, SensorModel::VELODYNE_VLS128,
        SensorModel::VELODYNE_HDL32, SensorModel::VELODYNE_HDL64}) {
    auto driver = make_driver(model);
    EXPECT_EQ(driver.get_status(), Status::OK) << static_cast<int>(model);
  }
}

TEST_F(VelodyneDriverTest, UnsupportedModelsAreInvalid)
{
  for (const auto model : {SensorModel::UNKNOWN, SensorModel::HESAI_PANDARXT32}) {
    auto driver = make_driver(model);
    EXPECT_EQ(driver.get_status(), Status::INVALID_SENSOR_MODEL) << static_cast<int>(model);
    Packet packet;
    const auto [cloud, timestamp] = driver.parse_cloud_packet(packet.bytes(), 1.0);
    EXPECT_EQ(cloud, nullptr);
    EXPECT_DOUBLE_EQ(timestamp, 0.0);
    ASSERT_EQ(logger_->errors.size(), 1u);
    EXPECT_EQ(logger_->errors[0], "Driver not OK.");
    logger_->errors.clear();
  }
}

TEST_F(VelodyneDriverTest, SetCalibrationConfigurationIsNotImplemented)
{
  auto driver = make_driver(SensorModel::VELODYNE_VLP16);
  CalibrationConfigurationBase calibration;
  calibration.calibration_file = "foo.yaml";
  try {
    driver.set_calibration_configuration(calibration);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(
      std::string(e.what()), "set_calibration_configuration. Not yet implemented (foo.yaml)");
  }
}

TEST_F(VelodyneDriverTest, PacketOfWrongSizeIsDroppedWithAnError)
{
  auto driver = make_driver(SensorModel::VELODYNE_VLP16);
  std::vector<uint8_t> bytes(1000, 0);
  const auto [cloud, timestamp] = driver.parse_cloud_packet(bytes, 1.0);
  EXPECT_EQ(cloud, nullptr);
  EXPECT_DOUBLE_EQ(timestamp, 0.0);
}

TEST_F(VelodyneDriverTest, CloudIsReturnedOnlyWhenTheScanIsComplete)
{
  auto driver = make_driver(SensorModel::VELODYNE_VLP16);
  auto packet_at = [](uint16_t azimuth, uint8_t intensity) {
    Packet packet(k_mode_strongest);
    packet.set_all_rotations(azimuth).set_return(0, 0, 1000, intensity);
    return packet;
  };

  EXPECT_EQ(std::get<0>(driver.parse_cloud_packet(packet_at(30000, 1).bytes(), 1.00)), nullptr);
  EXPECT_EQ(std::get<0>(driver.parse_cloud_packet(packet_at(35000, 2).bytes(), 1.01)), nullptr);
  const auto [cloud, timestamp] = driver.parse_cloud_packet(packet_at(100, 3).bytes(), 1.02);
  ASSERT_NE(cloud, nullptr);
  EXPECT_DOUBLE_EQ(timestamp, 1.00);
  ASSERT_EQ(cloud->size(), 2u);
  EXPECT_EQ(point_at(cloud, 0).intensity, 1);
  EXPECT_EQ(point_at(cloud, 1).intensity, 2);
}

TEST_F(VelodyneDriverTest, UnrecognizedBlockHeaderWarnsButStillCompletesTheScan)
{
  auto driver = make_driver(SensorModel::VELODYNE_VLP16);
  Packet first(k_mode_strongest), second(k_mode_strongest), third(k_mode_strongest);
  first.set_all_rotations(30000);
  second.set_all_rotations(35000);
  third.set_all_rotations(100);
  third.set_block(5, 0x1234, 100);
  driver.parse_cloud_packet(first.bytes(), 1.00);
  driver.parse_cloud_packet(second.bytes(), 1.01);
  EXPECT_TRUE(logger_->warnings.empty());
  const auto [cloud, timestamp] = driver.parse_cloud_packet(third.bytes(), 1.02);
  EXPECT_NE(cloud, nullptr);
  ASSERT_EQ(logger_->warnings.size(), 1u);
  EXPECT_EQ(logger_->warnings[0], "Unrecognized block header, skipping the rest of the packet.");
}

TEST_F(VelodyneDriverTest, HdlModelsUseTheVlp32Decoder)
{
  // The VLP-32 decoder accepts the lower bank (calibration indices 32..63), the VLP-16 does not.
  for (const auto model : {SensorModel::VELODYNE_HDL32, SensorModel::VELODYNE_HDL64}) {
    auto driver = make_driver(model);
    Packet a(k_mode_strongest), b(k_mode_strongest), c(k_mode_strongest);
    a.set_all_rotations(30000).set_block(0, k_bank_2, 30000).set_return(0, 0, 1000, 1);
    b.set_all_rotations(35000);
    c.set_all_rotations(100);
    driver.parse_cloud_packet(a.bytes(), 1.00);
    driver.parse_cloud_packet(b.bytes(), 1.01);
    const auto [cloud, timestamp] = driver.parse_cloud_packet(c.bytes(), 1.02);
    ASSERT_NE(cloud, nullptr);
    ASSERT_EQ(cloud->size(), 1u);
    EXPECT_EQ(point_at(cloud, 0).channel, 32u);
  }
}

}  // namespace nebula::drivers

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

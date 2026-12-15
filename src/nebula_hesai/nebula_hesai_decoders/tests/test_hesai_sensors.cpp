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

#include "nebula_hesai_decoders/decoders/angle_corrector_correction_based.hpp"
#include "nebula_hesai_decoders/decoders/functional_safety.hpp"
#include "nebula_hesai_decoders/decoders/hesai_packet.hpp"
#include "nebula_hesai_decoders/decoders/packet_loss_detector.hpp"
#include "nebula_hesai_decoders/decoders/pandar_128e4x.hpp"
#include "nebula_hesai_decoders/decoders/pandar_40.hpp"
#include "nebula_hesai_decoders/decoders/pandar_64.hpp"
#include "nebula_hesai_decoders/decoders/pandar_at128.hpp"
#include "nebula_hesai_decoders/decoders/pandar_qt128.hpp"
#include "nebula_hesai_decoders/decoders/pandar_qt64.hpp"
#include "nebula_hesai_decoders/decoders/pandar_xt16.hpp"
#include "nebula_hesai_decoders/decoders/pandar_xt32.hpp"
#include "nebula_hesai_decoders/decoders/pandar_xt32m.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace nebula::drivers
{

namespace rm = hesai_packet::return_mode;

namespace
{

template <typename SensorT>
using Unit = typename SensorT::packet_t::body_t::block_t::unit_t;

template <typename SensorT>
using UnitPtrs = std::vector<const Unit<SensorT> *>;

template <typename PacketT>
PacketT packet_with_return_mode(uint8_t return_mode)
{
  PacketT packet{};
  packet.tail.return_mode = return_mode;
  return packet;
}

}  // namespace

// ////////////////////////////////////////////////////////////////////////////
// hesai_packet.hpp
// ////////////////////////////////////////////////////////////////////////////

TEST(HesaiPacket, NumberOfReturnsPerReturnMode)
{
  EXPECT_EQ(hesai_packet::get_n_returns(rm::SINGLE_FIRST), 1);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::SINGLE_SECOND), 1);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::SINGLE_STRONGEST), 1);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::SINGLE_LAST), 1);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::DUAL_LAST_STRONGEST), 2);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::DUAL_FIRST_SECOND), 2);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::DUAL_FIRST_LAST), 2);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::DUAL_FIRST_STRONGEST), 2);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::DUAL_STRONGEST_SECONDSTRONGEST), 2);
  EXPECT_EQ(hesai_packet::get_n_returns(rm::TRIPLE_FIRST_LAST_STRONGEST), 3);
}

TEST(HesaiPacket, UnknownReturnModesThrow)
{
  for (const uint8_t invalid : {0x00, 0x32, 0x35, 0x36, 0x3f, 0xff}) {
    SCOPED_TRACE(static_cast<int>(invalid));
    EXPECT_THROW((void)hesai_packet::get_n_returns(invalid), std::runtime_error);
  }

  try {
    (void)hesai_packet::get_n_returns(0x00);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Unknown return mode");
  }
}

TEST(HesaiPacket, DateTimeIsConvertedToSecondsSinceEpoch)
{
  // 2025-01-02 03:04:05 UTC. `year` is relative to 1900 for DateTime<1900>
  const hesai_packet::DateTime<1900> date_time{125, 1, 2, 3, 4, 5};
  EXPECT_EQ(date_time.get_seconds(), 1735787045U);

  // 2024-02-29 23:59:59 UTC (leap day)
  const hesai_packet::DateTime<1900> leap_day{124, 2, 29, 23, 59, 59};
  EXPECT_EQ(leap_day.get_seconds(), 1709251199U);

  // With a year offset of 2000, the raw year is relative to the year 2000 (25 -> 2025)
  const hesai_packet::DateTime<2000> offset_2000{25, 1, 2, 3, 4, 5};
  EXPECT_EQ(offset_2000.get_seconds(), 1735787045U);
}

TEST(HesaiPacket, SecondsSinceEpochIsBigEndian)
{
  hesai_packet::SecondsSinceEpoch time{};
  EXPECT_EQ(time.get_seconds(), 0U);

  time.seconds[0] = 0x01;
  time.seconds[1] = 0x02;
  time.seconds[2] = 0x03;
  time.seconds[3] = 0x04;
  time.seconds[4] = 0x05;
  EXPECT_EQ(time.get_seconds(), 0x0102030405ULL);
}

TEST(HesaiPacket, FineAzimuthBlockCombinesCoarseAndFineAzimuth)
{
  hesai_packet::FineAzimuthBlock<hesai_packet::Unit4B, 1> block{};
  block.azimuth = 0x1234;
  block.fine_azimuth = 0x56;
  EXPECT_EQ(block.get_azimuth(), 0x123456U);
}

TEST(HesaiPacket, SobBlockAzimuth)
{
  hesai_packet::SOBBlock<hesai_packet::Unit3B, 1> block{};
  block.sob = 0xFFEE;
  block.azimuth = 4321;
  EXPECT_EQ(block.get_azimuth(), 4321U);
}

TEST(HesaiPacket, TimestampCombinesSecondsAndMicroseconds)
{
  auto packet = packet_with_return_mode<hesai_packet::PacketQT128C2X>(rm::SINGLE_FIRST);
  packet.tail.date_time = {125, 1, 2, 3, 4, 5};
  packet.tail.timestamp = 123456;  // us
  EXPECT_EQ(hesai_packet::get_timestamp_ns(packet), 1735787045ULL * 1'000'000'000ULL + 123456000);
}

TEST(HesaiPacket, TimestampOfAt128UsesSecondsSinceEpoch)
{
  hesai_packet::PacketAT128E2X packet{};
  packet.tail.date_time.seconds[4] = 10;
  packet.tail.timestamp = 7;
  EXPECT_EQ(hesai_packet::get_timestamp_ns(packet), 10'000'007'000ULL);
}

TEST(HesaiPacket, DistanceUnitIsGivenInMillimeters)
{
  hesai_packet::PacketQT128C2X packet{};
  packet.header.dis_unit = 4;
  EXPECT_DOUBLE_EQ(hesai_packet::get_dis_unit(packet), 0.004);

  hesai_packet::Packet64 packet64{};
  packet64.header.dis_unit = 5;
  EXPECT_DOUBLE_EQ(hesai_packet::get_dis_unit(packet64), 0.005);
}

TEST(HesaiPacket, PacketTraits)
{
  static_assert(hesai_packet::HasFunctionalSafety<hesai_packet::PacketQT128C2X>::value);
  static_assert(hesai_packet::HasFunctionalSafety<hesai_packet::Packet128E4X>::value);
  static_assert(!hesai_packet::HasFunctionalSafety<hesai_packet::PacketXT32>::value);
  static_assert(hesai_packet::HasPacketLossDetection<hesai_packet::PacketQT128C2X>::value);
  static_assert(hesai_packet::HasPacketLossDetection<hesai_packet::Packet128E4X>::value);
  // Characterization: the UDP sequence is not part of the packet struct of these sensors (it is
  // commented out or placed after the tail), so no packet loss detector can be created for them,
  // even though `supports_packet_loss_detection()` returns true for the AT128, 64 and 40.
  static_assert(!hesai_packet::HasPacketLossDetection<hesai_packet::Packet64>::value);
  static_assert(!hesai_packet::HasPacketLossDetection<hesai_packet::PacketXT32>::value);
  static_assert(!hesai_packet::HasPacketLossDetection<hesai_packet::PacketAT128E2X>::value);
}

// ////////////////////////////////////////////////////////////////////////////
// HesaiSensor::get_return_type (base class implementation)
// ////////////////////////////////////////////////////////////////////////////

class HesaiReturnTypeTest : public ::testing::Test
{
protected:
  using Sensor = PandarQT128;
  using U = Unit<Sensor>;

  ReturnType type(rm::ReturnMode mode, unsigned int idx, const std::vector<U> & units)
  {
    UnitPtrs<Sensor> ptrs;
    for (const auto & u : units) {
      ptrs.push_back(&u);
    }
    return sensor_.get_return_type(mode, idx, ptrs);
  }

  Sensor sensor_;
};

TEST_F(HesaiReturnTypeTest, SingleReturnModes)
{
  const std::vector<U> units{{1000, 10, 0}};
  EXPECT_EQ(type(rm::SINGLE_FIRST, 0, units), ReturnType::FIRST);
  EXPECT_EQ(type(rm::SINGLE_SECOND, 0, units), ReturnType::SECOND);
  EXPECT_EQ(type(rm::SINGLE_STRONGEST, 0, units), ReturnType::STRONGEST);
  EXPECT_EQ(type(rm::SINGLE_LAST, 0, units), ReturnType::LAST);
}

TEST_F(HesaiReturnTypeTest, DualLastStrongest)
{
  // Block 0 is the last return, block 1 the strongest return
  const std::vector<U> strongest_is_second{{1000, 10, 0}, {500, 90, 0}};
  EXPECT_EQ(type(rm::DUAL_LAST_STRONGEST, 0, strongest_is_second), ReturnType::LAST);
  EXPECT_EQ(type(rm::DUAL_LAST_STRONGEST, 1, strongest_is_second), ReturnType::STRONGEST);

  // If the last return is also the strongest, it is reported as such and the other one is the
  // second strongest
  const std::vector<U> last_is_strongest{{1000, 90, 0}, {500, 10, 0}};
  EXPECT_EQ(type(rm::DUAL_LAST_STRONGEST, 0, last_is_strongest), ReturnType::LAST_STRONGEST);
  EXPECT_EQ(type(rm::DUAL_LAST_STRONGEST, 1, last_is_strongest), ReturnType::SECONDSTRONGEST);
}

TEST_F(HesaiReturnTypeTest, DualFirstStrongest)
{
  const std::vector<U> strongest_is_second{{500, 10, 0}, {1000, 90, 0}};
  EXPECT_EQ(type(rm::DUAL_FIRST_STRONGEST, 0, strongest_is_second), ReturnType::FIRST);
  EXPECT_EQ(type(rm::DUAL_FIRST_STRONGEST, 1, strongest_is_second), ReturnType::STRONGEST);

  const std::vector<U> first_is_strongest{{500, 90, 0}, {1000, 10, 0}};
  EXPECT_EQ(type(rm::DUAL_FIRST_STRONGEST, 0, first_is_strongest), ReturnType::FIRST_STRONGEST);
  EXPECT_EQ(type(rm::DUAL_FIRST_STRONGEST, 1, first_is_strongest), ReturnType::SECONDSTRONGEST);
}

TEST_F(HesaiReturnTypeTest, StrongestComparisonIsNotStrictForEqualReflectivity)
{
  // Characterization: if two different returns have equal reflectivity, `is_strongest_return` is
  // true for both of them, so both are reported as (first/last) strongest.
  const std::vector<U> equal_reflectivity{{500, 50, 0}, {1000, 50, 0}};
  EXPECT_EQ(type(rm::DUAL_LAST_STRONGEST, 0, equal_reflectivity), ReturnType::LAST_STRONGEST);
  EXPECT_EQ(type(rm::DUAL_LAST_STRONGEST, 1, equal_reflectivity), ReturnType::STRONGEST);
}

TEST_F(HesaiReturnTypeTest, OtherDualModes)
{
  const std::vector<U> units{{500, 10, 0}, {1000, 90, 0}};
  EXPECT_EQ(type(rm::DUAL_FIRST_SECOND, 0, units), ReturnType::FIRST);
  EXPECT_EQ(type(rm::DUAL_FIRST_SECOND, 1, units), ReturnType::SECOND);
  EXPECT_EQ(type(rm::DUAL_FIRST_LAST, 0, units), ReturnType::FIRST);
  EXPECT_EQ(type(rm::DUAL_FIRST_LAST, 1, units), ReturnType::LAST);
  EXPECT_EQ(type(rm::DUAL_STRONGEST_SECONDSTRONGEST, 0, units), ReturnType::STRONGEST);
  EXPECT_EQ(type(rm::DUAL_STRONGEST_SECONDSTRONGEST, 1, units), ReturnType::SECONDSTRONGEST);
}

TEST_F(HesaiReturnTypeTest, TripleReturn)
{
  const std::vector<U> units{{500, 10, 0}, {1000, 20, 0}, {700, 90, 0}};
  EXPECT_EQ(type(rm::TRIPLE_FIRST_LAST_STRONGEST, 0, units), ReturnType::FIRST);
  EXPECT_EQ(type(rm::TRIPLE_FIRST_LAST_STRONGEST, 1, units), ReturnType::LAST);
  EXPECT_EQ(type(rm::TRIPLE_FIRST_LAST_STRONGEST, 2, units), ReturnType::STRONGEST);

  // A fourth return does not exist in this mode
  const std::vector<U> four_units{{500, 10, 0}, {1000, 20, 0}, {700, 90, 0}, {800, 5, 0}};
  EXPECT_EQ(type(rm::TRIPLE_FIRST_LAST_STRONGEST, 3, four_units), ReturnType::UNKNOWN);
}

TEST_F(HesaiReturnTypeTest, DuplicatesAreIdenticalInEveryMode)
{
  const std::vector<U> units{{500, 10, 0}, {500, 10, 0}};
  for (const auto mode :
       {rm::SINGLE_FIRST, rm::DUAL_LAST_STRONGEST, rm::DUAL_FIRST_LAST, rm::DUAL_FIRST_STRONGEST}) {
    EXPECT_EQ(type(mode, 0, units), ReturnType::IDENTICAL);
    EXPECT_EQ(type(mode, 1, units), ReturnType::IDENTICAL);
  }

  // Only exactly equal distance and reflectivity count as identical
  const std::vector<U> same_distance_other_intensity{{500, 10, 0}, {500, 11, 0}};
  EXPECT_NE(type(rm::DUAL_FIRST_LAST, 0, same_distance_other_intensity), ReturnType::IDENTICAL);
  const std::vector<U> same_intensity_other_distance{{500, 10, 0}, {501, 10, 0}};
  EXPECT_NE(type(rm::DUAL_FIRST_LAST, 0, same_intensity_other_distance), ReturnType::IDENTICAL);
}

TEST_F(HesaiReturnTypeTest, UnknownReturnModeIsUnknown)
{
  const std::vector<U> units{{500, 10, 0}};
  EXPECT_EQ(type(static_cast<rm::ReturnMode>(0x00), 0, units), ReturnType::UNKNOWN);
  EXPECT_EQ(type(static_cast<rm::ReturnMode>(0xFF), 0, units), ReturnType::UNKNOWN);
}

TEST_F(HesaiReturnTypeTest, DefaultsOfTheBaseClass)
{
  // The default blockage type is UNSURE for every distance and the default dither transform is x+y
  EXPECT_EQ(sensor_.get_blockage_type(0), point_filters::BlockageState::UNSURE);
  EXPECT_EQ(sensor_.get_blockage_type(1), point_filters::BlockageState::UNSURE);
  EXPECT_EQ(sensor_.get_blockage_type(65535), point_filters::BlockageState::UNSURE);

  const auto transform = sensor_.get_dither_transform();
  EXPECT_EQ(transform(0, 0), 0U);
  EXPECT_EQ(transform(3, 5), 8U);
}

// ////////////////////////////////////////////////////////////////////////////
// Per-sensor timing and return type quirks
// ////////////////////////////////////////////////////////////////////////////

TEST(PandarQT128, PointTimeOffsetInSingleReturnMode)
{
  PandarQT128 sensor;
  const auto packet = packet_with_return_mode<PandarQT128::packet_t>(rm::SINGLE_FIRST);

  // Block 0: 9000 + 111110 = 120110 ns, block 1: 9000 ns.
  // Even blocks use the first firing sequence ("loop1"), odd blocks the second one ("loop2").
  // Channels 0-31 do not fire in loop1, channels 32-63 do not fire in loop2.
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), 120110 + 0);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 32, packet), 120110 + 27656);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 127, packet), 120110 + 48120);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 0, packet), 9000 + 2312);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 32, packet), 9000 + 0);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 127, packet), 9000 + 48976);
}

TEST(PandarQT128, PointTimeOffsetInDualReturnMode)
{
  PandarQT128 sensor;
  auto packet = packet_with_return_mode<PandarQT128::packet_t>(rm::DUAL_LAST_STRONGEST);

  // Block 0: 9000 + 111110 / 2 = 64555 ns, block 1: 9000 ns
  // The firing sequence is selected by the mode flag, both blocks use the same one
  packet.tail.mode_flag = 0x01;
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 32, packet), 64555 + 27656);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 32, packet), 9000 + 27656);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 0, packet), 9000 + 0);

  packet.tail.mode_flag = 0x00;
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), 64555 + 2312);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 32, packet), 9000 + 0);

  // Only bit 0 of the mode flag selects the sequence
  packet.tail.mode_flag = 0xFE;
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), 64555 + 2312);
  packet.tail.mode_flag = 0xFF;
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), 64555 + 0);
}

TEST(PandarQT128, EarliestPointTimeOffset)
{
  PandarQT128 sensor;
  auto single = packet_with_return_mode<PandarQT128::packet_t>(rm::SINGLE_LAST);
  // Only the start block is considered in single return mode. Channel 0 has no delay in loop1
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(0, single), 120110);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(1, single), 9000);

  auto dual = packet_with_return_mode<PandarQT128::packet_t>(rm::DUAL_FIRST_LAST);
  // Both blocks of the return group are considered, the second one is earlier
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(0, dual), 9000);
}

TEST(PandarQT128, SensorLimits)
{
  EXPECT_FLOAT_EQ(PandarQT128::min_range, 0.05f);
  EXPECT_FLOAT_EQ(PandarQT128::max_range, 50.f);
  EXPECT_EQ(PandarQT128::fov_mdeg.elevation.start, -52'630);
  EXPECT_EQ(PandarQT128::fov_mdeg.elevation.end, 52'630);
}

TEST(PandarQT128, FunctionalSafetySeverityPerLidarState)
{
  using FS = hesai_packet::FunctionalSafetyQT128C2X;
  const struct
  {
    uint8_t state;
    FunctionalSafetySeverity severity;
  } cases[] = {
    {0, FunctionalSafetySeverity::OK},    {1, FunctionalSafetySeverity::OK},
    {2, FunctionalSafetySeverity::OK},    {3, FunctionalSafetySeverity::WARNING},
    {4, FunctionalSafetySeverity::ERROR}, {5, FunctionalSafetySeverity::ERROR},
    {7, FunctionalSafetySeverity::ERROR},
  };
  for (const auto & c : cases) {
    FS fs{};
    fs.bitfield1 = static_cast<uint8_t>(c.state << 5);
    EXPECT_EQ(fs.severity(), c.severity) << "state " << static_cast<int>(c.state);
  }
}

TEST(PandarQT128, FunctionalSafetyEqualityIgnoresReservedFieldsAndCrc)
{
  using FS = hesai_packet::FunctionalSafetyQT128C2X;
  FS a{};
  FS b{};
  EXPECT_TRUE(a == b);
  EXPECT_FALSE(a != b);

  b.crc_fs = 0xDEADBEEF;
  b.fs_version = 3;
  b.reserved1[0] = 9;
  EXPECT_TRUE(a == b);

  b = a;
  b.fault_code = 1;
  EXPECT_TRUE(a != b);
  b = a;
  b.bitfield1 = 1;  // rolling counter
  EXPECT_TRUE(a != b);
  b = a;
  b.bitfield1 = 1 << 3;  // fault code type
  EXPECT_TRUE(a != b);
  b = a;
  b.bitfield1 = 1 << 5;  // lidar state
  EXPECT_TRUE(a != b);
  b = a;
  b.bitfield2 = 1 << 4;  // total fault code number
  EXPECT_TRUE(a != b);
  b = a;
  b.bitfield2 = 1;  // fault code id is not part of the comparison
  EXPECT_TRUE(a == b);
}

TEST(Pandar128E4X, PointTimeOffsetInStandardMode)
{
  Pandar128E4X sensor;
  auto packet = packet_with_return_mode<Pandar128E4X::packet_t>(rm::SINGLE_FIRST);
  packet.tail.operational_state = 1;  // STANDARD

  // Single return: block 0 is 2 * 27778 ns earlier than block 1
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), -55556 + 43346 + 49758);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 0, packet), 0 + 43346 + 49758);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 7, packet), 43346 + 2378);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 127, packet), 43346 + 30156);

  // Dual return: both blocks fire at the same time
  packet.tail.return_mode = rm::DUAL_LAST_STRONGEST;
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), 43346 + 49758);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 0, packet), 43346 + 49758);
}

TEST(Pandar128E4X, PointTimeOffsetInHighResolutionMode)
{
  Pandar128E4X sensor;
  auto packet = packet_with_return_mode<Pandar128E4X::packet_t>(rm::DUAL_LAST_STRONGEST);
  packet.tail.operational_state = 0;  // HIGH_RESOLUTION

  // Azimuth state of block 0 is in bits 15..14, the one of block 1 in bits 13..12
  packet.tail.azimuth_state = 0x4000;
  ASSERT_EQ(packet.tail.get_azimuth_state(0), 1);
  ASSERT_EQ(packet.tail.get_azimuth_state(1), 0);

  // Azimuth state 0 uses the "as0" table, any other state the "as1" table
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, packet), 43346 + 21980);  // as1[0]
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 0, packet), 43346 + (-1));   // as0[0]
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 4, packet), 43346 + 21980);  // as0[4]
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 4, packet), 43346 + (-1));   // as1[4]
  EXPECT_EQ(
    sensor.get_packet_relative_point_time_offset(0, 127, packet), 43346 + (-1));  // as1[127]
  EXPECT_EQ(
    sensor.get_packet_relative_point_time_offset(1, 127, packet), 43346 + 2378);  // as0[127]

  packet.tail.azimuth_state = 0x1000;
  EXPECT_EQ(packet.tail.get_azimuth_state(1), 1);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 0, packet), 43346 + 21980);
}

TEST(Pandar128E4X, ReturnTypesAreFlippedForFirstLast)
{
  Pandar128E4X sensor;
  using U = Unit<Pandar128E4X>;
  const U a{500, 10};
  const U b{1000, 20};
  const UnitPtrs<Pandar128E4X> units{&a, &b};

  // This sensor stores the last return first, so FIRST/LAST are swapped
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 0, units), ReturnType::LAST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 1, units), ReturnType::FIRST);

  // Other modes are unchanged
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_SECOND, 0, units), ReturnType::FIRST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_LAST_STRONGEST, 1, units), ReturnType::STRONGEST);

  // Identical returns are not flipped
  const U c{500, 10};
  const UnitPtrs<Pandar128E4X> same{&a, &c};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 0, same), ReturnType::IDENTICAL);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 1, same), ReturnType::IDENTICAL);
}

TEST(Pandar128E4X, BlockageTypeOfRawDistance)
{
  Pandar128E4X sensor;
  using point_filters::BlockageState;
  // Raw distances 0..3 are placeholder codes: only "too close" proves a blockage
  EXPECT_EQ(sensor.get_blockage_type(0), BlockageState::UNSURE);
  EXPECT_EQ(sensor.get_blockage_type(1), BlockageState::BLOCKAGE);
  EXPECT_EQ(sensor.get_blockage_type(2), BlockageState::UNSURE);
  EXPECT_EQ(sensor.get_blockage_type(3), BlockageState::UNSURE);
  // Everything else is a valid return
  EXPECT_EQ(sensor.get_blockage_type(4), BlockageState::NO_BLOCKAGE);
  EXPECT_EQ(sensor.get_blockage_type(1000), BlockageState::NO_BLOCKAGE);
  EXPECT_EQ(sensor.get_blockage_type(65535), BlockageState::NO_BLOCKAGE);
}

TEST(Pandar128E4X, DitherTransformQuantizesToTwoBlocksByFourChannels)
{
  Pandar128E4X sensor;
  const auto transform = sensor.get_dither_transform();

  // x is quantized to multiples of 2, y to multiples of 4, plus the offset within the channel pair
  EXPECT_EQ(transform(0, 0), 0U);
  EXPECT_EQ(transform(1, 0), 0U);
  EXPECT_EQ(transform(2, 0), 2U);
  EXPECT_EQ(transform(3, 0), 2U);
  EXPECT_EQ(transform(0, 1), 1U);
  EXPECT_EQ(transform(0, 2), 0U);  // quantized y = 0, channel 2 is the start of a pair
  EXPECT_EQ(transform(0, 3), 1U);
  EXPECT_EQ(transform(0, 4), 4U);
  EXPECT_EQ(transform(0, 5), 5U);
  EXPECT_EQ(transform(5, 7), 4U + 4U + 1U);
  EXPECT_EQ(transform(10, 10), 10U + 8U + 0U);
}

TEST(Pandar128E4X, FunctionalSafetySeverityPerLidarState)
{
  using FS = hesai_packet::FunctionalSafety128E4X;
  const FunctionalSafetySeverity expected[] = {
    FunctionalSafetySeverity::OK,      FunctionalSafetySeverity::OK,
    FunctionalSafetySeverity::OK,      FunctionalSafetySeverity::WARNING,
    FunctionalSafetySeverity::WARNING, FunctionalSafetySeverity::WARNING,
    FunctionalSafetySeverity::ERROR,   FunctionalSafetySeverity::ERROR};
  for (uint8_t state = 0; state < 8; ++state) {
    FS fs{};
    fs.bitfield1 = static_cast<uint8_t>(state << 5);
    EXPECT_EQ(fs.severity(), expected[state]) << "state " << static_cast<int>(state);
  }
}

TEST(Pandar128E4X, FunctionalSafetyEquality)
{
  using FS = hesai_packet::FunctionalSafety128E4X;
  FS a{};
  FS b{};
  EXPECT_TRUE(a == b);
  b.crc_fs = 5;
  EXPECT_TRUE(a == b);
  b.fault_code = 5;
  EXPECT_TRUE(a != b);
}

TEST(PandarAT128, PointTimeOffset)
{
  PandarAT128 sensor;
  auto single = packet_with_return_mode<PandarAT128::packet_t>(rm::SINGLE_LAST);
  // Single return: -9249 - 41666 * (2 - block)
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, single), -9249 - 83332 + 0);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 2, single), -9249 - 41666 + 8240);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 127, single), -9249 - 41666 + 8264);

  // Dual return: both blocks share the same offset
  auto dual = packet_with_return_mode<PandarAT128::packet_t>(rm::DUAL_LAST_STRONGEST);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 2, dual), -9249 - 41666 + 8240);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 2, dual), -9249 - 41666 + 8240);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(1, 31, dual), -9249 - 41666 + 848);
}

TEST(PandarAT128, ReturnTypesUseTheBaseClassOrder)
{
  PandarAT128 sensor;
  using U = Unit<PandarAT128>;
  const U first{500, 10, 0};
  const U strongest{1000, 90, 0};
  const UnitPtrs<PandarAT128> units{&first, &strongest};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_STRONGEST, 0, units), ReturnType::FIRST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_STRONGEST, 1, units), ReturnType::STRONGEST);
}

TEST(PandarAT128P, RangesAreWiderThanThoseOfTheAt128)
{
  EXPECT_FLOAT_EQ(PandarAT128::min_range, 1.f);
  EXPECT_FLOAT_EQ(PandarAT128::max_range, 180.f);
  EXPECT_FLOAT_EQ(PandarAT128P::min_range, 0.5f);
  EXPECT_FLOAT_EQ(PandarAT128P::max_range, 260.f);
}

TEST(PandarAT128P, OtherReturnModesFallBackToTheAt128)
{
  PandarAT128P sensor;
  using U = Unit<PandarAT128P>;
  const U a{500, 10, 0};
  const U b{1000, 90, 0};
  const UnitPtrs<PandarAT128P> units{&a, &b};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_LAST_STRONGEST, 0, units), ReturnType::LAST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 1, units), ReturnType::LAST);
  EXPECT_EQ(
    sensor.get_return_type(rm::SINGLE_FIRST, 0, UnitPtrs<PandarAT128P>{&a}), ReturnType::FIRST);

  // The special handling only applies to dual returns. With a single unit, the base class decides
  const UnitPtrs<PandarAT128P> one_unit{&a};
  EXPECT_EQ(
    sensor.get_return_type(rm::DUAL_FIRST_STRONGEST, 0, one_unit), ReturnType::FIRST_STRONGEST);
}

TEST(PandarXT32, PointTimeOffset)
{
  PandarXT32 sensor;
  auto single = packet_with_return_mode<PandarXT32::packet_t>(rm::SINGLE_FIRST);
  // 5632 - 50000 * ((8 - block - 1) / n_returns) + 368 + 1512 * channel
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, single), 5632 - 350000 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(7, 0, single), 5632 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(7, 31, single), 5632 + 368 + 1512 * 31);

  auto dual = packet_with_return_mode<PandarXT32::packet_t>(rm::DUAL_LAST_STRONGEST);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, dual), 5632 - 150000 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(5, 0, dual), 5632 - 50000 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(6, 0, dual), 5632 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(7, 0, dual), 5632 + 368);
}

TEST(PandarXT32, EarliestPointTimeOffset)
{
  PandarXT32 sensor;
  auto single = packet_with_return_mode<PandarXT32::packet_t>(rm::SINGLE_FIRST);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(0, single), 5632 - 350000 + 368);
}

TEST(PandarXT32, ReturnTypesAreFlippedForFirstLast)
{
  PandarXT32 sensor;
  using U = Unit<PandarXT32>;
  const U a{500, 10, 0};
  const U b{1000, 20, 0};
  const UnitPtrs<PandarXT32> units{&a, &b};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 0, units), ReturnType::LAST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 1, units), ReturnType::FIRST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_SECOND, 0, units), ReturnType::FIRST);

  const U c{500, 10, 0};
  const UnitPtrs<PandarXT32> same{&a, &c};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 0, same), ReturnType::IDENTICAL);
}

TEST(PandarXT16, PointTimeOffsetAndReturnTypes)
{
  PandarXT16 sensor;
  auto single = packet_with_return_mode<PandarXT16::packet_t>(rm::SINGLE_FIRST);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, single), 5632 - 350000 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(7, 15, single), 5632 + 368 + 3024 * 15);

  auto dual = packet_with_return_mode<PandarXT16::packet_t>(rm::DUAL_FIRST_LAST);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(2, 1, dual), 5632 - 100000 + 368 + 3024);

  using U = Unit<PandarXT16>;
  const U a{500, 10, 0};
  const U b{1000, 20, 0};
  const UnitPtrs<PandarXT16> units{&a, &b};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 0, units), ReturnType::LAST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 1, units), ReturnType::FIRST);
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_LAST_STRONGEST, 1, units), ReturnType::STRONGEST);

  const U c{500, 10, 0};
  const UnitPtrs<PandarXT16> same{&a, &c};
  EXPECT_EQ(sensor.get_return_type(rm::DUAL_FIRST_LAST, 1, same), ReturnType::IDENTICAL);
}

TEST(PandarXT32M, PointTimeOffset)
{
  PandarXT32M sensor;
  auto single = packet_with_return_mode<PandarXT32M::packet_t>(rm::SINGLE_FIRST);
  // Channels 16-31 reuse the timing of channels 0-15
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, single), 5632 - 350000 + 368);
  EXPECT_EQ(
    sensor.get_packet_relative_point_time_offset(5, 15, single), 5632 - 100000 + 368 + 2888 * 15);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(7, 17, single), 5632 + 368 + 2888);

  auto dual = packet_with_return_mode<PandarXT32M::packet_t>(rm::DUAL_FIRST_SECOND);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, dual), 5632 - 150000 + 368);

  // Triple return: 6 blocks in groups of 3
  auto triple = packet_with_return_mode<PandarXT32M::packet_t>(rm::TRIPLE_FIRST_LAST_STRONGEST);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(0, 0, triple), 5632 - 50000 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(2, 0, triple), 5632 - 50000 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(3, 16, triple), 5632 + 368);
  EXPECT_EQ(sensor.get_packet_relative_point_time_offset(5, 31, triple), 5632 + 368 + 2888 * 15);
}

TEST(PandarXT32M, EarliestPointTimeOffsetOfTripleReturnConsidersThreeBlocks)
{
  PandarXT32M sensor;
  auto triple = packet_with_return_mode<PandarXT32M::packet_t>(rm::TRIPLE_FIRST_LAST_STRONGEST);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(0, triple), 5632 - 50000 + 368);
  EXPECT_EQ(sensor.get_earliest_point_time_offset_for_block(3, triple), 5632 + 368);
}

TEST(Pandar64And40, PointTimeOffsets)
{
  Pandar64 sensor64;
  auto packet64 = packet_with_return_mode<Pandar64::packet_t>(rm::SINGLE_FIRST);
  // -42580 - 55560 * ((6 - block - 1) / n_returns) + firing_time_offset[channel]
  EXPECT_EQ(sensor64.get_packet_relative_point_time_offset(5, 0, packet64), -42580 - 23180);
  EXPECT_EQ(
    sensor64.get_packet_relative_point_time_offset(0, 0, packet64), -42580 - 55560 * 5 - 23180);
}

// ////////////////////////////////////////////////////////////////////////////
// Packet loss detection
// ////////////////////////////////////////////////////////////////////////////

class PacketLossDetectorTest : public ::testing::Test
{
protected:
  using Packet = hesai_packet::PacketQT128C2X;

  void SetUp() override
  {
    detector_.set_lost_callback([this](uint64_t n_lost) { lost_.push_back(n_lost); });
  }

  void feed(uint32_t sequence)
  {
    Packet packet{};
    packet.tail.udp_sequence = sequence;
    detector_.update(packet);
  }

  PacketLossDetector<Packet> detector_;
  std::vector<uint64_t> lost_;
};

TEST_F(PacketLossDetectorTest, FirstPacketNeverReportsLoss)
{
  feed(12345);
  EXPECT_TRUE(lost_.empty());
}

TEST_F(PacketLossDetectorTest, ConsecutivePacketsReportNoLoss)
{
  feed(10);
  feed(11);
  feed(12);
  EXPECT_TRUE(lost_.empty());
}

TEST_F(PacketLossDetectorTest, GapsReportTheNumberOfMissingPackets)
{
  feed(10);
  feed(13);  // 11 and 12 missing
  ASSERT_EQ(lost_.size(), 1U);
  EXPECT_EQ(lost_[0], 2U);

  feed(14);  // the detector continues from the last packet it saw
  EXPECT_EQ(lost_.size(), 1U);

  feed(15 + 100);
  ASSERT_EQ(lost_.size(), 2U);
  EXPECT_EQ(lost_[1], 100U);
}

TEST_F(PacketLossDetectorTest, SequenceNumberWrapAroundIsNotALoss)
{
  feed(0xFFFFFFFFU);
  feed(0);
  EXPECT_TRUE(lost_.empty());

  feed(2);  // 1 missing
  ASSERT_EQ(lost_.size(), 1U);
  EXPECT_EQ(lost_[0], 1U);
}

TEST_F(PacketLossDetectorTest, ReorderedPacketsReportAHugeLossCount)
{
  // Characterization: a sequence number that goes backwards is not distinguished from a loss.
  // The difference is computed in 32 bit and wraps, so 4294967292 "lost" packets are reported.
  feed(10);
  feed(7);  // expected 11
  ASSERT_EQ(lost_.size(), 1U);
  EXPECT_EQ(lost_[0], 4294967292U);
}

TEST_F(PacketLossDetectorTest, WithoutCallbackLossIsIgnored)
{
  PacketLossDetector<Packet> detector;
  Packet packet{};
  packet.tail.udp_sequence = 1;
  detector.update(packet);
  packet.tail.udp_sequence = 50;
  EXPECT_NO_THROW(detector.update(packet));
}

TEST(PacketLossDetectorBase, DefaultImplementationsDoNothing)
{
  PacketLossDetectorTypedBase<hesai_packet::PacketQT128C2X> detector;
  bool called = false;
  detector.set_lost_callback([&called](uint64_t) { called = true; });
  hesai_packet::PacketQT128C2X packet{};
  detector.update(packet);
  packet.tail.udp_sequence = 1000;
  detector.update(packet);
  EXPECT_FALSE(called);
}

// ////////////////////////////////////////////////////////////////////////////
// Functional safety decoding
// ////////////////////////////////////////////////////////////////////////////

TEST(FunctionalSafetySeverityStream, PrintsNames)
{
  std::ostringstream ss;
  ss << FunctionalSafetySeverity::OK << "," << FunctionalSafetySeverity::WARNING << ","
     << FunctionalSafetySeverity::ERROR << "," << static_cast<FunctionalSafetySeverity>(42);
  EXPECT_EQ(ss.str(), "OK,WARNING,ERROR,UNKNOWN");
}

TEST(FunctionalSafetyDecoderBase, DefaultImplementationsDoNothing)
{
  FunctionalSafetyDecoderTypedBase<hesai_packet::PacketQT128C2X> decoder;
  decoder.set_alive_callback([] { FAIL(); });
  decoder.set_stuck_callback([](bool) { FAIL(); });
  decoder.set_status_callback([](FunctionalSafetySeverity, FunctionalSafetyErrorCodes) { FAIL(); });
  hesai_packet::PacketQT128C2X packet{};
  decoder.update(packet);
}

class FunctionalSafetyDecoderTest : public ::testing::Test
{
protected:
  using Packet = hesai_packet::PacketQT128C2X;
  static constexpr uint16_t rpm = 600;  // 100 ms per scan

  static Packet make_packet(
    uint64_t t_ns, uint8_t lidar_state, uint8_t n_codes, uint8_t code_id, uint16_t code)
  {
    Packet packet{};
    packet.tail.date_time = {125, 1, 2, 3, 4, 5};
    packet.tail.timestamp = static_cast<uint32_t>(t_ns / 1000);
    packet.fs.bitfield1 = static_cast<uint8_t>(lidar_state << 5);
    packet.fs.bitfield2 = static_cast<uint8_t>((n_codes << 4) | code_id);
    packet.fs.fault_code = code;
    return packet;
  }

  FunctionalSafetyDecoderTest() : decoder_(rpm)
  {
    // The decoder does not initialize the stored previous value, so prime it with a packet that is
    // different from the ones of the tests and then drop its effects
    decoder_.update(make_packet(0, 4, 9, 9, 0xFFFF));
    decoder_.set_alive_callback([this] { ++n_alive_; });
    decoder_.set_stuck_callback([this](bool stuck) { stuck_.push_back(stuck); });
    decoder_.set_status_callback([this](FunctionalSafetySeverity severity, auto codes) {
      statuses_.emplace_back(severity, std::vector<uint16_t>(codes.begin(), codes.end()));
    });
  }

  FunctionalSafetyDecoder<Packet> decoder_;
  int n_alive_{0};
  std::vector<bool> stuck_;
  std::vector<std::pair<FunctionalSafetySeverity, std::vector<uint16_t>>> statuses_;
};

TEST_F(FunctionalSafetyDecoderTest, AliveCallbackIsCalledForEveryPacket)
{
  decoder_.update(make_packet(1000, 1, 0, 0, 0));
  decoder_.update(make_packet(2000, 1, 0, 0, 0));
  decoder_.update(make_packet(3000, 1, 0, 0, 0));
  EXPECT_EQ(n_alive_, 3);
}

TEST_F(FunctionalSafetyDecoderTest, ChangedDataReportsStatusWithoutErrorCodes)
{
  decoder_.update(make_packet(1000, 1, 0, 0, 0));
  ASSERT_EQ(statuses_.size(), 1U);
  EXPECT_EQ(statuses_[0].first, FunctionalSafetySeverity::OK);
  EXPECT_TRUE(statuses_[0].second.empty());

  // Unchanged data is not reported again
  decoder_.update(make_packet(2000, 1, 0, 0, 0));
  EXPECT_EQ(statuses_.size(), 1U);

  // A different lidar state is
  decoder_.update(make_packet(3000, 3, 0, 0, 0));
  ASSERT_EQ(statuses_.size(), 2U);
  EXPECT_EQ(statuses_[1].first, FunctionalSafetySeverity::WARNING);

  decoder_.update(make_packet(4000, 4, 0, 0, 0));
  ASSERT_EQ(statuses_.size(), 3U);
  EXPECT_EQ(statuses_[2].first, FunctionalSafetySeverity::ERROR);
}

TEST_F(FunctionalSafetyDecoderTest, StuckIsReportedAfterOneScanPeriodWithoutChange)
{
  decoder_.update(make_packet(1'000'000, 1, 0, 0, 0));  // changed at t = 1 ms
  ASSERT_EQ(stuck_.size(), 1U);
  EXPECT_FALSE(stuck_.back());

  decoder_.update(make_packet(50'000'000, 1, 0, 0, 0));  // 49 ms later: not overdue
  EXPECT_FALSE(stuck_.back());

  decoder_.update(make_packet(100'999'000, 1, 0, 0, 0));  // 99.999 ms later: not overdue
  EXPECT_FALSE(stuck_.back());

  decoder_.update(make_packet(101'000'000, 1, 0, 0, 0));  // exactly one scan period (100 ms)
  EXPECT_TRUE(stuck_.back());
  ASSERT_EQ(stuck_.size(), 4U);

  // A change resets the condition
  decoder_.update(make_packet(102'000'000, 2, 0, 0, 0));
  EXPECT_FALSE(stuck_.back());
}

TEST_F(FunctionalSafetyDecoderTest, ErrorCodesAreAccumulatedUntilTheQueueIsComplete)
{
  decoder_.update(make_packet(1'000'000, 2, 3, 1, 0x0101));
  EXPECT_TRUE(statuses_.empty());
  decoder_.update(make_packet(2'000'000, 2, 3, 2, 0x0202));
  EXPECT_TRUE(statuses_.empty());
  decoder_.update(make_packet(3'000'000, 2, 3, 3, 0x0303));
  ASSERT_EQ(statuses_.size(), 1U);
  EXPECT_EQ(statuses_[0].first, FunctionalSafetySeverity::OK);
  EXPECT_EQ(statuses_[0].second, (std::vector<uint16_t>{0x0101, 0x0202, 0x0303}));
}

TEST_F(FunctionalSafetyDecoderTest, SkippedCodeIndexInvalidatesTheAccumulator)
{
  decoder_.update(make_packet(1'000'000, 2, 3, 1, 0x0101));
  decoder_.update(make_packet(2'000'000, 2, 3, 3, 0x0303));  // index 2 skipped
  decoder_.update(make_packet(3'000'000, 2, 3, 1, 0x0404));  // new queue
  decoder_.update(make_packet(4'000'000, 2, 3, 2, 0x0505));
  EXPECT_TRUE(statuses_.empty());
  decoder_.update(make_packet(5'000'000, 2, 3, 3, 0x0606));
  ASSERT_EQ(statuses_.size(), 1U);
  EXPECT_EQ(statuses_[0].second, (std::vector<uint16_t>{0x0404, 0x0505, 0x0606}));
}

TEST_F(FunctionalSafetyDecoderTest, JoiningInTheMiddleOfAQueueWaitsForTheNextOne)
{
  decoder_.update(make_packet(1'000'000, 2, 2, 2, 0x0202));  // queue of 2, but starts at index 2
  EXPECT_TRUE(statuses_.empty());
  decoder_.update(make_packet(2'000'000, 2, 2, 1, 0x0101));
  decoder_.update(make_packet(3'000'000, 2, 2, 2, 0x0202));
  ASSERT_EQ(statuses_.size(), 1U);
  EXPECT_EQ(statuses_[0].second, (std::vector<uint16_t>{0x0101, 0x0202}));
}

TEST_F(FunctionalSafetyDecoderTest, ATimeJumpInvalidatesTheAccumulator)
{
  decoder_.update(make_packet(1'000'000, 2, 2, 1, 0x0101));
  // The next code is expected after 5 ms, a gap of 10 ms or more drops the buffered code
  decoder_.update(make_packet(11'000'000, 2, 2, 2, 0x0202));
  EXPECT_TRUE(statuses_.empty());

  // A gap of slightly less than 10 ms is tolerated
  decoder_.update(make_packet(12'000'000, 2, 2, 1, 0x0303));
  decoder_.update(make_packet(21'999'000, 2, 2, 2, 0x0404));
  ASSERT_EQ(statuses_.size(), 1U);
  EXPECT_EQ(statuses_[0].second, (std::vector<uint16_t>{0x0303, 0x0404}));
}

TEST_F(FunctionalSafetyDecoderTest, WithoutCallbacksUpdatesAreHarmless)
{
  FunctionalSafetyDecoder<Packet> decoder(rpm);
  decoder.update(make_packet(1000, 1, 1, 1, 1));
  decoder.update(make_packet(2000, 1, 1, 1, 1));
  decoder.update(make_packet(3000, 2, 0, 0, 0));
  SUCCEED();
}

TEST(FunctionalSafetyDecoder128E4X, UsesTheSensorSpecificSeverity)
{
  using Packet = hesai_packet::Packet128E4X;
  FunctionalSafetyDecoder<Packet> decoder(600);
  std::vector<FunctionalSafetySeverity> severities;
  decoder.set_status_callback(
    [&](FunctionalSafetySeverity severity, auto) { severities.push_back(severity); });

  Packet packet{};
  packet.tail.date_time = {125, 1, 2, 3, 4, 5};
  packet.fs.bitfield1 = 4 << 5;  // PERFORMANCE_DEGRADATION
  packet.fs.fault_code = 0x1234;
  decoder.update(packet);
  // The first value is compared with uninitialized memory. The second one is a defined change
  packet.fs.bitfield1 = 6 << 5;  // SHUTDOWN_OR_OUTPUT_UNTRUSTED
  decoder.update(packet);
  ASSERT_FALSE(severities.empty());
  EXPECT_EQ(severities.back(), FunctionalSafetySeverity::ERROR);
}

// ////////////////////////////////////////////////////////////////////////////
// Angle corrector (correction file based)
// ////////////////////////////////////////////////////////////////////////////

class CorrectionBasedAngleCorrectorTest : public ::testing::Test
{
protected:
  static constexpr size_t unit = 25600;  // AT128: 1/100 deg / 256

  void SetUp() override
  {
    correction_ = std::make_shared<HesaiCorrection>();
    correction_->frameNumber = 2;
    correction_->startFrame[0] = 1'000'000;
    correction_->endFrame[0] = 3'000'000;
    correction_->startFrame[1] = 3'000'000;
    correction_->endFrame[1] = 5'000'000;
    correction_->azimuth[5] = static_cast<int32_t>(unit);        // +1 deg correction
    correction_->azimuth[7] = -static_cast<int32_t>(unit);       // -1 deg correction
    correction_->elevation[5] = 2 * static_cast<int32_t>(unit);  // 2 deg
    // The corrector is large (trigonometry tables), keep it off the stack
    corrector_ = std::make_unique<AngleCorrectorCorrectionBased<128, unit>>(correction_);
  }

  std::shared_ptr<HesaiCorrection> correction_;
  std::unique_ptr<AngleCorrectorCorrectionBased<128, unit>> corrector_;
};

TEST_F(CorrectionBasedAngleCorrectorTest, CorrectedAzimuthsAreTwiceTheEncoderAngleInTheField)
{
  // 200000 units after the start of field 0: 2 * 200000 / 25600 = 15.625 deg
  const auto azimuths = corrector_->get_corrected_azimuths(1'200'000);
  EXPECT_NEAR(azimuths.azimuths[0], deg2rad(15.625), 1e-6);
  // The azimuth correction is subtracted
  EXPECT_NEAR(azimuths.azimuths[5], deg2rad(14.625), 1e-6);
  EXPECT_NEAR(azimuths.azimuths[7], deg2rad(16.625), 1e-6);
  EXPECT_EQ(azimuths.min_correction_index, 5U);
  EXPECT_EQ(azimuths.max_correction_index, 7U);

  // The second field restarts the angle
  const auto second_field = corrector_->get_corrected_azimuths(3'200'000);
  EXPECT_NEAR(second_field.azimuths[0], deg2rad(15.625), 1e-6);
}

TEST_F(CorrectionBasedAngleCorrectorTest, CorrectedAngleDataIncludesElevationAndTrigonometry)
{
  const auto data = corrector_->get_corrected_angle_data(1'200'000, 5);
  EXPECT_NEAR(data.azimuth_rad, deg2rad(14.625), 1e-6);
  EXPECT_NEAR(data.elevation_rad, deg2rad(2.0), 1e-6);
  EXPECT_NEAR(data.sin_azimuth, std::sin(deg2rad(14.625)), 1e-6);
  EXPECT_NEAR(data.cos_azimuth, std::cos(deg2rad(14.625)), 1e-6);
  EXPECT_NEAR(data.sin_elevation, std::sin(deg2rad(2.0)), 1e-6);
  EXPECT_NEAR(data.cos_elevation, std::cos(deg2rad(2.0)), 1e-6);

  // Negative elevations keep their sign in radians but index the tables as positive angles
  correction_->elevation[9] = -3 * static_cast<int32_t>(unit);
  const auto negative = corrector_->get_corrected_angle_data(1'200'000, 9);
  EXPECT_NEAR(negative.elevation_rad, deg2rad(-3.0), 1e-6);
  EXPECT_NEAR(negative.sin_elevation, std::sin(deg2rad(-3.0)), 1e-6);
  EXPECT_NEAR(negative.cos_elevation, std::cos(deg2rad(-3.0)), 1e-6);
}

TEST_F(CorrectionBasedAngleCorrectorTest, AzimuthOutsideOfAllFieldsThrows)
{
  try {
    (void)corrector_->get_corrected_azimuths(6'000'000);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(
      e.what(),
      "Azimuth 6000000 not in any field\n"
      "Field 0: 1000000 - 3000000\n"
      "Field 1: 3000000 - 5000000\n");
  }

  EXPECT_THROW((void)corrector_->get_corrected_angle_data(6'000'000, 0), std::runtime_error);
  EXPECT_THROW((void)corrector_->get_corrected_azimuths(999'999), std::runtime_error);
}

TEST_F(CorrectionBasedAngleCorrectorTest, FieldBoundariesAreInclusiveAndTheFirstMatchingFieldWins)
{
  // 3000000 is the end of field 0 and the start of field 1. Field 0 is checked first, so the angle
  // is relative to the start of field 0 (4000000 -> 156.25 deg, which is within the asserted range
  // of the corrector).
  const auto boundary = corrector_->get_corrected_azimuths(3'000'000);
  EXPECT_NEAR(boundary.azimuths[0], deg2rad(2.0 * 2'000'000 / unit), 1e-5);
}

TEST(CorrectionBasedAngleCorrector, RejectsMissingCorrection)
{
  // On the heap, the corrector is too big for the stack
  EXPECT_THROW(
    (std::make_unique<AngleCorrectorCorrectionBased<128, 25600>>(nullptr)), std::runtime_error);
}

}  // namespace nebula::drivers

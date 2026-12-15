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

#include "nebula_continental_decoders/decoders/continental_ars548_decoder.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace nebula::drivers::continental_ars548
{

namespace
{

class RecordingLogger : public loggers::Logger
{
public:
  void debug(const std::string &) override {}
  void info(const std::string &) override {}
  void warn(const std::string & message) override { warnings.push_back(message); }
  void error(const std::string & message) override { errors.push_back(message); }
  std::shared_ptr<loggers::Logger> child(const std::string &) override
  {
    return std::make_shared<RecordingLogger>();
  }

  std::vector<std::string> warnings;
  std::vector<std::string> errors;
};

using PacketPtr = std::unique_ptr<nebula_msgs::msg::NebulaPacket>;

PacketPtr make_packet(const void * data, size_t size, uint32_t sec = 0, uint32_t nanosec = 0)
{
  auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  packet->stamp.sec = sec;
  packet->stamp.nanosec = nanosec;
  packet->data.resize(size);
  std::memcpy(packet->data.data(), data, size);
  return packet;
}

void set_header(HeaderPacket & header, int method_id, int length, int service_id = 0)
{
  header.service_id = service_id;
  header.method_id = method_id;
  header.length = length;
}

PacketPtr make_detection_packet(
  uint32_t sec, uint32_t nanosec, uint32_t number_of_detections,
  const std::vector<DetectionPacket> & detections = {}, uint8_t sync_status = sync_ok,
  int length = detection_list_pdu_length)
{
  auto list = std::make_unique<DetectionListPacket>();
  std::memset(static_cast<void *>(list.get()), 0, sizeof(DetectionListPacket));
  set_header(list->header, detection_list_method_id, length);
  list->stamp.timestamp_seconds = sec;
  list->stamp.timestamp_nanoseconds = nanosec;
  list->stamp.timestamp_sync_status = sync_status;
  list->origin_x_pos = 1.5f;
  list->origin_y_pos = -2.5f;
  list->origin_z_pos = 0.75f;
  list->origin_pitch = 0.25f;
  list->origin_pitch_std = 0.125f;
  list->origin_yaw = -0.5f;
  list->origin_yaw_std = 0.0625f;
  list->list_rad_vel_domain_min = -50.f;
  list->list_rad_vel_domain_max = 60.f;
  list->number_of_detections = number_of_detections;
  list->alignment_azimuth_correction = 0.03125f;
  list->alignment_elevation_correction = -0.015625f;
  list->alignment_status = 2;
  for (size_t i = 0; i < detections.size(); ++i) {
    list->detections[i] = detections[i];
  }
  return make_packet(list.get(), sizeof(DetectionListPacket), 11, 22);
}

DetectionPacket make_detection(uint8_t invalid_flags)
{
  DetectionPacket d{};
  d.azimuth_angle = 0.5f;
  d.azimuth_angle_std = 0.25f;
  d.invalid_flags = invalid_flags;
  d.elevation_angle = -0.5f;
  d.elevation_angle_std = 0.125f;
  d.range = 100.f;
  d.range_std = 0.5f;
  d.range_rate = -12.5f;
  d.range_rate_std = 0.75f;
  d.rcs = -7;
  d.measurement_id = 4242;
  d.raw_positive_predictive_value = 90;
  d.classification = 4;
  d.raw_multi_target_probability = 33;
  d.object_id = 777;
  d.raw_ambiguity_flag = 11;
  return d;
}

struct SensorStatusOptions
{
  float ego_length = 4.f;
  float ego_width = 2.f;
  float ego_height = 1.5f;
  float ego_wheelbase = 3.f;
  uint16_t max_distance = 300;
  uint8_t sync_status = sync_ok;
  uint32_t sec = 100;
  uint32_t nanosec = 5;
  float yaw = 0.f;
  uint8_t sw_minor = 0;
  uint8_t cycle_time = 50;
  uint8_t time_slot = 20;
  uint8_t vdy = vdy_ok;
  uint8_t radar_status = state_ok;
  uint8_t voltage = 0;
  uint8_t temperature = 0;
  uint8_t blockage = 0x14;  // status0: none (4), status1: passed (1)
  uint8_t plug = plug_left;
  uint8_t frequency_slot = frequency_slot_mid;
  uint8_t hcc = hcc_worldwide;
  uint8_t powersave = powersave_standstill_off;
  int length = sensor_status_pdu_length;
};

template <typename F>
SensorStatusOptions opts(F && modify)
{
  SensorStatusOptions o;
  modify(o);
  return o;
}

PacketPtr make_status_packet(
  const SensorStatusOptions & o = {}, uint32_t rx_sec = 3, uint32_t rx_nanosec = 4)
{
  SensorStatusPacket p{};
  set_header(p.header, sensor_status_method_id, o.length);
  p.stamp.timestamp_seconds = o.sec;
  p.stamp.timestamp_nanoseconds = o.nanosec;
  p.stamp.timestamp_sync_status = o.sync_status;
  p.sw_version_major = 3;
  p.sw_version_minor = o.sw_minor;
  p.sw_version_patch = 9;
  p.status.longitudinal = 1.f;
  p.status.lateral = 2.f;
  p.status.vertical = 0.5f;
  p.status.yaw = o.yaw;
  p.status.pitch = 0.1f;
  p.status.plug_orientation = o.plug;
  p.status.length = o.ego_length;
  p.status.width = o.ego_width;
  p.status.height = o.ego_height;
  p.status.wheelbase = o.ego_wheelbase;
  p.status.maximum_distance = o.max_distance;
  p.status.frequency_slot = o.frequency_slot;
  p.status.cycle_time = o.cycle_time;
  p.status.time_slot = o.time_slot;
  p.status.hcc = o.hcc;
  p.status.powersave_standstill = o.powersave;
  p.status.sensor_ip_address00 = 192;
  p.status.sensor_ip_address01 = 168;
  p.status.sensor_ip_address02 = 1;
  p.status.sensor_ip_address03 = 2;
  p.status.sensor_ip_address10 = 10;
  p.status.sensor_ip_address11 = 0;
  p.status.sensor_ip_address12 = 0;
  p.status.sensor_ip_address13 = 7;
  p.configuration_counter = 9;
  p.longitudinal_velocity_status = o.vdy;
  p.longitudinal_acceleration_status = o.vdy;
  p.lateral_acceleration_status = o.vdy;
  p.yaw_rate_status = o.vdy;
  p.steering_angle_status = o.vdy;
  p.driving_direction_status = o.vdy;
  p.characteristic_speed_status = o.vdy;
  p.radar_status = o.radar_status;
  p.voltage_status = o.voltage;
  p.temperature_status = o.temperature;
  p.blockage_status = o.blockage;
  return make_packet(&p, sizeof(p), rx_sec, rx_nanosec);
}

ObjectPacket make_object(uint32_t id)
{
  ObjectPacket o{};
  o.id = id;
  o.age = 12;
  o.status_measurement = 1;
  o.status_movement = 1;
  o.position_reference = 3;
  o.position_x = 10.f;
  o.position_x_std = 0.5f;
  o.position_y = -20.f;
  o.position_y_std = 0.25f;
  o.position_z = 1.f;
  o.position_z_std = 0.125f;
  o.position_covariance_xy = 0.0625f;
  o.position_orientation = 1.f;
  o.position_orientation_std = 0.5f;
  o.raw_existence_probability = 0.75f;
  o.raw_classification_car = 1;
  o.raw_classification_truck = 2;
  o.raw_classification_motorcycle = 3;
  o.raw_classification_bicycle = 4;
  o.raw_classification_pedestrian = 5;
  o.raw_classification_animal = 6;
  o.raw_classification_hazard = 7;
  o.raw_classification_unknown = 8;
  o.dynamics_abs_vel_x = 1.f;
  o.dynamics_abs_vel_x_std = 0.1f;
  o.dynamics_abs_vel_y = 2.f;
  o.dynamics_abs_vel_y_std = 0.2f;
  o.dynamics_abs_vel_covariance_xy = 0.3f;
  o.dynamics_rel_vel_x = 3.f;
  o.dynamics_rel_vel_x_std = 0.4f;
  o.dynamics_rel_vel_y = 4.f;
  o.dynamics_rel_vel_y_std = 0.5f;
  o.dynamics_rel_vel_covariance_xy = 0.6f;
  o.dynamics_abs_accel_x = 5.f;
  o.dynamics_abs_accel_x_std = 0.7f;
  o.dynamics_abs_accel_y = 6.f;
  o.dynamics_abs_accel_y_std = 0.8f;
  o.dynamics_abs_accel_covariance_xy = 0.9f;
  o.dynamics_rel_accel_x = 7.f;
  o.dynamics_rel_accel_x_std = 1.1f;
  o.dynamics_rel_accel_y = 8.f;
  o.dynamics_rel_accel_y_std = 1.2f;
  o.dynamics_rel_accel_covariance_xy = 1.3f;
  o.dynamics_orientation_rate_mean = 0.01f;
  o.dynamics_orientation_rate_std = 0.02f;
  o.shape_length_edge_mean = 4.5f;
  o.shape_width_edge_mean = 1.8f;
  return o;
}

PacketPtr make_object_packet(
  uint32_t sec, uint32_t nanosec, uint8_t number_of_objects, int max_objects,
  const std::vector<ObjectPacket> & objects = {}, int length = -1, size_t size = 0)
{
  const size_t header_size = offsetof(ObjectListPacket, objects);
  std::vector<uint8_t> data(size != 0 ? size : header_size + max_objects * sizeof(ObjectPacket), 0);

  ObjectListPacket header{};
  set_header(
    header.header, object_list_method_id,
    length >= 0 ? length
                : (max_objects == max_objects_common ? object_list_pdu_length_common
                                                     : object_list_pdu_length_fw40));
  header.stamp.timestamp_seconds = sec;
  header.stamp.timestamp_nanoseconds = nanosec;
  header.stamp.timestamp_sync_status = sync_ok;
  header.number_of_objects = number_of_objects;
  std::memcpy(data.data(), static_cast<void *>(&header), header_size);
  for (size_t i = 0; i < objects.size(); ++i) {
    std::memcpy(
      data.data() + header_size + i * sizeof(ObjectPacket), &objects[i], sizeof(ObjectPacket));
  }
  return make_packet(data.data(), data.size(), 11, 22);
}

}  // namespace

class Ars548DecoderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    logger_ = std::make_shared<RecordingLogger>();
    config_ = std::make_shared<ContinentalARS548SensorConfiguration>();
    config_->frame_id = "radar_frame";
    config_->object_frame = "object_frame";
    config_->use_sensor_time = true;
    config_->blockage_status_level_ok = 3;
    config_->blockage_status_level_warn = 2;
    config_->blockage_test_level_ok = 1;
    config_->blockage_test_level_warn = 1;
    make_decoder();
  }

  void make_decoder()
  {
    decoder_ = std::make_unique<ContinentalARS548Decoder>(config_, logger_);
    detections_.clear();
    objects_.clear();
    statuses_.clear();
    packets_.clear();
    syncs_.clear();
    decoder_->register_detection_list_callback(
      [this](auto msg) { detections_.push_back(std::move(msg)); });
    decoder_->register_object_list_callback(
      [this](auto msg) { objects_.push_back(std::move(msg)); });
    decoder_->register_sensor_status_callback(
      [this](const ContinentalARS548Status & s) { statuses_.push_back(s); });
    decoder_->register_packets_callback([this](auto msg) { packets_.push_back(std::move(msg)); });
    decoder_->register_sync_status_callback(
      [this](uint64_t rx, uint64_t pkt, bool ok) { syncs_.emplace_back(rx, pkt, ok); });
  }

  ContinentalARS548Status status_with(const SensorStatusOptions & o)
  {
    EXPECT_TRUE(decoder_->process_packet(make_status_packet(o)));
    return statuses_.back();
  }

  std::shared_ptr<RecordingLogger> logger_;
  std::shared_ptr<ContinentalARS548SensorConfiguration> config_;
  std::unique_ptr<ContinentalARS548Decoder> decoder_;
  std::vector<std::unique_ptr<continental_msgs::msg::ContinentalArs548DetectionList>> detections_;
  std::vector<std::unique_ptr<continental_msgs::msg::ContinentalArs548ObjectList>> objects_;
  std::vector<ContinentalARS548Status> statuses_;
  std::vector<std::unique_ptr<nebula_msgs::msg::NebulaPackets>> packets_;
  std::vector<std::tuple<uint64_t, uint64_t, bool>> syncs_;
};

TEST_F(Ars548DecoderTest, StatusIsAlwaysOk)
{
  EXPECT_EQ(decoder_->get_status(), Status::OK);
}

TEST_F(Ars548DecoderTest, PacketShorterThanHeaderIsRejectedAndStillForwarded)
{
  std::vector<uint8_t> data(sizeof(HeaderPacket) - 1, 0);
  auto packet = make_packet(data.data(), data.size(), 5, 6);
  EXPECT_FALSE(decoder_->process_packet(std::move(packet)));

  ASSERT_EQ(packets_.size(), 1u);
  ASSERT_EQ(packets_[0]->packets.size(), 1u);
  EXPECT_EQ(packets_[0]->packets[0].data.size(), sizeof(HeaderPacket) - 1);
  EXPECT_EQ(packets_[0]->header.frame_id, "radar_frame");
  EXPECT_EQ(packets_[0]->header.stamp.sec, 5);
  EXPECT_EQ(packets_[0]->header.stamp.nanosec, 6u);
}

TEST_F(Ars548DecoderTest, WorksWithoutAnyCallbackRegistered)
{
  ContinentalARS548Decoder bare(config_, logger_);
  EXPECT_FALSE(bare.process_packet(make_packet("abc", 3)));
  EXPECT_TRUE(bare.process_packet(make_detection_packet(1, 2, 0)));
  EXPECT_TRUE(bare.process_packet(make_object_packet(1, 2, 0, max_objects_common)));
  EXPECT_TRUE(bare.process_packet(make_status_packet()));
}

TEST_F(Ars548DecoderTest, NonZeroServiceIdIsRejected)
{
  HeaderPacket header{};
  set_header(header, detection_list_method_id, detection_list_pdu_length, 1);
  EXPECT_FALSE(decoder_->process_packet(make_packet(&header, sizeof(header))));
  EXPECT_TRUE(detections_.empty());
  EXPECT_EQ(packets_.size(), 1u);
}

TEST_F(Ars548DecoderTest, UnknownMethodIdIsAcceptedButProducesNothing)
{
  HeaderPacket header{};
  set_header(header, filter_status_method_id, filter_status_pdu_length);
  EXPECT_TRUE(decoder_->process_packet(make_packet(&header, sizeof(header))));
  EXPECT_TRUE(detections_.empty());
  EXPECT_TRUE(objects_.empty());
  EXPECT_TRUE(statuses_.empty());
  EXPECT_EQ(packets_.size(), 1u);
}

TEST_F(Ars548DecoderTest, DetectionListWithWrongSizeOrLengthIsRejected)
{
  auto good = make_detection_packet(1, 2, 0);
  auto short_packet = make_packet(good->data.data(), good->data.size() - 1);
  EXPECT_FALSE(decoder_->process_packet(std::move(short_packet)));

  EXPECT_FALSE(decoder_->process_packet(
    make_detection_packet(1, 2, 0, {}, sync_ok, detection_list_pdu_length + 1)));
  EXPECT_TRUE(detections_.empty());
  EXPECT_EQ(packets_.size(), 2u);
}

TEST_F(Ars548DecoderTest, DetectionListIsDecoded)
{
  std::vector<DetectionPacket> input{make_detection(0x00), make_detection(0xFF)};
  input[1].measurement_id = 1;
  input[1].object_id = 2;
  ASSERT_TRUE(decoder_->process_packet(make_detection_packet(100, 250, 2, input, never_sync)));

  ASSERT_EQ(detections_.size(), 1u);
  const auto & msg = *detections_[0];
  EXPECT_EQ(msg.header.frame_id, "radar_frame");
  EXPECT_EQ(msg.header.stamp.sec, 100);
  EXPECT_EQ(msg.header.stamp.nanosec, 250u);
  EXPECT_EQ(msg.stamp_sync_status, never_sync);
  EXPECT_FLOAT_EQ(msg.origin_pos.x, 1.5f);
  EXPECT_FLOAT_EQ(msg.origin_pos.y, -2.5f);
  EXPECT_FLOAT_EQ(msg.origin_pos.z, 0.75f);
  EXPECT_FLOAT_EQ(msg.origin_pitch, 0.25f);
  EXPECT_FLOAT_EQ(msg.origin_pitch_std, 0.125f);
  EXPECT_FLOAT_EQ(msg.origin_yaw, -0.5f);
  EXPECT_FLOAT_EQ(msg.origin_yaw_std, 0.0625f);
  EXPECT_FLOAT_EQ(msg.ambiguity_free_velocity_min, -50.f);
  EXPECT_FLOAT_EQ(msg.ambiguity_free_velocity_max, 60.f);
  EXPECT_FLOAT_EQ(msg.alignment_azimuth_correction, 0.03125f);
  EXPECT_FLOAT_EQ(msg.alignment_elevation_correction, -0.015625f);
  EXPECT_EQ(msg.alignment_status, 2);

  ASSERT_EQ(msg.detections.size(), 2u);
  const auto & d = msg.detections[0];
  EXPECT_FALSE(d.invalid_distance);
  EXPECT_FALSE(d.invalid_distance_std);
  EXPECT_FALSE(d.invalid_azimuth);
  EXPECT_FALSE(d.invalid_azimuth_std);
  EXPECT_FALSE(d.invalid_elevation);
  EXPECT_FALSE(d.invalid_elevation_std);
  EXPECT_FALSE(d.invalid_range_rate);
  EXPECT_FALSE(d.invalid_range_rate_std);
  EXPECT_EQ(d.rcs, -7);
  EXPECT_EQ(d.measurement_id, 4242);
  EXPECT_EQ(d.raw_positive_predictive_value, 90);
  EXPECT_EQ(d.classification, 4);
  EXPECT_EQ(d.raw_multi_target_probability, 33);
  EXPECT_EQ(d.object_id, 777);
  EXPECT_EQ(d.raw_ambiguity_flag, 11);
  EXPECT_FLOAT_EQ(d.azimuth_angle, 0.5f);
  EXPECT_FLOAT_EQ(d.azimuth_angle_std, 0.25f);
  EXPECT_FLOAT_EQ(d.elevation_angle, -0.5f);
  EXPECT_FLOAT_EQ(d.elevation_angle_std, 0.125f);
  EXPECT_FLOAT_EQ(d.range, 100.f);
  EXPECT_FLOAT_EQ(d.range_std, 0.5f);
  EXPECT_FLOAT_EQ(d.range_rate, -12.5f);
  EXPECT_FLOAT_EQ(d.range_rate_std, 0.75f);

  const auto & all = msg.detections[1];
  EXPECT_TRUE(all.invalid_distance);
  EXPECT_TRUE(all.invalid_distance_std);
  EXPECT_TRUE(all.invalid_azimuth);
  EXPECT_TRUE(all.invalid_azimuth_std);
  EXPECT_TRUE(all.invalid_elevation);
  EXPECT_TRUE(all.invalid_elevation_std);
  EXPECT_TRUE(all.invalid_range_rate);
  EXPECT_TRUE(all.invalid_range_rate_std);
  EXPECT_EQ(all.measurement_id, 1);
  EXPECT_EQ(all.object_id, 2);
}

TEST_F(Ars548DecoderTest, InvalidFlagsMapToIndividualBits)
{
  std::vector<DetectionPacket> input{
    make_detection(0x01), make_detection(0x02), make_detection(0x04), make_detection(0x08),
    make_detection(0x10), make_detection(0x20), make_detection(0x40), make_detection(0x80)};
  ASSERT_TRUE(decoder_->process_packet(make_detection_packet(1, 0, 8, input)));
  const auto & d = detections_.at(0)->detections;
  ASSERT_EQ(d.size(), 8u);
  for (size_t i = 0; i < 8; ++i) {
    const bool flags[8] = {d[i].invalid_distance,   d[i].invalid_distance_std,
                           d[i].invalid_azimuth,    d[i].invalid_azimuth_std,
                           d[i].invalid_elevation,  d[i].invalid_elevation_std,
                           d[i].invalid_range_rate, d[i].invalid_range_rate_std};
    for (size_t j = 0; j < 8; ++j) {
      EXPECT_EQ(flags[j], i == j) << "detection " << i << " flag " << j;
    }
  }
}

TEST_F(Ars548DecoderTest, DetectionListUsesReceiveTimeWhenSensorTimeIsDisabled)
{
  config_->use_sensor_time = false;
  ASSERT_TRUE(decoder_->process_packet(make_detection_packet(100, 250, 0)));
  ASSERT_EQ(detections_.size(), 1u);
  EXPECT_EQ(detections_[0]->header.stamp.sec, 11);
  EXPECT_EQ(detections_[0]->header.stamp.nanosec, 22u);
  EXPECT_TRUE(detections_[0]->detections.empty());
}

TEST_F(Ars548DecoderTest, ObjectListWithWrongSizeOrLengthIsRejected)
{
  EXPECT_FALSE(decoder_->process_packet(
    make_object_packet(1, 2, 0, max_objects_common, {}, object_list_pdu_length_common + 1)));
  EXPECT_FALSE(decoder_->process_packet(
    make_object_packet(1, 2, 0, max_objects_common, {}, object_list_pdu_length_fw40)));
  EXPECT_FALSE(decoder_->process_packet(make_object_packet(
    1, 2, 0, max_objects_common, {}, object_list_pdu_length_common,
    object_list_udp_payload_common - 1)));
  EXPECT_TRUE(objects_.empty());
  EXPECT_EQ(packets_.size(), 3u);
}

TEST_F(Ars548DecoderTest, ObjectListIsDecoded)
{
  ASSERT_TRUE(decoder_->process_packet(
    make_object_packet(200, 300, 2, max_objects_common, {make_object(5), make_object(6)})));
  ASSERT_EQ(objects_.size(), 1u);
  const auto & msg = *objects_[0];
  EXPECT_EQ(msg.header.frame_id, "object_frame");
  EXPECT_EQ(msg.header.stamp.sec, 200);
  EXPECT_EQ(msg.header.stamp.nanosec, 300u);
  EXPECT_EQ(msg.stamp_sync_status, sync_ok);
  ASSERT_EQ(msg.objects.size(), 2u);
  EXPECT_EQ(msg.objects[0].object_id, 5u);
  EXPECT_EQ(msg.objects[1].object_id, 6u);

  const auto & o = msg.objects[0];
  EXPECT_EQ(o.age, 12);
  EXPECT_EQ(o.status_measurement, 1);
  EXPECT_EQ(o.status_movement, 1);
  EXPECT_EQ(o.position_reference, 3);
  EXPECT_DOUBLE_EQ(o.position.x, 10.0);
  EXPECT_DOUBLE_EQ(o.position.y, -20.0);
  EXPECT_DOUBLE_EQ(o.position.z, 1.0);
  EXPECT_DOUBLE_EQ(o.position_std.x, 0.5);
  EXPECT_DOUBLE_EQ(o.position_std.y, 0.25);
  EXPECT_DOUBLE_EQ(o.position_std.z, 0.125);
  EXPECT_FLOAT_EQ(o.position_covariance_xy, 0.0625f);
  EXPECT_FLOAT_EQ(o.orientation, 1.f);
  EXPECT_FLOAT_EQ(o.orientation_std, 0.5f);
  EXPECT_FLOAT_EQ(o.raw_existence_probability, 0.75f);
  EXPECT_EQ(o.raw_classification_car, 1);
  EXPECT_EQ(o.raw_classification_truck, 2);
  EXPECT_EQ(o.raw_classification_motorcycle, 3);
  EXPECT_EQ(o.raw_classification_bicycle, 4);
  EXPECT_EQ(o.raw_classification_pedestrian, 5);
  EXPECT_EQ(o.raw_classification_animal, 6);
  EXPECT_EQ(o.raw_classification_hazard, 7);
  EXPECT_EQ(o.raw_classification_unknown, 8);
  EXPECT_DOUBLE_EQ(o.absolute_velocity.x, 1.0);
  EXPECT_DOUBLE_EQ(o.absolute_velocity.y, 2.0);
  EXPECT_NEAR(o.absolute_velocity_std.x, 0.1, 1e-6);
  EXPECT_NEAR(o.absolute_velocity_std.y, 0.2, 1e-6);
  EXPECT_FLOAT_EQ(o.absolute_velocity_covariance_xy, 0.3f);
  EXPECT_DOUBLE_EQ(o.absolute_acceleration.x, 5.0);
  EXPECT_DOUBLE_EQ(o.absolute_acceleration.y, 6.0);
  EXPECT_NEAR(o.absolute_acceleration_std.x, 0.7, 1e-6);
  EXPECT_NEAR(o.absolute_acceleration_std.y, 0.8, 1e-6);
  EXPECT_FLOAT_EQ(o.absolute_acceleration_covariance_xy, 0.9f);
  EXPECT_FLOAT_EQ(o.orientation_rate_mean, 0.01f);
  EXPECT_FLOAT_EQ(o.orientation_rate_std, 0.02f);
  EXPECT_FLOAT_EQ(o.shape_length_edge_mean, 4.5f);
  EXPECT_FLOAT_EQ(o.shape_width_edge_mean, 1.8f);

  // Characterization of suspected bug: the decoder first fills the relative velocity from the
  // dynamics_rel_vel fields (3, 4, ...) and then overwrites it with the dynamics_rel_accel fields
  // (7, 8, ...). The relative velocity in the message is therefore the relative acceleration, and
  // there is no relative acceleration in the message at all.
  EXPECT_DOUBLE_EQ(o.relative_velocity.x, 7.0);
  EXPECT_DOUBLE_EQ(o.relative_velocity.y, 8.0);
  EXPECT_NEAR(o.relative_velocity_std.x, 1.1, 1e-6);
  EXPECT_NEAR(o.relative_velocity_std.y, 1.2, 1e-6);
  EXPECT_FLOAT_EQ(o.relative_velocity_covariance_xy, 1.3f);
}

TEST_F(Ars548DecoderTest, ObjectListUsesReceiveTimeWhenSensorTimeIsDisabled)
{
  config_->use_sensor_time = false;
  ASSERT_TRUE(decoder_->process_packet(make_object_packet(200, 300, 0, max_objects_common)));
  ASSERT_EQ(objects_.size(), 1u);
  EXPECT_EQ(objects_[0]->header.stamp.sec, 11);
  EXPECT_EQ(objects_[0]->header.stamp.nanosec, 22u);
}

TEST_F(Ars548DecoderTest, Firmware40ObjectListHolds200Objects)
{
  std::vector<ObjectPacket> input;
  for (uint32_t i = 0; i < 200; ++i) input.push_back(make_object(1000 + i));
  // The firmware 4.0 payload is one byte longer than header + 200 objects
  ASSERT_TRUE(decoder_->process_packet(make_object_packet(
    1, 2, 200, max_objects_fw40, input, object_list_pdu_length_fw40,
    object_list_udp_payload_fw40)));
  ASSERT_EQ(objects_.size(), 1u);
  ASSERT_EQ(objects_[0]->objects.size(), 200u);
  EXPECT_EQ(objects_[0]->objects[0].object_id, 1000u);
  EXPECT_EQ(objects_[0]->objects[199].object_id, 1199u);
}

TEST_F(Ars548DecoderTest, CornerRadarWithWrongFirmwareSkipsObjectListWithWarning)
{
  status_with(opts([](SensorStatusOptions & o) {
    o.yaw = 1.0f;
    o.sw_minor = 41;
  }));
  EXPECT_TRUE(
    decoder_->process_packet(make_object_packet(1, 2, 1, max_objects_common, {make_object(1)})));
  EXPECT_TRUE(
    decoder_->process_packet(make_object_packet(1, 2, 1, max_objects_common, {make_object(1)})));
  EXPECT_TRUE(objects_.empty());
  // The warning is only logged once
  ASSERT_EQ(logger_->warnings.size(), 1u);
  EXPECT_NE(logger_->warnings[0].find("corner radar"), std::string::npos);
  EXPECT_NE(logger_->warnings[0].find("3.41.9"), std::string::npos);
}

TEST_F(Ars548DecoderTest, CornerRadarWithMatchingFirmwareDecodesObjectList)
{
  status_with(opts([](SensorStatusOptions & o) {
    o.yaw = 1.0f;
    o.sw_minor = 40;
  }));
  EXPECT_TRUE(
    decoder_->process_packet(make_object_packet(1, 2, 1, max_objects_common, {make_object(1)})));
  EXPECT_EQ(objects_.size(), 1u);
  EXPECT_TRUE(logger_->warnings.empty());
}

TEST_F(Ars548DecoderTest, FrontRadarIgnoresFirmwareVersionForObjectList)
{
  status_with(opts([](SensorStatusOptions & o) {
    o.yaw = 0.0f;
    o.sw_minor = 41;
  }));
  EXPECT_TRUE(decoder_->process_packet(make_object_packet(1, 2, 0, max_objects_common)));
  EXPECT_EQ(objects_.size(), 1u);
}

TEST_F(Ars548DecoderTest, DetectionDropCountersAreOnlyUpdatedWhileSynchronized)
{
  // Not synchronized: counters stay at zero
  status_with(opts([](SensorStatusOptions & o) { o.sync_status = never_sync; }));
  decoder_->process_packet(make_detection_packet(10, 0, 0));
  decoder_->process_packet(make_detection_packet(20, 0, 0));
  auto s = status_with(opts([](SensorStatusOptions & o) { o.sync_status = never_sync; }));
  EXPECT_EQ(s.detection_first_stamp, 0u);
  EXPECT_EQ(s.detection_total_count, 0u);
}

TEST_F(Ars548DecoderTest, DetectionAndObjectCountersTrackEmptyListsAndGaps)
{
  status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  // First list only records the stamp
  decoder_->process_packet(make_detection_packet(10, 0, 0));
  auto s = status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  EXPECT_EQ(s.detection_first_stamp, 10'000'000'000u);
  EXPECT_EQ(s.detection_last_stamp, 10'000'000'000u);
  EXPECT_EQ(s.detection_total_count, 0u);

  // Empty list 100 ms later: counted and empty, gap too small
  decoder_->process_packet(make_detection_packet(10, 100'000'000, 0));
  // Non-empty list 2 s later: counted and a gap
  decoder_->process_packet(make_detection_packet(12, 100'000'000, 1, {make_detection(0)}));
  s = status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  EXPECT_EQ(s.detection_total_count, 2u);
  EXPECT_EQ(s.detection_empty_count, 1u);
  EXPECT_EQ(s.detection_dropped_dt_count, 1u);
  EXPECT_EQ(s.detection_last_stamp, 12'100'000'000u);

  // Same for objects
  decoder_->process_packet(make_object_packet(10, 0, 0, max_objects_common));
  decoder_->process_packet(make_object_packet(10, 100'000'000, 0, max_objects_common));
  decoder_->process_packet(
    make_object_packet(12, 100'000'000, 1, max_objects_common, {make_object(1)}));
  s = status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  EXPECT_EQ(s.object_first_stamp, 10'000'000'000u);
  EXPECT_EQ(s.object_total_count, 2u);
  EXPECT_EQ(s.object_empty_count, 1u);
  EXPECT_EQ(s.object_dropped_dt_count, 1u);
  EXPECT_EQ(s.object_last_stamp, 12'100'000'000u);
  EXPECT_EQ(s.status_total_count, 4u);
}

TEST_F(Ars548DecoderTest, CharacterizeDroppedGapThresholdIsTenTimesTheCycleTimeMultiple)
{
  // Characterization of a suspected bug: the threshold is `1.75 * cycle_time * 10e6`. With the
  // cycle time in milliseconds, converting to nanoseconds needs 1e6, so the threshold is 10 times
  // larger than the documented 1.75 cycles. With a 50 ms cycle a gap of 500 ms (10 missed cycles)
  // is not counted as dropped, and only gaps above 875 ms are.
  status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  decoder_->process_packet(make_detection_packet(10, 0, 0));
  decoder_->process_packet(make_detection_packet(10, 500'000'000, 0));
  auto s = status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  EXPECT_EQ(s.detection_dropped_dt_count, 0u);

  decoder_->process_packet(make_detection_packet(11, 400'000'001, 0));  // 900 ms gap
  s = status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  EXPECT_EQ(s.detection_dropped_dt_count, 1u);
}

TEST_F(Ars548DecoderTest, SensorStatusWithWrongSizeOrLengthIsRejected)
{
  EXPECT_FALSE(decoder_->process_packet(make_status_packet(
    opts([](SensorStatusOptions & o) { o.length = sensor_status_pdu_length + 1; }))));
  auto good = make_status_packet();
  EXPECT_FALSE(decoder_->process_packet(make_packet(good->data.data(), good->data.size() - 1)));
  EXPECT_TRUE(statuses_.empty());
}

TEST_F(Ars548DecoderTest, SensorStatusIsDecoded)
{
  const auto s = status_with({});
  EXPECT_EQ(s.timestamp_seconds, 100u);
  EXPECT_EQ(s.timestamp_nanoseconds, 5u);
  EXPECT_EQ(s.timestamp_sync_status, "1:SYNC_OK");
  EXPECT_EQ(s.sw_version_major, 3);
  EXPECT_EQ(s.sw_version_minor, 0);
  EXPECT_EQ(s.sw_version_patch, 9);
  EXPECT_FLOAT_EQ(s.longitudinal, 1.f);
  EXPECT_FLOAT_EQ(s.lateral, 2.f);
  EXPECT_FLOAT_EQ(s.vertical, 0.5f);
  EXPECT_FLOAT_EQ(s.pitch, 0.1f);
  EXPECT_EQ(s.plug_orientation, "1:PLUG_LEFT");
  EXPECT_FLOAT_EQ(s.length, 4.f);
  EXPECT_FLOAT_EQ(s.width, 2.f);
  EXPECT_FLOAT_EQ(s.height, 1.5f);
  EXPECT_FLOAT_EQ(s.wheel_base, 3.f);
  EXPECT_EQ(s.max_distance, 300);
  EXPECT_EQ(s.frequency_slot, "1:Mid (76.48 GHz)");
  EXPECT_EQ(s.cycle_time, 50);
  EXPECT_EQ(s.time_slot, 20);
  EXPECT_EQ(s.hcc, "1:Worldwide");
  EXPECT_EQ(s.power_save_standstill, "0:Off");
  EXPECT_EQ(s.sensor_ip_address0, "192.168.1.2");
  EXPECT_EQ(s.sensor_ip_address1, "10.0.0.7");
  EXPECT_EQ(s.configuration_counter, 9);
  EXPECT_EQ(s.longitudinal_velocity_status, "0:VDY_OK");
  EXPECT_EQ(s.characteristic_speed_status, "0:VDY_OK");
  EXPECT_EQ(s.radar_status, "1:STATE_OK");
  EXPECT_EQ(s.voltage_status, "Ok");
  EXPECT_EQ(s.temperature_status, "Ok");
  EXPECT_EQ(s.blockage_status, "4:None. 1:Self test passed");
  EXPECT_EQ(s.dynamics_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(s.internal_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(s.blockage_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(s.configuration_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(s.status_total_count, 1u);
  EXPECT_EQ(s.radar_invalid_count, 0u);
}

TEST_F(Ars548DecoderTest, SyncStatusCallbackReceivesTimesAndSyncFlag)
{
  status_with(opts([](SensorStatusOptions & o) {
    o.sync_status = sync_ok;
    o.sec = 100;
    o.nanosec = 5;
  }));
  status_with(opts([](SensorStatusOptions & o) {
    o.sync_status = sync_lost;
    o.sec = 101;
    o.nanosec = 6;
  }));
  ASSERT_EQ(syncs_.size(), 2u);
  EXPECT_EQ(std::get<0>(syncs_[0]), 3'000'000'004u);
  EXPECT_EQ(std::get<1>(syncs_[0]), 100'000'000'005u);
  EXPECT_TRUE(std::get<2>(syncs_[0]));
  EXPECT_EQ(std::get<1>(syncs_[1]), 101'000'000'006u);
  EXPECT_FALSE(std::get<2>(syncs_[1]));
}

TEST_F(Ars548DecoderTest, SyncStatusStrings)
{
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.sync_status = never_sync; }))
      .timestamp_sync_status,
    "2:NEVER_SYNC");
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.sync_status = sync_lost; }))
      .timestamp_sync_status,
    "3:SYNC_LOST");
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.sync_status = 9; })).timestamp_sync_status,
    "9:Invalid");
}

TEST_F(Ars548DecoderTest, EnumerationStrings)
{
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.plug = plug_right; })).plug_orientation,
    "0:PLUG_RIGHT");
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.plug = 5; })).plug_orientation, "5:Invalid");

  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.frequency_slot = frequency_slot_low; }))
      .frequency_slot,
    "0:Low (76.23 GHz)");
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.frequency_slot = frequency_slot_high; }))
      .frequency_slot,
    "2:High (76.73 GHz)");
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.frequency_slot = 7; })).frequency_slot,
    "7:Invalid");

  EXPECT_EQ(status_with(opts([](SensorStatusOptions & o) { o.hcc = hcc_japan; })).hcc, "2:Japan");
  EXPECT_EQ(status_with(opts([](SensorStatusOptions & o) { o.hcc = 0; })).hcc, "0:Invalid hcc");

  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.powersave = powersave_standstill_on; }))
      .power_save_standstill,
    "1:On");
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.powersave = 4; })).power_save_standstill,
    "4:Invalid");
}

TEST_F(Ars548DecoderTest, VdyStatesRaiseDynamicsDiagnosticsExceptCharacteristicSpeed)
{
  auto s = status_with(opts([](SensorStatusOptions & o) { o.vdy = vdy_notok; }));
  EXPECT_EQ(s.longitudinal_velocity_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.longitudinal_acceleration_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.lateral_acceleration_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.yaw_rate_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.steering_angle_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.driving_direction_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.characteristic_speed_status, "1:VDY_NOTOK");
  EXPECT_EQ(s.dynamics_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::WARN);

  s = status_with(opts([](SensorStatusOptions & o) { o.vdy = 6; }));
  EXPECT_EQ(s.driving_direction_status, "6:Invalid");
  EXPECT_EQ(s.dynamics_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::WARN);

  // Diagnostics are recomputed for each status packet
  s = status_with(opts([](SensorStatusOptions & o) { o.vdy = vdy_ok; }));
  EXPECT_EQ(s.dynamics_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(Ars548DecoderTest, RadarStateSetsInternalDiagnostics)
{
  auto s = status_with(opts([](SensorStatusOptions & o) { o.radar_status = state_init; }));
  EXPECT_EQ(s.radar_status, "0:STATE_INIT");
  EXPECT_EQ(s.internal_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(s.radar_invalid_count, 0u);

  s = status_with(opts([](SensorStatusOptions & o) { o.radar_status = state_invalid; }));
  EXPECT_EQ(s.radar_status, "2:STATE_INVALID");
  EXPECT_EQ(s.internal_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(s.radar_invalid_count, 1u);

  // Characterization: an unknown state is reported as invalid but does not raise the diagnostics
  s = status_with(opts([](SensorStatusOptions & o) { o.radar_status = 9; }));
  EXPECT_EQ(s.radar_status, "9:Invalid");
  EXPECT_EQ(s.internal_diagnostics_status, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(Ars548DecoderTest, VoltageAndTemperatureBitsAreListedAndRaiseSeverity)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  auto s = status_with(opts([](SensorStatusOptions & o) {
    o.voltage = 0x02;
    o.temperature = 0x02;
  }));
  EXPECT_EQ(s.voltage_status, "Past undervoltage");
  EXPECT_EQ(s.temperature_status, "Past undertemperature");
  EXPECT_EQ(s.internal_diagnostics_status, DS::WARN);

  s = status_with(opts([](SensorStatusOptions & o) {
    o.voltage = 0x08;
    o.temperature = 0x08;
  }));
  EXPECT_EQ(s.voltage_status, "Past overvoltage");
  EXPECT_EQ(s.temperature_status, "Past overtemperature");
  EXPECT_EQ(s.internal_diagnostics_status, DS::WARN);

  s = status_with(opts([](SensorStatusOptions & o) {
    o.voltage = 0x01;
    o.temperature = 0x00;
  }));
  EXPECT_EQ(s.voltage_status, "Current undervoltage");
  EXPECT_EQ(s.temperature_status, "Ok");
  EXPECT_EQ(s.internal_diagnostics_status, DS::ERROR);

  s = status_with(opts([](SensorStatusOptions & o) {
    o.voltage = 0x04;
    o.temperature = 0x01;
  }));
  EXPECT_EQ(s.voltage_status, "Current overvoltage");
  EXPECT_EQ(s.temperature_status, "Current undertemperature");
  EXPECT_EQ(s.internal_diagnostics_status, DS::ERROR);

  s = status_with(opts([](SensorStatusOptions & o) {
    o.voltage = 0x0F;
    o.temperature = 0x04;
  }));
  EXPECT_EQ(
    s.voltage_status,
    "Current undervoltage, Past undervoltage, Current overvoltage, Past overvoltage");
  EXPECT_EQ(s.temperature_status, "Current overtemperature");
  EXPECT_EQ(s.internal_diagnostics_status, DS::ERROR);

  s = status_with(opts([](SensorStatusOptions & o) {
    o.voltage = 0x00;
    o.temperature = 0x0B;
  }));
  EXPECT_EQ(s.voltage_status, "Ok");
  EXPECT_EQ(
    s.temperature_status, "Current undertemperature, Past undertemperature, Past overtemperature");
}

TEST_F(Ars548DecoderTest, BlockageStatusStringsAndDiagnostics)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  // config: status ok >= 3, warn >= 2; test ok >= 1, warn >= 1
  auto s = status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x04; }));
  EXPECT_EQ(s.blockage_status, "4:None. 0:Self test failed");
  EXPECT_EQ(s.blockage_diagnostics_status, DS::ERROR);  // test level 0 < warn level 1

  s = status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x23; }));
  EXPECT_EQ(s.blockage_status, "3:Low. 2:Self test ongoing");
  EXPECT_EQ(s.blockage_diagnostics_status, DS::OK);

  s = status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x12; }));
  EXPECT_EQ(s.blockage_status, "2:Mid. 1:Self test passed");
  EXPECT_EQ(s.blockage_diagnostics_status, DS::WARN);

  s = status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x11; }));
  EXPECT_EQ(s.blockage_status, "1:High. 1:Self test passed");
  EXPECT_EQ(s.blockage_diagnostics_status, DS::ERROR);

  s = status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x10; }));
  EXPECT_EQ(s.blockage_status, "0:Blind. 1:Self test passed");
  EXPECT_EQ(s.blockage_diagnostics_status, DS::ERROR);

  s = status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x35; }));
  EXPECT_EQ(s.blockage_status, "5:Invalid3:Invalid");
  EXPECT_EQ(s.blockage_diagnostics_status, DS::ERROR);
}

TEST_F(Ars548DecoderTest, EqualOkAndWarnBlockageLevelsEscalateStraightToError)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  config_->blockage_status_level_ok = 2;
  config_->blockage_status_level_warn = 2;
  config_->blockage_test_level_ok = 1;
  config_->blockage_test_level_warn = 1;
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x13; }))
      .blockage_diagnostics_status,
    DS::OK);
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.blockage = 0x11; }))
      .blockage_diagnostics_status,
    DS::ERROR);
}

TEST_F(Ars548DecoderTest, ImplausibleConfigurationRaisesConfigurationDiagnostics)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 0; }))
      .configuration_diagnostics_status,
    DS::WARN);
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.time_slot = 0; }))
      .configuration_diagnostics_status,
    DS::WARN);
  EXPECT_EQ(status_with({}).configuration_diagnostics_status, DS::OK);
}

TEST_F(Ars548DecoderTest, EachImplausibleVehicleDimensionRaisesConfigurationDiagnostics)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.ego_length = 0.f; }))
      .configuration_diagnostics_status,
    DS::WARN);
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.ego_width = 0.f; }))
      .configuration_diagnostics_status,
    DS::WARN);
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.ego_height = 0.f; }))
      .configuration_diagnostics_status,
    DS::WARN);
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.ego_wheelbase = 0.f; }))
      .configuration_diagnostics_status,
    DS::WARN);
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) { o.max_distance = 0; }))
      .configuration_diagnostics_status,
    DS::WARN);
  // The smallest positive values are plausible
  EXPECT_EQ(
    status_with(opts([](SensorStatusOptions & o) {
      o.ego_length = 0.01f;
      o.ego_width = 0.01f;
      o.ego_height = 0.01f;
      o.ego_wheelbase = 0.01f;
      o.max_distance = 1;
    }))
      .configuration_diagnostics_status,
    DS::OK);
}

TEST_F(Ars548DecoderTest, DroppedGapIsCountedOnlyAboveTheThreshold)
{
  // The threshold is 875 ms for a 50 ms cycle (see the characterization test above): a gap of
  // exactly that is not dropped. The first packet's nanoseconds matter for the gap.
  const auto status = [&]() {
    return status_with(opts([](SensorStatusOptions & o) { o.cycle_time = 50; }));
  };
  status();
  decoder_->process_packet(make_detection_packet(10, 400'000'000, 0));
  decoder_->process_packet(make_detection_packet(10, 800'000'000, 0));  // gap 400 ms
  EXPECT_EQ(status().detection_dropped_dt_count, 0u);
  decoder_->process_packet(make_detection_packet(11, 675'000'000, 0));  // gap exactly 875 ms
  EXPECT_EQ(status().detection_dropped_dt_count, 0u);
  decoder_->process_packet(make_detection_packet(12, 550'000'001, 0));  // gap 875.000001 ms
  EXPECT_EQ(status().detection_dropped_dt_count, 1u);

  decoder_->process_packet(make_object_packet(10, 400'000'000, 0, max_objects_common));
  decoder_->process_packet(make_object_packet(10, 800'000'000, 0, max_objects_common));
  EXPECT_EQ(status().object_dropped_dt_count, 0u);
  decoder_->process_packet(make_object_packet(11, 675'000'000, 0, max_objects_common));
  EXPECT_EQ(status().object_dropped_dt_count, 0u);
  decoder_->process_packet(make_object_packet(12, 550'000'001, 0, max_objects_common));
  EXPECT_EQ(status().object_dropped_dt_count, 1u);
}

TEST_F(Ars548DecoderTest, EmptyListsAreCountedOnlyWhenTheyAreEmpty)
{
  status_with({});
  std::vector<DetectionPacket> one(1);
  decoder_->process_packet(make_detection_packet(10, 0, 0));          // first: not counted at all
  decoder_->process_packet(make_detection_packet(10, 1000, 1, one));  // not empty
  auto s = status_with({});
  EXPECT_EQ(s.detection_total_count, 1u);
  EXPECT_EQ(s.detection_empty_count, 0u);
  decoder_->process_packet(make_detection_packet(10, 2000, 0));  // empty
  s = status_with({});
  EXPECT_EQ(s.detection_total_count, 2u);
  EXPECT_EQ(s.detection_empty_count, 1u);

  decoder_->process_packet(make_object_packet(10, 0, 0, max_objects_common));
  decoder_->process_packet(
    make_object_packet(10, 1000, 1, max_objects_common, {ObjectPacket{}}));  // not empty
  s = status_with({});
  EXPECT_EQ(s.object_total_count, 1u);
  EXPECT_EQ(s.object_empty_count, 0u);
  decoder_->process_packet(make_object_packet(10, 2000, 0, max_objects_common));
  s = status_with({});
  EXPECT_EQ(s.object_total_count, 2u);
  EXPECT_EQ(s.object_empty_count, 1u);
}

}  // namespace nebula::drivers::continental_ars548

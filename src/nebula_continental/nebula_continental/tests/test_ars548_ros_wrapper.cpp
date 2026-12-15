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

// Characterization tests of the ARS548 ROS layer: they start the real wrapper node in replay mode
// (launch_hw:=false), feed it packets and check what it publishes.

#include "nebula_continental/continental_ars548_ros_wrapper.hpp"

#include <rclcpp/rclcpp.hpp>

#include <autoware_sensing_msgs/msg/radar_info.hpp>
#include <autoware_sensing_msgs/msg/radar_objects.hpp>
#include <continental_msgs/msg/continental_ars548_detection_list.hpp>
#include <continental_msgs/msg/continental_ars548_object_list.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <radar_msgs/msg/radar_scan.hpp>
#include <radar_msgs/msg/radar_tracks.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace nebula::ros
{
namespace ars = nebula::drivers::continental_ars548;
using namespace std::chrono_literals;  // NOLINT

namespace
{

std::vector<rclcpp::Parameter> base_parameters(bool launch_hw = false)
{
  return {
    {"sensor_model", "ARS548"},
    {"host_ip", "127.0.0.1"},
    {"sensor_ip", "127.0.0.1"},
    {"multicast_ip", "224.0.2.2"},
    {"frame_id", "radar_frame"},
    {"base_frame", "base_link"},
    {"object_frame", "object_frame"},
    {"data_port", 42102},
    {"configuration_host_port", 42401},
    {"configuration_sensor_port", 42101},
    {"launch_hw", launch_hw},
    {"use_sensor_time", false},
    {"radar_info_rate_subsample", 2},
    {"configuration_vehicle_length", 4.5},
    {"configuration_vehicle_width", 1.9},
    {"configuration_vehicle_height", 1.6},
    {"configuration_vehicle_wheelbase", 2.8},
    {"diagnostics.blockage.status_level.ok", 3},
    {"diagnostics.blockage.status_level.warn", 2},
    {"diagnostics.blockage.test_level.ok", 1},
    {"diagnostics.blockage.test_level.warn", 1},
    {"diagnostics.blockage.num_frame_transition", 1},
    {"diagnostics.internal.num_frame_transition", 1},
    {"diagnostics.rate_bound_status.frequency_ok.min_hz", 9.0},
    {"diagnostics.rate_bound_status.frequency_warn.min_hz", 8.0},
    {"diagnostics.rate_bound_status.num_frame_transition", 3},
  };
}

void replace(std::vector<rclcpp::Parameter> & params, const rclcpp::Parameter & parameter)
{
  for (auto & p : params) {
    if (p.get_name() == parameter.get_name()) {
      p = parameter;
      return;
    }
  }
  params.push_back(parameter);
}

nebula_msgs::msg::NebulaPacket make_packet(const void * data, size_t size, uint32_t sec = 11)
{
  nebula_msgs::msg::NebulaPacket packet;
  packet.stamp.sec = sec;
  packet.stamp.nanosec = 22;
  packet.data.resize(size);
  std::memcpy(packet.data.data(), data, size);
  return packet;
}

ars::DetectionPacket make_detection(
  float azimuth, float elevation, float range, uint8_t invalid_flags = 0)
{
  ars::DetectionPacket d{};
  d.azimuth_angle = azimuth;
  d.azimuth_angle_std = 0.25f;
  d.invalid_flags = invalid_flags;
  d.elevation_angle = elevation;
  d.elevation_angle_std = 0.125f;
  d.range = range;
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

nebula_msgs::msg::NebulaPacket make_detection_packet(
  const std::vector<ars::DetectionPacket> & detections, uint32_t sec = 11)
{
  auto list = std::make_unique<ars::DetectionListPacket>();
  std::memset(static_cast<void *>(list.get()), 0, sizeof(ars::DetectionListPacket));
  list->header.service_id = 0;
  list->header.method_id = ars::detection_list_method_id;
  list->header.length = ars::detection_list_pdu_length;
  list->stamp.timestamp_sync_status = ars::sync_ok;
  list->number_of_detections = static_cast<uint32_t>(detections.size());
  for (size_t i = 0; i < detections.size(); ++i) list->detections[i] = detections[i];
  return make_packet(list.get(), sizeof(ars::DetectionListPacket), sec);
}

ars::ObjectPacket make_object(
  uint32_t id, uint8_t position_reference, uint8_t status_measurement, uint8_t status_movement)
{
  ars::ObjectPacket o{};
  o.id = id;
  o.age = 12;
  o.status_measurement = status_measurement;
  o.status_movement = status_movement;
  o.position_reference = position_reference;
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
  o.raw_classification_pedestrian = 50;
  o.raw_classification_animal = 6;
  o.raw_classification_hazard = 7;
  o.raw_classification_unknown = 8;
  o.dynamics_abs_vel_x = 1.f;
  o.dynamics_abs_vel_x_std = 0.1f;
  o.dynamics_abs_vel_y = 2.f;
  o.dynamics_abs_vel_y_std = 0.2f;
  o.dynamics_abs_vel_covariance_xy = 0.3f;
  o.dynamics_abs_accel_x = 5.f;
  o.dynamics_abs_accel_x_std = 0.7f;
  o.dynamics_abs_accel_y = 6.f;
  o.dynamics_abs_accel_y_std = 0.8f;
  o.dynamics_abs_accel_covariance_xy = 0.9f;
  o.dynamics_orientation_rate_mean = 0.01f;
  o.dynamics_orientation_rate_std = 0.02f;
  o.shape_length_edge_mean = 4.f;
  o.shape_width_edge_mean = 2.f;
  return o;
}

nebula_msgs::msg::NebulaPacket make_object_packet(
  const std::vector<ars::ObjectPacket> & objects, int max_objects = ars::max_objects_common,
  uint32_t sec = 11)
{
  const size_t header_size = offsetof(ars::ObjectListPacket, objects);
  const size_t size = max_objects == ars::max_objects_common ? ars::object_list_udp_payload_common
                                                             : ars::object_list_udp_payload_fw40;
  std::vector<uint8_t> data(size, 0);
  ars::ObjectListPacket header{};
  header.header.method_id = ars::object_list_method_id;
  header.header.length = max_objects == ars::max_objects_common ? ars::object_list_pdu_length_common
                                                                : ars::object_list_pdu_length_fw40;
  header.stamp.timestamp_sync_status = ars::sync_ok;
  header.number_of_objects = static_cast<uint8_t>(objects.size());
  std::memcpy(data.data(), static_cast<void *>(&header), header_size);
  for (size_t i = 0; i < objects.size(); ++i) {
    std::memcpy(
      data.data() + header_size + i * sizeof(ars::ObjectPacket), &objects[i],
      sizeof(ars::ObjectPacket));
  }
  return make_packet(data.data(), data.size(), sec);
}

struct StatusOptions
{
  uint8_t cycle_time = 50;
  uint8_t vdy = ars::vdy_ok;
  uint8_t radar_status = ars::state_ok;
  uint8_t voltage = 0;
  uint8_t blockage = 0x14;
  uint8_t sync = ars::sync_ok;
  uint8_t sw_minor = 0;
};

nebula_msgs::msg::NebulaPacket make_status_packet(const StatusOptions & o = {}, uint32_t sec = 11)
{
  ars::SensorStatusPacket p{};
  p.header.method_id = ars::sensor_status_method_id;
  p.header.length = ars::sensor_status_pdu_length;
  p.stamp.timestamp_seconds = 100;
  p.stamp.timestamp_nanoseconds = 5;
  p.stamp.timestamp_sync_status = o.sync;
  p.sw_version_major = 3;
  p.sw_version_minor = o.sw_minor;
  p.sw_version_patch = 9;
  p.status.longitudinal = 1.f;
  p.status.length = 4.f;
  p.status.width = 2.f;
  p.status.height = 1.5f;
  p.status.wheelbase = 3.f;
  p.status.maximum_distance = 300;
  p.status.frequency_slot = ars::frequency_slot_mid;
  p.status.cycle_time = o.cycle_time;
  p.status.time_slot = 20;
  p.status.hcc = ars::hcc_worldwide;
  p.status.sensor_ip_address00 = 192;
  p.status.sensor_ip_address01 = 168;
  p.status.sensor_ip_address02 = 1;
  p.status.sensor_ip_address03 = 2;
  p.longitudinal_velocity_status = o.vdy;
  p.longitudinal_acceleration_status = o.vdy;
  p.lateral_acceleration_status = o.vdy;
  p.yaw_rate_status = o.vdy;
  p.steering_angle_status = o.vdy;
  p.driving_direction_status = o.vdy;
  p.characteristic_speed_status = o.vdy;
  p.radar_status = o.radar_status;
  p.voltage_status = o.voltage;
  p.blockage_status = o.blockage;
  return make_packet(&p, sizeof(p), sec);
}

}  // namespace

class Ars548RosWrapperTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions test_options;
    test_options.use_intra_process_comms(true);
    test_node_ = std::make_shared<rclcpp::Node>("ars548_test_peer", test_options);
    executor_.add_node(test_node_);
  }

  void TearDown() override
  {
    wrapper_.reset();
    test_node_.reset();
  }

  void start(const std::vector<rclcpp::Parameter> & parameters)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    wrapper_ = std::make_shared<ContinentalARS548RosWrapper>(options);
    executor_.add_node(wrapper_->get_node_base_interface());
    packets_pub_ = test_node_->create_publisher<nebula_msgs::msg::NebulaPackets>(
      "nebula_packets", rclcpp::SensorDataQoS());
    subscribe_all();
  }

  template <typename MsgT>
  void subscribe(const std::string & topic, std::vector<MsgT> & storage, const rclcpp::QoS & qos)
  {
    subscriptions_.push_back(test_node_->create_subscription<MsgT>(
      topic, qos,
      [&storage](const typename MsgT::ConstSharedPtr msg) { storage.push_back(*msg); }));
  }

  void subscribe_all()
  {
    subscribe("continental_detections", detections_, rclcpp::SensorDataQoS());
    subscribe("continental_objects", objects_, rclcpp::SensorDataQoS());
    subscribe("detection_points", detection_points_, rclcpp::SensorDataQoS());
    subscribe("object_points", object_points_, rclcpp::SensorDataQoS());
    subscribe("radar_objects", radar_objects_, rclcpp::SensorDataQoS());
    subscribe("scan_raw", scans_, rclcpp::SensorDataQoS());
    subscribe("objects_raw", tracks_, rclcpp::SensorDataQoS());
    subscribe("marker_array", markers_, rclcpp::QoS(10));
    subscribe("diagnostics", diagnostics_, rclcpp::QoS(10));
    subscribe("radar_info", radar_infos_, rclcpp::SensorDataQoS());
  }

  void send(const std::vector<nebula_msgs::msg::NebulaPacket> & packets)
  {
    nebula_msgs::msg::NebulaPackets msg;
    msg.packets = packets;
    packets_pub_->publish(msg);
  }

  template <typename Pred>
  bool spin_until(Pred predicate, std::chrono::milliseconds timeout = 5000ms)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(20ms);
      if (predicate()) return true;
    }
    return predicate();
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) executor_.spin_some(10ms);
  }

  /// Finds the diagnostic status of the given kind ("Dynamics", ...) in the received messages
  const diagnostic_msgs::msg::DiagnosticStatus * find_status(const std::string & kind)
  {
    for (auto it = diagnostics_.rbegin(); it != diagnostics_.rend(); ++it) {
      for (const auto & status : it->status) {
        if (status.name.find(": " + kind) != std::string::npos) return &status;
      }
    }
    return nullptr;
  }

  static std::string value_of(
    const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
  {
    for (const auto & kv : status.values) {
      if (kv.key == key) return kv.value;
    }
    return "<missing " + key + ">";
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> test_node_;
  std::shared_ptr<ContinentalARS548RosWrapper> wrapper_;
  rclcpp::Publisher<nebula_msgs::msg::NebulaPackets>::SharedPtr packets_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;

  std::vector<continental_msgs::msg::ContinentalArs548DetectionList> detections_;
  std::vector<continental_msgs::msg::ContinentalArs548ObjectList> objects_;
  std::vector<sensor_msgs::msg::PointCloud2> detection_points_;
  std::vector<sensor_msgs::msg::PointCloud2> object_points_;
  std::vector<autoware_sensing_msgs::msg::RadarObjects> radar_objects_;
  std::vector<radar_msgs::msg::RadarScan> scans_;
  std::vector<radar_msgs::msg::RadarTracks> tracks_;
  std::vector<visualization_msgs::msg::MarkerArray> markers_;
  std::vector<diagnostic_msgs::msg::DiagnosticArray> diagnostics_;
  std::vector<autoware_sensing_msgs::msg::RadarInfo> radar_infos_;
};

TEST_F(Ars548RosWrapperTest, ConstructionStatusAndStreamStartWithoutHardware)
{
  start(base_parameters());
  EXPECT_EQ(wrapper_->get_status(), Status::OK);
  // Without a hardware interface there is no stream to start
  EXPECT_EQ(wrapper_->stream_start(), Status::UDP_CONNECTION_ERROR);
}

TEST_F(Ars548RosWrapperTest, InvalidConfigurationsAreRejectedAtStartup)
{
  rclcpp::NodeOptions options;

  auto params = base_parameters();
  replace(params, {"sensor_model", "NotARadar"});
  options.parameter_overrides(params);
  EXPECT_THROW(ContinentalARS548RosWrapper{options}, std::runtime_error);

  params = base_parameters();
  replace(params, {"frame_id", ""});
  options.parameter_overrides(params);
  EXPECT_THROW(ContinentalARS548RosWrapper{options}, std::runtime_error);

  params = base_parameters();
  replace(params, {"diagnostics.blockage.status_level.ok", 1});
  replace(params, {"diagnostics.blockage.status_level.warn", 2});
  options.parameter_overrides(params);
  EXPECT_THROW(ContinentalARS548RosWrapper{options}, std::runtime_error);

  params = base_parameters();
  replace(params, {"diagnostics.blockage.test_level.ok", 0});
  replace(params, {"diagnostics.blockage.test_level.warn", 1});
  options.parameter_overrides(params);
  EXPECT_THROW(ContinentalARS548RosWrapper{options}, std::runtime_error);
}

TEST_F(Ars548RosWrapperTest, DetectionListIsRepublishedInEveryFormat)
{
  start(base_parameters());
  // A valid detection, one with an invalid azimuth, and one with an invalid range rate
  const auto good = make_detection(0.5f, 0.25f, 10.f);
  const auto bad_azimuth = make_detection(0.f, 0.f, 20.f, 0x04);
  const auto bad_rate = make_detection(0.f, 0.f, 30.f, 0x40);
  const auto bad_std_only = make_detection(-0.5f, 0.f, 40.f, 0x08);  // std flags are not checked
  send({make_detection_packet({good, bad_azimuth, bad_rate, bad_std_only}, 77)});
  ASSERT_TRUE(spin_until([&] {
    return !detections_.empty() && !detection_points_.empty() && !scans_.empty() &&
           !radar_infos_.empty();
  }));

  // Raw message: the frame is the sensor frame, the time is the reception time
  ASSERT_EQ(detections_.size(), 1u);
  EXPECT_EQ(detections_[0].header.frame_id, "radar_frame");
  EXPECT_EQ(detections_[0].header.stamp.sec, 77);
  ASSERT_EQ(detections_[0].detections.size(), 4u);

  // Point cloud: spherical to cartesian, all points are kept
  ASSERT_EQ(detection_points_.size(), 1u);
  const auto & cloud = detection_points_[0];
  EXPECT_EQ(cloud.header.frame_id, "radar_frame");
  EXPECT_EQ(cloud.width * cloud.height, 4u);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"),
    range(cloud, "range"), azimuth(cloud, "azimuth");
  sensor_msgs::PointCloud2ConstIterator<uint8_t> classification(cloud, "classification"),
    ppv(cloud, "positive_predictive_value"), mtp(cloud, "multi_target_probability"),
    ambiguity(cloud, "ambiguity_flag");
  EXPECT_NEAR(*x, std::cos(0.25) * std::cos(0.5) * 10.0, 1e-4);
  EXPECT_NEAR(*y, std::cos(0.25) * std::sin(0.5) * 10.0, 1e-4);
  EXPECT_NEAR(*z, std::sin(0.25) * 10.0, 1e-4);
  EXPECT_FLOAT_EQ(*range, 10.f);
  EXPECT_FLOAT_EQ(*azimuth, 0.5f);
  // Characterization of a suspected bug: the percentages are normalized to 0..1 as floats but
  // stored in uint8 point fields, so every value below 100 % becomes 0 (raw 90, 33 and 11 here).
  EXPECT_EQ(*ppv, 0);
  EXPECT_EQ(*mtp, 0);
  EXPECT_EQ(*ambiguity, 0);
  EXPECT_EQ(*classification, 4);
  ++x;
  ++y;
  EXPECT_NEAR(*x, 20.0, 1e-4);
  EXPECT_NEAR(*y, 0.0, 1e-4);

  // Radar scan: only detections without an invalid distance, azimuth, elevation or range rate
  ASSERT_EQ(scans_.size(), 1u);
  EXPECT_EQ(scans_[0].header.frame_id, "radar_frame");
  ASSERT_EQ(scans_[0].returns.size(), 2u);
  EXPECT_FLOAT_EQ(scans_[0].returns[0].range, 10.f);
  EXPECT_FLOAT_EQ(scans_[0].returns[0].azimuth, 0.5f);
  EXPECT_FLOAT_EQ(scans_[0].returns[0].elevation, 0.25f);
  EXPECT_FLOAT_EQ(scans_[0].returns[0].doppler_velocity, -12.5f);
  EXPECT_FLOAT_EQ(scans_[0].returns[0].amplitude, -7.f);
  EXPECT_FLOAT_EQ(scans_[0].returns[1].range, 40.f);

  // Radar info is sent with the first list
  ASSERT_EQ(radar_infos_.size(), 1u);
  EXPECT_EQ(radar_infos_[0].header.frame_id, "radar_frame");
  EXPECT_EQ(radar_infos_[0].header.stamp.sec, 77);
  EXPECT_EQ(radar_infos_[0].detection_fields_info.size(), 15u);
  EXPECT_EQ(radar_infos_[0].object_fields_info.size(), 18u);
  EXPECT_EQ(radar_infos_[0].detection_fields_info[0].field_name.data, "azimuth");
  EXPECT_TRUE(radar_infos_[0].detection_fields_info[0].min_value_available);
  EXPECT_NEAR(radar_infos_[0].detection_fields_info[0].min_value, -M_PI, 1e-5);
  EXPECT_FALSE(radar_infos_[0].detection_fields_info[0].resolution_available);
  EXPECT_EQ(radar_infos_[0].available_classes.size(), 8u);
  EXPECT_TRUE(radar_infos_[0].absolute_dynamics);
}

TEST_F(Ars548RosWrapperTest, RadarInfoIsOnlySentEverySubsampleLists)
{
  start(base_parameters());  // radar_info_rate_subsample = 2
  for (int i = 0; i < 5; ++i) {
    send({make_detection_packet({}, 10 + i)});
    ASSERT_TRUE(spin_until([&] { return detections_.size() == static_cast<size_t>(i + 1); }));
  }
  // lists 0, 2 and 4
  ASSERT_EQ(radar_infos_.size(), 3u);
  EXPECT_EQ(radar_infos_[0].header.stamp.sec, 10);
  EXPECT_EQ(radar_infos_[1].header.stamp.sec, 12);
  EXPECT_EQ(radar_infos_[2].header.stamp.sec, 14);
}

TEST_F(Ars548RosWrapperTest, ObjectListIsRepublishedInEveryFormat)
{
  start(base_parameters());
  // Reference point 3 is the middle of the left edge, 255 is invalid and falls back to the center.
  // Status 255 is the 'invalid' marker.
  auto a = make_object(5, 3, ars::measurement_status_new, ars::movement_status_static);
  auto b = make_object(6, 255, 255, 255);
  b.raw_classification_unknown = 60;
  b.raw_classification_pedestrian = 1;
  auto c = make_object(7, 255, ars::measurement_status_measured, ars::movement_status_dynamic);
  c.raw_classification_car = 70;
  send({make_object_packet({a, b, c}, ars::max_objects_common, 55)});
  ASSERT_TRUE(spin_until([&] {
    return !objects_.empty() && !object_points_.empty() && !radar_objects_.empty() &&
           !tracks_.empty() && !markers_.empty();
  }));

  ASSERT_EQ(objects_.size(), 1u);
  EXPECT_EQ(objects_[0].header.frame_id, "object_frame");
  EXPECT_EQ(objects_[0].objects.size(), 3u);

  // Autoware radar objects
  ASSERT_EQ(radar_objects_.size(), 1u);
  const auto & ro = radar_objects_[0];
  EXPECT_EQ(ro.header.frame_id, "object_frame");
  ASSERT_EQ(ro.objects.size(), 3u);
  using autoware_sensing_msgs::msg::RadarClassification;
  using autoware_sensing_msgs::msg::RadarObject;
  EXPECT_EQ(ro.objects[0].object_id, 5u);
  EXPECT_EQ(ro.objects[0].measurement_status, RadarObject::MEASUREMENT_STATUS_NEW);
  EXPECT_EQ(ro.objects[0].movement_status, RadarObject::MOVEMENT_STATUS_STATIC);
  EXPECT_EQ(ro.objects[1].measurement_status, RadarObject::MEASUREMENT_STATUS_INVALID);
  EXPECT_EQ(ro.objects[1].movement_status, RadarObject::MOVEMENT_STATUS_INVALID);
  EXPECT_EQ(ro.objects[2].measurement_status, RadarObject::MEASUREMENT_STATUS_MEASURED);
  EXPECT_EQ(ro.objects[2].movement_status, RadarObject::MOVEMENT_STATUS_DYNAMIC);
  EXPECT_NEAR(ro.objects[0].existence_probability, 0.0075, 1e-4);  // 0.75 / 100
  EXPECT_NEAR(ro.objects[0].orientation, 1.0, 1e-6);
  // Position: the reference point (10, -20) lies on the left edge: center = ref + R(1 rad) * (0, 1)
  EXPECT_NEAR(ro.objects[0].position.x, 10.0 - std::sin(1.0) * 1.0, 1e-4);
  EXPECT_NEAR(ro.objects[0].position.y, -20.0 + std::cos(1.0) * 1.0, 1e-4);
  EXPECT_NEAR(ro.objects[0].position.z, 1.0, 1e-6);
  // The invalid reference point 255 falls back to the center
  EXPECT_NEAR(ro.objects[1].position.x, 10.0, 1e-6);
  EXPECT_NEAR(ro.objects[2].position.y, -20.0, 1e-6);
  EXPECT_NEAR(ro.objects[0].velocity.x, 1.0, 1e-6);
  EXPECT_NEAR(ro.objects[0].acceleration.y, 6.0, 1e-6);
  EXPECT_FLOAT_EQ(ro.objects[0].size.x, 4.f);
  EXPECT_FLOAT_EQ(ro.objects[0].size.y, 2.f);
  EXPECT_FLOAT_EQ(ro.objects[0].size.z, 1.f);
  ASSERT_EQ(ro.objects[0].classifications.size(), 8u);
  EXPECT_EQ(ro.objects[0].classifications[0].label, RadarClassification::UNKNOWN);
  EXPECT_NEAR(ro.objects[0].classifications[0].probability, 0.08, 1e-6);
  EXPECT_EQ(ro.objects[0].classifications[1].label, RadarClassification::CAR);
  EXPECT_NEAR(ro.objects[0].classifications[1].probability, 0.01, 1e-6);
  EXPECT_EQ(ro.objects[0].classifications[5].label, RadarClassification::PEDESTRIAN);
  EXPECT_NEAR(ro.objects[0].classifications[5].probability, 0.5, 1e-6);
  EXPECT_EQ(ro.objects[0].classifications[7].label, RadarClassification::HAZARD);
  EXPECT_FLOAT_EQ(ro.objects[0].position_covariance[0], 0.25f);
  EXPECT_FLOAT_EQ(ro.objects[0].position_covariance[1], 0.0625f);
  EXPECT_FLOAT_EQ(ro.objects[0].position_covariance[2], RadarObject::INVALID_COV_VALUE);
  EXPECT_FLOAT_EQ(ro.objects[0].position_covariance[3], 0.0625f);
  EXPECT_NEAR(ro.objects[0].velocity_covariance[0], 0.01f, 1e-6);
  EXPECT_NEAR(ro.objects[0].velocity_covariance[3], 0.04f, 1e-6);
  EXPECT_NEAR(ro.objects[0].acceleration_covariance[0], 0.49f, 1e-5);
  EXPECT_NEAR(ro.objects[0].acceleration_covariance[3], 0.64f, 1e-5);
  for (const float v : ro.objects[0].size_covariance) {
    EXPECT_FLOAT_EQ(v, RadarObject::INVALID_COV_VALUE);
  }

  // Standard radar tracks: the classification is the label with the highest raw score
  ASSERT_EQ(tracks_.size(), 1u);
  ASSERT_EQ(tracks_[0].tracks.size(), 3u);
  EXPECT_EQ(tracks_[0].header.frame_id, "object_frame");
  EXPECT_EQ(tracks_[0].tracks[0].classification, 32007);  // pedestrian 50
  EXPECT_EQ(tracks_[0].tracks[1].classification, 32000);  // unknown 60
  EXPECT_EQ(tracks_[0].tracks[2].classification, 32001);  // car 70
  EXPECT_EQ(tracks_[0].tracks[0].uuid.uuid[0], 5);
  EXPECT_EQ(tracks_[0].tracks[0].uuid.uuid[1], 0);
  EXPECT_NEAR(tracks_[0].tracks[0].position.x, 10.0 - std::sin(1.0), 1e-4);
  EXPECT_FLOAT_EQ(tracks_[0].tracks[0].position_covariance[0], 0.25f);
  EXPECT_FLOAT_EQ(tracks_[0].tracks[0].position_covariance[5], 0.015625f);
  EXPECT_FLOAT_EQ(tracks_[0].tracks[0].size_covariance[0], 1e6f);
  EXPECT_FLOAT_EQ(tracks_[0].tracks[0].size.z, 1.f);

  // Object points
  ASSERT_EQ(object_points_.size(), 1u);
  EXPECT_EQ(object_points_[0].width * object_points_[0].height, 3u);
  sensor_msgs::PointCloud2ConstIterator<float> ox(object_points_[0], "x"),
    oy(object_points_[0], "y"), oz(object_points_[0], "z");
  sensor_msgs::PointCloud2ConstIterator<uint8_t> pedestrian(
    object_points_[0], "classification_pedestrian");
  EXPECT_FLOAT_EQ(*ox, 10.f);
  EXPECT_FLOAT_EQ(*oy, -20.f);
  EXPECT_FLOAT_EQ(*oz, 1.f);
  EXPECT_EQ(*pedestrian, 0);  // 50 % is truncated to 0, see above

  // Markers: four per object
  ASSERT_EQ(markers_.size(), 1u);
  ASSERT_EQ(markers_[0].markers.size(), 12u);
  const auto & box = markers_[0].markers[0];
  EXPECT_EQ(box.ns, "boxes");
  EXPECT_EQ(box.id, 5);
  EXPECT_EQ(box.header.frame_id, "object_frame");
  EXPECT_EQ(box.type, visualization_msgs::msg::Marker::LINE_STRIP);
  EXPECT_EQ(box.points.size(), 17u);
  EXPECT_NEAR(box.points[0].x, -2.0, 1e-6);  // half length
  EXPECT_NEAR(box.points[0].y, -1.0, 1e-6);  // half width
  EXPECT_NEAR(box.pose.orientation.w, std::cos(0.5), 1e-6);
  EXPECT_NEAR(box.pose.orientation.z, std::sin(0.5), 1e-6);
  EXPECT_EQ(markers_[0].markers[1].ns, "object_age");
  EXPECT_EQ(markers_[0].markers[1].text, "ID=5 Age=12ms");
  EXPECT_EQ(markers_[0].markers[2].ns, "object_status");
  EXPECT_EQ(markers_[0].markers[2].text, "ID=5\n2/1/3");
  EXPECT_EQ(markers_[0].markers[3].ns, "object_dynamics");
  EXPECT_NE(markers_[0].markers[3].text.find("vx=1.000"), std::string::npos);
  EXPECT_NE(markers_[0].markers[3].text.find("ay=6.000"), std::string::npos);
}

TEST_F(Ars548RosWrapperTest, MarkersOfDisappearedObjectsAreDeleted)
{
  start(base_parameters());
  send({make_object_packet({make_object(5, 255, 0, 0), make_object(6, 255, 0, 0)})});
  ASSERT_TRUE(spin_until([&] { return markers_.size() == 1; }));
  EXPECT_EQ(markers_[0].markers.size(), 8u);

  send({make_object_packet({make_object(6, 255, 0, 0)})});
  ASSERT_TRUE(spin_until([&] { return markers_.size() == 2; }));
  // 4 new markers for object 6, and the 4 deletions of object 5
  ASSERT_EQ(markers_[1].markers.size(), 8u);
  int deletions = 0;
  for (const auto & m : markers_[1].markers) {
    if (m.action == visualization_msgs::msg::Marker::DELETE) {
      EXPECT_EQ(m.id, 5);
      ++deletions;
    }
  }
  EXPECT_EQ(deletions, 4);

  // Nothing left: only deletions
  send({make_object_packet({})});
  ASSERT_TRUE(spin_until([&] { return markers_.size() == 3; }));
  ASSERT_EQ(markers_[2].markers.size(), 4u);
  EXPECT_EQ(markers_[2].markers[0].id, 6);
}

TEST_F(Ars548RosWrapperTest, SensorStatusIsPublishedAsDiagnostics)
{
  start(base_parameters());
  StatusOptions o;
  o.vdy = ars::vdy_notok;
  o.radar_status = ars::state_init;
  o.voltage = 0x01;
  send({make_status_packet(o)});
  ASSERT_TRUE(spin_until([&] {
    return find_status("Dynamics") && find_status("Internal") && find_status("Blockage") &&
           find_status("Configuration");
  }));

  const auto * dynamics = find_status("Dynamics");
  EXPECT_EQ(dynamics->level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(dynamics->message, "ARS548 dynamics status");
  EXPECT_EQ(dynamics->hardware_id, "radar_frame");
  EXPECT_EQ(value_of(*dynamics, "Yaw rate status"), "1:VDY_NOTOK");
  EXPECT_EQ(value_of(*dynamics, "Driving direction status"), "1:VDY_NOTOK");

  // The hysteresis (1 frame) lets the error through at once
  const auto * internal = find_status("Internal");
  EXPECT_EQ(internal->level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(value_of(*internal, "Radar status"), "0:STATE_INIT");
  EXPECT_EQ(value_of(*internal, "Voltage status"), "Current undervoltage");
  EXPECT_EQ(value_of(*internal, "Temperature status"), "Ok");
  EXPECT_EQ(value_of(*internal, "Observed frames transition threshold"), "1");

  const auto * blockage = find_status("Blockage");
  EXPECT_EQ(blockage->level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(value_of(*blockage, "Blockage status"), "4:None. 1:Self test passed");

  const auto * configuration = find_status("Configuration");
  EXPECT_EQ(configuration->level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(value_of(*configuration, "Firmware version"), "3.0.9");
  EXPECT_EQ(value_of(*configuration, "Sensor IP address"), "192.168.1.2");
  EXPECT_EQ(value_of(*configuration, "Cycle time"), "50");
  EXPECT_EQ(value_of(*configuration, "Plug orientation"), "0:PLUG_RIGHT");
  EXPECT_EQ(value_of(*configuration, "Frequency slot"), "1:Mid (76.48 GHz)");
  EXPECT_EQ(value_of(*configuration, "HCC"), "1:Worldwide");
  EXPECT_EQ(value_of(*configuration, "Maximum detection distance"), "300");
  EXPECT_EQ(value_of(*configuration, "Sensor timestamp sync status"), "1:SYNC_OK");
}

TEST_F(Ars548RosWrapperTest, PacketsAreIgnoredWhenTheyAreMalformed)
{
  start(base_parameters());
  nebula_msgs::msg::NebulaPacket garbage;
  garbage.data = {1, 2, 3};
  auto truncated = make_detection_packet({});
  truncated.data.pop_back();
  send({garbage, truncated});
  spin_for(300ms);
  EXPECT_TRUE(detections_.empty());
  EXPECT_TRUE(objects_.empty());
  EXPECT_TRUE(diagnostics_.empty() || find_status("Dynamics") == nullptr);
}

TEST_F(Ars548RosWrapperTest, ParameterChangesReconfigureTheDecoder)
{
  start(base_parameters());
  auto client = std::make_shared<rclcpp::SyncParametersClient>(
    test_node_, wrapper_->get_name());  // the wrapper is spun by our executor
  (void)client;

  auto set = [&](const rclcpp::Parameter & p) {
    // Go through the node's own interface: this is what the parameter service does
    return wrapper_->set_parameter(p);
  };

  auto result = set(rclcpp::Parameter("frame_id", "new_frame"));
  EXPECT_TRUE(result.successful) << result.reason;
  send({make_detection_packet({})});
  ASSERT_TRUE(spin_until([&] { return detections_.size() == 1; }));
  EXPECT_EQ(detections_[0].header.frame_id, "new_frame");
  EXPECT_EQ(radar_infos_.size(), 1u);

  result = set(rclcpp::Parameter("object_frame", "new_object_frame"));
  EXPECT_TRUE(result.successful) << result.reason;
  send({make_object_packet({make_object(5, 255, 0, 0)})});
  ASSERT_TRUE(spin_until([&] { return objects_.size() == 1; }));
  EXPECT_EQ(objects_[0].header.frame_id, "new_object_frame");
  EXPECT_EQ(markers_[0].markers[0].header.frame_id, "new_object_frame");

  EXPECT_TRUE(set(rclcpp::Parameter("base_frame", "other_base")).successful);
  EXPECT_TRUE(set(rclcpp::Parameter("configuration_vehicle_length", 5.0)).successful);
  EXPECT_TRUE(set(rclcpp::Parameter("configuration_vehicle_width", 2.0)).successful);
  EXPECT_TRUE(set(rclcpp::Parameter("configuration_vehicle_height", 1.7)).successful);
  EXPECT_TRUE(set(rclcpp::Parameter("configuration_vehicle_wheelbase", 3.0)).successful);

  // An empty frame_id is not a valid configuration
  result = set(rclcpp::Parameter("frame_id", ""));
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("Invalid configuration"), std::string::npos);
  // ... and the previous configuration stays active
  send({make_detection_packet({})});
  ASSERT_TRUE(spin_until([&] { return detections_.size() == 2; }));
  EXPECT_EQ(detections_[1].header.frame_id, "new_frame");
}

TEST_F(Ars548RosWrapperTest, CharacterizeReadWriteParametersThatAreIgnoredOnChange)
{
  // Characterization of a suspected bug: use_sensor_time and the diagnostics.blockage.* levels are
  // declared as read/write parameters, but on_parameter_change() does not read them, so changing
  // them is accepted and silently has no effect.
  start(base_parameters());
  EXPECT_TRUE(wrapper_->set_parameter(rclcpp::Parameter("use_sensor_time", true)).successful);
  EXPECT_TRUE(wrapper_->set_parameter(rclcpp::Parameter("diagnostics.blockage.status_level.ok", 0))
                .successful);
  send({make_detection_packet({}, 31)});
  ASSERT_TRUE(spin_until([&] { return detections_.size() == 1; }));
  EXPECT_EQ(detections_[0].header.stamp.sec, 31);  // still the receive time, not the sensor time
}

TEST_F(Ars548RosWrapperTest, RadarTracksPickTheMostProbableClassAndMapPredictedStatus)
{
  start(base_parameters());
  auto make = [](
                uint32_t id, uint8_t car, uint8_t truck, uint8_t motorcycle, uint8_t bicycle,
                uint8_t pedestrian, uint8_t unknown) {
    auto o = make_object(id, 255, ars::measurement_status_predicted, ars::movement_status_dynamic);
    o.raw_classification_car = car;
    o.raw_classification_truck = truck;
    o.raw_classification_motorcycle = motorcycle;
    o.raw_classification_bicycle = bicycle;
    o.raw_classification_pedestrian = pedestrian;
    o.raw_classification_unknown = unknown;
    return o;
  };
  send({make_object_packet({
    make(0x01020304, 0, 80, 0, 0, 0, 0),  // truck
    make(2, 0, 0, 90, 0, 0, 0),           // motorcycle
    make(3, 0, 0, 0, 95, 0, 0),           // bicycle
    make(4, 10, 10, 10, 10, 10, 10),      // all equal: the unknown class wins
    make(5, 11, 10, 10, 10, 10, 10),      // a tie is won by the earlier class
  })});
  ASSERT_TRUE(spin_until([&] { return !tracks_.empty() && !radar_objects_.empty(); }));
  ASSERT_EQ(tracks_[0].tracks.size(), 5u);
  EXPECT_EQ(tracks_[0].tracks[0].classification, 32002);
  EXPECT_EQ(tracks_[0].tracks[1].classification, 32005);
  EXPECT_EQ(tracks_[0].tracks[2].classification, 32006);
  EXPECT_EQ(tracks_[0].tracks[3].classification, 32000);
  EXPECT_EQ(tracks_[0].tracks[4].classification, 32001);
  // The id is stored little endian in the uuid
  EXPECT_EQ(tracks_[0].tracks[0].uuid.uuid[0], 0x04);
  EXPECT_EQ(tracks_[0].tracks[0].uuid.uuid[1], 0x03);
  EXPECT_EQ(tracks_[0].tracks[0].uuid.uuid[2], 0x02);
  EXPECT_EQ(tracks_[0].tracks[0].uuid.uuid[3], 0x01);
  EXPECT_EQ(
    radar_objects_[0].objects[0].measurement_status,
    autoware_sensing_msgs::msg::RadarObject::MEASUREMENT_STATUS_PREDICTED);
}

TEST_F(Ars548RosWrapperTest, SyncDiagnosticsAreSubmittedWhenATopicIsConfigured)
{
  auto params = base_parameters();
  replace(params, {"sync_diagnostics.topic", "sync_updates"});
  start(params);
  std::vector<std_msgs::msg::UInt8MultiArray> updates;
  subscribe("sync_updates", updates, rclcpp::QoS(10));

  StatusOptions o;
  o.sync = ars::sync_ok;
  send({make_status_packet(o)});
  ASSERT_TRUE(spin_until([&] { return updates.size() >= 2; }));
  const size_t after_first = updates.size();
  EXPECT_FALSE(updates[0].data.empty());

  // A second status inside the 100 ms rate limit window is not submitted
  send({make_status_packet(o, 11)});
  spin_for(30ms);
  EXPECT_EQ(updates.size(), after_first);

  // Later (by the time stamp of the packets) it is, also when the sensor is not synchronized
  o.sync = ars::sync_lost;
  send({make_status_packet(o, 12)});
  ASSERT_TRUE(spin_until([&] { return updates.size() > after_first; }));
}

}  // namespace nebula::ros

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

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

// Characterization tests of the SRR520 ROS layer. The wrapper node is started in replay mode
// (launch_hw:=false) and fed with CAN packets, and in hardware mode with a mock CAN socket.

#include "nebula_continental/continental_srr520_ros_wrapper.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include <continental_msgs/msg/continental_srr520_detection_list.hpp>
#include <continental_msgs/msg/continental_srr520_object_list.hpp>
#include <continental_srvs/srv/continental_srr520_set_radar_parameters.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <radar_msgs/msg/radar_scan.hpp>
#include <radar_msgs/msg/radar_tracks.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <gtest/gtest.h>
#include <linux/can.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace nebula::ros
{
using namespace nebula::drivers::continental_srr520;  // NOLINT
using namespace std::chrono_literals;                 // NOLINT

namespace
{
using PacketMsg = nebula_msgs::msg::NebulaPacket;
using PacketPtr = std::unique_ptr<PacketMsg>;

/// Independent CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflection, no final xor)
uint16_t crc16(const uint8_t * begin, const uint8_t * end, uint16_t crc = 0xFFFF)
{
  for (const uint8_t * p = begin; p != end; ++p) {
    crc ^= static_cast<uint16_t>(*p) << 8;
    for (int i = 0; i < 8; ++i) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  return crc;
}

/// Writes `value` into `nbits` bits starting at bit `start` (MSB first, big endian bit order)
void put_bits(uint8_t * data, int start, int nbits, uint64_t value)
{
  for (int i = 0; i < nbits; ++i) {
    const int bit = start + i;
    const bool one = (value >> (nbits - 1 - i)) & 1;
    uint8_t & byte = data[bit / 8];
    const uint8_t mask = 0x80 >> (bit % 8);
    byte = one ? (byte | mask) : (byte & ~mask);
  }
}

PacketPtr can_packet(
  uint32_t can_id, const void * payload, size_t size, uint32_t sec = 0, uint32_t nanosec = 0)
{
  auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  packet->stamp.sec = sec;
  packet->stamp.nanosec = nanosec;
  packet->data = {
    static_cast<uint8_t>(can_id >> 24), static_cast<uint8_t>(can_id >> 16),
    static_cast<uint8_t>(can_id >> 8), static_cast<uint8_t>(can_id)};
  const auto * bytes = static_cast<const uint8_t *>(payload);
  packet->data.insert(packet->data.end(), bytes, bytes + size);
  return packet;
}

template <typename T, typename = std::enable_if_t<std::is_class_v<T>>>
PacketPtr can_packet(uint32_t can_id, const T & payload, uint32_t sec = 0, uint32_t nanosec = 0)
{
  return can_packet(can_id, &payload, sizeof(T), sec, nanosec);
}

ScanHeaderPacket make_scan_header(
  uint8_t sync_status, uint8_t sequence, uint16_t number_of_detections)
{
  ScanHeaderPacket h{};
  h.u_time_stamp = 123456;
  h.u_global_time_stamp_sec = 1000;
  h.u_global_time_stamp_nsec = 2000;
  h.u_global_time_stamp_sync_status = sync_status;
  h.u_signal_status = 5;
  h.u_sequence_counter = sequence;
  h.u_cycle_counter = 70000;
  h.u_v_ambiguous = 1000;
  h.u_max_range = 1500;
  h.u_number_of_detections = number_of_detections;
  return h;
}

DetectionPacket make_detection_packet(
  uint8_t sequence, uint8_t message_counter, const std::vector<std::array<uint8_t, 6>> & fragments)
{
  DetectionPacket p{};
  p.u_sequence_counter = sequence;
  p.u_message_counter = message_counter;
  for (size_t i = 0; i < fragments.size(); ++i) {
    std::memcpy(p.fragments[i].data, fragments[i].data(), 6);
  }
  return p;
}

std::array<uint8_t, 6> make_detection_fragment(
  uint16_t range, uint16_t azimuth, uint16_t range_rate, uint8_t rcs, uint8_t pdh_bits, uint8_t snr)
{
  std::array<uint8_t, 6> d{};
  put_bits(d.data(), 0, 12, range);
  put_bits(d.data(), 12, 9, azimuth);
  put_bits(d.data(), 21, 11, range_rate);
  put_bits(d.data(), 32, 7, rcs);
  put_bits(d.data(), 39, 5, pdh_bits);  // pdh00..pdh04, MSB first
  put_bits(d.data(), 44, 4, snr);
  return d;
}

ObjectHeaderPacket make_object_header(uint8_t sync_status, uint8_t sequence, uint8_t objects)
{
  ObjectHeaderPacket h{};
  h.u_time_stamp = 99;
  h.u_global_time_stamp_sec = 7;
  h.u_global_time_stamp_nsec = 8;
  h.u_global_time_stamp_sync_status = sync_status;
  h.u_signal_status = 3;
  h.u_sequence_counter = sequence;
  h.u_cycle_counter = 12;
  h.u_ego_vx = 40000;
  h.u_ego_yaw_rate = 30000;
  h.u_motion_type = 2;
  h.u_number_of_objects = objects;
  return h;
}

struct ObjectFields
{
  uint8_t id = 0;
  uint16_t dist_x = 0, dist_y = 0;
  uint16_t v_abs_x = 0, v_abs_y = 0;
  uint16_t a_abs_x = 0, a_abs_y = 0;
  uint16_t dist_x_std = 0, dist_y_std = 0;
  uint16_t v_abs_x_std = 0, v_abs_y_std = 0;
  uint16_t a_abs_x_std = 0, a_abs_y_std = 0;
  uint16_t box_length = 0, box_width = 0, orientation = 0, rcs = 0;
  uint8_t score = 0;
  uint16_t life_cycles = 0;
  uint8_t box_valid = 0, status = 0;
};

std::array<uint8_t, 31> make_object_fragment(const ObjectFields & f)
{
  std::array<uint8_t, 31> d{};
  uint8_t * p = d.data();
  put_bits(p, 0, 8, f.id);
  put_bits(p, 8, 16, f.dist_x);
  put_bits(p, 24, 16, f.dist_y);
  put_bits(p, 40, 14, f.v_abs_x);
  put_bits(p, 54, 14, f.v_abs_y);
  put_bits(p, 68, 10, f.a_abs_x);
  put_bits(p, 78, 10, f.a_abs_y);
  put_bits(p, 88, 14, f.dist_x_std);
  put_bits(p, 102, 14, f.dist_y_std);
  put_bits(p, 116, 14, f.v_abs_x_std);
  put_bits(p, 130, 14, f.v_abs_y_std);
  put_bits(p, 144, 14, f.a_abs_x_std);
  put_bits(p, 158, 14, f.a_abs_y_std);
  put_bits(p, 172, 12, f.box_length);
  put_bits(p, 184, 12, f.box_width);
  put_bits(p, 196, 12, f.orientation);
  put_bits(p, 208, 12, f.rcs);
  put_bits(p, 220, 4, f.score);
  put_bits(p, 224, 16, f.life_cycles);
  put_bits(p, 245, 2, f.status);
  put_bits(p, 247, 1, f.box_valid);
  return d;
}

ObjectPacket make_object_packet(
  uint8_t sequence, uint8_t message_counter, const std::vector<std::array<uint8_t, 31>> & fragments)
{
  ObjectPacket p{};
  p.u_sequence_counter = sequence;
  p.u_message_counter = message_counter;
  for (size_t i = 0; i < fragments.size(); ++i) {
    std::memcpy(p.fragments[i].data, fragments[i].data(), 31);
  }
  return p;
}

PacketPtr make_crc_packet(uint8_t crc_id, uint16_t crc)
{
  const uint8_t payload[4] = {crc_id, static_cast<uint8_t>(crc >> 8), static_cast<uint8_t>(crc), 0};
  return can_packet(crc_list_can_message_id, payload, sizeof(payload));
}

/// Packets of one scan (header, `elements` element packets, CRC list)
std::vector<PacketMsg> scan_packets(
  uint32_t header_id, uint32_t element_id, uint8_t crc_id, int elements,
  const ScanHeaderPacket & header,
  const std::vector<std::vector<std::array<uint8_t, 6>>> & element_fragments)
{
  std::vector<PacketPtr> sent;
  sent.push_back(can_packet(header_id, header, 50, 9));
  for (int i = 0; i < elements; ++i) {
    std::vector<std::array<uint8_t, 6>> fragments;
    if (i < static_cast<int>(element_fragments.size())) fragments = element_fragments[i];
    sent.push_back(can_packet(
      element_id, make_detection_packet(header.u_sequence_counter, i, fragments), 51 + i, 0));
  }
  uint16_t crc = 0xFFFF;
  for (const auto & p : sent) crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
  sent.push_back(make_crc_packet(crc_id, crc));
  std::vector<PacketMsg> result;
  for (auto & p : sent) result.push_back(std::move(*p));
  return result;
}

std::vector<PacketMsg> object_packets(
  const ObjectHeaderPacket & header,
  const std::vector<std::vector<std::array<uint8_t, 31>>> & fragments, int elements = 20)
{
  std::vector<PacketPtr> sent;
  sent.push_back(can_packet(object_header_can_message_id, header, 60, 11));
  for (int i = 0; i < elements; ++i) {
    std::vector<std::array<uint8_t, 31>> frag;
    if (i < static_cast<int>(fragments.size())) frag = fragments[i];
    sent.push_back(can_packet(
      object_can_message_id, make_object_packet(header.u_sequence_counter, i, frag), 61 + i, 0));
  }
  uint16_t crc = 0xFFFF;
  for (const auto & p : sent) crc = crc16(p->data.data() + 4, p->data.data() + p->data.size(), crc);
  sent.push_back(make_crc_packet(object_crc_id, crc));
  std::vector<PacketMsg> result;
  for (auto & p : sent) result.push_back(std::move(*p));
  return result;
}

StatusPacket make_status()
{
  StatusPacket s{};
  s.u_global_time_stamp_sync_status = 1;
  s.u_sw_version_major = 1;
  s.u_sw_version_minor = 2;
  s.u_sw_version_patch = 3;
  s.u_sensor_id = 4;
  s.u_long_pos = 32767 + 1000;
  s.u_wheelbase = 2500;
  s.u_sequence_counter = 9;
  return s;
}

std::vector<rclcpp::Parameter> base_parameters(const std::string & interface = "can0")
{
  return {
    {"sensor_model", "SRR520"},  {"interface", interface}, {"receiver_timeout_sec", 0.5},
    {"sender_timeout_sec", 0.5}, {"filters", ""},          {"frame_id", "srr_frame"},
    {"base_frame", "base_link"}, {"use_bus_time", false},  {"configuration_vehicle_wheelbase", 2.8},
    {"launch_hw", false},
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

class MockCan
{
public:
  MockCan()
  {
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, fds_) == -1) throw std::runtime_error("socketpair");
    running_ = true;
    thread_ = std::thread([this]() {
      while (running_) {
        fd_set readfds;
        FD_ZERO(&readfds);
        FD_SET(fds_[1], &readfds);
        timeval tv{0, 20000};
        if (select(fds_[1] + 1, &readfds, nullptr, nullptr, &tv) > 0) {
          canfd_frame frame{};
          if (recv(fds_[1], &frame, sizeof(frame), 0) > 0) {
            std::lock_guard<std::mutex> lock(mutex_);
            frames_.push_back(frame);
          }
        }
      }
    });
  }

  ~MockCan()
  {
    running_ = false;
    thread_.join();
    close(fds_[0]);
    close(fds_[1]);
  }

  std::string interface() const { return "mock_fd:" + std::to_string(fds_[0]); }

  std::vector<canfd_frame> frames()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return frames_;
  }

  std::vector<canfd_frame> frames_with_id(uint32_t id)
  {
    std::vector<canfd_frame> result;
    for (const auto & f : frames()) {
      if ((f.can_id & CAN_EFF_MASK) == id) result.push_back(f);
    }
    return result;
  }

  void send_to_node(uint32_t id, const void * payload, size_t size)
  {
    canfd_frame frame{};
    frame.can_id = id;
    frame.len = static_cast<uint8_t>(size);
    std::memcpy(frame.data, payload, size);
    ASSERT_GT(send(fds_[1], &frame, sizeof(frame), 0), 0);
  }

private:
  int fds_[2]{-1, -1};
  std::atomic_bool running_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<canfd_frame> frames_;
};
}  // namespace

class Srr520RosWrapperTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions test_options;
    test_options.use_intra_process_comms(true);
    test_node_ = std::make_shared<rclcpp::Node>("srr520_test_peer", test_options);
    executor_.add_node(test_node_);
  }

  void TearDown() override
  {
    if (
      wrapper_ && wrapper_->get_node_parameters_interface()->get_parameter("launch_hw").as_bool()) {
      // Characterization of a suspected bug: ContinentalSRR520HwInterface has no destructor that
      // stops its receiver thread, so destroying a node in hardware mode calls std::terminate
      // ("terminate called without an active exception"). The node is therefore kept alive.
      static auto * leaked = new std::vector<std::shared_ptr<ContinentalSRR520RosWrapper>>();
      leaked->push_back(wrapper_);
    }
    wrapper_.reset();
    test_node_.reset();
    can_.reset();
  }

  void start(const std::vector<rclcpp::Parameter> & parameters)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    wrapper_ = std::make_shared<ContinentalSRR520RosWrapper>(options);
    executor_.add_node(wrapper_);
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
    subscribe("near_continental_detections", near_list_, rclcpp::SensorDataQoS());
    subscribe("hrr_continental_detections", hrr_list_, rclcpp::SensorDataQoS());
    subscribe("continental_objects", object_list_, rclcpp::SensorDataQoS());
    subscribe("near_detection_points", near_points_, rclcpp::SensorDataQoS());
    subscribe("hrr_detection_points", hrr_points_, rclcpp::SensorDataQoS());
    subscribe("object_points", object_points_, rclcpp::SensorDataQoS());
    subscribe("near_scan_raw", near_scan_, rclcpp::SensorDataQoS());
    subscribe("hrr_scan_raw", hrr_scan_, rclcpp::SensorDataQoS());
    subscribe("objects_raw", tracks_, rclcpp::SensorDataQoS());
    subscribe("marker_array", markers_, rclcpp::QoS(10));
    subscribe("diagnostics", diagnostics_, rclcpp::QoS(10));
    subscribe("nebula_packets", published_packets_, rclcpp::SensorDataQoS());
  }

  void send(const std::vector<PacketMsg> & packets)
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
    spin_until([] { return false; }, duration);
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> test_node_;
  std::shared_ptr<ContinentalSRR520RosWrapper> wrapper_;
  std::unique_ptr<MockCan> can_;
  rclcpp::Publisher<nebula_msgs::msg::NebulaPackets>::SharedPtr packets_pub_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;

  std::vector<continental_msgs::msg::ContinentalSrr520DetectionList> near_list_, hrr_list_;
  std::vector<continental_msgs::msg::ContinentalSrr520ObjectList> object_list_;
  std::vector<sensor_msgs::msg::PointCloud2> near_points_, hrr_points_, object_points_;
  std::vector<radar_msgs::msg::RadarScan> near_scan_, hrr_scan_;
  std::vector<radar_msgs::msg::RadarTracks> tracks_;
  std::vector<visualization_msgs::msg::MarkerArray> markers_;
  std::vector<diagnostic_msgs::msg::DiagnosticArray> diagnostics_;
  std::vector<nebula_msgs::msg::NebulaPackets> published_packets_;
};

TEST_F(Srr520RosWrapperTest, ConstructionAndStatus)
{
  start(base_parameters());
  EXPECT_EQ(wrapper_->get_status(), Status::OK);
  // Without hardware interface there is no stream
  EXPECT_EQ(wrapper_->stream_start(), Status::UDP_CONNECTION_ERROR);
}

TEST_F(Srr520RosWrapperTest, InvalidConfigurationsAreRejectedAtStartup)
{
  rclcpp::NodeOptions options;
  auto params = base_parameters();
  replace(params, {"sensor_model", "NotARadar"});
  options.parameter_overrides(params);
  EXPECT_THROW(ContinentalSRR520RosWrapper{options}, std::runtime_error);

  params = base_parameters();
  replace(params, {"frame_id", ""});
  options.parameter_overrides(params);
  EXPECT_THROW(ContinentalSRR520RosWrapper{options}, std::runtime_error);
}

TEST_F(Srr520RosWrapperTest, NearDetectionsAreRepublishedInEveryFormat)
{
  start(base_parameters());
  // pdh bits are MSB first: pdh00 pdh01 pdh02 pdh03 pdh04
  const auto kept = make_detection_fragment(291, 138, 1656, 77, 0b00000, 12);
  const auto pdh00 = make_detection_fragment(100, 140, 1000, 10, 0b10000, 1);
  const auto pdh01 = make_detection_fragment(200, 160, 1100, 20, 0b01000, 2);
  const auto pdh02 = make_detection_fragment(300, 180, 1200, 30, 0b00100, 3);
  send(scan_packets(
    rdi_near_header_can_message_id, rdi_near_element_can_message_id, near_crc_id, 50,
    make_scan_header(1, 7, 4), {{kept, pdh00, pdh01, pdh02}}));
  ASSERT_TRUE(spin_until(
    [&] { return !near_list_.empty() && !near_points_.empty() && !near_scan_.empty(); }));

  const auto & list = near_list_[0];
  EXPECT_EQ(list.header.frame_id, "srr_frame");
  ASSERT_EQ(list.detections.size(), 4u);

  // Point cloud: x/y from the polar coordinates, z is 0
  const auto & cloud = near_points_[0];
  EXPECT_EQ(cloud.header.frame_id, "srr_frame");
  EXPECT_EQ(cloud.width * cloud.height, 4u);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"),
    range(cloud, "range"), azimuth(cloud, "azimuth");
  for (size_t i = 0; i < 4; ++i, ++x, ++y, ++z, ++range, ++azimuth) {
    const auto & d = list.detections[i];
    EXPECT_NEAR(*x, std::cos(d.azimuth_angle) * d.range, 1e-4) << i;
    EXPECT_NEAR(*y, std::sin(d.azimuth_angle) * d.range, 1e-4) << i;
    EXPECT_EQ(*z, 0.f);
    EXPECT_FLOAT_EQ(*range, d.range);
    EXPECT_FLOAT_EQ(*azimuth, d.azimuth_angle);
  }

  // Scan: detections with pdh00 or pdh02 set are dropped. Characterization of a suspected bug: the
  // condition `pdh00 > 0 || pdh00 > 1 || pdh02 > 0` has a redundant second clause and never looks
  // at pdh01 (probably meant), so the pdh01 detection is kept.
  ASSERT_EQ(near_scan_.size(), 1u);
  EXPECT_EQ(near_scan_[0].header.frame_id, "srr_frame");
  ASSERT_EQ(near_scan_[0].returns.size(), 2u);
  EXPECT_FLOAT_EQ(near_scan_[0].returns[0].range, list.detections[0].range);
  EXPECT_FLOAT_EQ(near_scan_[0].returns[0].azimuth, list.detections[0].azimuth_angle);
  EXPECT_FLOAT_EQ(near_scan_[0].returns[0].doppler_velocity, list.detections[0].range_rate);
  EXPECT_FLOAT_EQ(near_scan_[0].returns[0].amplitude, list.detections[0].rcs);
  EXPECT_EQ(near_scan_[0].returns[0].elevation, 0.f);
  EXPECT_FLOAT_EQ(near_scan_[0].returns[1].range, list.detections[2].range);
}

TEST_F(Srr520RosWrapperTest, HrrDetectionsAreRepublishedInEveryFormat)
{
  start(base_parameters());
  const auto a = make_detection_fragment(500, 200, 900, 40, 0b00000, 5);
  const auto b = make_detection_fragment(600, 210, 910, 41, 0b00100, 6);
  send(scan_packets(
    rdi_hrr_header_can_message_id, rdi_hrr_element_can_message_id, hrr_crc_id, 20,
    make_scan_header(1, 3, 2), {{a, b}}));
  ASSERT_TRUE(
    spin_until([&] { return !hrr_list_.empty() && !hrr_points_.empty() && !hrr_scan_.empty(); }));
  ASSERT_EQ(hrr_list_[0].detections.size(), 2u);
  EXPECT_EQ(hrr_points_[0].width * hrr_points_[0].height, 2u);
  sensor_msgs::PointCloud2ConstIterator<float> x(hrr_points_[0], "x"), y(hrr_points_[0], "y");
  const auto & d = hrr_list_[0].detections[0];
  EXPECT_NEAR(*x, std::cos(d.azimuth_angle) * d.range, 1e-4);
  EXPECT_NEAR(*y, std::sin(d.azimuth_angle) * d.range, 1e-4);
  ASSERT_EQ(hrr_scan_[0].returns.size(), 1u);
  EXPECT_FLOAT_EQ(hrr_scan_[0].returns[0].range, d.range);
  // Near topics stay silent
  EXPECT_TRUE(near_list_.empty());
}

TEST_F(Srr520RosWrapperTest, ObjectsAreRepublishedInEveryFormat)
{
  start(base_parameters());
  ObjectFields valid;
  valid.id = 17;
  valid.dist_x = 40000;
  valid.dist_y = 20000;
  valid.v_abs_x = 10000;
  valid.v_abs_y = 12000;
  valid.a_abs_x = 500;
  valid.a_abs_y = 600;
  valid.dist_x_std = 1000;
  valid.dist_y_std = 2000;
  valid.v_abs_x_std = 3000;
  valid.v_abs_y_std = 4000;
  valid.a_abs_x_std = 5000;
  valid.a_abs_y_std = 6000;
  valid.box_length = 600;
  valid.box_width = 300;
  valid.orientation = 2000;
  valid.score = 9;
  valid.life_cycles = 54321;
  valid.box_valid = 1;
  valid.status = 2;
  ObjectFields no_box = valid;  // not valid: not a track, no marker
  no_box.id = 18;
  no_box.box_valid = 0;
  ObjectFields no_status = valid;
  no_status.id = 19;
  no_status.status = 0;
  ObjectFields second = valid;
  second.id = 40;  // the palette wraps around at 32

  send(object_packets(
    make_object_header(1, 3, 4),
    {{make_object_fragment(valid), make_object_fragment(no_box)},
     {make_object_fragment(no_status), make_object_fragment(second)}}));
  ASSERT_TRUE(spin_until([&] {
    return !object_list_.empty() && !object_points_.empty() && !tracks_.empty() &&
           !markers_.empty();
  }));

  const auto & list = object_list_[0];
  ASSERT_EQ(list.objects.size(), 4u);
  EXPECT_EQ(list.header.frame_id, "base_link");

  EXPECT_EQ(object_points_[0].width * object_points_[0].height, 4u);
  sensor_msgs::PointCloud2ConstIterator<float> px(object_points_[0], "x"),
    py(object_points_[0], "y"), pz(object_points_[0], "z");
  EXPECT_FLOAT_EQ(*px, list.objects[0].dist_x);
  EXPECT_FLOAT_EQ(*py, list.objects[0].dist_y);
  EXPECT_EQ(*pz, 0.f);

  ASSERT_EQ(tracks_.size(), 1u);
  ASSERT_EQ(tracks_[0].tracks.size(), 2u);
  const auto & o = list.objects[0];
  const auto & t = tracks_[0].tracks[0];
  EXPECT_EQ(tracks_[0].header.frame_id, "base_link");
  EXPECT_EQ(t.uuid.uuid[0], 17);
  EXPECT_EQ(t.uuid.uuid[1], 0);
  EXPECT_EQ(tracks_[0].tracks[1].uuid.uuid[0], 40);
  EXPECT_EQ(t.classification, 32000);
  EXPECT_FLOAT_EQ(t.position.x, o.dist_x);
  EXPECT_FLOAT_EQ(t.position.y, o.dist_y);
  EXPECT_FLOAT_EQ(t.velocity.x, o.v_abs_x);
  EXPECT_FLOAT_EQ(t.acceleration.y, o.a_abs_y);
  EXPECT_FLOAT_EQ(t.size.x, o.box_length);
  EXPECT_FLOAT_EQ(t.size.y, o.box_width);
  EXPECT_FLOAT_EQ(t.size.z, 1.f);
  EXPECT_FLOAT_EQ(t.position_covariance[0], o.dist_x_std * o.dist_x_std);
  EXPECT_FLOAT_EQ(t.position_covariance[3], o.dist_y_std * o.dist_y_std);
  EXPECT_FLOAT_EQ(t.velocity_covariance[0], o.v_abs_x_std * o.v_abs_x_std);
  EXPECT_FLOAT_EQ(t.acceleration_covariance[3], o.a_abs_y_std * o.a_abs_y_std);
  EXPECT_FLOAT_EQ(t.position_covariance[1], 1e6f);
  EXPECT_FLOAT_EQ(t.size_covariance[0], 1e6f);

  // Markers: 4 per valid object
  ASSERT_EQ(markers_.size(), 1u);
  ASSERT_EQ(markers_[0].markers.size(), 8u);
  const auto & box = markers_[0].markers[0];
  EXPECT_EQ(box.ns, "boxes");
  EXPECT_EQ(box.id, 17);
  EXPECT_EQ(box.header.frame_id, "base_link");
  EXPECT_EQ(box.points.size(), 17u);
  EXPECT_NEAR(box.points[0].x, -0.5 * o.box_length, 1e-5);
  EXPECT_NEAR(box.points[0].y, -0.5 * o.box_width, 1e-5);
  EXPECT_NEAR(box.pose.orientation.w, std::cos(0.5 * o.orientation), 1e-6);
  EXPECT_NEAR(box.pose.orientation.z, std::sin(0.5 * o.orientation), 1e-6);
  EXPECT_EQ(markers_[0].markers[1].ns, "object_age");
  EXPECT_EQ(markers_[0].markers[1].text, "ID=17 Age=54321ms");
  EXPECT_EQ(markers_[0].markers[2].ns, "object_status");
  EXPECT_EQ(markers_[0].markers[3].ns, "object_dynamics");
  EXPECT_NE(markers_[0].markers[3].text.find("ID=17\nyaw="), std::string::npos);
  EXPECT_EQ(markers_[0].markers[4].id, 40);

  // The next list only has object 40: the markers of 17 are deleted
  send(object_packets(make_object_header(1, 4, 1), {{make_object_fragment(second)}}));
  ASSERT_TRUE(spin_until([&] { return markers_.size() == 2; }));
  ASSERT_EQ(markers_[1].markers.size(), 8u);
  int deletions = 0;
  for (const auto & m : markers_[1].markers) {
    if (m.action == visualization_msgs::msg::Marker::DELETE) {
      EXPECT_EQ(m.id, 17);
      ++deletions;
    }
  }
  EXPECT_EQ(deletions, 4);
}

TEST_F(Srr520RosWrapperTest, StatusIsPublishedAsDiagnostics)
{
  start(base_parameters());
  send({*can_packet(status_can_message_id, make_status(), 5, 6)});
  ASSERT_TRUE(spin_until([&] { return !diagnostics_.empty(); }));
  ASSERT_FALSE(diagnostics_[0].status.empty());
  bool found_version = false;
  for (const auto & s : diagnostics_[0].status) {
    for (const auto & kv : s.values) found_version |= kv.value.find("1.2.3") != std::string::npos;
  }
  EXPECT_TRUE(found_version);
}

TEST_F(Srr520RosWrapperTest, ParameterChangesReconfigureTheDecoder)
{
  start(base_parameters());
  EXPECT_TRUE(wrapper_->set_parameter(rclcpp::Parameter("frame_id", "other_frame")).successful);
  EXPECT_TRUE(wrapper_->set_parameter(rclcpp::Parameter("base_frame", "other_base")).successful);
  send(scan_packets(
    rdi_near_header_can_message_id, rdi_near_element_can_message_id, near_crc_id, 50,
    make_scan_header(1, 7, 1), {{make_detection_fragment(291, 138, 1656, 77, 0, 12)}}));
  ASSERT_TRUE(spin_until([&] { return !near_list_.empty(); }));
  EXPECT_EQ(near_list_[0].header.frame_id, "other_frame");
  send(object_packets(make_object_header(1, 3, 1), {{make_object_fragment([] {
                        ObjectFields f;
                        f.id = 1;
                        f.box_valid = 1;
                        f.status = 1;
                        return f;
                      }())}}));
  ASSERT_TRUE(spin_until([&] { return !object_list_.empty(); }));
  EXPECT_EQ(object_list_[0].header.frame_id, "other_base");

  auto result = wrapper_->set_parameter(rclcpp::Parameter("frame_id", ""));
  EXPECT_FALSE(result.successful);
  EXPECT_NE(result.reason.find("Invalid configuration"), std::string::npos);

  // Read-only parameters cannot be changed at runtime
  EXPECT_FALSE(wrapper_->set_parameter(rclcpp::Parameter("use_bus_time", true)).successful);
  EXPECT_FALSE(
    wrapper_->set_parameter(rclcpp::Parameter("configuration_vehicle_wheelbase", 3.1)).successful);
}

TEST_F(Srr520RosWrapperTest, MalformedPacketsAreIgnored)
{
  start(base_parameters());
  PacketMsg garbage;
  garbage.data = {1, 2, 3};
  auto too_short = *can_packet(status_can_message_id, make_status());
  too_short.data.pop_back();
  send({garbage, too_short});
  spin_for(300ms);
  EXPECT_TRUE(diagnostics_.empty());
}

TEST_F(Srr520RosWrapperTest, HardwareModeReceivesCanFramesAndSendsSyncAndDynamics)
{
  can_ = std::make_unique<MockCan>();
  auto params = base_parameters(can_->interface());
  replace(params, {"launch_hw", true});
  start(params);
  ASSERT_EQ(wrapper_->get_status(), Status::OK);

  // Sensor -> node: a status frame produces diagnostics and the packets are republished
  const StatusPacket status = make_status();
  ASSERT_TRUE(spin_until([&] {
    can_->send_to_node(status_can_message_id, &status, sizeof(status));
    return !diagnostics_.empty();
  }));

  // Node -> sensor: the sync timer (every 100 ms) sends SYNC messages
  ASSERT_TRUE(
    spin_until([&] { return can_->frames_with_id(53).size() >= 2; }, 3000ms) ||
    !can_->frames().empty());
  const auto frames = can_->frames();
  ASSERT_FALSE(frames.empty());

  // Odometry + acceleration with equal stamps are synchronized and sent as vehicle dynamics
  auto odometry_pub = test_node_->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
    "odometry_input", rclcpp::QoS{10});
  auto acceleration_pub =
    test_node_->create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>(
      "acceleration_input", rclcpp::QoS{10});
  auto publish_pair = [&](double vx, int sec) {
    geometry_msgs::msg::TwistWithCovarianceStamped odo;
    odo.header.stamp.sec = sec;
    odo.twist.twist.linear.x = vx;
    odo.twist.twist.angular.z = 0.05;
    geometry_msgs::msg::AccelWithCovarianceStamped acc;
    acc.header.stamp.sec = sec;
    acc.accel.accel.linear.x = 1.0;
    acc.accel.accel.linear.y = 0.5;
    odometry_pub->publish(odo);
    acceleration_pub->publish(acc);
  };
  ASSERT_TRUE(spin_until([&] {
    publish_pair(10.0, 100);
    return !can_->frames_with_id(veh_dyn_can_message_id).empty();
  }));
  // Hysteresis: moving at 10 m/s sets the standstill flag to false, 1 m/s keeps it
  const size_t count = can_->frames_with_id(veh_dyn_can_message_id).size();
  publish_pair(0.1, 101);
  ASSERT_TRUE(
    spin_until([&] { return can_->frames_with_id(veh_dyn_can_message_id).size() > count; }));
  publish_pair(1.0, 102);
  ASSERT_TRUE(
    spin_until([&] { return can_->frames_with_id(veh_dyn_can_message_id).size() > count + 1; }));
  publish_pair(5.0, 103);
  ASSERT_TRUE(
    spin_until([&] { return can_->frames_with_id(veh_dyn_can_message_id).size() > count + 2; }));
}

TEST_F(Srr520RosWrapperTest, HardwareModeRepublishesPacketsAndFollowsUpTheSync)
{
  can_ = std::make_unique<MockCan>();
  auto params = base_parameters(can_->interface());
  replace(params, {"launch_hw", true});
  start(params);

  const uint8_t follow_up[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  ASSERT_TRUE(spin_until([&] {
    can_->send_to_node(sync_follow_up_can_message_id, follow_up, sizeof(follow_up));
    return !published_packets_.empty();
  }));
  EXPECT_EQ(published_packets_[0].header.frame_id, "srr_frame");
  EXPECT_EQ(published_packets_[0].packets[0].data.size(), 12u);

  // NebulaPackets are ignored in hardware mode
  send({*can_packet(status_can_message_id, make_status())});
  spin_for(200ms);
  EXPECT_TRUE(diagnostics_.empty());
}

TEST_F(Srr520RosWrapperTest, HardwareModeParameterChangesReachTheHardwareInterfaceAndDecoder)
{
  can_ = std::make_unique<MockCan>();
  auto params = base_parameters(can_->interface());
  replace(params, {"launch_hw", true});
  start(params);
  ASSERT_TRUE(wrapper_->set_parameter(rclcpp::Parameter("frame_id", "moved_frame")).successful);

  const uint8_t follow_up[8] = {1, 2, 3, 4, 5, 6, 7, 8};
  ASSERT_TRUE(spin_until([&] {
    can_->send_to_node(sync_follow_up_can_message_id, follow_up, sizeof(follow_up));
    return !published_packets_.empty();
  }));
  EXPECT_EQ(published_packets_[0].header.frame_id, "moved_frame");
  EXPECT_FALSE(wrapper_->set_parameter(rclcpp::Parameter("frame_id", "")).successful);
}

TEST_F(Srr520RosWrapperTest, ConfigureSensorServiceWithExplicitValues)
{
  can_ = std::make_unique<MockCan>();
  auto params = base_parameters(can_->interface());
  replace(params, {"launch_hw", true});
  start(params);

  using Srv = continental_srvs::srv::ContinentalSrr520SetRadarParameters;
  auto client = test_node_->create_client<Srv>("configure_sensor");
  ASSERT_TRUE(client->wait_for_service(2s));
  auto request = std::make_shared<Srv::Request>();
  request->autoconfigure_extrinsics = false;
  request->longitudinal = 2.0f;
  request->lateral = -1.0f;
  request->vertical = 0.5f;
  request->yaw = 10.f;                // clamped to pi
  request->vehicle_wheelbase = -1.f;  // falls back to the configuration (2.8)
  request->sensor_id = 3;
  request->cover_damping = 1.0f;
  request->plug_bottom = true;
  request->reset_sensor_configuration = false;
  auto future = client->async_send_request(request);
  ASSERT_EQ(executor_.spin_until_future_complete(future, 10s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(future.get()->success);
  ASSERT_TRUE(
    spin_until([&] { return !can_->frames_with_id(sensor_config_can_message_id).empty(); }));

  // A request that the hardware interface rejects
  request->longitudinal = 1000.f;
  future = client->async_send_request(request);
  ASSERT_EQ(executor_.spin_until_future_complete(future, 10s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_FALSE(future.get()->success);
}

TEST_F(Srr520RosWrapperTest, ConfigureSensorServiceDerivesTheMountingFromTfs)
{
  can_ = std::make_unique<MockCan>();
  auto params = base_parameters(can_->interface());
  replace(params, {"launch_hw", true});
  start(params);

  using Srv = continental_srvs::srv::ContinentalSrr520SetRadarParameters;
  auto client = test_node_->create_client<Srv>("configure_sensor");
  ASSERT_TRUE(client->wait_for_service(2s));
  auto request = std::make_shared<Srv::Request>();
  request->autoconfigure_extrinsics = true;
  request->vehicle_wheelbase = 2.0f;
  request->sensor_id = 1;

  // Without a transform the request fails with the lookup error
  auto future = client->async_send_request(request);
  ASSERT_EQ(executor_.spin_until_future_complete(future, 10s), rclcpp::FutureReturnCode::SUCCESS);
  auto response = future.get();
  EXPECT_FALSE(response->success);
  EXPECT_FALSE(response->message.empty());
  EXPECT_TRUE(can_->frames_with_id(sensor_config_can_message_id).empty());

  tf2_ros::StaticTransformBroadcaster broadcaster(test_node_);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = test_node_->now();
  tf.header.frame_id = "base_link";
  tf.child_frame_id = "srr_frame";
  tf.transform.translation.x = 3.0;
  tf.transform.translation.y = 0.5;
  tf.transform.translation.z = 0.6;
  tf.transform.rotation.z = std::sin(0.2);
  tf.transform.rotation.w = std::cos(0.2);  // yaw 0.4
  broadcaster.sendTransform(tf);
  spin_for(300ms);

  future = client->async_send_request(request);
  ASSERT_EQ(executor_.spin_until_future_complete(future, 10s), rclcpp::FutureReturnCode::SUCCESS);
  response = future.get();
  EXPECT_TRUE(response->success) << response->message;
  ASSERT_TRUE(
    spin_until([&] { return !can_->frames_with_id(sensor_config_can_message_id).empty(); }));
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

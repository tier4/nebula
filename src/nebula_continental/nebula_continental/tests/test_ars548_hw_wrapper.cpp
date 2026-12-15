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

// Characterization tests of the ARS548 hardware path of the ROS layer (launch_hw:=true): the node
// talks to a mock sensor over UDP on the loopback interface.

#include "nebula_continental/continental_ars548_ros_wrapper.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include <continental_msgs/msg/continental_ars548_detection_list.hpp>
#include <continental_srvs/srv/continental_ars548_set_network_configuration.hpp>
#include <continental_srvs/srv/continental_ars548_set_radar_parameters.hpp>
#include <continental_srvs/srv/continental_ars548_set_sensor_mounting.hpp>
#include <continental_srvs/srv/continental_ars548_set_vehicle_parameters.hpp>
#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <std_msgs/msg/float32.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace nebula::ros
{
namespace ars = nebula::drivers::continental_ars548;
using namespace std::chrono_literals;  // NOLINT

namespace
{
// Ports that differ from the ones of the hardware interface tests
constexpr uint16_t data_port = 43102;
constexpr uint16_t sensor_config_port = 43101;
constexpr uint16_t host_config_port = 43401;

class MockSensor
{
public:
  MockSensor()
  {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(sensor_config_port);
    inet_pton(AF_INET, "127.0.0.1", &address.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
      throw std::runtime_error("bind failed");
    }
    running_ = true;
    thread_ = std::thread([this]() {
      while (running_) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd_, &fds);
        timeval tv{0, 20000};
        if (select(fd_ + 1, &fds, nullptr, nullptr, &tv) > 0) {
          std::vector<uint8_t> buffer(65536);
          const ssize_t n = recv(fd_, buffer.data(), buffer.size(), 0);
          if (n > 0) {
            std::lock_guard<std::mutex> lock(mutex_);
            packets_.emplace_back(buffer.begin(), buffer.begin() + n);
          }
        }
      }
    });
  }

  ~MockSensor()
  {
    running_ = false;
    thread_.join();
    close(fd_);
  }

  std::vector<std::vector<uint8_t>> packets()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return packets_;
  }

  /// Sends a data packet from the sensor address to the multicast group of the host
  static void send_data(const std::vector<uint8_t> & data)
  {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));
    sockaddr_in src{};
    src.sin_family = AF_INET;
    src.sin_port = htons(data_port);
    inet_pton(AF_INET, "127.0.0.1", &src.sin_addr);
    bind(fd, reinterpret_cast<sockaddr *>(&src), sizeof(src));
    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_port = htons(data_port);
    inet_pton(AF_INET, "224.0.2.2", &dest.sin_addr);
    sendto(fd, data.data(), data.size(), 0, reinterpret_cast<sockaddr *>(&dest), sizeof(dest));
    close(fd);
  }

private:
  int fd_{-1};
  std::atomic_bool running_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::vector<std::vector<uint8_t>> packets_;
};

std::vector<rclcpp::Parameter> hw_parameters()
{
  return {
    {"sensor_model", "ARS548"},
    {"host_ip", "127.0.0.1"},
    {"sensor_ip", "127.0.0.1"},
    {"multicast_ip", "224.0.2.2"},
    {"frame_id", "radar_frame"},
    {"base_frame", "base_link"},
    {"object_frame", "object_frame"},
    {"data_port", data_port},
    {"configuration_host_port", host_config_port},
    {"configuration_sensor_port", sensor_config_port},
    {"launch_hw", true},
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

template <typename T>
T parse(const std::vector<uint8_t> & bytes)
{
  T packet{};
  EXPECT_EQ(bytes.size(), sizeof(T));
  std::memcpy(&packet, bytes.data(), std::min(bytes.size(), sizeof(T)));
  return packet;
}

int method_id_of(const std::vector<uint8_t> & bytes)
{
  return (bytes[2] << 8) | bytes[3];
}
}  // namespace

class Ars548HwWrapperTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions test_options;
    test_options.use_intra_process_comms(true);
    test_node_ = std::make_shared<rclcpp::Node>("ars548_hw_test_peer", test_options);
    executor_.add_node(test_node_);
    sensor_ = std::make_unique<MockSensor>();

    rclcpp::NodeOptions options;
    options.parameter_overrides(hw_parameters());
    wrapper_ = std::make_shared<ContinentalARS548RosWrapper>(options);
    executor_.add_node(wrapper_->get_node_base_interface());

    odometry_pub_ = test_node_->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "odometry_input", rclcpp::QoS{10});
    acceleration_pub_ =
      test_node_->create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>(
        "acceleration_input", rclcpp::QoS{10});
    steering_pub_ =
      test_node_->create_publisher<std_msgs::msg::Float32>("steering_angle_input", rclcpp::QoS{10});
  }

  void TearDown() override
  {
    wrapper_.reset();
    test_node_.reset();
    sensor_.reset();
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

  bool wait_for_packets(size_t count)
  {
    return spin_until([&] { return sensor_->packets().size() >= count; });
  }

  template <typename SrvT>
  typename SrvT::Response::SharedPtr call(
    const std::string & name, typename SrvT::Request::SharedPtr request)
  {
    auto client = test_node_->create_client<SrvT>(name);
    EXPECT_TRUE(client->wait_for_service(2s)) << name;
    auto future = client->async_send_request(request);
    if (executor_.spin_until_future_complete(future, 10s) != rclcpp::FutureReturnCode::SUCCESS) {
      return nullptr;
    }
    return future.get();
  }

  void publish_odometry(double stamp, double vx, double yaw_rate)
  {
    geometry_msgs::msg::TwistWithCovarianceStamped msg;
    msg.header.stamp.sec = static_cast<int32_t>(stamp);
    msg.header.stamp.nanosec = static_cast<uint32_t>((stamp - std::floor(stamp)) * 1e9);
    msg.twist.twist.linear.x = vx;
    msg.twist.twist.angular.z = yaw_rate;
    odometry_pub_->publish(msg);
  }

  /// Publishes `count` odometry messages with the given rate and returns once the wrapper has
  /// processed all of them (it sends three packets for every processed message once it is warm)
  void warm_up_odometry(double hz, double vx = 0.0)
  {
    for (int i = 0; i < 101; ++i) {
      publish_odometry(100.0 + i / hz, vx, 0.0);
      executor_.spin_some(5ms);
    }
    spin_until([&] { return sensor_->packets().size() >= 3; });
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> test_node_;
  std::unique_ptr<MockSensor> sensor_;
  std::shared_ptr<ContinentalARS548RosWrapper> wrapper_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr odometry_pub_;
  rclcpp::Publisher<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr acceleration_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steering_pub_;
};

TEST_F(Ars548HwWrapperTest, ReceivedDatagramsAreDecodedAndRepublishedAsPackets)
{
  std::vector<nebula_msgs::msg::NebulaPackets> packets;
  std::vector<continental_msgs::msg::ContinentalArs548DetectionList> detections;
  auto packets_sub = test_node_->create_subscription<nebula_msgs::msg::NebulaPackets>(
    "nebula_packets", rclcpp::SensorDataQoS(),
    [&](const nebula_msgs::msg::NebulaPackets::ConstSharedPtr m) { packets.push_back(*m); });
  auto detections_sub =
    test_node_->create_subscription<continental_msgs::msg::ContinentalArs548DetectionList>(
      "continental_detections", rclcpp::SensorDataQoS(),
      [&](const continental_msgs::msg::ContinentalArs548DetectionList::ConstSharedPtr m) {
        detections.push_back(*m);
      });

  // Garbage is republished as a packet but does not produce any list
  MockSensor::send_data(std::vector<uint8_t>(16, 0xAA));

  auto list = std::make_unique<ars::DetectionListPacket>();
  std::memset(static_cast<void *>(list.get()), 0, sizeof(ars::DetectionListPacket));
  list->header.method_id = ars::detection_list_method_id;
  list->header.length = ars::detection_list_pdu_length;
  list->stamp.timestamp_sync_status = ars::sync_ok;
  list->number_of_detections = 0;
  std::vector<uint8_t> bytes(sizeof(ars::DetectionListPacket));
  std::memcpy(bytes.data(), list.get(), bytes.size());

  // The data is sent repeatedly because the subscriptions are set up concurrently
  ASSERT_TRUE(spin_until([&] {
    MockSensor::send_data(bytes);
    return !detections.empty() && packets.size() >= 2;
  }));
  EXPECT_EQ(detections[0].header.frame_id, "radar_frame");
  bool garbage_seen = false;
  bool list_seen = false;
  for (const auto & msg : packets) {
    EXPECT_EQ(msg.header.frame_id, "radar_frame");
    ASSERT_EQ(msg.packets.size(), 1u);
    garbage_seen |= msg.packets[0].data.size() == 16;
    list_seen |= msg.packets[0].data.size() == bytes.size();
  }
  EXPECT_TRUE(garbage_seen);
  EXPECT_TRUE(list_seen);
}

TEST_F(Ars548HwWrapperTest, OdometryIsForwardedOnceTheRateIsKnown)
{
  // The first 100 messages only fill the buffer of the rate measurement (it holds the 100 time
  // differences between 101 messages): nothing is sent yet
  for (int i = 0; i < 100; ++i) {
    publish_odometry(100.0 + i * 0.05, 10.0, 0.1);
    executor_.spin_some(5ms);
  }
  spin_until([&] { return false; }, 200ms);
  EXPECT_TRUE(sensor_->packets().empty());

  publish_odometry(100.0 + 100 * 0.05, 10.0, 0.1);
  ASSERT_TRUE(wait_for_packets(3));
  const auto packets = sensor_->packets();
  ASSERT_EQ(packets.size(), 3u);
  // Order: driving direction, velocity, yaw rate
  ASSERT_EQ(method_id_of(packets[0]), 325);
  EXPECT_EQ(parse<ars::DrivingDirectionPacket>(packets[0]).driving_direction, 1);  // forward
  ASSERT_EQ(method_id_of(packets[1]), 323);
  EXPECT_NEAR(parse<ars::VelocityVehiclePacket>(packets[1]).velocity_vehicle.value(), 36.0, 1e-3);
  ASSERT_EQ(method_id_of(packets[2]), 326);
  EXPECT_NEAR(parse<ars::YawRatePacket>(packets[2]).yaw_rate.value(), 0.1 * 180.0 / M_PI, 1e-3);
}

TEST_F(Ars548HwWrapperTest, StandstillHysteresisAndReverseDirection)
{
  warm_up_odometry(20.0, 0.0);  // standstill, rate in range
  auto last_direction = [&]() {
    const auto packets = sensor_->packets();
    for (auto it = packets.rbegin(); it != packets.rend(); ++it) {
      if (method_id_of(*it) == 325)
        return static_cast<int>(parse<ars::DrivingDirectionPacket>(*it).driving_direction);
    }
    return -1;
  };
  auto step = [&](double vx, double stamp) {
    const size_t before = sensor_->packets().size();
    publish_odometry(stamp, vx, 0.0);
    EXPECT_TRUE(spin_until([&] { return sensor_->packets().size() >= before + 3; }));
    return last_direction();
  };

  EXPECT_EQ(last_direction(), 0);
  EXPECT_EQ(step(1.0, 110.0), 0);    // between 0.5 and 2 m/s the state does not change
  EXPECT_EQ(step(2.5, 110.05), 1);   // above 2 m/s: moving forward
  EXPECT_EQ(step(1.0, 110.1), 1);    // still moving
  EXPECT_EQ(step(-3.0, 110.15), 2);  // reverse
  EXPECT_EQ(step(-1.0, 110.2), 2);
  EXPECT_EQ(step(0.3, 110.25), 0);  // below 0.5 m/s: standstill
}

TEST_F(Ars548HwWrapperTest, OdometryOutsideTheSensorRateIsStillForwarded)
{
  // 2 Hz is far below the 10 Hz that the sensor requires: the node warns and sends anyway
  warm_up_odometry(2.0, 5.0);
  const auto packets = sensor_->packets();
  ASSERT_GE(packets.size(), 3u);
  EXPECT_EQ(method_id_of(packets[0]), 325);
  EXPECT_NEAR(parse<ars::VelocityVehiclePacket>(packets[1]).velocity_vehicle.value(), 18.0, 1e-3);
}

TEST_F(Ars548HwWrapperTest, AccelerationIsForwardedOnceTheRateIsKnown)
{
  for (int i = 0; i < 101; ++i) {
    geometry_msgs::msg::AccelWithCovarianceStamped msg;
    const double stamp = 50.0 + i * 0.05;
    msg.header.stamp.sec = static_cast<int32_t>(stamp);
    msg.header.stamp.nanosec = static_cast<uint32_t>((stamp - std::floor(stamp)) * 1e9);
    msg.accel.accel.linear.x = 1.5;
    msg.accel.accel.linear.y = -0.5;
    acceleration_pub_->publish(msg);
    executor_.spin_some(5ms);
  }
  ASSERT_TRUE(wait_for_packets(2));
  const auto packets = sensor_->packets();
  // The rate checker is full with the 101st message: lateral, then longitudinal acceleration
  ASSERT_EQ(packets.size(), 2u);
  ASSERT_EQ(method_id_of(packets[0]), 321);
  EXPECT_FLOAT_EQ(
    parse<ars::AccelerationLateralCoGPacket>(packets[0]).acceleration_lateral.value(), -0.5f);
  ASSERT_EQ(method_id_of(packets[1]), 322);
  EXPECT_FLOAT_EQ(
    parse<ars::AccelerationLongitudinalCoGPacket>(packets[1]).acceleration_lateral.value(), 1.5f);

  // Out of the rate bounds (messages 10 ms apart in time stamps) is still forwarded, with a warning
  for (int i = 0; i < 3; ++i) {
    geometry_msgs::msg::AccelWithCovarianceStamped msg;
    msg.header.stamp.sec = 200 + i;
    msg.accel.accel.linear.x = 0.25;
    acceleration_pub_->publish(msg);
    executor_.spin_some(5ms);
  }
  EXPECT_TRUE(wait_for_packets(8));
}

TEST_F(Ars548HwWrapperTest, SteeringAngleIsForwardedInDegrees)
{
  // The rate is measured with the reception time: publishing fast is out of bounds, but forwarded
  for (int i = 0; i < 101; ++i) {
    std_msgs::msg::Float32 msg;
    msg.data = 0.5f;
    steering_pub_->publish(msg);
    executor_.spin_some(5ms);
  }
  ASSERT_TRUE(wait_for_packets(1));
  const auto packets = sensor_->packets();
  ASSERT_EQ(method_id_of(packets.back()), 327);
  EXPECT_NEAR(
    parse<ars::SteeringAngleFrontAxlePacket>(packets.back()).steering_angle_front_axle.value(),
    0.5 * 180.0 / M_PI, 1e-3);
}

TEST_F(Ars548HwWrapperTest, NetworkConfigurationService)
{
  using Srv = continental_srvs::srv::ContinentalArs548SetNetworkConfiguration;
  auto request = std::make_shared<Srv::Request>();
  request->sensor_ip.data = "not an ip";
  auto response = call<Srv>("set_network_configuration", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_FALSE(response->message.empty());

  request->sensor_ip.data = "10.13.1.77";
  response = call<Srv>("set_network_configuration", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success);
  ASSERT_TRUE(wait_for_packets(1));
  const auto packet = parse<ars::ConfigurationPacket>(sensor_->packets()[0]);
  EXPECT_EQ(packet.configuration.sensor_ip_address00, 10);
  EXPECT_EQ(packet.configuration.sensor_ip_address03, 77);
  EXPECT_EQ(packet.new_network_configuration, 1);
}

TEST_F(Ars548HwWrapperTest, SensorMountingServiceWithExplicitValues)
{
#ifdef ROS_DISTRO_HUMBLE
  // Suspected bug: the node enables intra-process communication, and the service creates a tf
  // listener on it for every request. The listener subscribes to /tf_static with transient local
  // durability, which Humble rejects on an intra-process node ("intraprocess communication allowed
  // only with volatile durability"), so the service call throws.
  GTEST_SKIP() << "set_sensor_mounting cannot work on Humble";
#endif
  using Srv = continental_srvs::srv::ContinentalArs548SetSensorMounting;
  auto request = std::make_shared<Srv::Request>();
  request->autoconfigure_extrinsics = false;
  request->longitudinal = 1.5f;
  request->lateral = -0.5f;
  request->vertical = 0.75f;
  request->yaw = 0.25f;
  request->pitch = 0.125f;
  request->plug_orientation = true;
  auto response = call<Srv>("set_sensor_mounting", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->message;
  ASSERT_TRUE(wait_for_packets(1));
  const auto packet = parse<ars::ConfigurationPacket>(sensor_->packets()[0]);
  EXPECT_FLOAT_EQ(packet.configuration.longitudinal.value(), 1.5f);
  EXPECT_FLOAT_EQ(packet.configuration.lateral.value(), -0.5f);
  EXPECT_FLOAT_EQ(packet.configuration.vertical.value(), 0.75f);
  EXPECT_FLOAT_EQ(packet.configuration.yaw.value(), 0.25f);
  EXPECT_FLOAT_EQ(packet.configuration.pitch.value(), 0.125f);
  EXPECT_EQ(packet.configuration.plug_orientation, 1);

  // A corner radar yaw is only reported as unsupported, and the values are still validated
  request->yaw = 1.0f;
  response = call<Srv>("set_sensor_mounting", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success);

  request->vertical = 0.f;
  response = call<Srv>("set_sensor_mounting", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
}

TEST_F(Ars548HwWrapperTest, SensorMountingServiceFailsWithoutTransform)
{
#ifdef ROS_DISTRO_HUMBLE
  // Suspected bug: the node enables intra-process communication, and the service creates a tf
  // listener on it for every request. The listener subscribes to /tf_static with transient local
  // durability, which Humble rejects on an intra-process node ("intraprocess communication allowed
  // only with volatile durability"), so the service call throws.
  GTEST_SKIP() << "set_sensor_mounting cannot work on Humble";
#endif
  using Srv = continental_srvs::srv::ContinentalArs548SetSensorMounting;
  auto request = std::make_shared<Srv::Request>();
  request->autoconfigure_extrinsics = true;
  auto response = call<Srv>("set_sensor_mounting", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_FALSE(response->message.empty());
  EXPECT_TRUE(sensor_->packets().empty());
}

TEST_F(Ars548HwWrapperTest, SensorMountingServiceDerivesTheMountingFromTheTransformTree)
{
#ifdef ROS_DISTRO_HUMBLE
  // Suspected bug: the node enables intra-process communication, and the service creates a tf
  // listener on it for every request. The listener subscribes to /tf_static with transient local
  // durability, which Humble rejects on an intra-process node ("intraprocess communication allowed
  // only with volatile durability"), so the service call throws.
  GTEST_SKIP() << "set_sensor_mounting cannot work on Humble";
#endif
  tf2_ros::StaticTransformBroadcaster broadcaster(test_node_);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = test_node_->now();
  tf.header.frame_id = "base_link";
  tf.child_frame_id = "radar_frame";
  tf.transform.translation.x = 3.8;
  tf.transform.translation.y = 0.5;
  tf.transform.translation.z = 0.6;
  // yaw 0.4 rad, pitch 0.1 rad
  const double yaw = 0.4, pitch = 0.1;
  tf.transform.rotation.x = 0.0;
  tf.transform.rotation.y = std::sin(pitch / 2) * std::cos(yaw / 2);
  tf.transform.rotation.z = std::cos(pitch / 2) * std::sin(yaw / 2);
  tf.transform.rotation.w = std::cos(pitch / 2) * std::cos(yaw / 2);
  tf.transform.rotation.x = -std::sin(pitch / 2) * std::sin(yaw / 2);
  broadcaster.sendTransform(tf);
  spin_until([&] { return false; }, 200ms);

  using Srv = continental_srvs::srv::ContinentalArs548SetSensorMounting;
  auto request = std::make_shared<Srv::Request>();
  request->autoconfigure_extrinsics = true;
  request->plug_orientation = false;
  auto response = call<Srv>("set_sensor_mounting", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->message;
  ASSERT_TRUE(wait_for_packets(1));
  const auto packet = parse<ars::ConfigurationPacket>(sensor_->packets()[0]);
  // The longitudinal position is relative to the rear axle: x - wheelbase (2.8)
  EXPECT_NEAR(packet.configuration.longitudinal.value(), 3.8 - 2.8, 1e-4);
  EXPECT_NEAR(packet.configuration.lateral.value(), 0.5, 1e-4);
  EXPECT_NEAR(packet.configuration.vertical.value(), 0.6, 1e-4);
  EXPECT_NEAR(packet.configuration.yaw.value(), yaw, 1e-3);
  EXPECT_NEAR(packet.configuration.pitch.value(), pitch, 1e-3);
}

TEST_F(Ars548HwWrapperTest, VehicleParametersServiceFallsBackToTheConfiguration)
{
  using Srv = continental_srvs::srv::ContinentalArs548SetVehicleParameters;
  auto request = std::make_shared<Srv::Request>();
  // All values default to -1: take them from the node configuration
  auto response = call<Srv>("set_vehicle_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->message;
  ASSERT_TRUE(wait_for_packets(1));
  auto packet = parse<ars::ConfigurationPacket>(sensor_->packets()[0]);
  EXPECT_FLOAT_EQ(packet.configuration.length.value(), 4.5f);
  EXPECT_FLOAT_EQ(packet.configuration.width.value(), 1.9f);
  EXPECT_FLOAT_EQ(packet.configuration.height.value(), 1.6f);
  EXPECT_FLOAT_EQ(packet.configuration.wheelbase.value(), 2.8f);

  request->vehicle_length = 5.f;
  request->vehicle_width = 2.f;
  request->vehicle_height = 1.7f;
  request->vehicle_wheelbase = 3.f;
  response = call<Srv>("set_vehicle_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success);
  ASSERT_TRUE(wait_for_packets(2));
  packet = parse<ars::ConfigurationPacket>(sensor_->packets()[1]);
  EXPECT_FLOAT_EQ(packet.configuration.length.value(), 5.f);
  EXPECT_FLOAT_EQ(packet.configuration.width.value(), 2.f);
  EXPECT_FLOAT_EQ(packet.configuration.height.value(), 1.7f);
  EXPECT_FLOAT_EQ(packet.configuration.wheelbase.value(), 3.f);

  request->vehicle_length = 500.f;
  response = call<Srv>("set_vehicle_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
}

TEST_F(Ars548HwWrapperTest, RadarParametersService)
{
  using Srv = continental_srvs::srv::ContinentalArs548SetRadarParameters;
  auto request = std::make_shared<Srv::Request>();
  request->maximum_distance = 300;
  request->cycle_time_ms = 100;
  request->time_slot_ms = 50;
  request->powersave_standstill = 1;

  request->frequency_band = Srv::Request::FREQUENCY_BAND_LOW;
  request->country_code = Srv::Request::COUNTRY_CODE_WORLDWIDE;
  auto response = call<Srv>("set_radar_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success) << response->message;

  request->frequency_band = Srv::Request::FREQUENCY_BAND_MID;
  request->country_code = Srv::Request::COUNTRY_CODE_JAPAN;
  response = call<Srv>("set_radar_parameters", request);
  EXPECT_TRUE(response && response->success);

  request->frequency_band = Srv::Request::FREQUENCY_BAND_HIGH;
  response = call<Srv>("set_radar_parameters", request);
  EXPECT_TRUE(response && response->success);

  ASSERT_TRUE(wait_for_packets(3));
  const auto packets = sensor_->packets();
  auto p = parse<ars::ConfigurationPacket>(packets[0]);
  EXPECT_EQ(p.configuration.maximum_distance.value(), 300);
  EXPECT_EQ(p.configuration.frequency_slot, ars::frequency_slot_low);
  EXPECT_EQ(p.configuration.hcc, ars::hcc_worldwide);
  EXPECT_EQ(p.configuration.cycle_time, 100);
  EXPECT_EQ(p.configuration.time_slot, 50);
  EXPECT_EQ(p.configuration.powersave_standstill, 1);
  p = parse<ars::ConfigurationPacket>(packets[1]);
  EXPECT_EQ(p.configuration.frequency_slot, ars::frequency_slot_mid);
  EXPECT_EQ(p.configuration.hcc, ars::hcc_japan);
  p = parse<ars::ConfigurationPacket>(packets[2]);
  EXPECT_EQ(p.configuration.frequency_slot, ars::frequency_slot_high);

  request->frequency_band = "ultra";
  response = call<Srv>("set_radar_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Invalid frequency_band value");

  request->frequency_band = Srv::Request::FREQUENCY_BAND_LOW;
  request->country_code = "mars";
  response = call<Srv>("set_radar_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(response->message, "Invalid country_code value");

  // Valid band and code, but a value that the sensor does not accept
  request->country_code = Srv::Request::COUNTRY_CODE_WORLDWIDE;
  request->maximum_distance = 10;
  response = call<Srv>("set_radar_parameters", request);
  ASSERT_NE(response, nullptr);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(sensor_->packets().size(), 3u);
}

TEST_F(Ars548HwWrapperTest, ConfigurationChangesAreAppliedToTheHardwareInterface)
{
  // The services use the configuration for the fallbacks: after a change they see the new values
  ASSERT_TRUE(
    wrapper_->set_parameter(rclcpp::Parameter("configuration_vehicle_length", 6.0)).successful);
  using Srv = continental_srvs::srv::ContinentalArs548SetVehicleParameters;
  auto response = call<Srv>("set_vehicle_parameters", std::make_shared<Srv::Request>());
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success);
  ASSERT_TRUE(wait_for_packets(1));
  EXPECT_FLOAT_EQ(
    parse<ars::ConfigurationPacket>(sensor_->packets()[0]).configuration.length.value(), 6.0f);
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

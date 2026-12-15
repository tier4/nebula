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

// Characterization tests of the ROS layer of nebula_robosense: the node, the decoder wrapper, the
// hardware monitor wrapper and the hardware interface wrapper. They run with a Helios sensor,
// with the sensor replaced either by topic replay (launch_hw:=false) or by a UDP sender on the
// loopback interface (launch_hw:=true).

#include "nebula_core_ros/rclcpp_logger.hpp"
#include "nebula_robosense/decoder_wrapper.hpp"
#include "nebula_robosense/hw_interface_wrapper.hpp"
#include "nebula_robosense/hw_monitor_wrapper.hpp"
#include "nebula_robosense/robosense_ros_wrapper.hpp"
#include "nebula_robosense_decoders/decoders/helios.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <new>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// RobosenseDecoder leaves some members uninitialized (suspected bug, see the decoders tests), and
// the drivers create it with `new`. Zero-fill every allocation of this test binary so that the
// tests are deterministic.
// GCC 11+ at -O1 and above cannot see that `operator new` is the replacement that uses calloc and
// reports the matching `free` in `operator delete` as a mismatched allocation.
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

namespace nebula::ros
{
namespace
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)
using drivers::ReturnMode;
using drivers::SensorModel;
namespace hel = drivers::robosense_packet::helios;

constexpr size_t kPacketSize = 1248;
static_assert(sizeof(hel::Packet) <= kPacketSize);
static_assert(sizeof(hel::InfoPacket) <= kPacketSize);

constexpr uint16_t kDataPort = 27368;
constexpr uint16_t kGnssPort = 27369;

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

/// Info packet of a Helios sensor that reports single/last return and a synchronized clock. Channel
/// 0 has an elevation of +10 deg, all others 0 deg.
std::vector<uint8_t> make_info_bytes(uint8_t return_mode_flag = 0x05)
{
  hel::InfoPacket info;
  std::memset(&info, 0, sizeof(info));
  info.return_mode = return_mode_flag;
  info.sync_status = 0x01;
  info.serial_number.first_octet = 0x11;
  info.serial_number.second_octet = 0x22;
  info.serial_number.third_octet = 0x33;
  info.serial_number.fourth_octet = 0x44;
  info.serial_number.fifth_octet = 0x55;
  info.serial_number.sixth_octet = 0x66;
  info.sensor_calibration.corrected_vertical_angle.angles[0].sign = 0;
  info.sensor_calibration.corrected_vertical_angle.angles[0].angle = 1000;  // 10.00 deg
  std::vector<uint8_t> bytes(kPacketSize, 0);
  std::memcpy(bytes.data(), &info, sizeof(info));
  return bytes;
}

/// MSOP packet with one point at channel 0, block 0, raw distance 400 (2 m for resolution 5 mm).
/// All blocks have ascending azimuths starting at `azimuth` (1/100 deg).
std::vector<uint8_t> make_scan_bytes(uint16_t azimuth, uint32_t seconds)
{
  hel::Packet packet;
  std::memset(&packet, 0, sizeof(packet));
  packet.header.timestamp.seconds = seconds;
  packet.header.range_resolution = 0;
  for (size_t b = 0; b < hel::Packet::n_blocks; ++b) {
    packet.body.blocks[b].azimuth = static_cast<uint16_t>(azimuth + 100 * b);
  }
  packet.body.blocks[0].units[0].distance = 400;
  packet.body.blocks[0].units[0].reflectivity = 42;
  std::vector<uint8_t> bytes(kPacketSize, 0);
  std::memcpy(bytes.data(), &packet, sizeof(packet));
  return bytes;
}

std::shared_ptr<drivers::RobosenseSensorConfiguration> make_config(
  SensorModel model = SensorModel::ROBOSENSE_HELIOS, ReturnMode mode = ReturnMode::SINGLE_LAST)
{
  auto config = std::make_shared<drivers::RobosenseSensorConfiguration>();
  config->sensor_model = model;
  config->return_mode = mode;
  config->frame_id = "robosense";
  config->host_ip = "127.0.0.1";
  config->sensor_ip = "127.0.0.2";
  config->data_port = kDataPort;
  config->gnss_port = kGnssPort;
  config->dual_return_distance_threshold = 0.1;
  return config;
}

std::shared_ptr<const drivers::RobosenseCalibrationConfiguration> make_calibration()
{
  auto calibration = std::make_shared<drivers::RobosenseCalibrationConfiguration>();
  calibration->set_channel_size(32);
  for (auto & c : calibration->calibration) {
    c.azimuth = 0.f;
    c.elevation = 0.f;
  }
  calibration->calibration[0].elevation = 10.f;
  calibration->create_corrected_channels();
  return calibration;
}

rclcpp::NodeOptions make_options(
  bool launch_hw, const std::string & host_ip = "127.0.0.1",
  const std::string & sensor_model = "Helios", const std::string & return_mode = "Strongest",
  const std::string & frame_id = "robosense")
{
  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  options.parameter_overrides(
    {{"sensor_model", sensor_model},
     {"return_mode", return_mode},
     {"host_ip", host_ip},
     {"sensor_ip", "127.0.0.2"},
     {"data_port", static_cast<int>(kDataPort)},
     {"gnss_port", static_cast<int>(kGnssPort)},
     {"frame_id", frame_id},
     {"scan_phase", 0.0},
     {"dual_return_distance_threshold", 0.1},
     {"launch_hw", launch_hw},
     {"diag_span", 1000}});
  return options;
}

std::string status_text(Status status)
{
  std::ostringstream stream;
  stream << status;
  return stream.str();
}

/// Spins nodes until a condition becomes true
class Spinner
{
public:
  void add(const rclcpp::Node::SharedPtr & node) { executor_.add_node(node); }

  bool wait_for(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 5s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (condition()) {
        return true;
      }
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(2ms);
    }
    return condition();
  }

  void spin_for(std::chrono::milliseconds duration)
  {
    wait_for([] { return false; }, duration);
  }

private:
  rclcpp::executors::SingleThreadedExecutor executor_;
};

/// Subscribes to all three point cloud topics of the wrapper
struct CloudCollector
{
  explicit CloudCollector(const rclcpp::Node::SharedPtr & node)
  {
    const auto qos = rclcpp::SensorDataQoS();
    nebula_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "robosense_points", qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { nebula_clouds.push_back(*m); });
    base_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "aw_points", qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { base_clouds.push_back(*m); });
    ex_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "aw_points_ex", qos,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { ex_clouds.push_back(*m); });
  }

  bool all_received() const
  {
    return !nebula_clouds.empty() && !base_clouds.empty() && !ex_clouds.empty();
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr nebula_sub, base_sub, ex_sub;
  std::vector<sensor_msgs::msg::PointCloud2> nebula_clouds, base_clouds, ex_clouds;
};

/// Checks the single point produced by `make_scan_bytes` + calibration of `make_calibration()`
void expect_the_scan_point(const sensor_msgs::msg::PointCloud2 & cloud)
{
  ASSERT_EQ(cloud.width * cloud.height, 1u);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
  // 2 m at azimuth 10 deg (raw 1000) and elevation 10 deg
  const float el = 10.f * static_cast<float>(M_PI) / 180.f;
  const float az = 10.f * static_cast<float>(M_PI) / 180.f;
  EXPECT_NEAR(*x, 2.f * std::cos(el) * std::cos(az), 1e-4);
  EXPECT_NEAR(*y, -2.f * std::cos(el) * std::sin(az), 1e-4);
  EXPECT_NEAR(*z, 2.f * std::sin(el), 1e-4);
}

class RosTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // A private domain keeps concurrently running tests from seeing each other's topics
    rclcpp::InitOptions init_options;
    init_options.set_domain_id(static_cast<size_t>(110 + getpid() % 100));
    rclcpp::init(0, nullptr, init_options);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  rclcpp::Node::SharedPtr make_helper_node(const std::string & name = "helper")
  {
    return std::make_shared<rclcpp::Node>(name);
  }

  /// Node that has the `diag_span` parameter, which the hardware monitor wrapper requires
  rclcpp::Node::SharedPtr make_node_with_diag_span(const std::string & name)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"diag_span", 1000}});
    return std::make_shared<rclcpp::Node>(name, options);
  }
};

// ---------------------------------------------------------------------------------------------
// Hardware interface wrapper
// ---------------------------------------------------------------------------------------------

TEST_F(RosTest, HwInterfaceWrapperValidatesTheSensorModel)
{
  auto node = make_helper_node();
  std::shared_ptr<const drivers::RobosenseSensorConfiguration> config = make_config();

  RobosenseHwInterfaceWrapper wrapper(node.get(), config);
  EXPECT_EQ(wrapper.status(), Status::OK);
  EXPECT_NE(wrapper.hw_interface(), nullptr);

  // Changing the config goes through to the interface without throwing
  EXPECT_NO_THROW(wrapper.on_config_change(make_config(SensorModel::ROBOSENSE_BPEARL_V3)));

  std::shared_ptr<const drivers::RobosenseSensorConfiguration> invalid =
    make_config(SensorModel::UNKNOWN);
  try {
    RobosenseHwInterfaceWrapper bad(node.get(), invalid);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(
      std::string(e.what()),
      "Sensor configuration invalid: " + status_text(Status::INVALID_SENSOR_MODEL));
  }
}

// ---------------------------------------------------------------------------------------------
// Hardware monitor wrapper
// ---------------------------------------------------------------------------------------------

TEST_F(RosTest, HwMonitorWrapperRejectsInvalidConfigChanges)
{
  auto node = make_node_with_diag_span("monitor_node");
  std::shared_ptr<const drivers::RobosenseSensorConfiguration> config = make_config();
  RobosenseHwMonitorWrapper monitor(node.get(), config);

  EXPECT_NO_THROW(monitor.on_config_change(make_config()));
  EXPECT_THROW(monitor.on_config_change(nullptr), std::invalid_argument);
  try {
    monitor.on_config_change(make_config(SensorModel::ROBOSENSE_BPEARL_V3));
    FAIL() << "expected an exception";
  } catch (const std::invalid_argument & e) {
    EXPECT_EQ(std::string(e.what()), "Sensor model is read-only during runtime");
  }
}

TEST_F(RosTest, HwMonitorWrapperPublishesDiagnosticsOnceSensorInfoIsKnown)
{
  auto node = make_node_with_diag_span("monitor_node");
  auto helper = make_helper_node();
  std::shared_ptr<const drivers::RobosenseSensorConfiguration> config = make_config();
  RobosenseHwMonitorWrapper monitor(node.get(), config);

  std::vector<diagnostic_msgs::msg::DiagnosticArray> arrays;
  auto sub = helper->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10,
    [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) { arrays.push_back(*m); });

  Spinner spinner;
  spinner.add(node);
  spinner.add(helper);

  // Without sensor info no updater is created and nothing is published
  monitor.diagnostics_callback({});
  spinner.spin_for(1500ms);
  EXPECT_TRUE(arrays.empty());

  monitor.diagnostics_callback({{"serial_number", "112233445566"}, {"motor_speed", "600"}});

  const auto has_status = [&] {
    for (const auto & array : arrays) {
      for (const auto & status : array.status) {
        if (status.name.find("robosense_status") != std::string::npos && status.message == "OK") {
          return true;
        }
      }
    }
    return false;
  };
  ASSERT_TRUE(spinner.wait_for(has_status, 5s));

  for (const auto & array : arrays) {
    for (const auto & status : array.status) {
      if (status.name.find("robosense_status") == std::string::npos || status.message != "OK") {
        continue;
      }
      EXPECT_EQ(status.hardware_id, "Helios: 112233445566");
      EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
      EXPECT_EQ(status.message, "OK");
      std::map<std::string, std::string> values;
      for (const auto & kv : status.values) {
        values[kv.key] = kv.value;
      }
      EXPECT_EQ(values.at("serial_number"), "112233445566");
      EXPECT_EQ(values.at("motor_speed"), "600");
      return;
    }
  }
}

// ---------------------------------------------------------------------------------------------
// Decoder wrapper
// ---------------------------------------------------------------------------------------------

std::unique_ptr<nebula_msgs::msg::NebulaPacket> make_nebula_packet(
  const std::vector<uint8_t> & bytes, int32_t stamp_sec)
{
  auto msg = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  msg->stamp.sec = stamp_sec;
  msg->data = bytes;
  return msg;
}

TEST_F(RosTest, DecoderWrapperPublishesAllCloudFlavoursOnceAScanCompletes)
{
  auto node = make_helper_node("decoder_node");
  auto helper = make_helper_node();
  CloudCollector clouds(helper);

  RobosenseDecoderWrapper wrapper(node.get(), nullptr, make_config(), make_calibration());
  EXPECT_EQ(wrapper.status(), Status::OK);

  Spinner spinner;
  spinner.add(node);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return node->count_subscribers("robosense_points") > 0 &&
           node->count_subscribers("aw_points") > 0 && node->count_subscribers("aw_points_ex") > 0;
  }));

  // The first packet does not complete a scan, so nothing is published
  wrapper.process_cloud_packet(make_nebula_packet(make_scan_bytes(1000, 1000), 5));
  spinner.spin_for(200ms);
  EXPECT_TRUE(clouds.nebula_clouds.empty());

  // The second packet wraps around in azimuth and completes the first scan
  wrapper.process_cloud_packet(make_nebula_packet(make_scan_bytes(0, 1000), 5));
  ASSERT_TRUE(spinner.wait_for([&] { return clouds.all_received(); }));

  for (const auto * list : {&clouds.nebula_clouds, &clouds.base_clouds, &clouds.ex_clouds}) {
    ASSERT_EQ(list->size(), 1u);
    EXPECT_EQ(list->front().header.frame_id, "robosense");
    // Scan timestamp is the timestamp of the first packet: 1000 s
    EXPECT_EQ(list->front().header.stamp.sec, 1000);
    EXPECT_EQ(list->front().header.stamp.nanosec, 0u);
    expect_the_scan_point(list->front());
  }
  // Only the full Nebula point type carries the return type
  bool has_return_type = false;
  for (const auto & field : clouds.nebula_clouds.front().fields) {
    has_return_type |= field.name == "return_type";
  }
  EXPECT_TRUE(has_return_type);
}

TEST_F(RosTest, DecoderWrapperRecordsPacketsOfEachScanWhenAnInterfaceIsConnected)
{
  auto node = make_helper_node("decoder_node");
  auto helper = make_helper_node();
  auto hw_interface = std::make_shared<drivers::RobosenseHwInterface>(
    std::make_shared<drivers::loggers::RclcppLogger>(node->get_logger()));

  std::vector<robosense_msgs::msg::RobosenseScan> scans;
  auto scan_sub = helper->create_subscription<robosense_msgs::msg::RobosenseScan>(
    "robosense_packets", rclcpp::SensorDataQoS(),
    [&](robosense_msgs::msg::RobosenseScan::ConstSharedPtr m) { scans.push_back(*m); });

  RobosenseDecoderWrapper wrapper(node.get(), hw_interface, make_config(), make_calibration());

  Spinner spinner;
  spinner.add(node);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] { return node->count_subscribers("robosense_packets") > 0; }));

  const auto first = make_scan_bytes(1000, 1000);
  const auto second = make_scan_bytes(0, 1000);
  wrapper.process_cloud_packet(make_nebula_packet(first, 7));
  wrapper.process_cloud_packet(make_nebula_packet(second, 8));
  ASSERT_TRUE(spinner.wait_for([&] { return !scans.empty(); }));

  // The scan message holds all packets received until the scan completed, in order
  ASSERT_EQ(scans.size(), 1u);
  ASSERT_EQ(scans[0].packets.size(), 2u);
  EXPECT_EQ(scans[0].header.stamp.sec, 7);
  EXPECT_EQ(scans[0].packets[0].stamp.sec, 7);
  EXPECT_EQ(scans[0].packets[1].stamp.sec, 8);
  EXPECT_EQ(
    std::vector<uint8_t>(scans[0].packets[0].data.begin(), scans[0].packets[0].data.end()), first);
  EXPECT_EQ(
    std::vector<uint8_t>(scans[0].packets[1].data.begin(), scans[0].packets[1].data.end()), second);

  // The next scan starts with a fresh message
  // (the first packet's azimuth must not be below the last one of the previous scan, or it would
  // complete a scan of its own)
  const auto first_again = make_scan_bytes(1200, 1000);
  wrapper.process_cloud_packet(make_nebula_packet(first_again, 9));
  wrapper.process_cloud_packet(make_nebula_packet(second, 10));
  ASSERT_TRUE(spinner.wait_for([&] { return scans.size() == 2; }));
  EXPECT_EQ(scans[1].header.stamp.sec, 9);
  EXPECT_EQ(scans[1].packets.size(), 2u);
}

TEST_F(RosTest, DecoderWrapperUsesTheNewConfigAfterAConfigChange)
{
  auto node = make_helper_node("decoder_node");
  auto helper = make_helper_node();
  CloudCollector clouds(helper);
  RobosenseDecoderWrapper wrapper(node.get(), nullptr, make_config(), make_calibration());

  Spinner spinner;
  spinner.add(node);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] { return node->count_subscribers("robosense_points") > 0; }));

  auto new_config = make_config();
  new_config->frame_id = "renamed_frame";
  wrapper.on_config_change(new_config);

  wrapper.process_cloud_packet(make_nebula_packet(make_scan_bytes(1000, 1000), 5));
  wrapper.process_cloud_packet(make_nebula_packet(make_scan_bytes(0, 1000), 5));
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.nebula_clouds.empty(); }));
  EXPECT_EQ(clouds.nebula_clouds.front().header.frame_id, "renamed_frame");
}

// ---------------------------------------------------------------------------------------------
// Node, topic replay (launch_hw:=false)
// ---------------------------------------------------------------------------------------------

robosense_msgs::msg::RobosenseInfoPacket make_info_msg(const std::vector<uint8_t> & bytes)
{
  robosense_msgs::msg::RobosenseInfoPacket msg;
  std::copy(bytes.begin(), bytes.end(), msg.packet.data.begin());
  return msg;
}

robosense_msgs::msg::RobosenseScan make_scan_msg(const std::vector<std::vector<uint8_t>> & packets)
{
  robosense_msgs::msg::RobosenseScan msg;
  for (const auto & bytes : packets) {
    robosense_msgs::msg::RobosensePacket packet;
    std::copy(bytes.begin(), bytes.end(), packet.data.begin());
    packet.stamp.sec = 1000;
    msg.packets.push_back(packet);
  }
  return msg;
}

TEST_F(RosTest, NodeRejectsInvalidSensorConfigurations)
{
  const auto expect_error = [](const rclcpp::NodeOptions & options, Status expected) {
    try {
      RobosenseRosWrapper wrapper(options);
      FAIL() << "expected an exception";
    } catch (const std::runtime_error & e) {
      EXPECT_EQ(std::string(e.what()), "Sensor configuration invalid: " + status_text(expected));
    }
  };

  expect_error(make_options(false, "127.0.0.1", "NotASensor"), Status::INVALID_SENSOR_MODEL);
  expect_error(make_options(false, "127.0.0.1", "Helios", "NotAMode"), Status::INVALID_ECHO_MODE);
  // The parameter-based return mode names are the Robosense ones, not the core ones
  expect_error(make_options(false, "127.0.0.1", "Helios", "SingleLast"), Status::INVALID_ECHO_MODE);
  expect_error(make_options(false, "127.0.0.1", "Helios", "Dual", ""), Status::SENSOR_CONFIG_ERROR);
}

TEST_F(RosTest, NodeReplaysInfoAndScanPacketsFromTopics)
{
  auto wrapper = std::make_shared<RobosenseRosWrapper>(make_options(false));
  auto helper = make_helper_node();
  CloudCollector clouds(helper);

  EXPECT_EQ(wrapper->get_status(), Status::OK);
  // Without hardware there is no interface to start
  EXPECT_EQ(wrapper->stream_start(), Status::UDP_CONNECTION_ERROR);

  auto info_pub = helper->create_publisher<robosense_msgs::msg::RobosenseInfoPacket>(
    "robosense_info_packets", 10);
  auto scan_pub = helper->create_publisher<robosense_msgs::msg::RobosenseScan>(
    "robosense_packets", rclcpp::SensorDataQoS());

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return info_pub->get_subscription_count() > 0 && scan_pub->get_subscription_count() > 0 &&
           wrapper->count_subscribers("robosense_points") > 0 &&
           wrapper->count_subscribers("aw_points") > 0 &&
           wrapper->count_subscribers("aw_points_ex") > 0;
  }));

  // Scans are ignored until the first info packet has initialized the decoder
  scan_pub->publish(make_scan_msg({make_scan_bytes(1000, 1000), make_scan_bytes(0, 1000)}));
  spinner.spin_for(300ms);
  EXPECT_TRUE(clouds.nebula_clouds.empty());

  // The sensor reports single/last return and time sync, which replace the configured return mode
  info_pub->publish(make_info_msg(make_info_bytes(0x05)));
  spinner.spin_for(500ms);

  scan_pub->publish(make_scan_msg({make_scan_bytes(1000, 1000), make_scan_bytes(0, 1000)}));
  ASSERT_TRUE(spinner.wait_for([&] { return clouds.all_received(); }));
  for (const auto * list : {&clouds.nebula_clouds, &clouds.base_clouds, &clouds.ex_clouds}) {
    EXPECT_EQ(list->front().header.frame_id, "robosense");
    expect_the_scan_point(list->front());
  }
}

TEST_F(RosTest, NodeRejectsInfoPacketsWithAnUnknownReturnMode)
{
  auto wrapper = std::make_shared<RobosenseRosWrapper>(make_options(false));
  auto helper = make_helper_node();
  CloudCollector clouds(helper);
  auto info_pub = helper->create_publisher<robosense_msgs::msg::RobosenseInfoPacket>(
    "robosense_info_packets", 10);
  auto scan_pub = helper->create_publisher<robosense_msgs::msg::RobosenseScan>(
    "robosense_packets", rclcpp::SensorDataQoS());

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return info_pub->get_subscription_count() > 0 && scan_pub->get_subscription_count() > 0 &&
           wrapper->count_subscribers("robosense_points") > 0;
  }));

  // Return mode flag 0x01 is unknown for Helios: the config derived from the sensor is invalid and
  // no decoder is created
  info_pub->publish(make_info_msg(make_info_bytes(0x01)));
  spinner.spin_for(500ms);
  scan_pub->publish(make_scan_msg({make_scan_bytes(1000, 1000), make_scan_bytes(0, 1000)}));
  spinner.spin_for(500ms);
  EXPECT_TRUE(clouds.nebula_clouds.empty());

  // A valid info packet afterwards recovers
  info_pub->publish(make_info_msg(make_info_bytes(0x05)));
  spinner.spin_for(500ms);
  scan_pub->publish(make_scan_msg({make_scan_bytes(1000, 1000), make_scan_bytes(0, 1000)}));
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.nebula_clouds.empty(); }));
}

// ---------------------------------------------------------------------------------------------
// Node, parameter changes
// ---------------------------------------------------------------------------------------------

TEST_F(RosTest, NodeValidatesRuntimeParameterChanges)
{
  auto wrapper = std::make_shared<RobosenseRosWrapper>(make_options(false));
  auto helper = make_helper_node();
  CloudCollector clouds(helper);
  auto info_pub = helper->create_publisher<robosense_msgs::msg::RobosenseInfoPacket>(
    "robosense_info_packets", 10);
  auto scan_pub = helper->create_publisher<robosense_msgs::msg::RobosenseScan>(
    "robosense_packets", rclcpp::SensorDataQoS());

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return info_pub->get_subscription_count() > 0 && scan_pub->get_subscription_count() > 0 &&
           wrapper->count_subscribers("robosense_points") > 0;
  }));
  info_pub->publish(make_info_msg(make_info_bytes(0x05)));
  spinner.spin_for(500ms);

  // A parameter that none of the wrapper's handlers know is accepted and ignored
  auto result = wrapper->set_parameter(rclcpp::Parameter("unrelated", 1));
  EXPECT_TRUE(result.successful);

  // Empty frame ids are rejected
  result = wrapper->set_parameter(rclcpp::Parameter("frame_id", ""));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, "Invalid configuration: " + status_text(Status::SENSOR_CONFIG_ERROR));

  // Characterization: the runtime handler parses the return mode with the core parser
  // (`return_mode_from_string`: "SingleLast", "Dual" -> DUAL_ONLY), while the initial parameters
  // use the Robosense names ("Last", "Dual" -> DUAL). Robosense names are therefore rejected at
  // runtime, and the core names are accepted at runtime but rejected at startup.
  result = wrapper->set_parameter(rclcpp::Parameter("return_mode", "Strongest"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, "Invalid configuration: " + status_text(Status::INVALID_ECHO_MODE));
  result = wrapper->set_parameter(rclcpp::Parameter("return_mode", "SingleStrongest"));
  EXPECT_TRUE(result.successful);

  // Out-of-range values are rejected by the parameter descriptors before the handler runs
  EXPECT_FALSE(wrapper->set_parameter(rclcpp::Parameter("scan_phase", 400.0)).successful);
  EXPECT_FALSE(
    wrapper->set_parameter(rclcpp::Parameter("dual_return_distance_threshold", 0.9)).successful);

  // Read-only parameters cannot be changed
  EXPECT_FALSE(wrapper->set_parameter(rclcpp::Parameter("sensor_model", "Bpearl")).successful);
  EXPECT_FALSE(wrapper->set_parameter(rclcpp::Parameter("launch_hw", true)).successful);

  // Valid changes take effect: the frame id is used for the next cloud
  EXPECT_TRUE(wrapper->set_parameter(rclcpp::Parameter("frame_id", "new_frame")).successful);
  EXPECT_TRUE(wrapper->set_parameter(rclcpp::Parameter("scan_phase", 90.0)).successful);
  EXPECT_TRUE(
    wrapper->set_parameter(rclcpp::Parameter("dual_return_distance_threshold", 0.2)).successful);
  EXPECT_TRUE(wrapper->get_parameter("scan_phase").as_double() == 90.0);

  // The decoder was re-created by the config changes, so its state starts fresh. With a scan phase
  // of 90 deg, a packet at raw azimuth 100 deg is at 10 deg, and one at 90 deg wraps to 0 deg
  scan_pub->publish(make_scan_msg({make_scan_bytes(10000, 1000), make_scan_bytes(9000, 1000)}));
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.nebula_clouds.empty(); }));
  EXPECT_EQ(clouds.nebula_clouds.front().header.frame_id, "new_frame");
}

// ---------------------------------------------------------------------------------------------
// Node, hardware (launch_hw:=true) over the loopback interface
// ---------------------------------------------------------------------------------------------

class UdpSender
{
public:
  explicit UdpSender(uint16_t port)
  {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));
    sockaddr_in src{};
    src.sin_family = AF_INET;
    src.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.2", &src.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&src), sizeof(src)) < 0) {
      throw std::runtime_error("bind failed");
    }
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &dst_.sin_addr);
  }
  ~UdpSender() { close(fd_); }

  void send(const std::vector<uint8_t> & bytes)
  {
    sendto(
      fd_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr *>(&dst_), sizeof(dst_));
  }

private:
  int fd_{-1};
  sockaddr_in dst_{};
};

TEST_F(RosTest, NodeProcessesSensorPacketsFromTheNetwork)
{
  auto wrapper = std::make_shared<RobosenseRosWrapper>(make_options(true));
  auto helper = make_helper_node();
  CloudCollector clouds(helper);

  std::vector<robosense_msgs::msg::RobosenseInfoPacket> infos;
  auto info_sub = helper->create_subscription<robosense_msgs::msg::RobosenseInfoPacket>(
    "robosense_info_packets", 10,
    [&](robosense_msgs::msg::RobosenseInfoPacket::ConstSharedPtr m) { infos.push_back(*m); });
  std::vector<robosense_msgs::msg::RobosenseScan> scans;
  auto scan_sub = helper->create_subscription<robosense_msgs::msg::RobosenseScan>(
    "robosense_packets", rclcpp::SensorDataQoS(),
    [&](robosense_msgs::msg::RobosenseScan::ConstSharedPtr m) { scans.push_back(*m); });
  // There is deliberately no subscription to /diagnostics here. The monitor creates its diagnostics
  // publisher on the receiver thread. With a matched reader, FastDDS 2.14 (Jazzy and Humble CI
  // images) segfaults in TopicPayloadPool::shrink when the publisher is destroyed. The diagnostics
  // themselves are covered by the tests of the monitor wrapper.

  UdpSender data_sender(kDataPort);
  UdpSender info_sender(kGnssPort);

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return wrapper->count_subscribers("robosense_points") > 0 &&
           wrapper->count_subscribers("robosense_packets") > 0 &&
           wrapper->count_publishers("robosense_info_packets") > 0;
  }));
  EXPECT_EQ(wrapper->get_status(), Status::OK);

  // MSOP packets before the first DIFOP packet are dropped
  data_sender.send(make_scan_bytes(1000, 1000));
  data_sender.send(make_scan_bytes(0, 1000));
  spinner.spin_for(300ms);
  EXPECT_TRUE(clouds.nebula_clouds.empty());

  // A DIFOP packet of the wrong size is neither republished nor decoded
  info_sender.send(std::vector<uint8_t>(512, 0));
  spinner.spin_for(300ms);
  EXPECT_TRUE(infos.empty());
  data_sender.send(make_scan_bytes(1000, 1000));
  data_sender.send(make_scan_bytes(0, 1000));
  spinner.spin_for(300ms);
  EXPECT_TRUE(clouds.nebula_clouds.empty());

  // A valid DIFOP packet is republished, initializes the decoder and feeds the diagnostics
  const auto info_bytes = make_info_bytes(0x05);
  info_sender.send(info_bytes);
  ASSERT_TRUE(spinner.wait_for([&] { return !infos.empty(); }));
  ASSERT_EQ(infos.size(), 1u);
  EXPECT_EQ(
    std::vector<uint8_t>(infos[0].packet.data.begin(), infos[0].packet.data.end()), info_bytes);
  EXPECT_GT(rclcpp::Time(infos[0].packet.stamp).nanoseconds(), 0);

  // The info packet is republished before the decoder is created: give it time to finish
  spinner.spin_for(500ms);

  // Now MSOP packets are decoded, and published as clouds and as recorded scans
  const auto first = make_scan_bytes(1000, 1000);
  const auto second = make_scan_bytes(0, 1000);
  data_sender.send(first);
  data_sender.send(second);
  ASSERT_TRUE(spinner.wait_for([&] { return clouds.all_received() && !scans.empty(); }))
    << clouds.nebula_clouds.size() << " " << clouds.base_clouds.size() << " "
    << clouds.ex_clouds.size() << " " << scans.size();
  expect_the_scan_point(clouds.nebula_clouds.front());
  ASSERT_EQ(scans.front().packets.size(), 2u);
  EXPECT_EQ(
    std::vector<uint8_t>(
      scans.front().packets[0].data.begin(), scans.front().packets[0].data.end()),
    first);

  // Further DIFOP packets update the diagnostics
  info_sender.send(info_bytes);
  // The info packet is republished at the start of the callback, which then goes on to update the
  // diagnostics on the receiver thread. That thread keeps using the node after the republish, and
  // the node does not wait for it when it is destroyed (suspected bug: ThreadSanitizer reports a
  // race with ~RobosenseHwMonitorWrapper, and CI crashed with a segmentation fault). So wait for
  // the callback to be done before the end of the test destroys the node.
  ASSERT_TRUE(spinner.wait_for([&] { return infos.size() == 2u; }));
  spinner.spin_for(1s);
  // The first DIFOP packet made the monitor create its diagnostics publisher
  ASSERT_TRUE(spinner.wait_for([&] { return wrapper->count_publishers("/diagnostics") > 0; }));
}

TEST_F(RosTest, NodeStartsWithoutConnectionWhenTheHostAddressIsNotLocal)
{
  // 192.0.2.1 (TEST-NET-1) cannot be bound: the node still starts, streaming fails
  auto wrapper = std::make_shared<RobosenseRosWrapper>(make_options(true, "192.0.2.1"));
  EXPECT_EQ(wrapper->get_status(), Status::OK);
  EXPECT_EQ(wrapper->stream_start(), Status::UDP_CONNECTION_ERROR);
}

TEST_F(RosTest, NodeStreamStartReportsTheStatusOfTheInterface)
{
  auto wrapper = std::make_shared<RobosenseRosWrapper>(make_options(true));
  // The constructor already started streaming on the same ports. Starting again replaces the
  // sockets; whether the rebind succeeds is up to the socket options of the UDP implementation.
  const auto status = wrapper->stream_start();
  EXPECT_TRUE(status == Status::OK || status == Status::UDP_CONNECTION_ERROR)
    << status_text(status);
}

}  // namespace
}  // namespace nebula::ros

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

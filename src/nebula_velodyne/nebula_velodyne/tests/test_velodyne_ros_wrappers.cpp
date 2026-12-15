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

// Characterization tests of the Velodyne ROS layer (node, decoder, HW interface and HW monitor
// wrappers). They describe the behaviour of the current implementation.

#include "nebula_velodyne/hw_monitor_wrapper.hpp"
#include "nebula_velodyne/velodyne_ros_wrapper.hpp"

#include <nebula_core_ros/rclcpp_logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <velodyne_msgs/msg/velodyne_scan.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

namespace nebula::ros
{
namespace
{

using diagnostic_msgs::msg::DiagnosticStatus;

// ---------------------------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------------------------

/// Minimal HTTP server answering every request with the same JSON document.
class MockSensor
{
public:
  explicit MockSensor(std::string json) : json_(std::move(json))
  {
    fd_ = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(0);
    inet_pton(AF_INET, "127.0.0.2", &addr.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
      throw std::runtime_error("bind failed");
    }
    socklen_t len = sizeof(addr);
    getsockname(fd_, reinterpret_cast<sockaddr *>(&addr), &len);
    port_ = ntohs(addr.sin_port);
    listen(fd_, 5);
    thread_ = std::thread([this]() { loop(); });
  }
  ~MockSensor()
  {
    running_ = false;
    thread_.join();
    close(fd_);
  }
  uint16_t port() const { return port_; }

private:
  void loop()
  {
    while (running_) {
      fd_set fds;
      FD_ZERO(&fds);
      FD_SET(fd_, &fds);
      timeval tv{0, 50000};
      if (select(fd_ + 1, &fds, nullptr, nullptr, &tv) > 0) {
        const int client = accept(fd_, nullptr, nullptr);
        if (client < 0) continue;
        char buf[4096];
        recv(client, buf, sizeof(buf), 0);
        const std::string response = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n" +
                                     std::string("Content-Length: ") +
                                     std::to_string(json_.size()) + "\r\n\r\n" + json_;
        send(client, response.data(), response.size(), 0);
        close(client);
      }
    }
  }

  std::string json_;
  int fd_{-1};
  uint16_t port_{0};
  std::atomic_bool running_{true};
  std::thread thread_;
};

/// Raw 1206 byte VLP-16 packet with `block_count` blocks having the given rotation and one return
/// per block in channel 0 (2 m).
std::vector<uint8_t> make_packet(uint16_t rotation, int returns = 2, uint8_t return_mode = 55)
{
  std::vector<uint8_t> bytes(1206, 0);
  for (int b = 0; b < 12; ++b) {
    const int base = b * 100;
    bytes[base] = 0xff;
    bytes[base + 1] = 0xee;
    bytes[base + 2] = rotation & 0xff;
    bytes[base + 3] = rotation >> 8;
    if (b < returns) {
      bytes[base + 4] = 1000 & 0xff;  // 1000 * 2 mm
      bytes[base + 5] = 1000 >> 8;
      bytes[base + 6] = 50;
    }
  }
  bytes[1204] = return_mode;
  return bytes;
}

velodyne_msgs::msg::VelodynePacket to_msg(const std::vector<uint8_t> & bytes, int sec)
{
  velodyne_msgs::msg::VelodynePacket packet;
  packet.stamp.sec = sec;
  packet.stamp.nanosec = 0;
  std::copy(bytes.begin(), bytes.end(), packet.data.begin());
  return packet;
}

/// Three packets of which the third wraps the azimuth and thus completes the scan.
velodyne_msgs::msg::VelodyneScan make_scan(int first_sec = 100)
{
  velodyne_msgs::msg::VelodyneScan scan;
  scan.packets.push_back(to_msg(make_packet(30000), first_sec));
  scan.packets.push_back(to_msg(make_packet(35000), first_sec + 1));
  scan.packets.push_back(to_msg(make_packet(100), first_sec + 2));
  return scan;
}

std::string calibration_path(const std::string & name)
{
  return std::string(_SRC_CALIBRATION_DIR_PATH) + name;
}

using ParamMap = std::map<std::string, rclcpp::ParameterValue>;

std::vector<rclcpp::Parameter> make_params(const ParamMap & overrides = {})
{
  ParamMap p = {
    {"sensor_model", rclcpp::ParameterValue(std::string("VLP16"))},
    {"return_mode", rclcpp::ParameterValue(std::string("SingleStrongest"))},
    {"host_ip", rclcpp::ParameterValue(std::string("127.0.0.1"))},
    {"sensor_ip", rclcpp::ParameterValue(std::string("127.0.0.2"))},
    {"data_port", rclcpp::ParameterValue(23680)},
    {"gnss_port", rclcpp::ParameterValue(23681)},
    {"frame_id", rclcpp::ParameterValue(std::string("velodyne_test"))},
    {"scan_phase", rclcpp::ParameterValue(0.0)},
    {"min_range", rclcpp::ParameterValue(0.3)},
    {"max_range", rclcpp::ParameterValue(300.0)},
    {"packet_mtu_size", rclcpp::ParameterValue(1500)},
    {"rotation_speed", rclcpp::ParameterValue(600)},
    {"cloud_min_angle", rclcpp::ParameterValue(0)},
    {"cloud_max_angle", rclcpp::ParameterValue(360)},
    {"launch_hw", rclcpp::ParameterValue(false)},
    {"udp_only", rclcpp::ParameterValue(false)},
    {"setup_sensor", rclcpp::ParameterValue(false)},
    {"advanced_diagnostics", rclcpp::ParameterValue(false)},
    {"diag_span", rclcpp::ParameterValue(1000)},
    {"calibration_file", rclcpp::ParameterValue(calibration_path("VLP16.yaml"))},
  };
  for (const auto & [name, value] : overrides) {
    p[name] = value;
  }
  std::vector<rclcpp::Parameter> out;
  for (const auto & [name, value] : p) {
    out.emplace_back(name, value);
  }
  return out;
}

rclcpp::NodeOptions make_options(const ParamMap & overrides = {})
{
  return rclcpp::NodeOptions().parameter_overrides(make_params(overrides));
}

template <typename T>
rclcpp::ParameterValue pv(const T & v)
{
  return rclcpp::ParameterValue(v);
}

bool spin_until(
  rclcpp::executors::SingleThreadedExecutor & executor, const std::function<bool()> & done,
  std::chrono::milliseconds timeout = 5s)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end) {
    executor.spin_some(20ms);
    if (done()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return done();
}

/// Test node collecting the outputs of the Velodyne node
class Collector
{
public:
  explicit Collector(const std::string & name) : node(std::make_shared<rclcpp::Node>(name))
  {
    nebula_points = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "velodyne_points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { nebula_clouds.push_back(*m); });
    aw_points = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "aw_points", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { aw_clouds.push_back(*m); });
    aw_points_ex = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "aw_points_ex", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { aw_ex_clouds.push_back(*m); });
    packets = node->create_subscription<velodyne_msgs::msg::VelodyneScan>(
      "velodyne_packets", rclcpp::SensorDataQoS(),
      [this](velodyne_msgs::msg::VelodyneScan::ConstSharedPtr m) { scans.push_back(*m); });
    scan_pub = node->create_publisher<velodyne_msgs::msg::VelodyneScan>(
      "velodyne_packets", rclcpp::SensorDataQoS());
  }

  std::shared_ptr<rclcpp::Node> node;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr nebula_points, aw_points,
    aw_points_ex;
  rclcpp::Subscription<velodyne_msgs::msg::VelodyneScan>::SharedPtr packets;
  rclcpp::Publisher<velodyne_msgs::msg::VelodyneScan>::SharedPtr scan_pub;
  std::vector<sensor_msgs::msg::PointCloud2> nebula_clouds, aw_clouds, aw_ex_clouds;
  std::vector<velodyne_msgs::msg::VelodyneScan> scans;
};

}  // namespace

// ---------------------------------------------------------------------------------------------
// Node: configuration validation
// ---------------------------------------------------------------------------------------------

class VelodyneRosWrapperTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  }

  /// Expect the constructor to throw a runtime_error whose message starts with `prefix`
  void expect_construction_fails(const ParamMap & overrides, const std::string & prefix)
  {
    try {
      VelodyneRosWrapper node(make_options(overrides));
      FAIL() << "expected construction to fail with: " << prefix;
    } catch (const std::runtime_error & e) {
      EXPECT_EQ(std::string(e.what()).rfind(prefix, 0), 0u) << e.what();
    }
  }

  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
};

TEST_F(VelodyneRosWrapperTest, RejectsInvalidSensorConfiguration)
{
  expect_construction_fails(
    {{"sensor_model", pv(std::string("Nonexistent"))}}, "Sensor configuration invalid: ");
  expect_construction_fails(
    {{"return_mode", pv(std::string("Triple"))}}, "Sensor configuration invalid: ");
  expect_construction_fails({{"frame_id", pv(std::string(""))}}, "Sensor configuration invalid: ");
  expect_construction_fails(
    {{"host_ip", pv(std::string("255.255.255.255"))}}, "Sensor configuration invalid: ");
}

TEST_F(VelodyneRosWrapperTest, DecoderWrapperRequiresAConfiguration)
{
  rclcpp::Node node("velodyne_decoder_wrapper_without_config", make_options());
  std::shared_ptr<const drivers::VelodyneSensorConfiguration> no_config;
  try {
    VelodyneDecoderWrapper wrapper(&node, nullptr, no_config);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "VelodyneDecoderWrapper cannot be instantiated without a valid config!");
  }
}

TEST_F(VelodyneRosWrapperTest, RejectsMissingOrBrokenCalibration)
{
  expect_construction_fails(
    {{"calibration_file", pv(std::string("/nonexistent/calibration.yaml"))}},
    "No valid calibration found: ");

  const std::string broken = "/tmp/velodyne_ros_wrapper_test_broken_calibration.yaml";
  std::ofstream(broken) << "not: [a, calibration";
  expect_construction_fails({{"calibration_file", pv(broken)}}, "No valid calibration found: ");
  std::remove(broken.c_str());
}

TEST_F(VelodyneRosWrapperTest, RejectsSensorModelWithoutDecoder)
{
  // Known to the Velodyne common code, but the driver has no decoder for it
  expect_construction_fails(
    {{"sensor_model", pv(std::string("VLP32MR"))}}, "Error instantiating decoder: ");
}

TEST_F(VelodyneRosWrapperTest, SensorSetupFailureWithUnreachableSensorIsFatal)
{
  // The sensor does not listen on port 80 of this address, so reading its snapshot fails.
  expect_construction_fails(
    {{"launch_hw", pv(true)}, {"setup_sensor", pv(true)}}, "Could not set sensor configuration: ");
}

TEST_F(VelodyneRosWrapperTest, HwInterfaceRejectsUnparsableSensorIp)
{
  expect_construction_fails(
    {{"launch_hw", pv(true)}, {"sensor_ip", pv(std::string("not-an-ip"))}},
    "Could not initialize HTTP client: ");
}

// ---------------------------------------------------------------------------------------------
// Node: replay mode (launch_hw = false)
// ---------------------------------------------------------------------------------------------

TEST_F(VelodyneRosWrapperTest, ReplayModeDecodesScansAndPublishesAllCloudTypes)
{
  auto node = std::make_shared<VelodyneRosWrapper>(make_options());
  EXPECT_EQ(node->get_status(), Status::OK);
  EXPECT_EQ(node->stream_start(), Status::UDP_CONNECTION_ERROR);  // there is no hardware

  Collector collector("velodyne_collector_replay");
  executor_->add_node(node);
  executor_->add_node(collector.node);
  ASSERT_TRUE(spin_until(*executor_, [&]() {
    return collector.scan_pub->get_subscription_count() > 1 &&
           collector.nebula_points->get_publisher_count() > 0 &&
           collector.aw_points->get_publisher_count() > 0 &&
           collector.aw_points_ex->get_publisher_count() > 0;
  }));

  collector.scan_pub->publish(make_scan(100));
  ASSERT_TRUE(spin_until(*executor_, [&]() {
    return !collector.nebula_clouds.empty() && !collector.aw_clouds.empty() &&
           !collector.aw_ex_clouds.empty();
  }));

  // The first two packets (2 returns each) are in the scan, the third starts the next scan
  for (const auto * clouds :
       {&collector.nebula_clouds, &collector.aw_clouds, &collector.aw_ex_clouds}) {
    ASSERT_EQ(clouds->size(), 1u);
    EXPECT_EQ(clouds->front().header.frame_id, "velodyne_test");
    EXPECT_EQ(clouds->front().width * clouds->front().height, 4u);
    EXPECT_EQ(clouds->front().header.stamp.sec, 100);
  }
  // The replay node does not publish packets of its own: only the injected scan is on the topic
  EXPECT_EQ(collector.scans.size(), 1u);
}

TEST_F(VelodyneRosWrapperTest, PacketWithNegativeStampThrowsOutOfTheSubscriptionCallback)
{
  // Characterization: rclcpp::Time cannot hold a negative time, so a negative packet stamp makes
  // the callback throw. The wrapper does not catch it and it escapes from the executor.
  auto node = std::make_shared<VelodyneRosWrapper>(make_options());
  Collector collector("velodyne_collector_negative");
  executor_->add_node(node);
  executor_->add_node(collector.node);
  ASSERT_TRUE(spin_until(*executor_, [&]() {
    return collector.scan_pub->get_subscription_count() > 1 &&
           collector.nebula_points->get_publisher_count() > 0;
  }));
  collector.scan_pub->publish(make_scan(-50));
  EXPECT_THROW(
    spin_until(*executor_, [&]() { return !collector.nebula_clouds.empty(); }), std::runtime_error);
  EXPECT_TRUE(collector.nebula_clouds.empty());
}

TEST_F(VelodyneRosWrapperTest, ParameterChangesAreValidatedAndApplied)
{
  auto node = std::make_shared<VelodyneRosWrapper>(make_options());
  Collector collector("velodyne_collector_params");
  executor_->add_node(node);
  executor_->add_node(collector.node);
  ASSERT_TRUE(spin_until(*executor_, [&]() {
    return collector.scan_pub->get_subscription_count() > 1 &&
           collector.nebula_points->get_publisher_count() > 0;
  }));

  // frame_id change is applied to the published clouds
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("frame_id", "renamed")).successful);
  collector.scan_pub->publish(make_scan(100));
  ASSERT_TRUE(spin_until(*executor_, [&]() { return !collector.nebula_clouds.empty(); }));
  EXPECT_EQ(collector.nebula_clouds.back().header.frame_id, "renamed");

  // invalid values are rejected and the previous configuration stays
  auto result = node->set_parameter(rclcpp::Parameter("frame_id", ""));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason.rfind("Invalid configuration: ", 0), 0u) << result.reason;
  result = node->set_parameter(rclcpp::Parameter("return_mode", "Triple"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason.rfind("Invalid configuration: ", 0), 0u) << result.reason;

  // valid changes of the other runtime parameters
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("return_mode", "Dual")).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("scan_phase", 90.0)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("min_range", 1.0)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("max_range", 100.0)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("rotation_speed", 1200)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("cloud_min_angle", 10)).successful);
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("cloud_max_angle", 350)).successful);
}

TEST_F(VelodyneRosWrapperTest, CalibrationParameterChanges)
{
  auto node = std::make_shared<VelodyneRosWrapper>(make_options());

  auto result =
    node->set_parameter(rclcpp::Parameter("calibration_file", "/nonexistent/calibration.yaml"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(
    result.reason,
    "The given calibration path does not exist, ignoring: '/nonexistent/calibration.yaml'");

  const std::string broken = "/tmp/velodyne_ros_wrapper_test_broken_calibration2.yaml";
  std::ofstream(broken) << "not: [a, calibration";
  result = node->set_parameter(rclcpp::Parameter("calibration_file", broken));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason.rfind("Could not change calibration file to '" + broken + "': ", 0), 0u)
    << result.reason;
  std::remove(broken.c_str());

  EXPECT_TRUE(
    node.get()
      ->set_parameter(rclcpp::Parameter("calibration_file", calibration_path("VLP16_hires.yaml")))
      .successful);
  EXPECT_EQ(
    node->get_parameter("calibration_file").as_string(), calibration_path("VLP16_hires.yaml"));
}

// ---------------------------------------------------------------------------------------------
// Node: hardware mode
// ---------------------------------------------------------------------------------------------

TEST_F(VelodyneRosWrapperTest, UdpOnlyModeDecodesReceivedPacketsAndRecordsThem)
{
  const uint16_t port = 23700 + (getpid() % 200);
  auto node = std::make_shared<VelodyneRosWrapper>(make_options(
    {{"launch_hw", pv(true)}, {"udp_only", pv(true)}, {"data_port", pv(static_cast<int>(port))}}));
  EXPECT_EQ(node->get_status(), Status::OK);

  Collector collector("velodyne_collector_udp");
  executor_->add_node(node);
  executor_->add_node(collector.node);
  ASSERT_TRUE(spin_until(*executor_, [&]() {
    return collector.nebula_points->get_publisher_count() > 0 &&
           collector.packets->get_publisher_count() > 0;
  }));

  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in dst{};
  dst.sin_family = AF_INET;
  dst.sin_port = htons(port);
  inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);
  const auto send_packet = [&](const std::vector<uint8_t> & bytes) {
    sendto(fd, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr *>(&dst), sizeof(dst));
  };

  // Packets are only recorded while someone listens (the collector does), the third one wraps
  // the azimuth and publishes the scan.
  for (const uint16_t rotation : {30000, 35000, 100}) {
    send_packet(make_packet(rotation));
    spin_until(*executor_, []() { return false; }, 50ms);
  }
  const bool got = spin_until(
    *executor_, [&]() { return !collector.nebula_clouds.empty() && !collector.scans.empty(); });
  close(fd);
  ASSERT_TRUE(got);

  EXPECT_EQ(collector.nebula_clouds.front().width, 4u);
  EXPECT_EQ(collector.nebula_clouds.front().header.frame_id, "velodyne_test");
  // all three packets belong to the published VelodyneScan
  ASSERT_EQ(collector.scans.size(), 1u);
  ASSERT_EQ(collector.scans.front().packets.size(), 3u);
  EXPECT_EQ(collector.scans.front().packets[0].data[2], 30000 & 0xff);
  EXPECT_EQ(collector.scans.front().packets[0].data[3], 30000 >> 8);
  EXPECT_EQ(collector.scans.front().packets[2].data[1204], 55);
  EXPECT_EQ(collector.scans.front().header.stamp, collector.scans.front().packets[0].stamp);

  // Changing the configuration at runtime goes through the HW wrapper as well
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("frame_id", "again")).successful);
}

TEST_F(VelodyneRosWrapperTest, HwModeWithUnreachableSensorStillStreamsUdp)
{
  const uint16_t port = 23900 + (getpid() % 100);
  auto node = std::make_shared<VelodyneRosWrapper>(make_options(
    {{"launch_hw", pv(true)},
     {"data_port", pv(static_cast<int>(port))},
     {"advanced_diagnostics", pv(true)}}));
  EXPECT_EQ(node->get_status(), Status::OK);
  // the HW interface is started by the constructor, a second start rebinds the socket
  EXPECT_EQ(node->stream_start(), Status::OK);
  // with an HTTP client the HW wrapper also re-initializes it on config change
  EXPECT_TRUE(node->set_parameter(rclcpp::Parameter("max_range", 200.0)).successful);
}

TEST_F(VelodyneRosWrapperTest, ReplayNodeIgnoresPacketsOfEmptyScan)
{
  auto node = std::make_shared<VelodyneRosWrapper>(make_options());
  Collector collector("velodyne_collector_empty");
  executor_->add_node(node);
  executor_->add_node(collector.node);
  ASSERT_TRUE(
    spin_until(*executor_, [&]() { return collector.scan_pub->get_subscription_count() > 1; }));
  collector.scan_pub->publish(velodyne_msgs::msg::VelodyneScan());
  spin_until(*executor_, []() { return false; }, 300ms);
  EXPECT_TRUE(collector.nebula_clouds.empty());
}

// ---------------------------------------------------------------------------------------------
// HW monitor wrapper
// ---------------------------------------------------------------------------------------------

namespace
{

struct DiagField
{
  const char * status_name;  // suffix of the advanced diagnostic task
  const char * group;        // "top" or "bot"
  const char * key;          // key below volt_temp.<group>
  const char * display;      // name of the field in the aggregated tasks
  int raw[3];                // nominal, low, high ADC reading
  const char * text[3];      // the message derived from `raw`
  const char * low;          // warning for the low reading
  const char * high;         // warning for the high reading
};

// Raw readings and the expected texts were derived from the conversion formulas of the Velodyne
// manual: V = k * raw * 5 / 4096, HV = 101 * (V - 5), I = 10 * (V - 2.5),
// T = -1481.96 + sqrt(2.1962e6 + (1.8639 - V) / 3.88e-6).
const DiagField g_fields[] = {
  {"top_hv",
   "top",
   "hv",
   "Top HV",
   {2950, 2800, 3200},
   {"-141.29 V", "-159.79 V", "-110.47 V"},
   "voltage low",
   "voltage high"},
  {"top_ad_temp",
   "top",
   "ad_temp",
   "Top A/D TD",
   {1000, 2000, 3000},
   {"1.22 V", "2.44 V", "3.66 V"},
   "",
   ""},
  {"top_lm20_temp",
   "top",
   "lm20_temp",
   "Top Temp",
   {1289, 1899, 553},
   {"25.04 C", "-40.04 C", "100.00 C"},
   "temperature cold",
   "temperature hot"},
  {"top_pwr_5v",
   "top",
   "pwr_5v",
   "Top 5v",
   {2000, 1900, 2200},
   {"4.88 V", "4.64 V", "5.37 V"},
   "voltage low",
   "voltage high"},
  {"top_pwr_2_5v",
   "top",
   "pwr_2_5v",
   "Top 2.5v",
   {2050, 1800, 2300},
   {"2.50 V", "2.20 V", "2.81 V"},
   "voltage low",
   "voltage high"},
  {"top_pwr_3_3v",
   "top",
   "pwr_3_3v",
   "Top 3.3v",
   {2700, 2400, 3000},
   {"3.30 V", "2.93 V", "3.66 V"},
   "voltage low",
   "voltage high"},
  {"top_pwr_5v_raw",
   "top",
   "pwr_5v_raw",
   "Top 5v(RAW)",
   {1100, 900, 1300},
   {"2.69 V", "2.20 V", "3.17 V"},
   "voltage low",
   "voltage high"},
  {"top_pwr_raw",
   "top",
   "pwr_raw",
   "Top RAW",
   {1400, 1200, 1700},
   {"1.71 V", "1.46 V", "2.08 V"},
   "voltage low",
   "voltage high"},
  {"top_pwr_vccint",
   "top",
   "pwr_vccint",
   "Top VCCINT",
   {1000, 700, 1300},
   {"1.22 V", "0.85 V", "1.59 V"},
   "voltage low",
   "voltage high"},
  {"bot_i_out",
   "bot",
   "i_out",
   "Bot I out",
   {2100, 2000, 2300},
   {"0.63 A", "-0.59 A", "3.08 A"},
   "ampere low",
   "ampere high"},
  {"bot_pwr_1_2v",
   "bot",
   "pwr_1_2v",
   "Bot 1.2v",
   {1000, 700, 1300},
   {"1.22 V", "0.85 V", "1.59 V"},
   "voltage low",
   "voltage high"},
  {"bot_lm20_temp",
   "bot",
   "lm20_temp",
   "Bot Temp",
   {1289, 1899, 553},
   {"25.04 C", "-40.04 C", "100.00 C"},
   "temperature cold",
   "temperature hot"},
  {"bot_pwr_5v",
   "bot",
   "pwr_5v",
   "Bot 5v",
   {2000, 1900, 2200},
   {"4.88 V", "4.64 V", "5.37 V"},
   "voltage low",
   "voltage high"},
  {"bot_pwr_2_5v",
   "bot",
   "pwr_2_5v",
   "Bot 2.5v",
   {2050, 1800, 2300},
   {"2.50 V", "2.20 V", "2.81 V"},
   "voltage low",
   "voltage high"},
  {"bot_pwr_3_3v",
   "bot",
   "pwr_3_3v",
   "Bot 3.3v",
   {2700, 2400, 3000},
   {"3.30 V", "2.93 V", "3.66 V"},
   "voltage low",
   "voltage high"},
  {"bot_pwr_v_in",
   "bot",
   "pwr_v_in",
   "Bot V in",
   {1000, 500, 1700},
   {"13.43 V", "6.71 V", "22.83 V"},
   "voltage low",
   "voltage high"},
  {"bot_pwr_1_25v",
   "bot",
   "pwr_1_25v",
   "Bot 1.25v",
   {1000, 700, 1300},
   {"1.22 V", "0.85 V", "1.59 V"},
   "voltage low",
   "voltage high"},
};

/// Snapshot document: `scenario` selects the nominal (0), low (1) or high (2) readings
std::string make_snapshot_json(
  int scenario, const std::string & pps_state = "Locked", bool with_diag_values = true,
  bool with_status_values = true, const std::string & vhv = "123.5")
{
  std::string json = "{\"info\": {\"model\": \"VLP-16\", \"serial\": \"SN123\"}, \"diag\": {";
  json += "\"volt_temp\": {\"top\": {";
  bool first = true;
  for (const auto & f : g_fields) {
    if (std::string(f.group) != "top" || !with_diag_values) continue;
    json +=
      std::string(first ? "" : ", ") + "\"" + f.key + "\": " + std::to_string(f.raw[scenario]);
    first = false;
  }
  json += "}, \"bot\": {";
  first = true;
  for (const auto & f : g_fields) {
    if (std::string(f.group) != "bot" || !with_diag_values) continue;
    json +=
      std::string(first ? "" : ", ") + "\"" + f.key + "\": " + std::to_string(f.raw[scenario]);
    first = false;
  }
  json += "}}, \"vhv\": " + vhv + ", \"adc_nf\": [1, 2, 3], ";
  json += "\"adc_stats\": [{\"mean\": 1.5, \"stddev\": 0.25}, {\"mean\": 2.5, \"stddev\": 0.5}], ";
  json += "\"ixe\": \"ok\", \"adctp_stat\": [7, 8]}, \"status\": {";
  if (with_status_values) {
    json += "\"gps\": {\"pps_state\": \"" + pps_state + "\", \"position\": \"$GPRMC,1\"}, ";
    json += "\"motor\": {\"state\": \"On\", \"rpm\": 600, \"lock\": \"On\", \"phase\": 0}, ";
    json += "\"laser\": {\"state\": \"Enabled\"}";
  } else {
    json += "\"other\": 1";
  }
  json += "}}";
  return json;
}

struct DiagResult
{
  std::map<std::string, DiagnosticStatus> by_name;  // keyed by the task name without node prefix

  const DiagnosticStatus & at(const std::string & task) const { return by_name.at(task); }
  static std::string value(const DiagnosticStatus & status, const std::string & key)
  {
    for (const auto & kv : status.values) {
      if (kv.key == key) return kv.value;
    }
    return "<missing>";
  }
};

/// Creates the monitor with a mocked sensor and collects the diagnostics it publishes.
DiagResult run_monitor(
  const std::string & snapshot, drivers::SensorModel model, bool advanced, size_t expected_tasks)
{
  MockSensor sensor(snapshot);
  auto params = make_params({{"advanced_diagnostics", pv(advanced)}});
  auto node = std::make_shared<rclcpp::Node>(
    "velodyne_monitor_test_node", rclcpp::NodeOptions().parameter_overrides(params));
  auto collector = std::make_shared<rclcpp::Node>("velodyne_monitor_collector");

  DiagResult result;
  auto sub = collector->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
      for (const auto & status : m->status) {
        const auto pos = status.name.rfind(": ");
        result.by_name[pos == std::string::npos ? status.name : status.name.substr(pos + 2)] =
          status;
      }
    });

  auto config = std::make_shared<drivers::VelodyneSensorConfiguration>();
  config->sensor_model = model;
  config->frame_id = "velodyne";
  config->sensor_ip = "127.0.0.2";
  config->host_ip = "127.0.0.1";
  auto hw = std::make_shared<drivers::VelodyneHwInterface>(
    std::make_shared<drivers::loggers::RclcppLogger>(node->get_logger()));
  std::shared_ptr<const drivers::VelodyneSensorConfiguration> const_config = config;
  hw->initialize_sensor_configuration(const_config);
  hw->set_target_port(sensor.port());
  EXPECT_EQ(hw->init_http_client(), Status::OK);

  auto monitor = std::make_unique<VelodyneHwMonitorWrapper>(node.get(), hw, const_config);
  EXPECT_EQ(monitor->status(), Status::OK);
  monitor->on_config_change(const_config);  // there is nothing to reconfigure

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(collector);
  spin_until(
    executor,
    [&]() {
      size_t seen = 0;
      for (const auto & [name, status] : result.by_name) {
        // the updater first publishes placeholder statuses before the checks have run
        if (name.rfind("velodyne_", 0) == 0 && status.message != "Node starting up") ++seen;
      }
      return seen >= expected_tasks;
    },
    5s);
  return result;
}

std::string join_warnings(
  const std::vector<std::string> & names, const std::string & message_suffix)
{
  std::string out;
  for (const auto & n : names) {
    out += (out.empty() ? "" : ", ") + n + ": " + message_suffix;
  }
  return out;
}

}  // namespace

TEST(VelodyneHwMonitorWrapperTest, NominalReadingsAreOkAndCarryTheConvertedValues)
{
  const auto result = run_monitor(
    make_snapshot_json(0), drivers::SensorModel::VELODYNE_VLP16, true,
    5 + 27 /* aggregated + advanced */);

  for (const auto & f : g_fields) {
    const std::string task = std::string("velodyne_volt_temp_") + f.status_name + "-velodyne";
    // The VLP-16 has no A/D temperature task and no separate 5 V raw task at all
    if (std::string(f.status_name) == "top_pwr_5v_raw") {
      EXPECT_EQ(result.by_name.count(task), 0u);
      continue;
    }
    if (std::string(f.status_name) == "top_ad_temp") {
      EXPECT_EQ(result.by_name.count(task), 0u);
      continue;
    }
    ASSERT_EQ(result.by_name.count(task), 1u) << task;
    EXPECT_EQ(result.at(task).level, DiagnosticStatus::OK) << task;
    EXPECT_EQ(result.at(task).message, f.text[0]) << task;
    EXPECT_EQ(DiagResult::value(result.at(task), "sensor"), "velodyne");
  }

  const auto & voltage = result.at("velodyne_voltage");
  EXPECT_EQ(voltage.level, DiagnosticStatus::OK);
  EXPECT_EQ(voltage.message, "");
  EXPECT_EQ(DiagResult::value(voltage, "Top HV"), "-141.29 V");
  EXPECT_EQ(DiagResult::value(voltage, "Top 5v(RAW)"), "2.69 V");  // VLP-16 reports the 5 V raw
  EXPECT_EQ(DiagResult::value(voltage, "Top RAW"), "<missing>");
  EXPECT_EQ(DiagResult::value(voltage, "Bot I out"), "0.63 A");
  EXPECT_EQ(DiagResult::value(voltage, "Bot V in"), "13.43 V");

  const auto & temperature = result.at("velodyne_temperature");
  EXPECT_EQ(temperature.level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(temperature, "Top Temp"), "25.04 C");
  EXPECT_EQ(DiagResult::value(temperature, "Bot Temp"), "25.04 C");

  const auto & rpm = result.at("velodyne_rpm");
  EXPECT_EQ(rpm.level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(rpm, "Motor RPM"), "600");
  EXPECT_EQ(DiagResult::value(rpm, "Motor Lock"), "On");

  const auto & status = result.at("velodyne_status");
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(status, "Motor State"), "On");
  EXPECT_EQ(DiagResult::value(status, "Laser State"), "Enabled");

  const auto & pps = result.at("velodyne_pps");
  EXPECT_EQ(pps.level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(pps, "GPS PPS"), "Locked");
  EXPECT_EQ(DiagResult::value(pps, "GPS Position"), "$GPRMC,1");

  // plain pass-through values of the advanced tasks
  EXPECT_EQ(result.at("velodyne_vhv-velodyne").message, "123.5");
  EXPECT_EQ(result.at("velodyne_adc_nf-velodyne").message, "1, 2, 3, ");
  EXPECT_EQ(
    result.at("velodyne_adc_stats-velodyne").message,
    "(mean: 1.5, stddev: 0.25, ), (mean: 2.5, stddev: 0.5, ), ");
  EXPECT_EQ(result.at("velodyne_ixe-velodyne").message, "ok");
  EXPECT_EQ(result.at("velodyne_adctp_stat-velodyne").message, "7, 8, ");
  EXPECT_EQ(result.at("velodyne_status_gps_pps_state-velodyne").message, "Locked");
  EXPECT_EQ(result.at("velodyne_status_gps_pps_position-velodyne").message, "$GPRMC,1");
  EXPECT_EQ(result.at("velodyne_status_motor_state-velodyne").message, "On");
  EXPECT_EQ(result.at("velodyne_status_motor_rpm-velodyne").message, "600");
  EXPECT_EQ(result.at("velodyne_status_motor_lock-velodyne").message, "On");
  EXPECT_EQ(result.at("velodyne_status_motor_phase-velodyne").message, "0");
  EXPECT_EQ(result.at("velodyne_status_laser_state-velodyne").message, "Enabled");
}

TEST(VelodyneHwMonitorWrapperTest, LowReadingsWarnAndGpsPpsAbsentWarns)
{
  const auto result =
    run_monitor(make_snapshot_json(1, "Absent"), drivers::SensorModel::VELODYNE_VLP16, false, 5);

  const auto & voltage = result.at("velodyne_voltage");
  EXPECT_EQ(voltage.level, DiagnosticStatus::WARN);
  // VLP-16 reports "Top 5v(RAW)" instead of "Top RAW"
  EXPECT_EQ(
    voltage.message,
    join_warnings(
      {"Top HV", "Top 5v", "Top 2.5v", "Top 3.3v", "Top 5v(RAW)", "Top VCCINT"}, "voltage low") +
      ", Bot I out: ampere low, " +
      join_warnings(
        {"Bot 1.2v", "Bot 5v", "Bot 2.5v", "Bot 3.3v", "Bot V in", "Bot 1.25v"}, "voltage low"));
  EXPECT_EQ(DiagResult::value(voltage, "Top HV"), "-159.79 V");
  EXPECT_EQ(DiagResult::value(voltage, "Top 5v(RAW)"), "2.20 V");
  EXPECT_EQ(DiagResult::value(voltage, "Top RAW"), "<missing>");
  EXPECT_EQ(DiagResult::value(voltage, "Bot I out"), "-0.59 A");

  const auto & temperature = result.at("velodyne_temperature");
  EXPECT_EQ(temperature.level, DiagnosticStatus::WARN);
  EXPECT_EQ(temperature.message, "Top Temp: temperature cold, Bot Temp: temperature cold");

  const auto & pps = result.at("velodyne_pps");
  EXPECT_EQ(pps.level, DiagnosticStatus::WARN);
  EXPECT_EQ(pps.message, "Absent");
  // advanced tasks are not registered when advanced_diagnostics is off
  EXPECT_EQ(result.by_name.count("velodyne_volt_temp_top_hv-velodyne"), 0u);
}

TEST(VelodyneHwMonitorWrapperTest, HighReadingsWarnAndGpsPpsErrorIsAnError)
{
  const auto result = run_monitor(
    make_snapshot_json(2, "Error"), drivers::SensorModel::VELODYNE_VLS128, true, 5 + 28);

  for (const auto & f : g_fields) {
    const std::string task = std::string("velodyne_volt_temp_") + f.status_name + "-velodyne";
    if (std::string(f.status_name) == "top_pwr_5v_raw") continue;
    ASSERT_EQ(result.by_name.count(task), 1u) << task;
    EXPECT_EQ(result.at(task).message, f.text[2]) << task;
    const bool has_limits = std::string(f.high).length() > 0;
    EXPECT_EQ(result.at(task).level, has_limits ? DiagnosticStatus::WARN : DiagnosticStatus::OK)
      << task;
  }

  const auto & voltage = result.at("velodyne_voltage");
  EXPECT_EQ(voltage.level, DiagnosticStatus::WARN);
  EXPECT_EQ(
    voltage.message,
    join_warnings(
      {"Top HV", "Top 5v", "Top 2.5v", "Top 3.3v", "Top RAW", "Top VCCINT"}, "voltage high") +
      ", Bot I out: ampere high, " +
      join_warnings(
        {"Bot 1.2v", "Bot 5v", "Bot 2.5v", "Bot 3.3v", "Bot V in", "Bot 1.25v"}, "voltage high"));
  EXPECT_EQ(
    result.at("velodyne_temperature").message,
    "Top Temp: temperature hot, Bot Temp: temperature hot");

  EXPECT_EQ(result.at("velodyne_pps").level, DiagnosticStatus::ERROR);
  EXPECT_EQ(result.at("velodyne_pps").message, "Error");
  EXPECT_EQ(result.at("velodyne_status_gps_pps_state-velodyne").level, DiagnosticStatus::ERROR);
}

TEST(VelodyneHwMonitorWrapperTest, HighFiveVoltRawReadingWarnsOnVlp16)
{
  const auto result =
    run_monitor(make_snapshot_json(2), drivers::SensorModel::VELODYNE_VLP16, false, 5);
  const auto & voltage = result.at("velodyne_voltage");
  EXPECT_EQ(voltage.level, DiagnosticStatus::WARN);
  EXPECT_EQ(DiagResult::value(voltage, "Top 5v(RAW)"), "3.17 V");
  EXPECT_NE(voltage.message.find("Top 5v(RAW): voltage high"), std::string::npos)
    << voltage.message;
}

TEST(VelodyneHwMonitorWrapperTest, MissingValuesAreReportedAsErrorsOfTheAdvancedTasks)
{
  // Characterization: with unreadable values the individual tasks report an ERROR, but the
  // aggregated tasks drop such a value from their level and message and stay OK.
  const auto result = run_monitor(
    make_snapshot_json(0, "Locked", false, false, "\"n/a\""), drivers::SensorModel::VELODYNE_VLS128,
    true, 5 + 28);

  EXPECT_EQ(result.at("velodyne_vhv-velodyne").level, DiagnosticStatus::ERROR);
  EXPECT_EQ(result.at("velodyne_vhv-velodyne").message, "Error");
  EXPECT_EQ(result.at("velodyne_volt_temp_top_ad_temp-velodyne").level, DiagnosticStatus::ERROR);
  EXPECT_EQ(result.at("velodyne_volt_temp_top_hv-velodyne").level, DiagnosticStatus::ERROR);
  EXPECT_EQ(result.at("velodyne_volt_temp_top_hv-velodyne").message, "Error");
  EXPECT_EQ(result.at("velodyne_volt_temp_bot_pwr_v_in-velodyne").level, DiagnosticStatus::ERROR);
  EXPECT_EQ(result.at("velodyne_volt_temp_bot_pwr_v_in-velodyne").message, "Error");
  // plain strings are returned as they are, including the "not supported" placeholder
  EXPECT_EQ(result.at("velodyne_ixe-velodyne").message, "ok");
  EXPECT_EQ(result.at("velodyne_status_motor_state-velodyne").message, "Not supported");
  EXPECT_EQ(result.at("velodyne_status_gps_pps_position-velodyne").message, "Not supported");

  EXPECT_EQ(result.at("velodyne_voltage").level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(result.at("velodyne_voltage"), "Top HV"), "Error");
  EXPECT_EQ(result.at("velodyne_temperature").level, DiagnosticStatus::OK);
  EXPECT_EQ(result.at("velodyne_status").level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(result.at("velodyne_status"), "Motor State"), "Not supported");
}

TEST(VelodyneHwMonitorWrapperTest, MissingFiveVoltRawReadingIsDroppedFromVlp16Voltage)
{
  const auto result = run_monitor(
    make_snapshot_json(0, "Locked", false, true), drivers::SensorModel::VELODYNE_VLP16, false, 5);
  const auto & voltage = result.at("velodyne_voltage");
  EXPECT_EQ(voltage.level, DiagnosticStatus::OK);
  EXPECT_EQ(DiagResult::value(voltage, "Top 5v(RAW)"), "Error");
}

TEST(VelodyneHwMonitorWrapperTest, LowRawVoltageWarnsOnVls128)
{
  const auto result =
    run_monitor(make_snapshot_json(1), drivers::SensorModel::VELODYNE_VLS128, true, 5 + 28);
  EXPECT_EQ(result.at("velodyne_volt_temp_top_pwr_raw-velodyne").level, DiagnosticStatus::WARN);
  EXPECT_EQ(result.at("velodyne_volt_temp_top_pwr_raw-velodyne").message, "1.46 V");
  EXPECT_EQ(result.at("velodyne_volt_temp_top_ad_temp-velodyne").message, "2.44 V");
  EXPECT_EQ(result.at("velodyne_volt_temp_top_ad_temp-velodyne").level, DiagnosticStatus::OK);
  EXPECT_EQ(result.at("velodyne_volt_temp_bot_i_out-velodyne").message, "-0.59 A");
  EXPECT_EQ(result.at("velodyne_volt_temp_bot_i_out-velodyne").level, DiagnosticStatus::WARN);
}

TEST(VelodyneHwMonitorWrapperTest, UnreachableSensorDisablesDiagnostics)
{
  auto params = make_params({{"advanced_diagnostics", pv(true)}});
  auto node = std::make_shared<rclcpp::Node>(
    "velodyne_monitor_unreachable", rclcpp::NodeOptions().parameter_overrides(params));
  auto config = std::make_shared<drivers::VelodyneSensorConfiguration>();
  config->sensor_ip = "127.0.0.2";
  config->host_ip = "127.0.0.1";
  auto hw = std::make_shared<drivers::VelodyneHwInterface>(
    std::make_shared<drivers::loggers::RclcppLogger>(node->get_logger()));
  std::shared_ptr<const drivers::VelodyneSensorConfiguration> const_config = config;
  hw->initialize_sensor_configuration(const_config);
  hw->set_target_port(1);  // nobody listens there
  ASSERT_EQ(hw->init_http_client(), Status::OK);

  VelodyneHwMonitorWrapper monitor(node.get(), hw, const_config);
  EXPECT_EQ(monitor.status(), Status::OK);
}

TEST(VelodyneHwMonitorWrapperTest, SnapshotWithoutDiagSectionThrows)
{
  // Characterization: the constructor does not handle a snapshot without "diag"/"status".
  MockSensor sensor("{\"info\": {\"model\": \"VLP-16\"}}");
  auto node = std::make_shared<rclcpp::Node>(
    "velodyne_monitor_no_diag", rclcpp::NodeOptions().parameter_overrides(make_params()));
  auto config = std::make_shared<drivers::VelodyneSensorConfiguration>();
  config->sensor_ip = "127.0.0.2";
  config->host_ip = "127.0.0.1";
  auto hw = std::make_shared<drivers::VelodyneHwInterface>(
    std::make_shared<drivers::loggers::RclcppLogger>(node->get_logger()));
  std::shared_ptr<const drivers::VelodyneSensorConfiguration> const_config = config;
  hw->initialize_sensor_configuration(const_config);
  hw->set_target_port(sensor.port());
  ASSERT_EQ(hw->init_http_client(), Status::OK);
  EXPECT_THROW(
    VelodyneHwMonitorWrapper(node.get(), hw, const_config), boost::property_tree::ptree_bad_path);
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

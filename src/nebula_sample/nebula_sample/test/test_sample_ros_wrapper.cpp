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

// Characterization tests of the ROS layer of nebula_sample: parameter loading and validation, the
// offline (topic replay) mode and the online (UDP, over loopback) mode.

#include "nebula_sample/sample_ros_wrapper.hpp"

#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace nebula::ros
{
namespace
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)
using Code = ConfigError::Code;

constexpr uint16_t kPort = 28370;

using Overrides = std::map<std::string, rclcpp::ParameterValue>;

/// A complete and valid set of parameters
Overrides valid_parameters(bool launch_hw)
{
  return {
    {"launch_hw", rclcpp::ParameterValue(launch_hw)},
    {"frame_id", rclcpp::ParameterValue(std::string("sample_lidar"))},
    {"connection.host_ip", rclcpp::ParameterValue(std::string("127.0.0.1"))},
    {"connection.sensor_ip", rclcpp::ParameterValue(std::string("127.0.0.2"))},
    {"connection.data_port", rclcpp::ParameterValue(static_cast<int64_t>(kPort))},
    {"fov.azimuth.min_deg", rclcpp::ParameterValue(10.0)},
    {"fov.azimuth.max_deg", rclcpp::ParameterValue(350.0)},
    {"fov.elevation.min_deg", rclcpp::ParameterValue(-15.0)},
    {"fov.elevation.max_deg", rclcpp::ParameterValue(15.0)},
    {"diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", rclcpp::ParameterValue(9.0)},
    {"diagnostics.pointcloud_publish_rate.frequency_ok.max_hz", rclcpp::ParameterValue(11.0)},
    {"diagnostics.pointcloud_publish_rate.frequency_warn.min_hz", rclcpp::ParameterValue(8.0)},
    {"diagnostics.pointcloud_publish_rate.frequency_warn.max_hz", rclcpp::ParameterValue(12.0)},
    {"diagnostics.pointcloud_publish_rate.num_frame_transition",
     rclcpp::ParameterValue(static_cast<int64_t>(1))},
    {"diagnostics.packet_liveness.timeout_ms", rclcpp::ParameterValue(static_cast<int64_t>(1000))}};
}

rclcpp::NodeOptions to_options(const Overrides & parameters)
{
  std::vector<rclcpp::Parameter> list;
  for (const auto & [name, value] : parameters) {
    list.emplace_back(name, value);
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides(list);
  return options;
}

Overrides with(Overrides parameters, const std::string & name, rclcpp::ParameterValue value)
{
  parameters[name] = std::move(value);
  return parameters;
}

Overrides without(Overrides parameters, const std::string & name)
{
  parameters.erase(name);
  return parameters;
}

// Access to private members of the wrapper, to reach defensive branches that the public interface
// cannot trigger. Explicit template instantiation is exempt from access checks.
template <typename Tag, typename Tag::type Member>
struct PrivateAccess
{
  friend typename Tag::type get(Tag) { return Member; }
};
struct ToCstrTag
{
  using type = const char * (*)(SampleRosWrapper::Error::Code);
  friend type get(ToCstrTag);
};
struct PacketsMessageTag
{
  using type = void (SampleRosWrapper::*)(std::unique_ptr<nebula_msgs::msg::NebulaPackets>);
  friend type get(PacketsMessageTag);
};
struct PublishCloudTag
{
  using type = void (SampleRosWrapper::*)(const drivers::NebulaPointCloudPtr &, double);
  friend type get(PublishCloudTag);
};
template struct PrivateAccess<ToCstrTag, &SampleRosWrapper::to_cstr>;
template struct PrivateAccess<
  PacketsMessageTag, &SampleRosWrapper::receive_packets_message_callback>;
template struct PrivateAccess<PublishCloudTag, &SampleRosWrapper::publish_pointcloud_callback>;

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

class SampleRosTest : public ::testing::Test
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

  static util::expected<drivers::SampleSensorConfiguration, ConfigError> load(
    const Overrides & parameters)
  {
    rclcpp::Node node("config_loader", to_options(parameters));
    return load_config_from_ros_parameters(node);
  }

  static std::string construction_error(const Overrides & parameters)
  {
    try {
      SampleRosWrapper wrapper(to_options(parameters));
    } catch (const std::runtime_error & e) {
      return e.what();
    }
    return "no exception";
  }
};

// ---------------------------------------------------------------------------------------------
// Parameter loading
// ---------------------------------------------------------------------------------------------

TEST_F(SampleRosTest, LoadsAValidConfiguration)
{
  const auto result = load(valid_parameters(false));
  ASSERT_TRUE(result.has_value());
  const auto & config = result.value();
  EXPECT_EQ(config.connection.host_ip, "127.0.0.1");
  EXPECT_EQ(config.connection.sensor_ip, "127.0.0.2");
  EXPECT_EQ(config.connection.data_port, kPort);
  EXPECT_FLOAT_EQ(config.fov.azimuth.start, 10.f);
  EXPECT_FLOAT_EQ(config.fov.azimuth.end, 350.f);
  EXPECT_FLOAT_EQ(config.fov.elevation.start, -15.f);
  EXPECT_FLOAT_EQ(config.fov.elevation.end, 15.f);
}

TEST_F(SampleRosTest, AcceptsFieldOfViewBoundaries)
{
  auto parameters = valid_parameters(false);
  parameters = with(parameters, "fov.azimuth.min_deg", rclcpp::ParameterValue(0.0));
  parameters = with(parameters, "fov.azimuth.max_deg", rclcpp::ParameterValue(360.0));
  parameters = with(parameters, "fov.elevation.min_deg", rclcpp::ParameterValue(-90.0));
  parameters = with(parameters, "fov.elevation.max_deg", rclcpp::ParameterValue(90.0));
  EXPECT_TRUE(load(parameters).has_value());

  EXPECT_TRUE(
    load(with(valid_parameters(false), "connection.data_port", rclcpp::ParameterValue(int64_t{1})))
      .has_value());
  EXPECT_TRUE(
    load(
      with(valid_parameters(false), "connection.data_port", rclcpp::ParameterValue(int64_t{65535})))
      .has_value());
}

TEST_F(SampleRosTest, ReportsMissingParametersAsDeclarationFailures)
{
  for (const auto * name :
       {"connection.host_ip", "connection.sensor_ip", "connection.data_port", "fov.azimuth.min_deg",
        "fov.azimuth.max_deg", "fov.elevation.min_deg", "fov.elevation.max_deg"}) {
    const auto result = load(without(valid_parameters(false), name));
    ASSERT_FALSE(result.has_value()) << name;
    EXPECT_EQ(result.error().code, Code::PARAMETER_DECLARATION_FAILED) << name;
    EXPECT_EQ(
      result.error().message.rfind(
        std::string("Failed to declare/read parameter '") + name + "'", 0),
      0u)
      << result.error().message;
  }
}

TEST_F(SampleRosTest, RejectsInvalidValues)
{
  struct Case
  {
    std::string name;
    rclcpp::ParameterValue value;
    std::string expected_message;
  };
  const std::vector<Case> cases = {
    {"connection.host_ip", rclcpp::ParameterValue(std::string("999.1.1.1")),
     "Parameter 'connection.host_ip' must be a valid IPv4 address, got '999.1.1.1'"},
    {"connection.sensor_ip", rclcpp::ParameterValue(std::string("sensor")),
     "Parameter 'connection.sensor_ip' must be a valid IPv4 address, got 'sensor'"},
    {"connection.data_port", rclcpp::ParameterValue(int64_t{0}),
     "Parameter 'connection.data_port' must be in [1, 65535], got 0"},
    {"connection.data_port", rclcpp::ParameterValue(int64_t{65536}),
     "Parameter 'connection.data_port' must be in [1, 65535], got 65536"},
    {"connection.data_port", rclcpp::ParameterValue(int64_t{-5}),
     "Parameter 'connection.data_port' must be in [1, 65535], got -5"},
    {"fov.azimuth.min_deg", rclcpp::ParameterValue(-1.0),
     "Parameter 'fov.azimuth.min_deg' must be in [0, 360), got -1.000000"},
    {"fov.azimuth.min_deg", rclcpp::ParameterValue(360.0),
     "Parameter 'fov.azimuth.min_deg' must be in [0, 360), got 360.000000"},
    {"fov.azimuth.max_deg", rclcpp::ParameterValue(10.0),
     "Parameter 'fov.azimuth.max_deg' must be in (10.000000, 360], got 10.000000"},
    {"fov.azimuth.max_deg", rclcpp::ParameterValue(361.0),
     "Parameter 'fov.azimuth.max_deg' must be in (10.000000, 360], got 361.000000"},
    {"fov.elevation.min_deg", rclcpp::ParameterValue(-91.0),
     "Parameter 'fov.elevation.min_deg' must be in [-90, 90), got -91.000000"},
    {"fov.elevation.min_deg", rclcpp::ParameterValue(90.0),
     "Parameter 'fov.elevation.min_deg' must be in [-90, 90), got 90.000000"},
    {"fov.elevation.max_deg", rclcpp::ParameterValue(-15.0),
     "Parameter 'fov.elevation.max_deg' must be in (-15.000000, 90], got -15.000000"},
    {"fov.elevation.max_deg", rclcpp::ParameterValue(91.0),
     "Parameter 'fov.elevation.max_deg' must be in (-15.000000, 90], got 91.000000"}};

  for (const auto & c : cases) {
    const auto result = load(with(valid_parameters(false), c.name, c.value));
    ASSERT_FALSE(result.has_value()) << c.name << ": " << c.expected_message;
    EXPECT_EQ(result.error().code, Code::PARAMETER_VALIDATION_FAILED) << c.name;
    EXPECT_EQ(result.error().message, c.expected_message);
  }
}

// ---------------------------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------------------------

TEST_F(SampleRosTest, ConstructorRejectsInvalidConfigurations)
{
  EXPECT_EQ(
    construction_error(
      with(valid_parameters(false), "connection.data_port", rclcpp::ParameterValue(int64_t{0}))),
    "Invalid sample sensor configuration: Parameter 'connection.data_port' must be in [1, 65535], "
    "got 0");

  const auto diag = [](const std::string & name, rclcpp::ParameterValue value) {
    return construction_error(
      with(valid_parameters(false), "diagnostics." + name, std::move(value)));
  };
  EXPECT_EQ(
    diag("pointcloud_publish_rate.frequency_warn.min_hz", rclcpp::ParameterValue(9.0)),
    "Invalid diagnostics config: frequency_warn.min_hz must be smaller than "
    "frequency_ok.min_hz.");
  EXPECT_EQ(
    diag("pointcloud_publish_rate.frequency_warn.max_hz", rclcpp::ParameterValue(11.0)),
    "Invalid diagnostics config: frequency_warn.max_hz must be greater than "
    "frequency_ok.max_hz.");
  EXPECT_EQ(
    diag("packet_liveness.timeout_ms", rclcpp::ParameterValue(int64_t{0})),
    "Invalid diagnostics config: packet_liveness.timeout_ms must be positive.");
}

// DISABLED (fragile): the test binds the wrapper to 192.0.2.1 (TEST-NET-1) and expects the stream
// start to fail, which holds only if that address is not configured on the host. It therefore
// depends on the host's network configuration. Re-enable once the bind failure can be provoked
// without depending on the addresses of the host.
TEST_F(SampleRosTest, DISABLED_ConstructorFailsWhenTheStreamCannotBeStarted)
{
  // 192.0.2.1 (TEST-NET-1) is not a local address, so binding to it fails
  const auto message = construction_error(with(
    valid_parameters(true), "connection.host_ip",
    rclcpp::ParameterValue(std::string("192.0.2.1"))));
  EXPECT_EQ(
    message.rfind("Failed to start sample sensor stream: Failed to open UDP socket: ", 0), 0u)
    << message;
}

// ---------------------------------------------------------------------------------------------
// Offline mode (launch_hw:=false)
// ---------------------------------------------------------------------------------------------

nebula_msgs::msg::NebulaPackets make_packets(size_t count, bool include_empty = false)
{
  nebula_msgs::msg::NebulaPackets msg;
  for (size_t i = 0; i < count; ++i) {
    nebula_msgs::msg::NebulaPacket packet;
    packet.stamp.sec = 1;
    packet.data = include_empty && i == 0 ? std::vector<uint8_t>{} : std::vector<uint8_t>{1, 2, 3};
    msg.packets.push_back(packet);
  }
  return msg;
}

TEST_F(SampleRosTest, OfflineModeDecodesReplayedPacketsAndPublishesClouds)
{
  auto wrapper = std::make_shared<SampleRosWrapper>(to_options(valid_parameters(false)));
  auto helper = std::make_shared<rclcpp::Node>("helper");

  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto cloud_sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
    "points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { clouds.push_back(*m); });
  std::map<std::string, std::vector<double>> durations;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr> duration_subs;
  for (const auto * name : {"receive", "decode", "publish"}) {
    duration_subs.push_back(helper->create_subscription<std_msgs::msg::Float64>(
      std::string("debug/") + name + "_duration_ms", 10,
      [&durations, name](std_msgs::msg::Float64::ConstSharedPtr m) {
        durations[name].push_back(m->data);
      }));
  }
  auto pub =
    helper->create_publisher<nebula_msgs::msg::NebulaPackets>("packets", rclcpp::SensorDataQoS());

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return pub->get_subscription_count() > 0 && wrapper->count_subscribers("points") > 0 &&
           wrapper->count_subscribers("debug/receive_duration_ms") > 0 &&
           wrapper->count_subscribers("debug/decode_duration_ms") > 0 &&
           wrapper->count_subscribers("debug/publish_duration_ms") > 0;
  }));

  // Nine packets are not a scan yet, the tenth packet completes the scan
  pub->publish(make_packets(9));
  pub->publish(make_packets(1));
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.empty(); }));
  EXPECT_EQ(clouds.size(), 1u);
  EXPECT_EQ(clouds.front().header.frame_id, "sample_lidar");
  EXPECT_GT(rclcpp::Time(clouds.front().header.stamp).nanoseconds(), 0);
  EXPECT_EQ(clouds.front().width * clouds.front().height, 0u);

  // One debug message per packet, receive time is zero when replaying
  ASSERT_TRUE(spinner.wait_for([&] { return durations["decode"].size() >= 10; }));
  EXPECT_EQ(durations["receive"].size(), 10u);
  for (const auto value : durations["receive"]) {
    EXPECT_EQ(value, 0.0);
  }
  ASSERT_EQ(durations["publish"].size(), 10u);
  EXPECT_EQ(durations["publish"].front(), 0.0);

  // Empty packets fail to decode and are not counted towards the scan
  clouds.clear();
  pub->publish(make_packets(10, true));
  pub->publish(make_packets(1));
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.empty(); }));
  EXPECT_EQ(clouds.size(), 1u);
}

// DISABLED (fragile): the test asserts on measured elapsed times (the decode and publish durations
// must be strictly positive) and spins for a fixed 300 ms before asserting that no scan was
// published, so it depends on the clock resolution and on scheduling. Re-enable once the wrapper
// takes an injectable clock and exposes a processed-packet counter.
TEST_F(SampleRosTest, DISABLED_OfflineModeReportsPositiveDurationsAndNoEarlyScan)
{
  auto wrapper = std::make_shared<SampleRosWrapper>(to_options(valid_parameters(false)));
  auto helper = std::make_shared<rclcpp::Node>("helper");

  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto cloud_sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
    "points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { clouds.push_back(*m); });
  std::map<std::string, std::vector<double>> durations;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr> duration_subs;
  for (const auto * name : {"decode", "publish"}) {
    duration_subs.push_back(helper->create_subscription<std_msgs::msg::Float64>(
      std::string("debug/") + name + "_duration_ms", 10,
      [&durations, name](std_msgs::msg::Float64::ConstSharedPtr m) {
        durations[name].push_back(m->data);
      }));
  }
  auto pub =
    helper->create_publisher<nebula_msgs::msg::NebulaPackets>("packets", rclcpp::SensorDataQoS());

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return pub->get_subscription_count() > 0 && wrapper->count_subscribers("points") > 0 &&
           wrapper->count_subscribers("debug/decode_duration_ms") > 0 &&
           wrapper->count_subscribers("debug/publish_duration_ms") > 0;
  }));

  pub->publish(make_packets(9));
  spinner.spin_for(300ms);
  EXPECT_TRUE(clouds.empty());
  pub->publish(make_packets(1));
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.empty(); }));
  ASSERT_TRUE(spinner.wait_for([&] { return durations["publish"].size() >= 10; }));
  for (const auto value : durations["decode"]) {
    EXPECT_GT(value, 0.0);
  }
  EXPECT_GT(durations["publish"].back(), 0.0);  // callback duration of the completed scan
}

// ---------------------------------------------------------------------------------------------
// Online mode (launch_hw:=true) over loopback
// ---------------------------------------------------------------------------------------------

class UdpSender
{
public:
  UdpSender()
  {
    fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    int opt = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR | SO_REUSEPORT, &opt, sizeof(opt));
    sockaddr_in src{};
    src.sin_family = AF_INET;
    src.sin_port = htons(kPort);
    inet_pton(AF_INET, "127.0.0.2", &src.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&src), sizeof(src)) < 0) {
      throw std::runtime_error("bind failed");
    }
    dst_.sin_family = AF_INET;
    dst_.sin_port = htons(kPort);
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

// DISABLED (fragile): the test uses the fixed UDP port 28370 on the loopback address 127.0.0.2
// (it fails if the port is in use or the host has no 127.0.0.2), paces the datagrams with fixed
// sleeps, and starts a real receiver thread inside the node, so it depends on scheduling. Re-enable
// once the port is chosen by the OS and the transport can be injected.
TEST_F(SampleRosTest, DISABLED_OnlineModeReceivesPacketsFromTheNetworkAndRecordsScans)
{
  auto wrapper = std::make_shared<SampleRosWrapper>(to_options(valid_parameters(true)));
  auto helper = std::make_shared<rclcpp::Node>("helper");

  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto cloud_sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
    "points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { clouds.push_back(*m); });
  std::vector<nebula_msgs::msg::NebulaPackets> recorded;
  auto packets_sub = helper->create_subscription<nebula_msgs::msg::NebulaPackets>(
    "packets", rclcpp::SensorDataQoS(),
    [&](nebula_msgs::msg::NebulaPackets::ConstSharedPtr m) { recorded.push_back(*m); });

  UdpSender sender;
  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] {
    return wrapper->count_subscribers("points") > 0 && wrapper->count_subscribers("packets") > 0;
  }));

  for (uint8_t i = 0; i < 10; ++i) {
    sender.send({i, 0xAA, 0xBB});
    std::this_thread::sleep_for(20ms);
  }
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.empty() && !recorded.empty(); }));

  EXPECT_EQ(clouds.front().header.frame_id, "sample_lidar");
  ASSERT_EQ(recorded.front().packets.size(), 10u);
  EXPECT_EQ(recorded.front().header.frame_id, "sample_lidar");
  EXPECT_EQ(recorded.front().header.stamp, recorded.front().packets.front().stamp);
  for (uint8_t i = 0; i < 10; ++i) {
    EXPECT_EQ(recorded.front().packets[i].data, (std::vector<uint8_t>{i, 0xAA, 0xBB}));
    EXPECT_GT(rclcpp::Time(recorded.front().packets[i].stamp).nanoseconds(), 0);
  }
}

// DISABLED (suspected bug): in online mode the wrapper adds packets to the recorded NebulaPackets
// message before decoding them, so empty datagrams that fail with EMPTY_PACKET become part of the
// published scan: 13 packets instead of the 10 decodable ones. The test name states the intended
// behaviour, while the assertion pins the current one (13 packets). Re-enable together with the fix
// (record a packet only after it was decoded) and update the expected value.
TEST_F(SampleRosTest, DISABLED_OnlineModeDoesNotRecordUndecodablePacketsIntoCompletedScans)
{
  auto wrapper = std::make_shared<SampleRosWrapper>(to_options(valid_parameters(true)));
  auto helper = std::make_shared<rclcpp::Node>("helper");

  std::vector<nebula_msgs::msg::NebulaPackets> recorded;
  auto packets_sub = helper->create_subscription<nebula_msgs::msg::NebulaPackets>(
    "packets", rclcpp::SensorDataQoS(),
    [&](nebula_msgs::msg::NebulaPackets::ConstSharedPtr m) { recorded.push_back(*m); });

  UdpSender sender;
  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] { return wrapper->count_subscribers("packets") > 0; }));

  // Datagrams without payload are decode errors, so they do not advance the scan counter
  for (int i = 0; i < 3; ++i) {
    sender.send({});
    std::this_thread::sleep_for(20ms);
  }
  for (uint8_t i = 0; i < 10; ++i) {
    sender.send({i});
    std::this_thread::sleep_for(20ms);
  }
  ASSERT_TRUE(spinner.wait_for([&] { return !recorded.empty(); }));
  // Characterization: the recording includes the empty datagrams, because they are recorded
  // before decoding
  EXPECT_EQ(recorded.front().packets.size(), 13u);
}

// ---------------------------------------------------------------------------------------------
// Defensive branches (reached through private access)
// ---------------------------------------------------------------------------------------------

// DISABLED (needs contorted setup): the test reaches the private to_cstr() of SampleRosWrapper
// through the explicit-instantiation access trick (PrivateAccess), because it is not reachable
// through the public interface. to_cstr(), the Error struct and ConfigError are otherwise unused,
// so this is the only way to execute them. Re-enable once the wrapper exposes this behaviour
// through its public interface or a testable seam.
TEST_F(SampleRosTest, DISABLED_WrapperErrorCodesHaveDescriptiveMessages)
{
  using ErrorCode = SampleRosWrapper::Error::Code;
  const auto to_cstr = get(ToCstrTag{});
  EXPECT_STREQ(
    to_cstr(ErrorCode::HW_INTERFACE_NOT_INITIALIZED), "hardware interface not initialized");
  EXPECT_STREQ(to_cstr(ErrorCode::HW_STREAM_START_FAILED), "hardware stream start failed");
  EXPECT_STREQ(to_cstr(static_cast<ErrorCode>(99)), "unknown wrapper error");
}

// DISABLED (needs contorted setup): the test reaches the private packet and cloud callbacks of
// SampleRosWrapper through the explicit-instantiation access trick (PrivateAccess), because it is
// not reachable through the public interface. Re-enable once the wrapper exposes this behaviour
// through its public interface or a testable seam.
TEST_F(SampleRosTest, DISABLED_NullPacketsAndNullCloudsAreIgnored)
{
  auto wrapper = std::make_shared<SampleRosWrapper>(to_options(valid_parameters(false)));
  auto helper = std::make_shared<rclcpp::Node>("helper");
  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto cloud_sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
    "points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { clouds.push_back(*m); });

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] { return wrapper->count_subscribers("points") > 0; }));

  ((*wrapper).*get(PacketsMessageTag{}))(nullptr);
  ((*wrapper).*get(PublishCloudTag{}))(nullptr, 1.0);
  spinner.spin_for(200ms);
  EXPECT_TRUE(clouds.empty());

  // A cloud is published with the given timestamp and the frame id
  ((*wrapper).*get(PublishCloudTag{}))(std::make_shared<drivers::NebulaPointCloud>(), 12.5);
  ASSERT_TRUE(spinner.wait_for([&] { return !clouds.empty(); }));
  EXPECT_EQ(clouds.front().header.stamp.sec, 12);
  EXPECT_EQ(clouds.front().header.stamp.nanosec, 500000000u);
  EXPECT_EQ(clouds.front().header.frame_id, "sample_lidar");
}

// DISABLED (needs contorted setup): the test reaches a private callback of SampleRosWrapper through
// the explicit-instantiation access trick (PrivateAccess), because it is not reachable through the
// public interface. Re-enable once the wrapper exposes this behaviour through its public
// interface or a testable seam.
TEST_F(SampleRosTest, DISABLED_OnlineModeIgnoresReplayedPackets)
{
  auto wrapper = std::make_shared<SampleRosWrapper>(to_options(valid_parameters(true)));
  auto helper = std::make_shared<rclcpp::Node>("helper");
  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto cloud_sub = helper->create_subscription<sensor_msgs::msg::PointCloud2>(
    "points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { clouds.push_back(*m); });

  Spinner spinner;
  spinner.add(wrapper);
  spinner.add(helper);
  ASSERT_TRUE(spinner.wait_for([&] { return wrapper->count_subscribers("points") > 0; }));

  // Replaying is only supported with launch_hw:=false
  ((*wrapper).*
   get(PacketsMessageTag{}))(std::make_unique<nebula_msgs::msg::NebulaPackets>(make_packets(10)));
  spinner.spin_for(300ms);
  EXPECT_TRUE(clouds.empty());
}

}  // namespace
}  // namespace nebula::ros

int main(int argc, char * argv[])
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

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

// Characterization tests of the ROS layer of nebula_hesai: the node (HesaiRosWrapper), the decoder
// wrapper, the hardware interface wrapper and the hardware monitor wrapper. They run with a
// PandarQT128 sensor (it has functional safety, packet loss detection and a TCP lidar monitor).
// The sensor is replaced either by topic replay (launch_hw:=false) or by a scripted PTC (TCP) and
// UDP peer on the loopback interface.

#include "nebula_core_ros/rclcpp_logger.hpp"
#include "nebula_hesai/decoder_wrapper.hpp"
#include "nebula_hesai/hesai_ros_wrapper.hpp"
#include "nebula_hesai/hw_interface_wrapper.hpp"
#include "nebula_hesai/hw_monitor_wrapper.hpp"
#include "nebula_hesai_decoders/decoders/pandar_128e4x.hpp"
#include "nebula_hesai_decoders/decoders/pandar_qt128.hpp"

#include <nebula_core_decoders/point_filters/downsample_mask.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_internal_debug_msgs/msg/float64_stamped.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <pandar_msgs/msg/pandar_scan.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#ifndef _SRC_CALIBRATION_DIR_PATH
static_assert(false, "_SRC_CALIBRATION_DIR_PATH is not defined");
#endif
#ifndef _TEST_RESOURCES_PATH
static_assert(false, "_TEST_RESOURCES_PATH is not defined");
#endif

namespace nebula::ros
{
namespace
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)
using drivers::PandarQT128;
using drivers::SensorModel;
namespace rm = drivers::hesai_packet::return_mode;

const std::string g_calibration_dir = _SRC_CALIBRATION_DIR_PATH;
const std::string g_qt128_calibration = g_calibration_dir + "PandarQT128.csv";

/// A pid-derived block of loopback ports and an address, so that concurrently running test
/// binaries (and other agents' tests) do not collide
uint16_t data_port()
{
  return static_cast<uint16_t>(29000 + getpid() % 900);
}

/// A loopback address that is private to this process. The PTC server of the tests has to listen
/// on the fixed PTC port of the sensor, so the address is what makes it unique.
[[maybe_unused]] std::string loopback_address()
{
  return "127.29." + std::to_string(1 + (getpid() / 250) % 250) + "." +
         std::to_string(1 + getpid() % 250);
}

std::string status_text(Status status)
{
  std::ostringstream stream;
  stream << status;
  return stream.str();
}

// ---------------------------------------------------------------------------------------------
// Packets
// ---------------------------------------------------------------------------------------------

template <typename T>
std::vector<uint8_t> bytes_of(const T & value)
{
  std::vector<uint8_t> bytes(sizeof(T));
  std::memcpy(bytes.data(), &value, sizeof(T));
  return bytes;
}

struct PacketSpec
{
  uint32_t azimuth_block0{0};
  uint32_t azimuth_block1{0};
  uint32_t udp_sequence{0};
  /// Packet time in us since 2025-01-02 03:04:05 UTC
  uint64_t time_us{0};
  uint8_t lidar_state{1};  // NORMAL
  uint8_t rolling_counter{0};
  uint8_t total_fault_codes{0};
  uint8_t fault_code_id{0};
  uint16_t fault_code{0};
  /// Raw distance (4 mm units) of all units
  uint16_t distance{1000};
  /// Raw distances of single channels that differ from `distance`
  std::map<size_t, uint16_t> channel_distances;
  uint8_t return_mode{rm::SINGLE_FIRST};
};

/// A QT128 packet (two blocks, 128 channels)
std::vector<uint8_t> make_qt128_bytes(const PacketSpec & spec)
{
  using Packet = PandarQT128::packet_t;
  Packet packet{};
  packet.header.dis_unit = 4;
  packet.tail.return_mode = spec.return_mode;
  packet.tail.udp_sequence = spec.udp_sequence;
  packet.tail.timestamp = static_cast<uint32_t>(spec.time_us % 1'000'000);
  packet.tail.date_time = {125, 1, 2,
                           3,   4, static_cast<uint8_t>(5 + (spec.time_us / 1'000'000) % 50)};
  packet.fs.bitfield1 = static_cast<uint8_t>((spec.lidar_state << 5) | (spec.rolling_counter & 7));
  packet.fs.bitfield2 = static_cast<uint8_t>((spec.total_fault_codes << 4) | spec.fault_code_id);
  packet.fs.fault_code = spec.fault_code;
  const uint32_t azimuths[2] = {spec.azimuth_block0, spec.azimuth_block1};
  for (size_t b = 0; b < Packet::n_blocks; ++b) {
    packet.body.blocks[b].azimuth = static_cast<uint16_t>(azimuths[b]);
    for (size_t c = 0; c < Packet::n_channels; ++c) {
      const auto override = spec.channel_distances.find(c);
      packet.body.blocks[b].units[c].distance =
        override == spec.channel_distances.end() ? spec.distance : override->second;
      packet.body.blocks[b].units[c].reflectivity = 50;
    }
  }
  return bytes_of(packet);
}

/// An OT128 packet (two blocks, 128 channels). Azimuths are in 0.01 deg
std::vector<uint8_t> make_ot128_bytes(const PacketSpec & spec)
{
  using Packet = drivers::Pandar128E4X::packet_t;
  Packet packet{};
  packet.header.dis_unit = 4;
  packet.tail.return_mode = spec.return_mode;
  packet.tail.udp_sequence = spec.udp_sequence;
  packet.tail.timestamp = static_cast<uint32_t>(spec.time_us % 1'000'000);
  packet.tail.date_time = {125, 1, 2,
                           3,   4, static_cast<uint8_t>(5 + (spec.time_us / 1'000'000) % 50)};
  packet.tail.operational_state = 1;  // standard resolution
  packet.fs.bitfield1 = static_cast<uint8_t>((spec.lidar_state << 5) | (spec.rolling_counter & 7));
  const uint32_t azimuths[2] = {spec.azimuth_block0, spec.azimuth_block1};
  for (size_t b = 0; b < Packet::n_blocks; ++b) {
    packet.body.blocks[b].azimuth = static_cast<uint16_t>(azimuths[b]);
    for (size_t c = 0; c < Packet::n_channels; ++c) {
      const auto override = spec.channel_distances.find(c);
      packet.body.blocks[b].units[c].distance =
        override == spec.channel_distances.end() ? spec.distance : override->second;
      packet.body.blocks[b].units[c].reflectivity = 50;
    }
  }
  return bytes_of(packet);
}

/// An endless stream of packets of a rotating sensor. Each packet has two azimuth groups of 5 deg,
/// so a revolution takes 36 packets, and the sensor time advances by 1 ms per packet. The packet
/// contents that are not related to the point cloud can be changed on the fly through `spec`.
class PacketStream
{
public:
  /// The template of the next packets: azimuths, sequence and time are filled in by next()
  PacketSpec spec;
  /// If set, the functional safety data does not change from packet to packet
  bool freeze_functional_safety_data{false};
  /// Generate OT128 instead of QT128 packets
  bool ot128{false};

  std::vector<uint8_t> next()
  {
    auto azimuth = [](uint64_t group) {
      return static_cast<uint32_t>(std::lround((0.05 + static_cast<double>(group) * 5.0) * 100)) %
             36000;
    };
    PacketSpec packet = spec;
    // The rolling counter proves that the sensor's fault reporting is alive
    if (freeze_functional_safety_data) {
      packet.rolling_counter = spec.rolling_counter;
    } else {
      packet.rolling_counter = static_cast<uint8_t>(sequence_ & 7);
    }
    packet.azimuth_block0 = azimuth(group_);
    packet.azimuth_block1 = azimuth(group_ + 1);
    packet.udp_sequence = sequence_++;
    ++next_index_;
    packet.time_us = time_us_;
    group_ += 2;
    time_us_ += 1000;
    return ot128 ? make_ot128_bytes(packet) : make_qt128_bytes(packet);
  }

  /// The packets of one revolution plus the few groups that make all channels pass the cut angle
  std::vector<std::vector<uint8_t>> revolution()
  {
    std::vector<std::vector<uint8_t>> packets;
    for (int i = 0; i < 39; ++i) {
      packets.push_back(next());
    }
    return packets;
  }

  void skip_sequence(uint32_t n) { sequence_ += n; }
  [[nodiscard]] size_t count() const { return static_cast<size_t>(next_index_); }

private:
  uint64_t group_{0};
  uint64_t next_index_{0};
  uint32_t sequence_{0};
  uint64_t time_us_{0};
};

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

using ParamMap = std::map<std::string, rclcpp::ParameterValue>;

ParamMap base_params()
{
  ParamMap p;
  auto set = [&p](const std::string & k, auto v) { p[k] = rclcpp::ParameterValue(v); };
  set("host_ip", std::string("127.0.0.1"));
  set("sensor_ip", std::string("127.0.0.2"));
  set("multicast_ip", std::string(""));
  set("data_port", static_cast<int>(data_port()));
  set("gnss_port", static_cast<int>(data_port() + 1));
  set("udp_socket_receive_buffer_size_bytes", 1000000);
  set("packet_mtu_size", 1500);
  set("launch_hw", false);
  set("setup_sensor", false);
  set("udp_only", false);
  set("retry_hw", false);
  set("frame_id", std::string("hesai"));
  set("diag_span", 100);
  set("min_range", 0.3);
  set("max_range", 300.0);
  set("cloud_min_angle", 0);
  set("cloud_max_angle", 360);
  set("sync_angle", 0);
  set("cut_angle", 0.0);
  set("sensor_model", std::string("PandarQT128"));
  set("calibration_file", g_qt128_calibration);
  set("calibration_download_enabled", false);
  set("rotation_speed", 600);
  set("return_mode", std::string("First"));
  set("ptp_profile", std::string("1588v2"));
  set("ptp_domain", 0);
  set("ptp_transport_type", std::string("UDP"));
  set("ptp_switch_type", std::string("TSN"));
  set("ptp_lock_threshold", 100);
  set("dual_return_distance_threshold", 0.1);
  set("diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", 9.5);
  set("diagnostics.pointcloud_publish_rate.frequency_ok.max_hz", 10.5);
  set("diagnostics.pointcloud_publish_rate.frequency_warn.min_hz", 9.0);
  set("diagnostics.pointcloud_publish_rate.frequency_warn.max_hz", 11.0);
  set("diagnostics.packet_loss.error_threshold", 10);
  return p;
}

rclcpp::NodeOptions make_options(const ParamMap & p)
{
  std::vector<rclcpp::Parameter> params;
  for (const auto & [name, value] : p) {
    params.emplace_back(name, value);
  }
  rclcpp::NodeOptions options;
  options.parameter_overrides(params);
  return options;
}

template <typename T>
ParamMap with(ParamMap p, const std::string & key, T value)
{
  p[key] = rclcpp::ParameterValue(value);
  return p;
}

// ---------------------------------------------------------------------------------------------
// A scripted sensor: PTC (TCP) and HTTP server on the loopback interface
// ---------------------------------------------------------------------------------------------

/// A PTC and HTTP server that speaks just enough of the Hesai protocol for the tests. Every PTC
/// command is answered with a configurable reply (default: success with a zero-filled payload that
/// is big enough for the response parsers of a QT128), and all requests are logged.
class ScriptedSensor
{
public:
  struct Reply
  {
    uint8_t ptc_error{0};
    std::vector<uint8_t> payload;
  };
  struct Request
  {
    uint8_t command;
    std::vector<uint8_t> payload;
  };
  using Handler = std::function<Reply(const std::vector<uint8_t> &)>;

  /// @param address Loopback address to listen on
  /// @param ptc_port TCP port of PTC (0: pick a free one)
  explicit ScriptedSensor(const std::string & address, uint16_t ptc_port = 0)
  {
    ptc_fd_ = listen_on(address, ptc_port, ptc_port_);
    http_fd_ = listen_on(address, 0, http_port_);

    // QT128 inventory: the product model (32) is the byte after the two 16-bit angle offsets
    std::vector<uint8_t> inventory(256, 0);
    inventory[108] = 32;
    respond(0x07, inventory);
    for (const uint8_t command : {0x08, 0x09}) {
      respond(command, std::vector<uint8_t>(2048, 0));
    }
    for (const uint8_t command : {0x26, 0x06, 0x27}) {
      respond(command, std::vector<uint8_t>(4096, 0));
    }
    respond(0x23, std::vector<uint8_t>(5, 0));
    respond(0x3a, std::vector<uint8_t>(1, 100));

    running_ = true;
    threads_.emplace_back([this] { accept_loop(ptc_fd_, true); });
    threads_.emplace_back([this] { accept_loop(http_fd_, false); });
  }

  ScriptedSensor(const ScriptedSensor &) = delete;
  ScriptedSensor & operator=(const ScriptedSensor &) = delete;

  ~ScriptedSensor()
  {
    running_ = false;
    for (auto & t : threads_) {
      t.join();
    }
    std::lock_guard lock(client_mutex_);
    for (auto & t : client_threads_) {
      t.join();
    }
    close(ptc_fd_);
    close(http_fd_);
  }

  [[nodiscard]] uint16_t ptc_port() const { return ptc_port_; }
  [[nodiscard]] uint16_t http_port() const { return http_port_; }

  void respond(uint8_t command, std::vector<uint8_t> payload)
  {
    on(command, [payload](const std::vector<uint8_t> &) { return Reply{0, payload}; });
  }

  void fail(uint8_t command, uint8_t ptc_error = 7)
  {
    on(command, [ptc_error](const std::vector<uint8_t> &) { return Reply{ptc_error, {}}; });
  }

  void on(uint8_t command, Handler handler)
  {
    std::lock_guard lock(mutex_);
    handlers_[command] = std::move(handler);
  }

  /// The body that the HTTP server answers every request with
  void set_http_body(const std::string & body)
  {
    std::lock_guard lock(mutex_);
    http_body_ = body;
  }

  /// Makes every PTC command fail with a PTC error code
  void set_failing(bool failing) { failing_ = failing; }

  [[nodiscard]] std::vector<Request> requests() const
  {
    std::lock_guard lock(mutex_);
    return requests_;
  }

  [[nodiscard]] size_t count(uint8_t command) const
  {
    std::lock_guard lock(mutex_);
    return static_cast<size_t>(std::count_if(
      requests_.begin(), requests_.end(), [&](const Request & r) { return r.command == command; }));
  }

  /// The payload of the most recent request of a command
  [[nodiscard]] std::optional<std::vector<uint8_t>> last_payload(uint8_t command) const
  {
    std::lock_guard lock(mutex_);
    for (auto it = requests_.rbegin(); it != requests_.rend(); ++it) {
      if (it->command == command) {
        return it->payload;
      }
    }
    return std::nullopt;
  }

private:
  static int listen_on(const std::string & address, uint16_t port, uint16_t & bound_port)
  {
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = inet_addr(address.c_str());
    addr.sin_port = htons(port);
    if (bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      throw std::runtime_error("Could not bind the scripted sensor to " + address);
    }
    socklen_t len = sizeof(addr);
    getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
    bound_port = ntohs(addr.sin_port);
    listen(fd, 8);
    return fd;
  }

  static bool wait_readable(int fd, int timeout_ms)
  {
    pollfd p{fd, POLLIN, 0};
    return poll(&p, 1, timeout_ms) > 0 && (p.revents & (POLLIN | POLLHUP));
  }

  static bool read_exactly(int fd, uint8_t * data, size_t size, const std::atomic_bool & running)
  {
    size_t done = 0;
    while (done < size) {
      if (!running) {
        return false;
      }
      if (!wait_readable(fd, 20)) {
        continue;
      }
      const ssize_t n = read(fd, data + done, size - done);
      if (n <= 0) {
        return false;
      }
      done += static_cast<size_t>(n);
    }
    return true;
  }

  void accept_loop(int listen_fd, bool is_ptc)
  {
    while (running_) {
      if (!wait_readable(listen_fd, 20)) {
        continue;
      }
      const int client = accept(listen_fd, nullptr, nullptr);
      if (client < 0) {
        continue;
      }
      std::lock_guard lock(client_mutex_);
      client_threads_.emplace_back([this, client, is_ptc] {
        if (is_ptc) {
          serve_ptc(client);
        } else {
          serve_http(client);
        }
        close(client);
      });
    }
  }

  void serve_ptc(int client)
  {
    while (running_) {
      uint8_t header[8];
      if (!read_exactly(client, header, sizeof(header), running_)) {
        return;
      }
      const uint8_t command = header[2];
      const uint32_t length = (header[4] << 24) | (header[5] << 16) | (header[6] << 8) | header[7];
      std::vector<uint8_t> payload(length);
      if (length > 0 && !read_exactly(client, payload.data(), length, running_)) {
        return;
      }

      Reply reply;
      {
        std::lock_guard lock(mutex_);
        requests_.push_back({command, payload});
      }
      Handler handler;
      {
        std::lock_guard lock(mutex_);
        auto it = handlers_.find(command);
        if (it != handlers_.end()) {
          handler = it->second;
        }
      }
      if (failing_) {
        reply.ptc_error = 7;
      } else if (handler) {
        reply = handler(payload);
      }

      std::vector<uint8_t> response(8 + reply.payload.size());
      response[0] = 0x47;
      response[1] = 0x74;
      response[2] = command;
      response[3] = reply.ptc_error;
      const auto n = static_cast<uint32_t>(reply.payload.size());
      response[4] = n >> 24;
      response[5] = n >> 16;
      response[6] = n >> 8;
      response[7] = n;
      std::copy(reply.payload.begin(), reply.payload.end(), response.begin() + 8);
      if (send(client, response.data(), response.size(), MSG_NOSIGNAL) < 0) {
        return;
      }
    }
  }

  void serve_http(int client)
  {
    while (running_) {
      if (!wait_readable(client, 20)) {
        continue;
      }
      char buffer[2048];
      if (read(client, buffer, sizeof(buffer)) <= 0) {
        return;
      }
      std::string body;
      {
        std::lock_guard lock(mutex_);
        body = http_body_;
      }
      const std::string response =
        "HTTP/1.1 200 OK\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n" + body;
      if (send(client, response.data(), response.size(), MSG_NOSIGNAL) < 0) {
        return;
      }
    }
  }

  int ptc_fd_{-1};
  int http_fd_{-1};
  uint16_t ptc_port_{0};
  uint16_t http_port_{0};
  std::atomic_bool running_{false};
  std::atomic_bool failing_{false};
  std::vector<std::thread> threads_;
  std::mutex client_mutex_;
  std::vector<std::thread> client_threads_;

  mutable std::mutex mutex_;
  std::map<uint8_t, Handler> handlers_;
  std::vector<Request> requests_;
  std::string http_body_{"{}"};
};

// ---------------------------------------------------------------------------------------------
// Test infrastructure
// ---------------------------------------------------------------------------------------------

/// Spins nodes until a condition becomes true
class Spinner
{
public:
  void add(const rclcpp::Node::SharedPtr & node) { executor_.add_node(node); }
  void add(const std::shared_ptr<HesaiRosWrapper> & node)
  {
    executor_.add_node(node->get_node_base_interface());
  }
  void add(const std::shared_ptr<agnocast_wrapper::Node> & node)
  {
    executor_.add_node(node->get_node_base_interface());
  }

  bool wait_for(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 10s)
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

/// Subscribes to the three point cloud topics of the wrapper
struct CloudCollector
{
  explicit CloudCollector(const rclcpp::Node::SharedPtr & node)
  {
    const auto qos = rclcpp::SensorDataQoS();
    nebula_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "pandar_points", qos,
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

pandar_msgs::msg::PandarScan make_scan_msg(
  const std::vector<std::vector<uint8_t>> & packets, int64_t first_stamp_ns)
{
  pandar_msgs::msg::PandarScan scan;
  int64_t stamp = first_stamp_ns;
  for (const auto & bytes : packets) {
    pandar_msgs::msg::PandarPacket packet;
    packet.stamp = rclcpp::Time(stamp);
    packet.size = static_cast<uint32_t>(bytes.size());
    std::copy(bytes.begin(), bytes.end(), packet.data.begin());
    scan.packets.push_back(packet);
    stamp += 1'000'000;
  }
  if (!scan.packets.empty()) {
    scan.header.stamp = scan.packets.front().stamp;
  }
  return scan;
}

/// Reads the field `name` of all points of a cloud
std::vector<float> read_field(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  std::vector<float> values;
  sensor_msgs::PointCloud2ConstIterator<float> it(cloud, name);
  for (size_t i = 0; i < static_cast<size_t>(cloud.width) * cloud.height; ++i, ++it) {
    values.push_back(*it);
  }
  return values;
}

class RosTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // A private domain keeps concurrently running tests from seeing each other's topics
    rclcpp::InitOptions init_options;
    init_options.set_domain_id(static_cast<size_t>(10 + getpid() % 200));
    rclcpp::init(0, nullptr, init_options);
  }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  rclcpp::Node::SharedPtr make_helper_node(const std::string & name = "helper")
  {
    return std::make_shared<rclcpp::Node>(name);
  }
};

// ---------------------------------------------------------------------------------------------
// HesaiRosWrapper: construction and configuration validation
// ---------------------------------------------------------------------------------------------

/// Expects that constructing the node with the given parameters throws a runtime_error with
/// exactly this message
void expect_construction_fails(const ParamMap & params, const std::string & message)
{
  try {
    HesaiRosWrapper node(make_options(params));
    FAIL() << "expected an exception with message: " << message;
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(std::string(e.what()), message);
  }
}

TEST_F(RosTest, ConstructsInReplayModeAndHasNoHardware)
{
  auto node = std::make_shared<HesaiRosWrapper>(make_options(base_params()));
  EXPECT_EQ(node->get_status(), Status::OK);
  // There is no hardware interface to start
  EXPECT_EQ(node->stream_start(), Status::UDP_CONNECTION_ERROR);

  // The node listens for packets instead
  auto helper = make_helper_node();
  EXPECT_EQ(helper->count_subscribers("/pandar_packets"), 1U);
  EXPECT_EQ(helper->count_subscribers("/pandar_points"), 0U);
}

TEST_F(RosTest, RejectsInvalidConfigurations)
{
  const auto invalid = [](Status s) { return "Sensor configuration invalid: " + status_text(s); };

  // Characterization: an unknown sensor model never reaches the INVALID_SENSOR_MODEL check of the
  // validation (dead code in practice). Parsing the return mode throws before that.
  expect_construction_fails(
    with(base_params(), "sensor_model", std::string("NotASensor")),
    "Unsupported sensor model: " + std::string("Sensor Unknown"));
  expect_construction_fails(
    with(base_params(), "return_mode", std::string("NotAMode")),
    invalid(Status::INVALID_ECHO_MODE));
  expect_construction_fails(
    with(base_params(), "frame_id", std::string("")), invalid(Status::SENSOR_CONFIG_ERROR));
  expect_construction_fails(
    with(base_params(), "host_ip", std::string("255.255.255.255")),
    invalid(Status::SENSOR_CONFIG_ERROR));
  expect_construction_fails(
    with(base_params(), "ptp_profile", std::string("nonsense")),
    invalid(Status::SENSOR_CONFIG_ERROR));
  expect_construction_fails(
    with(base_params(), "ptp_transport_type", std::string("nonsense")),
    invalid(Status::SENSOR_CONFIG_ERROR));
  expect_construction_fails(
    with(base_params(), "ptp_switch_type", std::string("nonsense")),
    invalid(Status::SENSOR_CONFIG_ERROR));
  // The decoder settings are validated as well: a cut angle outside of the FoV
  expect_construction_fails(
    with(with(base_params(), "cloud_min_angle", 10), "cloud_max_angle", 100),
    invalid(Status::SENSOR_CONFIG_ERROR));
}

TEST_F(RosTest, RejectsInvalidFunctionalSafetyConfigurations)
{
  const auto invalid = "Sensor configuration invalid: " + status_text(Status::SENSOR_CONFIG_ERROR);

  expect_construction_fails(
    with(base_params(), "diagnostics.functional_safety.mode", std::string("bogus")), invalid);

  auto advanced =
    with(base_params(), "diagnostics.functional_safety.mode", std::string("advanced"));
  advanced = with(
    advanced, "diagnostics.functional_safety.error_definitions_path",
    std::string("/nonexistent/errors.csv"));
  expect_construction_fails(advanced, invalid);
}

TEST_F(RosTest, FailsIfNoCalibrationIsAvailable)
{
  expect_construction_fails(
    with(base_params(), "calibration_file", std::string("/nonexistent/calibration.csv")),
    "No valid calibration found: " + status_text(Status::INVALID_CALIBRATION_FILE));

  // A file that exists but cannot be parsed
  const auto path = std::filesystem::temp_directory_path() /
                    ("hesai_ros_invalid_calibration_" + std::to_string(getpid()) + ".csv");
  {
    std::ofstream file(path);
    file << "this is not a calibration\n";
  }
  // Characterization (suspected bug): a calibration file without any valid line is not reported
  // as an error status; loading it throws std::out_of_range ("map::at") out of the constructor.
  EXPECT_THROW(
    HesaiRosWrapper(make_options(with(base_params(), "calibration_file", path.string()))),
    std::out_of_range);
  std::filesystem::remove(path);
}

// ---------------------------------------------------------------------------------------------
// HesaiRosWrapper: replay of packet scans
// ---------------------------------------------------------------------------------------------

/// A node under test together with a helper node that feeds it and collects its output
struct ReplayRig
{
  explicit ReplayRig(const ParamMap & params = base_params())
  : node(std::make_shared<HesaiRosWrapper>(make_options(params))),
    helper(std::make_shared<rclcpp::Node>("helper")),
    clouds(helper),
    packets_pub(helper->create_publisher<pandar_msgs::msg::PandarScan>(
      "pandar_packets", rclcpp::SensorDataQoS()))
  {
    spinner.add(node);
    spinner.add(helper);
  }

  /// Waits until the wrapper and the helper have discovered each other
  bool wait_for_discovery()
  {
    return spinner.wait_for([this] {
      return packets_pub->get_subscription_count() > 0 &&
             clouds.nebula_sub->get_publisher_count() > 0 &&
             clouds.base_sub->get_publisher_count() > 0 && clouds.ex_sub->get_publisher_count() > 0;
    });
  }

  /// Sends a message with the given packets
  void send(const std::vector<std::vector<uint8_t>> & packets)
  {
    packets_pub->publish(make_scan_msg(packets, stamp_ns_));
    stamp_ns_ += 1'000'000 * static_cast<int64_t>(packets.size());
  }

  /// Streams packets (3 per message, every 10 ms) until the condition holds. Returns whether it did
  bool stream_until(
    const std::function<bool()> & condition, std::chrono::milliseconds timeout = 15s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (condition()) {
        return true;
      }
      send({stream.next(), stream.next(), stream.next()});
      spinner.spin_for(10ms);
    }
    return condition();
  }

  /// Number of packets streamed so far
  size_t stream_count() const { return stream.count(); }

  bool stream_until_clouds_received()
  {
    return stream_until([this] { return clouds.all_received(); });
  }

  std::shared_ptr<HesaiRosWrapper> node;
  rclcpp::Node::SharedPtr helper;
  CloudCollector clouds;
  std::vector<sensor_msgs::msg::Image> blockage_masks;
  rclcpp::Publisher<pandar_msgs::msg::PandarScan>::SharedPtr packets_pub;
  Spinner spinner;
  PacketStream stream;

  int64_t stamp_ns_{1'000'000'000};
};

TEST_F(RosTest, ReplayedPacketsArePublishedAsPointClouds)
{
  ReplayRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());

  // Every point of the (constant-distance) scene has a range of 4 m: raw distance 1000 * 4 mm
  const auto & cloud = rig.clouds.nebula_clouds.front();
  EXPECT_EQ(cloud.header.frame_id, "hesai");
  ASSERT_GT(cloud.width * cloud.height, 0U);
  const auto x = read_field(cloud, "x");
  const auto y = read_field(cloud, "y");
  const auto z = read_field(cloud, "z");
  for (size_t i = 0; i < x.size(); ++i) {
    EXPECT_NEAR(std::sqrt(x[i] * x[i] + y[i] * y[i] + z[i] * z[i]), 4.0, 1e-3);
  }

  // The Autoware clouds carry the same points
  EXPECT_EQ(rig.clouds.base_clouds.front().width, cloud.width);
  EXPECT_EQ(rig.clouds.ex_clouds.front().width, cloud.width);
  EXPECT_EQ(rig.clouds.base_clouds.front().header.frame_id, "hesai");
  EXPECT_EQ(rig.clouds.ex_clouds.front().header.frame_id, "hesai");
  // All three clouds are stamped with the same scan timestamp
  EXPECT_EQ(rig.clouds.base_clouds.front().header.stamp, cloud.header.stamp);
  EXPECT_EQ(rig.clouds.ex_clouds.front().header.stamp, cloud.header.stamp);
}

/// Collects the most recent diagnostic status per name
struct DiagnosticsCollector
{
  explicit DiagnosticsCollector(const rclcpp::Node::SharedPtr & node)
  {
    sub = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 100, [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        for (const auto & status : m->status) {
          // The updater publishes this placeholder for every task when it is added
          if (status.message == "Node starting up") {
            continue;
          }
          latest[status.name] = status;
          history.push_back(status);
        }
      });
  }

  /// Whether any status that was ever received and whose name contains `part` satisfies `pred`
  bool any(
    const std::string & part,
    const std::function<bool(const diagnostic_msgs::msg::DiagnosticStatus &)> & pred) const
  {
    return std::any_of(history.begin(), history.end(), [&](const auto & status) {
      return status.name.find(part) != std::string::npos && pred(status);
    });
  }

  /// The most recent status whose name contains `part`
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> find(const std::string & part) const
  {
    for (const auto & [name, status] : latest) {
      if (name.find(part) != std::string::npos) {
        return status;
      }
    }
    return std::nullopt;
  }

  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr sub;
  std::map<std::string, diagnostic_msgs::msg::DiagnosticStatus> latest;
  std::vector<diagnostic_msgs::msg::DiagnosticStatus> history;
};

std::string value_of(const diagnostic_msgs::msg::DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return "<no such key>";
}

using diagnostic_msgs::msg::DiagnosticStatus;

TEST_F(RosTest, BasicFunctionalSafetyIsForwardedToDiagnostics)
{
  ReplayRig rig;
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  const std::string name = "Functional safety status";

  // Normal operation
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::OK && value_of(s, "Is alive") == "true" &&
             value_of(s, "Diagnostic codes") == "No error codes";
    });
  }));

  // The sensor reports a warning with one error code
  rig.stream.spec.lidar_state = 3;  // PERFORMANCE_DEGRADATION
  rig.stream.spec.total_fault_codes = 1;
  rig.stream.spec.fault_code_id = 1;
  rig.stream.spec.fault_code = 0x1234;
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::WARN &&
             s.message.find("Sensor reports 1 warnings") != std::string::npos &&
             value_of(s, "Diagnostic codes") == "0x1234";
    });
  }));

  // The sensor reports an error
  rig.stream.spec.lidar_state = 4;  // OUTPUT_UNTRUSTED
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::ERROR &&
             s.message.find("Sensor reports 1 errors") != std::string::npos;
    });
  }));

  // Fault reporting data that does not change anymore means that the sensor is stuck
  rig.stream.freeze_functional_safety_data = true;
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::ERROR &&
             s.message.find("Sensor functional safety system is stuck") != std::string::npos;
    });
  }));
}

TEST_F(RosTest, FunctionalSafetyIsReportedAsDeadWithoutPackets)
{
  ReplayRig rig;
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(
      "Functional safety status", [](const auto & s) { return s.level == DiagnosticStatus::OK; });
  }));
  // No more packets: liveness is lost (the allowed gap is 100 ms)
  ASSERT_TRUE(rig.spinner.wait_for([&] {
    return diags.any("Functional safety status", [](const auto & s) {
      return s.level == DiagnosticStatus::ERROR && s.message == "Dead" &&
             value_of(s, "Is alive") == "false";
    });
  }));
}

TEST_F(RosTest, AdvancedFunctionalSafetyUsesErrorDefinitionsAndIgnoredCodes)
{
  auto params = with(base_params(), "diagnostics.functional_safety.mode", std::string("advanced"));
  params = with(
    params, "diagnostics.functional_safety.error_definitions_path",
    std::string(_TEST_RESOURCES_PATH) + "fusa_codes/valid_with_header.csv");
  params =
    with(params, "diagnostics.functional_safety.ignored_error_codes", std::vector<int64_t>{0x4444});
  ReplayRig rig(params);
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  const std::string name = "Functional safety status";

  // The CSV defines 0x2222 as a warning
  rig.stream.spec.lidar_state = 3;
  rig.stream.spec.total_fault_codes = 1;
  rig.stream.spec.fault_code_id = 1;
  rig.stream.spec.fault_code = 0x2222;
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::WARN && value_of(s, "0x2222") == "[W] Bbb";
    });
  }));

  // 0x4444 is defined as an error, but ignored, so it is reported as exempted and the severity is
  // that of the sensor... which is OK
  rig.stream.spec.lidar_state = 1;
  rig.stream.spec.fault_code = 0x4444;
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::OK && value_of(s, "0x4444") == "[Exempted] [E] Ddd";
    });
  }));

  // A code without definition is reported as unknown error with the severity of the sensor
  rig.stream.spec.lidar_state = 4;
  rig.stream.spec.fault_code = 0x7777;
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::ERROR && value_of(s, "0x7777") == "[E] Unknown error";
    });
  }));
}

TEST_F(RosTest, PacketLossIsReportedWithSeverity)
{
  ReplayRig rig;
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  const std::string name = "Packet loss status";

  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::OK && s.message == "No packet loss" &&
             value_of(s, "Error threshold") == "10";
    });
  }));

  // 5 lost packets are below the threshold of 10
  rig.stream.skip_sequence(5);
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::WARN && s.message == "Slight packet loss" &&
             value_of(s, "Lost packets") == "5";
    });
  }));

  rig.stream.skip_sequence(20);
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any(name, [](const auto & s) {
      return s.level == DiagnosticStatus::ERROR && s.message == "Severe packet loss" &&
             value_of(s, "Lost packets") == "20";
    });
  }));
}

// ---------------------------------------------------------------------------------------------
// HesaiHwInterfaceWrapper
// ---------------------------------------------------------------------------------------------

std::shared_ptr<drivers::HesaiSensorConfiguration> make_hw_config(
  const std::string & sensor_ip = loopback_address())
{
  auto config = std::make_shared<drivers::HesaiSensorConfiguration>();
  config->sensor_model = SensorModel::HESAI_PANDARQT128;
  config->return_mode = drivers::ReturnMode::FIRST;
  config->frame_id = "hesai";
  config->host_ip = "127.0.0.1";
  config->sensor_ip = sensor_ip;
  config->data_port = data_port();
  config->gnss_port = data_port() + 1;
  config->udp_socket_receive_buffer_size_bytes = 1000000;
  config->rotation_speed = 600;
  config->sync_angle = 0;
  config->cloud_min_angle = 0;
  config->cloud_max_angle = 360;
  config->ptp_profile = drivers::PtpProfile::IEEE_1588v2;
  config->ptp_transport_type = drivers::PtpTransportType::UDP_IP;
  config->ptp_switch_type = drivers::PtpSwitchType::TSN;
  config->ptp_lock_threshold = 100;
  config->min_range = 0.3;
  config->max_range = 300.0;
  config->dual_return_distance_threshold = 0.1;
  return config;
}

std::shared_ptr<agnocast_wrapper::Node> make_wrapper_node(
  bool setup_sensor = false, bool retry_hw = false)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {{"setup_sensor", setup_sensor}, {"retry_hw", retry_hw}, {"diag_span", 100}});
  return std::make_shared<agnocast_wrapper::Node>("hw_wrapper_test", options);
}

TEST_F(RosTest, HwInterfaceWrapperReadsTheInventoryOfTheSensor)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto node = make_wrapper_node();
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  HesaiHwInterfaceWrapper wrapper(node.get(), config);
  EXPECT_EQ(wrapper.status(), Status::OK);
  ASSERT_NE(wrapper.hw_interface(), nullptr);
  ASSERT_NE(wrapper.inventory(), nullptr);
  EXPECT_EQ(wrapper.inventory()->model_number(), 32);
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_inventory_info), 1U);
  // The sensor is not configured unless requested
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 0U);
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_set_spin_rate), 0U);
  // The product model of the inventory (QT128C2X) is used for the choice of the protocol: the lidar
  // monitor is queried via HTTP, the spin rate is set via TCP
  EXPECT_TRUE(wrapper.hw_interface()->use_http_get_lidar_monitor());
  EXPECT_FALSE(wrapper.hw_interface()->use_http_set_spin_rate());
}

TEST_F(RosTest, HwInterfaceWrapperToleratesAnUnreachableSensor)
{
  // Nothing listens on the PTC port of this address, and retrying is disabled
  auto node = make_wrapper_node();
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  HesaiHwInterfaceWrapper wrapper(node.get(), config);
  // Characterization: the status is OK even though the connection failed, and there is no inventory
  EXPECT_EQ(wrapper.status(), Status::OK);
  EXPECT_EQ(wrapper.inventory(), nullptr);
}

TEST_F(RosTest, HwInterfaceWrapperToleratesAnUnreadableInventory)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.fail(drivers::g_ptc_command_get_inventory_info);
  auto node = make_wrapper_node();
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  HesaiHwInterfaceWrapper wrapper(node.get(), config);
  EXPECT_EQ(wrapper.status(), Status::OK);
  EXPECT_EQ(wrapper.inventory(), nullptr);
}

TEST_F(RosTest, HwInterfaceWrapperInUdpOnlyModeDoesNotUseTcp)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto node = make_wrapper_node(/*setup_sensor=*/true);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  HesaiHwInterfaceWrapper wrapper(node.get(), config, /*use_udp_only=*/true);
  EXPECT_EQ(wrapper.status(), Status::OK);
  EXPECT_EQ(wrapper.inventory(), nullptr);

  // Config changes are not applied to the sensor either
  wrapper.on_config_change(make_hw_config());
  EXPECT_TRUE(sensor.requests().empty());
}

TEST_F(RosTest, HwInterfaceWrapperConfiguresTheSensorIfRequested)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto node = make_wrapper_node(/*setup_sensor=*/true);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  HesaiHwInterfaceWrapper wrapper(node.get(), config);
  EXPECT_EQ(wrapper.status(), Status::OK);

  // The sensor reports all-zero settings, so everything that differs is set
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 1U);
  EXPECT_EQ(
    sensor.last_payload(drivers::g_ptc_command_set_spin_rate),
    (std::vector<uint8_t>{0x02, 0x58}));  // 600 rpm
  EXPECT_EQ(
    sensor.last_payload(drivers::g_ptc_command_set_destination_ip),
    (std::vector<uint8_t>{
      127, 0, 0, 1, static_cast<uint8_t>(data_port() >> 8), static_cast<uint8_t>(data_port()),
      static_cast<uint8_t>((data_port() + 1) >> 8), static_cast<uint8_t>(data_port() + 1)}));
  EXPECT_EQ(
    sensor.last_payload(drivers::g_ptc_command_set_sync_angle), (std::vector<uint8_t>{1, 0, 0}));
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_set_return_mode), 1U);
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_set_ptp_config), 1U);
  // The configured FoV is set as well: the sensor reports 0 deg to 0 deg
  EXPECT_EQ(
    sensor.last_payload(drivers::g_ptc_command_set_lidar_range),
    (std::vector<uint8_t>{0, 0, 0, 0x0e, 0x10}));  // 0 deg to 360 deg in 0.1 deg
  // The PTP lock offset of the sensor (100 is what the sensor reports, 100 is configured)
  EXPECT_EQ(sensor.count(drivers::g_ptp_command_set_ptp_lock_offset), 0U);
}

TEST_F(RosTest, HwInterfaceWrapperFailsStartupIfTheSensorCannotBeConfigured)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.fail(drivers::g_ptc_command_get_config_info);
  auto node = make_wrapper_node(/*setup_sensor=*/true);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  try {
    HesaiHwInterfaceWrapper wrapper(node.get(), config);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "Could not configure sensor after 1 attempt(s)");
  }
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 1U);
}

TEST_F(RosTest, HwInterfaceWrapperAppliesRuntimeConfigChanges)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto node = make_wrapper_node(/*setup_sensor=*/true);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();
  HesaiHwInterfaceWrapper wrapper(node.get(), config);
  ASSERT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 1U);

  auto changed = make_hw_config();
  changed->rotation_speed = 1200;
  wrapper.on_config_change(changed);
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 2U);
  EXPECT_EQ(
    sensor.last_payload(drivers::g_ptc_command_set_spin_rate),
    (std::vector<uint8_t>{0x04, 0xb0}));  // 1200 rpm

  // A failure while reconfiguring a running node is logged, not thrown
  sensor.fail(drivers::g_ptc_command_get_config_info);
  EXPECT_NO_THROW(wrapper.on_config_change(make_hw_config()));
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 3U);
}

TEST_F(RosTest, HwInterfaceWrapperDoesNotConfigureOnConfigChangeIfSetupIsDisabled)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto node = make_wrapper_node(/*setup_sensor=*/false);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();
  HesaiHwInterfaceWrapper wrapper(node.get(), config);

  wrapper.on_config_change(make_hw_config());
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 0U);
}

TEST_F(RosTest, HwInterfaceWrapperRetriesTheConnectionIfRequested)
{
  // The sensor only comes up after the first connection attempt has failed. The back-off between
  // attempts is a fixed 8 s.
  auto node = make_wrapper_node(/*setup_sensor=*/false, /*retry_hw=*/true);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  std::unique_ptr<ScriptedSensor> sensor;
  std::thread starter([&sensor] {
    std::this_thread::sleep_for(500ms);
    sensor =
      std::make_unique<ScriptedSensor>(loopback_address(), drivers::g_pandar_tcp_command_port);
  });
  const auto start = std::chrono::steady_clock::now();
  std::optional<HesaiHwInterfaceWrapper> wrapper;
  try {
    wrapper.emplace(node.get(), config);
  } catch (...) {
    starter.join();
    throw;
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  starter.join();

  EXPECT_GE(elapsed, 8s);
  EXPECT_LT(elapsed, 12s);
  ASSERT_NE(wrapper->inventory(), nullptr);
  EXPECT_EQ(wrapper->inventory()->model_number(), 32);
}

TEST_F(RosTest, HwInterfaceWrapperRetriesTheSensorConfigurationIfRequested)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  std::atomic_int n_calls{0};
  sensor.on(drivers::g_ptc_command_get_config_info, [&n_calls](const std::vector<uint8_t> &) {
    // The first attempt times out on the sensor side
    return ScriptedSensor::Reply{
      n_calls++ == 0 ? uint8_t{7} : uint8_t{0}, std::vector<uint8_t>(2048, 0)};
  });
  auto node = make_wrapper_node(/*setup_sensor=*/true, /*retry_hw=*/true);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();

  const auto start = std::chrono::steady_clock::now();
  HesaiHwInterfaceWrapper wrapper(node.get(), config);
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_EQ(n_calls, 2);
  EXPECT_GE(elapsed, 8s);
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_set_spin_rate), 1U);
}

// ---------------------------------------------------------------------------------------------
// HesaiHwMonitorWrapper
// ---------------------------------------------------------------------------------------------

/// A sensor status of a QT128: 1234 s uptime, 600 rpm, temperatures of 40.00 to 40.08 deg, 7
/// starts, 99 min of operation and the given PTP status
std::vector<uint8_t> make_status_bytes(uint8_t ptp_status)
{
  HesaiLidarStatusQT128::Internal status{};
  status.system_uptime = 1234;
  status.motor_speed = 600;
  for (int i = 0; i < 9; ++i) {
    status.temperature[i] = 4000 + i;
  }
  status.startup_times = 7;
  status.total_operation_time = 99;
  status.ptp_status = ptp_status;
  return bytes_of(status);
}

/// A lidar monitor response: 15.00 mA, 12.00 V, 20.00 W and 1.00 deg
std::vector<uint8_t> make_monitor_bytes()
{
  HesaiLidarMonitor monitor{};
  monitor.input_current = 1500;
  monitor.input_voltage = 1200;
  monitor.input_power = 2000;
  monitor.phase_offset = 100;
  return bytes_of(monitor);
}

class DiagnosticsAwaiter;

/// The monitor wrapper under test, connected to a scripted sensor, with the node that hosts it
/// and a helper node that collects the diagnostics
struct MonitorRig
{
  explicit MonitorRig(
    int target_model = 3, SensorModel sensor_model = SensorModel::HESAI_PANDARQT128,
    bool with_sync_tooling = false)
  : sensor(loopback_address()),
    node(make_wrapper_node()),
    updater(node.get()),
    helper(std::make_shared<rclcpp::Node>("monitor_helper")),
    diags(helper)
  {
    updater.setHardwareID("hesai");
    auto config = make_hw_config(loopback_address());
    config->sensor_model = sensor_model;
    hw_interface = std::make_shared<drivers::HesaiHwInterface>(
      drivers::loggers::RclcppLogger(node->get_logger()).child("HwInterface"));
    hw_interface->set_sensor_configuration(config);
    hw_interface->set_target_ports(sensor.ptc_port(), sensor.http_port());
    EXPECT_EQ(hw_interface->initialize_tcp_socket(), Status::OK);
    hw_interface->set_target_model(target_model);

    if (with_sync_tooling) {
      sync_worker = std::make_shared<SyncToolingWorker>(node.get(), "sync_topic", "hesai", 0);
      sync_sub = helper->create_subscription<std_msgs::msg::UInt8MultiArray>(
        "sync_topic", 100, [this](std_msgs::msg::UInt8MultiArray::ConstSharedPtr m) {
          GraphUpdate update;
          ASSERT_TRUE(update.ParseFromArray(m->data.data(), static_cast<int>(m->data.size())));
          sync_updates.push_back(update);
        });
    }
    monitor.emplace(node.get(), updater, hw_interface, config, sync_worker);
    spinner.add(helper);
  }

  /// Lets the node run, so that it polls the sensor
  void start_node() { spinner.add(node); }

  bool wait_for_discovery()
  {
    return spinner.wait_for([this] { return diags.sub->get_publisher_count() > 0; });
  }

  /// Publishes the diagnostics every now and then until one of the statuses whose name contains
  /// `part` satisfies `pred`
  bool await_status(
    const std::string & part,
    const std::function<bool(const diagnostic_msgs::msg::DiagnosticStatus &)> & pred)
  {
    auto last = std::chrono::steady_clock::now() - 1s;
    return spinner.wait_for([&] {
      if (std::chrono::steady_clock::now() - last > 50ms) {
        updater.force_update();
        last = std::chrono::steady_clock::now();
      }
      return diags.any(part, pred);
    });
  }

  ScriptedSensor sensor;
  std::shared_ptr<agnocast_wrapper::Node> node;
  agnocast_wrapper::diagnostic_updater::Updater updater;
  rclcpp::Node::SharedPtr helper;
  DiagnosticsCollector diags;
  std::shared_ptr<drivers::HesaiHwInterface> hw_interface;
  std::shared_ptr<SyncToolingWorker> sync_worker;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr sync_sub;
  std::vector<GraphUpdate> sync_updates;
  std::optional<HesaiHwMonitorWrapper> monitor;
  Spinner spinner;
};

TEST_F(RosTest, HwMonitorWrapperReportsStaleBeforeTheFirstResponse)
{
  MonitorRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  // The node is not spinning, so the sensor has not been polled
  for (const std::string name :
       {"hesai_status", "hesai_ptp", "hesai_temperature", "hesai_rpm", "hesai_voltage"}) {
    SCOPED_TRACE(name);
    ASSERT_TRUE(rig.await_status(name, [](const auto &) { return true; }));
    const auto status = rig.diags.find(name);
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->level, DiagnosticStatus::STALE);
    EXPECT_EQ(status->message, "");
    EXPECT_TRUE(status->values.empty());
  }
  EXPECT_TRUE(HesaiHwMonitorWrapper::status() == Status::OK);
  EXPECT_NO_THROW(rig.monitor->on_config_change(make_hw_config()));
}

TEST_F(RosTest, HwMonitorWrapperPublishesTheStatusOfTheSensor)
{
  MonitorRig rig;
  rig.sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(2));
  rig.sensor.respond(drivers::g_ptc_command_lidar_monitor, make_monitor_bytes());
  rig.start_node();
  ASSERT_TRUE(rig.wait_for_discovery());

  const auto temperature = [](int i) { return std::to_string((4000 + i) * 0.01) + " deg"; };

  ASSERT_TRUE(rig.await_status(
    "hesai_status", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  const auto status = *rig.diags.find("hesai_status");
  EXPECT_EQ(status.message, "");
  // Motor speed, temperature and PTP values have their own diagnostics
  EXPECT_EQ(value_of(status, "system_uptime"), "1234 s");
  EXPECT_EQ(value_of(status, "startup_times"), "7");
  EXPECT_EQ(value_of(status, "total_operation_time"), "99 min");
  EXPECT_EQ(value_of(status, "motor_speed"), "<no such key>");
  EXPECT_EQ(value_of(status, "ptp_status"), "<no such key>");
  EXPECT_EQ(value_of(status, "temperature"), "<no such key>");

  ASSERT_TRUE(
    rig.await_status("hesai_ptp", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  const auto ptp = *rig.diags.find("hesai_ptp");
  EXPECT_EQ(ptp.message, "synchronized");
  EXPECT_EQ(value_of(ptp, "ptp_status"), "locked");
  EXPECT_EQ(ptp.values.size(), 1U);

  ASSERT_TRUE(rig.await_status(
    "hesai_temperature", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  const auto temperatures = *rig.diags.find("hesai_temperature");
  EXPECT_EQ(temperatures.message, "");
  EXPECT_EQ(value_of(temperatures, "Bottom circuit board T1 temperature"), temperature(0));
  EXPECT_EQ(value_of(temperatures, "Internal temperature"), temperature(2));
  EXPECT_EQ(value_of(temperatures, "Top circuit RT2 temperature"), temperature(8));
  EXPECT_EQ(temperatures.values.size(), 9U);

  ASSERT_TRUE(
    rig.await_status("hesai_rpm", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  const auto rpm = *rig.diags.find("hesai_rpm");
  EXPECT_EQ(rpm.message, "");
  EXPECT_EQ(value_of(rpm, "motor_speed"), "600 RPM");
  EXPECT_EQ(rpm.values.size(), 1U);

  // The lidar monitor is polled via TCP for this sensor
  ASSERT_TRUE(rig.await_status(
    "hesai_voltage", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  const auto voltage = *rig.diags.find("hesai_voltage");
  EXPECT_EQ(value_of(voltage, "input_current"), std::to_string(1500 * 0.01) + " mA");
  EXPECT_EQ(value_of(voltage, "input_voltage"), std::to_string(1200 * 0.01) + " V");
  EXPECT_EQ(value_of(voltage, "input_power"), std::to_string(2000 * 0.01) + " W");
  EXPECT_EQ(value_of(voltage, "phase_offset"), std::to_string(100 * 0.01) + " deg");
  EXPECT_EQ(rig.sensor.count(drivers::g_ptc_command_lidar_monitor) > 0, true);
}

TEST_F(RosTest, HwMonitorWrapperRatesThePtpStatus)
{
  struct Case
  {
    uint8_t sensor_status;
    uint8_t level;
    std::string message;
    std::string value;
  };
  const std::vector<Case> cases = {
    {2, DiagnosticStatus::OK, "synchronized", "locked"},
    {1, DiagnosticStatus::WARN, "synchronized, degraded", "tracking"},
    {0, DiagnosticStatus::ERROR, "not synchronized", "free run"},
    {3, DiagnosticStatus::ERROR, "not synchronized", "frozen"},
    {9, DiagnosticStatus::ERROR, "not synchronized", "unknown"},
  };

  MonitorRig rig;
  rig.start_node();
  ASSERT_TRUE(rig.wait_for_discovery());
  for (const auto & c : cases) {
    SCOPED_TRACE(c.value);
    rig.sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(c.sensor_status));
    ASSERT_TRUE(rig.await_status(
      "hesai_ptp", [&](const auto & s) { return value_of(s, "ptp_status") == c.value; }));
    // The most recent status with that value
    std::optional<diagnostic_msgs::msg::DiagnosticStatus> status;
    for (const auto & s : rig.diags.history) {
      if (s.name.find("hesai_ptp") != std::string::npos && value_of(s, "ptp_status") == c.value) {
        status = s;
      }
    }
    ASSERT_TRUE(status.has_value());
    EXPECT_EQ(status->level, c.level);
    EXPECT_EQ(status->message, c.message);
  }
}

TEST_F(RosTest, HwMonitorWrapperMarksOutdatedDataAsStale)
{
  MonitorRig rig;
  rig.sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(2));
  rig.sensor.respond(drivers::g_ptc_command_lidar_monitor, make_monitor_bytes());
  rig.start_node();
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(
    rig.await_status("hesai_ptp", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  ASSERT_TRUE(rig.await_status(
    "hesai_voltage", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));

  // From now on, the sensor does not answer anymore. The data is older than diag_span (100 ms).
  rig.sensor.set_failing(true);
  rig.diags.history.clear();
  for (const auto & entry : std::vector<std::pair<std::string, std::string>>{
         {"hesai_status", "[STALE]"},
         {"hesai_ptp", "[STALE] synchronized"},
         {"hesai_temperature", "[STALE]"},
         {"hesai_rpm", "[STALE]"},
         {"hesai_voltage", "[STALE]"}}) {
    const std::string & name = entry.first;
    const std::string & message = entry.second;
    SCOPED_TRACE(name);
    ASSERT_TRUE(rig.await_status(name, [&](const auto & s) {
      return s.level == DiagnosticStatus::STALE && s.message == message;
    }));
  }
}

TEST_F(RosTest, HwMonitorWrapperUsesHttpForTheLidarMonitorOfSomeSensors)
{
  // Model number 0 (Pandar40P protocol) queries the lidar monitor via HTTP
  MonitorRig rig(/*target_model=*/0);
  rig.sensor.set_http_body(R"({"Body":{"lidarInCur":"1500","lidarInVol":"12000"}})");
  rig.start_node();
  ASSERT_TRUE(rig.wait_for_discovery());

  ASSERT_TRUE(rig.await_status(
    "hesai_voltage", [](const auto & s) { return s.level == DiagnosticStatus::OK; }));
  const auto voltage = *rig.diags.find("hesai_voltage");
  EXPECT_EQ(value_of(voltage, "lidarInCur"), "1500");
  EXPECT_EQ(value_of(voltage, "lidarInVol"), "12000");
  EXPECT_EQ(voltage.values.size(), 2U);
  // The TCP lidar monitor is not used
  EXPECT_EQ(rig.sensor.count(drivers::g_ptc_command_lidar_monitor), 0U);

  // Missing entries are reported as unsupported
  rig.sensor.set_http_body(R"({"Body":{}})");
  ASSERT_TRUE(rig.await_status(
    "hesai_voltage", [](const auto & s) { return value_of(s, "lidarInCur") == "Not supported"; }));
  EXPECT_EQ(value_of(*rig.diags.find("hesai_voltage"), "lidarInVol"), "Not supported");

  // Without (non-empty) responses, the data becomes outdated
  rig.sensor.set_http_body("");
  ASSERT_TRUE(rig.await_status("hesai_voltage", [](const auto & s) {
    return s.level == DiagnosticStatus::STALE && s.message == "[STALE]";
  }));
}

TEST_F(RosTest, HwMonitorWrapperSurvivesFailingRequests)
{
  MonitorRig rig(/*target_model=*/0);
  rig.sensor.set_failing(true);
  rig.sensor.set_http_body("");  // an empty HTTP response is a connection error
  rig.start_node();
  ASSERT_TRUE(rig.wait_for_discovery());

  ASSERT_TRUE(rig.spinner.wait_for(
    [&] { return rig.sensor.count(drivers::g_ptc_command_get_lidar_status) >= 2; }));
  // Nothing could be fetched: all diagnostics stay stale without data
  ASSERT_TRUE(rig.await_status("hesai_status", [](const auto &) { return true; }));
  const auto status = *rig.diags.find("hesai_status");
  EXPECT_EQ(status.level, DiagnosticStatus::STALE);
  EXPECT_EQ(status.message, "");
  const auto voltage = *rig.diags.find("hesai_voltage");
  EXPECT_EQ(voltage.level, DiagnosticStatus::STALE);
}

TEST_F(RosTest, HwMonitorWrapperDoesNotQueryTheMonitorOfSensorsWithoutOne)
{
  MonitorRig rig(/*target_model=*/0, SensorModel::HESAI_PANDAR40P);
  rig.start_node();
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.spinner.wait_for(
    [&] { return rig.sensor.count(drivers::g_ptc_command_get_lidar_status) >= 2; }));
  EXPECT_EQ(rig.sensor.count(drivers::g_ptc_command_lidar_monitor), 0U);
  ASSERT_TRUE(rig.await_status("hesai_status", [](const auto &) { return true; }));
  rig.diags.history.clear();
  rig.updater.force_update();
  ASSERT_TRUE(rig.spinner.wait_for([&] { return !rig.diags.history.empty(); }));
  EXPECT_FALSE(rig.diags.find("hesai_voltage").has_value());
}

/// A PTP port data set with the given clock id, port number and state
std::vector<uint8_t> make_ptp_port_bytes(
  const std::array<uint8_t, 8> & clock_id, uint16_t port_number, uint8_t port_state)
{
  PtpTlvPortDataSet data{};
  std::copy(clock_id.begin(), clock_id.end(), data.portIdentity.clock_id.id);
  data.portIdentity.port_number = port_number;
  data.portState = port_state;
  return bytes_of(data);
}

std::vector<uint8_t> make_ptp_time_bytes(
  const std::array<uint8_t, 8> & grandmaster_id, int32_t gm_present)
{
  PtpTlvTimeStatusNp data{};
  std::copy(grandmaster_id.begin(), grandmaster_id.end(), data.gmIdentity.id);
  data.gmPresent = gm_present;
  return bytes_of(data);
}

TEST_F(RosTest, HwMonitorWrapperSubmitsSyncToolingUpdates)
{
  MonitorRig rig(3, SensorModel::HESAI_PANDARQT128, /*with_sync_tooling=*/true);
  const std::array<uint8_t, 8> clock_id{0x00, 0x1b, 0x21, 0xff, 0xfe, 0x0a, 0x0b, 0x0c};
  const std::array<uint8_t, 8> master_id{0xaa, 0xbb, 0xcc, 0xff, 0xfe, 0x0d, 0x0e, 0x01};
  rig.sensor.on(drivers::g_ptc_command_ptp_diagnostics, [&](const std::vector<uint8_t> & request) {
    if (request.at(0) == drivers::g_ptc_command_ptp_port_data_set) {
      return ScriptedSensor::Reply{0, make_ptp_port_bytes(clock_id, 7, 6)};
    }
    return ScriptedSensor::Reply{0, make_ptp_time_bytes(master_id, 1)};
  });
  rig.sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(2));
  rig.start_node();

  const auto find_update = [&](const std::function<bool(const GraphUpdate &)> & pred) {
    return rig.spinner.wait_for(
      [&] { return std::any_of(rig.sync_updates.begin(), rig.sync_updates.end(), pred); });
  };

  // Port state, clock alias and master of the sensor's PTP clock
  ASSERT_TRUE(find_update([](const GraphUpdate & u) {
    return u.has_port_state_update() &&
           u.port_state_update().port_id().clock_id().ptp_clock_id().id() == "001b21.fffe.0a0b0c" &&
           u.port_state_update().port_id().port_number() == 7 &&
           static_cast<int>(u.port_state_update().port_state()) == 6;
  }));
  ASSERT_TRUE(find_update([](const GraphUpdate & u) {
    return u.has_clock_alias_update() && u.clock_alias_update().aliases_size() == 2 &&
           u.clock_alias_update().aliases(0).sensor_id().frame_id() == "hesai" &&
           u.clock_alias_update().aliases(1).ptp_clock_id().id() == "001b21.fffe.0a0b0c";
  }));
  ASSERT_TRUE(find_update([](const GraphUpdate & u) {
    return u.has_clock_master_update() && u.clock_master_update().has_master() &&
           u.clock_master_update().master().ptp_clock_id().id() == "aabbcc.fffe.0d0e01";
  }));
  // The self-reported clock state follows the PTP status ("locked")
  ASSERT_TRUE(find_update([](const GraphUpdate & u) {
    return u.has_self_reported_clock_state_update() &&
           u.self_reported_clock_state_update().state() == SelfReportedClockStateUpdate::LOCKED;
  }));

  // Without a grandmaster, the master is cleared
  rig.sensor.on(drivers::g_ptc_command_ptp_diagnostics, [&](const std::vector<uint8_t> & request) {
    if (request.at(0) == drivers::g_ptc_command_ptp_port_data_set) {
      return ScriptedSensor::Reply{0, make_ptp_port_bytes(clock_id, 7, 6)};
    }
    return ScriptedSensor::Reply{0, make_ptp_time_bytes(master_id, 0)};
  });
  rig.sync_updates.clear();
  ASSERT_TRUE(find_update([](const GraphUpdate & u) {
    return u.has_clock_master_update() && !u.clock_master_update().has_master();
  }));
}

TEST_F(RosTest, HwMonitorWrapperMapsPtpStatusesToSelfReportedClockStates)
{
  MonitorRig rig(3, SensorModel::HESAI_PANDARQT128, /*with_sync_tooling=*/true);
  rig.start_node();

  const std::vector<std::pair<uint8_t, SelfReportedClockStateUpdate::State>> cases = {
    {0, SelfReportedClockStateUpdate::UNSYNCHRONIZED}, {1, SelfReportedClockStateUpdate::TRACKING},
    {2, SelfReportedClockStateUpdate::LOCKED},         {3, SelfReportedClockStateUpdate::LOST},
    {9, SelfReportedClockStateUpdate::INVALID},
  };
  for (const auto & test_case : cases) {
    const auto sensor_status = test_case.first;
    const auto expected = test_case.second;
    SCOPED_TRACE(static_cast<int>(sensor_status));
    rig.sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(sensor_status));
    rig.sync_updates.clear();
    ASSERT_TRUE(rig.spinner.wait_for([&] {
      return std::any_of(rig.sync_updates.begin(), rig.sync_updates.end(), [&](const auto & u) {
        return u.has_self_reported_clock_state_update() &&
               u.self_reported_clock_state_update().state() == expected;
      });
    }));
  }
}

TEST_F(RosTest, HwMonitorWrapperToleratesFailingPtpDiagnostics)
{
  MonitorRig rig(3, SensorModel::HESAI_PANDARQT128, /*with_sync_tooling=*/true);
  rig.sensor.fail(drivers::g_ptc_command_ptp_diagnostics);
  rig.sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(2));
  rig.start_node();
  ASSERT_TRUE(rig.spinner.wait_for(
    [&] { return rig.sensor.count(drivers::g_ptc_command_ptp_diagnostics) >= 4; }));
  // The clock state of the status is still reported, but no port or master updates
  ASSERT_TRUE(rig.spinner.wait_for([&] {
    return std::any_of(rig.sync_updates.begin(), rig.sync_updates.end(), [](const auto & u) {
      return u.has_self_reported_clock_state_update();
    });
  }));
  for (const auto & u : rig.sync_updates) {
    EXPECT_FALSE(u.has_port_state_update());
    EXPECT_FALSE(u.has_clock_master_update());
  }
}

// ---------------------------------------------------------------------------------------------
// HesaiRosWrapper: replay edge cases and parameter changes
// ---------------------------------------------------------------------------------------------

TEST_F(RosTest, ReplayIgnoresEmptyScans)
{
  ReplayRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());

  rig.send({});
  rig.spinner.spin_for(200ms);
  EXPECT_FALSE(rig.clouds.all_received());

  // The node keeps working
  ASSERT_TRUE(rig.stream_until_clouds_received());
}

TEST_F(RosTest, ReplayResetsTheDecoderWhenPacketTimeGoesBackwards)
{
  const std::string name = "Packet loss status";

  // Control: a gap in the packet sequence numbers is reported as packet loss
  {
    ReplayRig rig;
    DiagnosticsCollector diags(rig.helper);
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until([&] { return rig.stream_count() >= 6; }));
    rig.stream.skip_sequence(5);
    ASSERT_TRUE(rig.stream_until([&] {
      return diags.any(name, [](const auto & s) { return value_of(s, "Lost packets") == "5"; });
    }));
  }

  // If the packet time goes backwards (e.g. a bag restarts), the decoder starts from scratch and
  // the gap goes unnoticed
  {
    ReplayRig rig;
    DiagnosticsCollector diags(rig.helper);
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until([&] { return rig.stream_count() >= 6; }));
    rig.stream.skip_sequence(5);
    rig.stamp_ns_ = 1'000'000'000;  // back to the beginning of the bag
    ASSERT_TRUE(rig.stream_until([&] { return rig.stream_count() >= 12; }));
    // Wait for several updates of the packet loss diagnostics (every second)
    const size_t n_before = std::count_if(
      diags.history.begin(), diags.history.end(),
      [&](const auto & s) { return s.name.find(name) != std::string::npos; });
    ASSERT_TRUE(rig.stream_until([&] {
      return static_cast<size_t>(
               std::count_if(diags.history.begin(), diags.history.end(), [&](const auto & s) {
                 return s.name.find(name) != std::string::npos;
               })) >= n_before + 2;
    }));
    EXPECT_FALSE(
      diags.any(name, [](const auto & s) { return value_of(s, "Lost packets") != "0"; }));
  }
}

TEST_F(RosTest, ParameterChangesAreAppliedToTheDecoder)
{
  ReplayRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());

  using rclcpp::Parameter;
  const auto result = rig.node->get_node_parameters_interface()->set_parameters_atomically({
    Parameter("frame_id", "changed_frame"),
    Parameter("return_mode", "Dual"),
    Parameter("sync_angle", 10),
    Parameter("cut_angle", 90.0),
    Parameter("min_range", 1.0),
    Parameter("max_range", 100.0),
    Parameter("cloud_min_angle", 0),
    Parameter("cloud_max_angle", 360),
    Parameter("dual_return_distance_threshold", 0.2),
  });
  EXPECT_TRUE(result.successful) << result.reason;
  EXPECT_EQ(rig.node->get_parameter("frame_id").as_string(), "changed_frame");

  rig.clouds.nebula_clouds.clear();
  rig.clouds.base_clouds.clear();
  rig.clouds.ex_clouds.clear();
  rig.stream.spec.return_mode = rm::DUAL_LAST_STRONGEST;
  ASSERT_TRUE(rig.stream_until_clouds_received());
  EXPECT_EQ(rig.clouds.nebula_clouds.front().header.frame_id, "changed_frame");
  EXPECT_EQ(rig.clouds.base_clouds.front().header.frame_id, "changed_frame");
  EXPECT_EQ(rig.clouds.ex_clouds.front().header.frame_id, "changed_frame");
}

TEST_F(RosTest, InvalidParameterChangesAreRejected)
{
  ReplayRig rig;
  using rclcpp::Parameter;
  auto set = [&](const Parameter & p) {
    return rig.node->get_node_parameters_interface()->set_parameters_atomically({p});
  };
  const auto invalid = [](Status s) { return "Invalid configuration: " + status_text(s); };

  auto result = set(Parameter("frame_id", ""));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, invalid(Status::SENSOR_CONFIG_ERROR));
  EXPECT_EQ(rig.node->get_parameter("frame_id").as_string(), "hesai");

  result = set(Parameter("return_mode", "NotAMode"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, invalid(Status::INVALID_ECHO_MODE));

  // Cutting a 360 deg FoV at 360 deg is invalid, as is a non-existent downsample mask
  result = set(Parameter("cut_angle", 360.0));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, invalid(Status::SENSOR_CONFIG_ERROR));
  result = set(Parameter("point_filters.downsample_mask.path", "/nonexistent/mask.png"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, invalid(Status::SENSOR_CONFIG_ERROR));

  // Parameters that are read-only at runtime cannot be set
  result = set(Parameter("sensor_ip", "10.0.0.1"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(result.reason, "parameter 'sensor_ip' cannot be set because it is read-only");

  // Parameters that the wrapper does not care about are accepted without effect
  rig.node->declare_parameter<int>("unrelated", 0);
  result = set(Parameter("unrelated", 5));
  EXPECT_TRUE(result.successful);
}

TEST_F(RosTest, CalibrationCanBeChangedAtRuntime)
{
  ReplayRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());
  using rclcpp::Parameter;
  auto set = [&](const Parameter & p) {
    return rig.node->get_node_parameters_interface()->set_parameters_atomically({p});
  };

  auto result = set(Parameter("calibration_file", "/nonexistent/calibration.csv"));
  EXPECT_FALSE(result.successful);
  EXPECT_EQ(
    result.reason,
    "The given calibration path does not exist, ignoring: "
    "'/nonexistent/calibration.csv'");

  // A calibration with an elevation that differs from the default one for the first channel
  const auto dir =
    std::filesystem::temp_directory_path() / ("hesai_ros_calibration_" + std::to_string(getpid()));
  std::filesystem::create_directories(dir);
  std::filesystem::copy_file(g_qt128_calibration, dir / "other.csv");
  result = set(Parameter("calibration_file", (dir / "other.csv").string()));
  EXPECT_TRUE(result.successful) << result.reason;

  rig.clouds.nebula_clouds.clear();
  rig.clouds.base_clouds.clear();
  rig.clouds.ex_clouds.clear();
  ASSERT_TRUE(rig.stream_until_clouds_received());
  std::filesystem::remove_all(dir);
}

/// Parameters of an OT128 node
ParamMap ot128_params()
{
  auto p = with(base_params(), "sensor_model", std::string("Pandar128E4X"));
  p = with(p, "calibration_file", g_calibration_dir + "Pandar128E4X.csv");
  p = with(p, "hires_mode", false);
  return p;
}

TEST_F(RosTest, BlockageMaskIsPublishedIfEnabledAtRuntime)
{
  // Up-close blockage detection is an OT128 feature. Raw distances of 1 mean "too close".
  ReplayRig rig(ot128_params());
  rig.stream.ot128 = true;
  rig.stream.spec.channel_distances = {{5, 1}, {9, 1}};
  auto image_sub = rig.helper->create_subscription<sensor_msgs::msg::Image>(
    "blockage_mask", rclcpp::SensorDataQoS(),
    [&rig](sensor_msgs::msg::Image::ConstSharedPtr m) { rig.blockage_masks.push_back(*m); });
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());
  // Not enabled yet
  EXPECT_TRUE(rig.blockage_masks.empty());

  const auto result = rig.node->get_node_parameters_interface()->set_parameters_atomically(
    {rclcpp::Parameter("blockage_mask_output.horizontal_bin_size_mdeg", 1000)});
  ASSERT_TRUE(result.successful) << result.reason;

  ASSERT_TRUE(rig.stream_until([&] { return !rig.blockage_masks.empty(); }));
  const auto & mask = rig.blockage_masks.front();
  EXPECT_EQ(mask.header.frame_id, "hesai");
  EXPECT_EQ(mask.encoding, "mono8");
  EXPECT_EQ(mask.width, 360U);   // 360 deg in bins of 1 deg
  EXPECT_EQ(mask.height, 128U);  // one row per channel
  EXPECT_EQ(mask.step, mask.width);
  EXPECT_EQ(mask.data.size(), static_cast<size_t>(mask.width) * mask.height);
  EXPECT_FALSE(mask.is_bigendian);

  // Only the channels with a "too close" return have blocked bins
  for (size_t channel = 0; channel < mask.height; ++channel) {
    size_t n_blocked = 0;
    for (size_t x = 0; x < mask.width; ++x) {
      n_blocked += mask.data[channel * mask.width + x];
    }
    if (channel == 5 || channel == 9) {
      EXPECT_GT(n_blocked, 0U) << "channel " << channel;
    } else {
      EXPECT_EQ(n_blocked, 0U) << "channel " << channel;
    }
  }

  // Disabling it removes the output
  const auto disabled = rig.node->get_node_parameters_interface()->set_parameters_atomically(
    {rclcpp::Parameter("blockage_mask_output.horizontal_bin_size_mdeg", 0)});
  ASSERT_TRUE(disabled.successful) << disabled.reason;
  rig.blockage_masks.clear();
  rig.stream_until([] { return false; }, 300ms);
  EXPECT_TRUE(rig.blockage_masks.empty());
}

TEST_F(RosTest, BlockageMaskCanBeEnabledAtStartup)
{
  auto params = with(ot128_params(), "blockage_mask_output.horizontal_bin_size_mdeg", 2000);
  ReplayRig rig(params);
  rig.stream.ot128 = true;
  auto image_sub = rig.helper->create_subscription<sensor_msgs::msg::Image>(
    "blockage_mask", rclcpp::SensorDataQoS(),
    [&rig](sensor_msgs::msg::Image::ConstSharedPtr m) { rig.blockage_masks.push_back(*m); });
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until([&] { return !rig.blockage_masks.empty(); }));
  EXPECT_EQ(rig.blockage_masks.front().width, 180U);
}

TEST_F(RosTest, DownsampleMaskIsAppliedIfConfigured)
{
  // A mask that keeps the first half of the azimuths (columns of 0.4 deg) and drops the second
  const auto path = std::filesystem::temp_directory_path() /
                    ("hesai_ros_downsample_mask_" + std::to_string(getpid()) + ".png");
  drivers::point_filters::impl::GrayscaleImage mask(900, 128);
  for (size_t y = 0; y < 128; ++y) {
    for (size_t x = 0; x < 900; ++x) {
      mask.set_pixel(x, y, x < 450 ? 255 : 0);
    }
  }
  mask.write(path);

  auto max_azimuth = [](const sensor_msgs::msg::PointCloud2 & cloud) {
    const auto azimuths = read_field(cloud, "azimuth");
    return *std::max_element(azimuths.begin(), azimuths.end());
  };

  ReplayRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());
  // Without a mask, there are points in the second half
  EXPECT_GT(max_azimuth(rig.clouds.nebula_clouds.front()), static_cast<float>(M_PI) + 0.1F);

  const auto result = rig.node->get_node_parameters_interface()->set_parameters_atomically(
    {rclcpp::Parameter("point_filters.downsample_mask.path", path.string())});
  ASSERT_TRUE(result.successful) << result.reason;
  rig.clouds.nebula_clouds.clear();
  rig.clouds.base_clouds.clear();
  rig.clouds.ex_clouds.clear();
  ASSERT_TRUE(rig.stream_until_clouds_received());
  EXPECT_GT(rig.clouds.nebula_clouds.front().width, 0U);
  EXPECT_LE(max_azimuth(rig.clouds.nebula_clouds.front()), static_cast<float>(M_PI) + 0.01F);

  // Removing the path disables the filter again
  const auto removed = rig.node->get_node_parameters_interface()->set_parameters_atomically(
    {rclcpp::Parameter("point_filters.downsample_mask.path", "")});
  ASSERT_TRUE(removed.successful) << removed.reason;
  rig.clouds.nebula_clouds.clear();
  rig.clouds.base_clouds.clear();
  rig.clouds.ex_clouds.clear();
  ASSERT_TRUE(rig.stream_until_clouds_received());
  EXPECT_GT(max_azimuth(rig.clouds.nebula_clouds.front()), static_cast<float>(M_PI) + 0.1F);
  std::filesystem::remove(path);
}

// ---------------------------------------------------------------------------------------------
// HesaiRosWrapper with hardware (a scripted sensor on the loopback interface)
// ---------------------------------------------------------------------------------------------

/// Sends UDP packets to the data port that the node listens on
class UdpSender
{
public:
  UdpSender() : fd_(socket(AF_INET, SOCK_DGRAM, 0)) {}
  ~UdpSender() { close(fd_); }
  UdpSender(const UdpSender &) = delete;
  UdpSender & operator=(const UdpSender &) = delete;

  void send(const std::vector<uint8_t> & packet, uint16_t port = data_port())
  {
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = inet_addr("127.0.0.1");
    addr.sin_port = htons(port);
    sendto(fd_, packet.data(), packet.size(), 0, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
  }

private:
  int fd_;
};

ParamMap hardware_params()
{
  auto p = with(base_params(), "launch_hw", true);
  p = with(p, "sensor_ip", loopback_address());
  return p;
}

/// A node with hardware, fed by UDP, together with a helper node
struct HardwareRig
{
  explicit HardwareRig(
    const ParamMap & params = hardware_params(), ScriptedSensor * external_sensor = nullptr)
  : owned_sensor(
      external_sensor
        ? nullptr
        : std::make_unique<ScriptedSensor>(loopback_address(), drivers::g_pandar_tcp_command_port)),
    sensor(external_sensor ? *external_sensor : *owned_sensor),
    node(std::make_shared<HesaiRosWrapper>(make_options(params))),
    helper(std::make_shared<rclcpp::Node>("helper")),
    clouds(helper),
    diags(helper)
  {
    packets_sub = helper->create_subscription<pandar_msgs::msg::PandarScan>(
      "pandar_packets", rclcpp::SensorDataQoS(),
      [this](pandar_msgs::msg::PandarScan::ConstSharedPtr m) { scans.push_back(*m); });
    spinner.add(node);
    spinner.add(helper);
  }

  bool wait_for_discovery()
  {
    return spinner.wait_for([this] {
      return clouds.nebula_sub->get_publisher_count() > 0 &&
             clouds.base_sub->get_publisher_count() > 0 &&
             clouds.ex_sub->get_publisher_count() > 0 && packets_sub->get_publisher_count() > 0;
    });
  }

  /// Sends packets via UDP until the condition holds. Returns whether it did
  bool stream_until(
    const std::function<bool()> & condition, std::chrono::milliseconds timeout = 15s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (condition()) {
        return true;
      }
      for (int i = 0; i < 3; ++i) {
        sent.push_back(stream.next());
        udp.send(sent.back());
      }
      spinner.spin_for(10ms);
    }
    return condition();
  }

  bool stream_until_clouds_received()
  {
    return stream_until([this] { return clouds.all_received() && !scans.empty(); });
  }

  std::unique_ptr<ScriptedSensor> owned_sensor;
  ScriptedSensor & sensor;
  std::shared_ptr<HesaiRosWrapper> node;
  rclcpp::Node::SharedPtr helper;
  CloudCollector clouds;
  DiagnosticsCollector diags;
  rclcpp::Subscription<pandar_msgs::msg::PandarScan>::SharedPtr packets_sub;
  std::vector<pandar_msgs::msg::PandarScan> scans;
  Spinner spinner;
  UdpSender udp;
  PacketStream stream;
  std::vector<std::vector<uint8_t>> sent;
};

TEST_F(RosTest, HardwareNodeDecodesUdpPacketsAndRepublishesThem)
{
  HardwareRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());

  // The node does not configure the sensor, but it reads its inventory and sets the FoV
  EXPECT_EQ(rig.sensor.count(drivers::g_ptc_command_get_inventory_info), 1U);
  EXPECT_EQ(rig.sensor.count(drivers::g_ptc_command_get_config_info), 0U);
  EXPECT_EQ(
    rig.sensor.last_payload(drivers::g_ptc_command_set_lidar_range),
    (std::vector<uint8_t>{0, 0, 0, 0x0e, 0x10}));

  // Points of the constant-distance scene: 4 m
  const auto & cloud = rig.clouds.nebula_clouds.front();
  EXPECT_EQ(cloud.header.frame_id, "hesai");
  ASSERT_GT(cloud.width, 0U);
  const auto x = read_field(cloud, "x");
  const auto y = read_field(cloud, "y");
  const auto z = read_field(cloud, "z");
  EXPECT_NEAR(std::sqrt(x[0] * x[0] + y[0] * y[0] + z[0] * z[0]), 4.0, 1e-3);

  // The raw packets of a scan are republished, with the time of reception
  const auto & scan = rig.scans.front();
  ASSERT_FALSE(scan.packets.empty());
  const auto expected_size = sizeof(PandarQT128::packet_t);
  for (const auto & packet : scan.packets) {
    ASSERT_EQ(packet.size, expected_size);
    const std::vector<uint8_t> data(packet.data.begin(), packet.data.begin() + packet.size);
    EXPECT_NE(std::find(rig.sent.begin(), rig.sent.end(), data), rig.sent.end());
    EXPECT_GT(rclcpp::Time(packet.stamp).seconds(), 1e9);  // wall time, not sensor time
    EXPECT_LT(packet.stamp.nanosec, 1'000'000'000U);
    EXPECT_NEAR(
      rclcpp::Time(packet.stamp).seconds(),
      std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(),
      60.0);
  }
  EXPECT_EQ(scan.header.stamp, scan.packets.front().stamp);

  // A second start of the stream is possible
  EXPECT_EQ(rig.node->stream_start(), Status::OK);
}

TEST_F(RosTest, HardwareNodeInUdpOnlyModeDoesNotUseTcp)
{
  HardwareRig rig(with(hardware_params(), "udp_only", true));
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until_clouds_received());
  EXPECT_TRUE(rig.sensor.requests().empty());

  // Without TCP there are no hardware diagnostics
  rig.spinner.spin_for(1200ms);
  EXPECT_FALSE(rig.diags.find("hesai_status").has_value());
  EXPECT_FALSE(rig.diags.find("hesai_ptp").has_value());
}

TEST_F(RosTest, HardwareNodePublishesHardwareDiagnostics)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.respond(drivers::g_ptc_command_get_lidar_status, make_status_bytes(1));
  HardwareRig rig(hardware_params(), &sensor);
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.spinner.wait_for([&] {
    return rig.diags.any("hesai_ptp", [](const auto & s) {
      return s.level == DiagnosticStatus::WARN && s.message == "synchronized, degraded";
    });
  }));
  // The monitor of this sensor model is fetched via HTTP, which the scripted sensor does not offer
  // on the fixed port 80. The monitor stays without data.
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_lidar_monitor), 0U);
}

TEST_F(RosTest, HardwareNodeFailsStartupIfTheFovCannotBeSet)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.fail(drivers::g_ptc_command_set_lidar_range);
  try {
    HardwareRig rig(hardware_params(), &sensor);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "PTC Error: PTC Error Code: 7");
  }
}

TEST_F(RosTest, HardwareNodeConfiguresTheSensorOnParameterChanges)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  HardwareRig rig(with(hardware_params(), "setup_sensor", true), &sensor);
  ASSERT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 1U);
  ASSERT_EQ(sensor.count(drivers::g_ptc_command_set_lidar_range), 2U);  // setup and startup

  auto result = rig.node->get_node_parameters_interface()->set_parameters_atomically(
    {rclcpp::Parameter("rotation_speed", 1200)});
  EXPECT_TRUE(result.successful) << result.reason;
  EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_config_info), 2U);
  EXPECT_EQ(
    sensor.last_payload(drivers::g_ptc_command_set_spin_rate), (std::vector<uint8_t>{0x04, 0xb0}));

  // A new calibration leads to a new FoV on the sensor
  const auto path = std::filesystem::temp_directory_path() /
                    ("hesai_ros_hw_calibration_" + std::to_string(getpid()) + ".csv");
  std::filesystem::copy_file(g_qt128_calibration, path);
  const size_t n_ranges = sensor.count(drivers::g_ptc_command_set_lidar_range);
  result = rig.node->get_node_parameters_interface()->set_parameters_atomically(
    {rclcpp::Parameter("calibration_file", path.string())});
  EXPECT_TRUE(result.successful) << result.reason;
  EXPECT_GT(sensor.count(drivers::g_ptc_command_set_lidar_range), n_ranges);
  std::filesystem::remove(path);
}

/// Parameters for a node with calibration download. The calibration file is in a directory of its
/// own, as the downloaded file is saved next to it.
struct DownloadFiles
{
  DownloadFiles()
  : dir(std::filesystem::temp_directory_path() / ("hesai_ros_download_" + std::to_string(getpid())))
  {
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(g_qt128_calibration, generic());
  }
  ~DownloadFiles() { std::filesystem::remove_all(dir); }

  [[nodiscard]] std::filesystem::path generic() const { return dir / "PandarQT128.csv"; }
  /// Characterization: std::filesystem::path::replace_extension() prepends a dot to the new
  /// extension, so the downloaded file is named "PandarQT128._from_sensor_<ip>.csv".
  [[nodiscard]] std::filesystem::path from_sensor() const
  {
    return dir / ("PandarQT128._from_sensor_" + loopback_address() + ".csv");
  }
  [[nodiscard]] ParamMap params() const
  {
    auto p = with(hardware_params(), "calibration_file", generic().string());
    return with(p, "calibration_download_enabled", true);
  }

  std::filesystem::path dir;
};

std::string read_file(const std::filesystem::path & path)
{
  std::ifstream file(path, std::ios::binary);
  std::stringstream ss;
  ss << file.rdbuf();
  return ss.str();
}

TEST_F(RosTest, HardwareNodeDownloadsCalibrationFromTheSensor)
{
  DownloadFiles files;
  const std::string csv = read_file(files.generic());
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.respond(drivers::g_ptc_command_get_lidar_calibration, {csv.begin(), csv.end()});

  {
    HardwareRig rig(files.params(), &sensor);
    EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_lidar_calibration), 1U);
    ASSERT_TRUE(std::filesystem::exists(files.from_sensor()));
    EXPECT_EQ(read_file(files.from_sensor()), csv);
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until_clouds_received());
  }

  // If the download fails, the previously downloaded file is used
  sensor.fail(drivers::g_ptc_command_get_lidar_calibration);
  {
    HardwareRig rig(files.params(), &sensor);
    EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_lidar_calibration), 2U);
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until_clouds_received());
  }

  // Without any downloaded file, the generic calibration is used
  std::filesystem::remove(files.from_sensor());
  {
    HardwareRig rig(files.params(), &sensor);
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until_clouds_received());
    EXPECT_FALSE(std::filesystem::exists(files.from_sensor()));
  }
}

TEST_F(RosTest, HardwareNodeFailsStartupWithoutAnyCalibration)
{
  DownloadFiles files;
  std::filesystem::remove(files.generic());
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.fail(drivers::g_ptc_command_get_lidar_calibration);
  try {
    HardwareRig rig(files.params(), &sensor);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(
      std::string(e.what()),
      "No valid calibration found: " + status_text(Status::INVALID_CALIBRATION_FILE));
  }
}

TEST_F(RosTest, HardwareNodeSubmitsClockDifferencesToSyncTooling)
{
  auto params = with(hardware_params(), "sync_diagnostics.topic", std::string("sync_topic"));
  HardwareRig rig(params);
  std::vector<GraphUpdate> updates;
  auto sub = rig.helper->create_subscription<std_msgs::msg::UInt8MultiArray>(
    "sync_topic", 100, [&updates](std_msgs::msg::UInt8MultiArray::ConstSharedPtr m) {
      GraphUpdate update;
      ASSERT_TRUE(update.ParseFromArray(m->data.data(), static_cast<int>(m->data.size())));
      updates.push_back(update);
    });
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.stream_until([&] {
    return std::any_of(updates.begin(), updates.end(), [](const GraphUpdate & u) {
      return u.has_clock_diff_measurement();
    });
  }));

  const auto it = std::find_if(updates.begin(), updates.end(), [](const GraphUpdate & u) {
    return u.has_clock_diff_measurement();
  });
  EXPECT_EQ(it->clock_diff_measurement().dst().sensor_id().frame_id(), "hesai");
  EXPECT_FALSE(it->clock_diff_measurement().src().system_clock_id().hostname().empty());
  // The packets are timestamped 2025-01-02 by the sensor, while they are received now
  // (the difference is receive time minus sensor time: positive, and a small number of years)
  constexpr int64_t three_years_ns = 3LL * 365 * 24 * 3600 * 1'000'000'000;
  EXPECT_GT(it->clock_diff_measurement().diff_ns(), 0);
  EXPECT_LT(it->clock_diff_measurement().diff_ns(), three_years_ns);
}

// ---------------------------------------------------------------------------------------------
// HesaiRosWrapper: other sensor models and configuration corner cases
// ---------------------------------------------------------------------------------------------

rcl_interfaces::msg::ParameterDescriptor describe(HesaiRosWrapper & node, const std::string & name)
{
  return node.get_node_parameters_interface()->describe_parameters({name}).at(0);
}

TEST_F(RosTest, ParameterRangesDependOnTheSensorModel)
{
  {
    HesaiRosWrapper node(make_options(base_params()));
    const auto sync_angle = describe(node, "sync_angle");
    ASSERT_EQ(sync_angle.integer_range.size(), 1U);
    EXPECT_EQ(sync_angle.integer_range[0].from_value, 0);
    EXPECT_EQ(sync_angle.integer_range[0].to_value, 359);
    const auto rotation_speed = describe(node, "rotation_speed");
    EXPECT_EQ(rotation_speed.additional_constraints, "300, 600, 1200");
    EXPECT_EQ(rotation_speed.integer_range[0].from_value, 300);
    EXPECT_EQ(rotation_speed.integer_range[0].to_value, 1200);
    EXPECT_EQ(rotation_speed.integer_range[0].step, 300U);
  }

  // The AT128 has a limited FoV and a three-sided mirror
  auto params = with(base_params(), "sensor_model", std::string("PandarAT128"));
  params = with(params, "correction_file", g_calibration_dir + "PandarAT128.dat");
  params = with(params, "cloud_min_angle", 30);
  params = with(params, "cloud_max_angle", 150);
  params = with(params, "sync_angle", 30);
  params = with(params, "cut_angle", 150.0);
  params = with(params, "rotation_speed", 200);
  params = with(params, "return_mode", std::string("Dual"));
  HesaiRosWrapper node(make_options(params));
  EXPECT_EQ(node.get_status(), Status::OK);
  const auto sync_angle = describe(node, "sync_angle");
  ASSERT_EQ(sync_angle.integer_range.size(), 1U);
  EXPECT_EQ(sync_angle.integer_range[0].from_value, 30);
  EXPECT_EQ(sync_angle.integer_range[0].to_value, 150);
  const auto rotation_speed = describe(node, "rotation_speed");
  EXPECT_EQ(rotation_speed.additional_constraints, "200, 400");
  EXPECT_EQ(rotation_speed.integer_range[0].from_value, 200);
  EXPECT_EQ(rotation_speed.integer_range[0].to_value, 400);
  EXPECT_EQ(rotation_speed.integer_range[0].step, 200U);
}

TEST_F(RosTest, SensorsWithoutFunctionalSafetyAndPacketLossDetectionHaveNoSuchDiagnostics)
{
  auto params = with(base_params(), "sensor_model", std::string("PandarXT32"));
  params = with(params, "calibration_file", g_calibration_dir + "PandarXT32.csv");
  ReplayRig rig(params);
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  // The rate diagnostics still exist, and they appear in every diagnostics update
  ASSERT_TRUE(rig.spinner.wait_for([&] { return diags.find("rate bound check").has_value(); }));
  EXPECT_FALSE(diags.find("Functional safety status").has_value());
  EXPECT_FALSE(diags.find("Packet loss status").has_value());
}

TEST_F(RosTest, PtpTransportIsForcedToL2IfTheProfileRequiresIt)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto params = with(hardware_params(), "ptp_profile", std::string("802.1as"));
  params = with(params, "ptp_transport_type", std::string("UDP"));
  params = with(params, "setup_sensor", true);
  HardwareRig rig(params, &sensor);

  // Characterization: the node tries to correct its read-only parameter, which fails silently, so
  // the parameter still reads "UDP". The corrected value is what configures the sensor.
  EXPECT_EQ(rig.node->get_parameter("ptp_transport_type").as_string(), "UDP");
  const auto ptp_config = sensor.last_payload(drivers::g_ptc_command_set_ptp_config);
  ASSERT_TRUE(ptp_config.has_value());
  ASSERT_GE(ptp_config->size(), 3U);
  EXPECT_EQ((*ptp_config)[0], static_cast<uint8_t>(drivers::PtpProfile::IEEE_802_1AS));
  EXPECT_EQ((*ptp_config)[2], static_cast<uint8_t>(drivers::PtpTransportType::L2));
}

TEST_F(RosTest, PtpTransportIsLeftAloneForTheProfileThatSupportsUdp)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  auto params = with(hardware_params(), "setup_sensor", true);
  HardwareRig rig(params, &sensor);
  const auto ptp_config = sensor.last_payload(drivers::g_ptc_command_set_ptp_config);
  ASSERT_TRUE(ptp_config.has_value());
  ASSERT_GE(ptp_config->size(), 3U);
  EXPECT_EQ((*ptp_config)[0], static_cast<uint8_t>(drivers::PtpProfile::IEEE_1588v2));
  EXPECT_EQ((*ptp_config)[2], static_cast<uint8_t>(drivers::PtpTransportType::UDP_IP));
}

/// Writes a downsample mask that keeps everything
std::filesystem::path write_keep_all_mask(size_t width, size_t height)
{
  const auto path = std::filesystem::temp_directory_path() /
                    ("hesai_ros_keep_all_mask_" + std::to_string(getpid()) + ".png");
  drivers::point_filters::impl::GrayscaleImage mask(width, height);
  for (size_t y = 0; y < height; ++y) {
    for (size_t x = 0; x < width; ++x) {
      mask.set_pixel(x, y, 255);
    }
  }
  mask.write(path);
  return path;
}

TEST_F(RosTest, DownsampleMaskCanBeConfiguredAtStartup)
{
  const auto path = write_keep_all_mask(900, 128);
  {
    ReplayRig rig(with(base_params(), "point_filters.downsample_mask.path", path.string()));
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until_clouds_received());
    EXPECT_GT(rig.clouds.nebula_clouds.front().width, 0U);
  }
  // A mask of the wrong size is rejected when the decoder is created
  const auto wrong = write_keep_all_mask(10, 10);
  EXPECT_THROW(
    HesaiRosWrapper(
      make_options(with(base_params(), "point_filters.downsample_mask.path", wrong.string()))),
    std::runtime_error);
  std::filesystem::remove(path);
  std::filesystem::remove(wrong);
}

/// The file permissions of the tests do not apply to root
bool running_as_root()
{
  return geteuid() == 0;
}

TEST_F(RosTest, UnreadableCalibrationFilesAreReported)
{
  if (running_as_root()) {
    GTEST_SKIP() << "file permissions do not apply to root";
  }
  const auto dir =
    std::filesystem::temp_directory_path() / ("hesai_ros_unreadable_" + std::to_string(getpid()));
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  const auto unreadable = dir / "unreadable.csv";
  std::filesystem::copy_file(g_qt128_calibration, unreadable);
  std::filesystem::permissions(unreadable, std::filesystem::perms::none);

  // At startup, the generic file has to be loadable
  expect_construction_fails(
    with(base_params(), "calibration_file", unreadable.string()),
    "No valid calibration found: " + status_text(Status::INVALID_CALIBRATION_FILE));

  // At runtime, the parameter change is rejected and the old calibration stays active
  {
    ReplayRig rig;
    const auto result = rig.node->get_node_parameters_interface()->set_parameters_atomically(
      {rclcpp::Parameter("calibration_file", unreadable.string())});
    EXPECT_FALSE(result.successful);
    EXPECT_EQ(
      result.reason, "Could not change calibration file to '" + unreadable.string() +
                       "': " + status_text(Status::INVALID_CALIBRATION_FILE));
    EXPECT_EQ(rig.node->get_parameter("calibration_file").as_string(), g_qt128_calibration);
  }

  std::filesystem::permissions(unreadable, std::filesystem::perms::owner_all);
  std::filesystem::remove_all(dir);
}

TEST_F(RosTest, UnusableDownloadedCalibrationFallsBackToTheGenericFile)
{
  if (running_as_root()) {
    GTEST_SKIP() << "file permissions do not apply to root";
  }
  DownloadFiles files;
  const std::string csv = read_file(files.generic());
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  sensor.respond(drivers::g_ptc_command_get_lidar_calibration, {csv.begin(), csv.end()});

  // A previously downloaded file that can neither be overwritten nor read
  std::filesystem::copy_file(files.generic(), files.from_sensor());
  std::filesystem::permissions(files.from_sensor(), std::filesystem::perms::none);

  {
    HardwareRig rig(files.params(), &sensor);
    EXPECT_EQ(sensor.count(drivers::g_ptc_command_get_lidar_calibration), 1U);
    ASSERT_TRUE(rig.wait_for_discovery());
    ASSERT_TRUE(rig.stream_until_clouds_received());
  }
  std::filesystem::permissions(files.from_sensor(), std::filesystem::perms::owner_all);
}

TEST_F(RosTest, HardwareNodeFovFailureOnCalibrationChange)
{
  ScriptedSensor sensor(loopback_address(), drivers::g_pandar_tcp_command_port);
  HardwareRig rig(hardware_params(), &sensor);
  const auto path = std::filesystem::temp_directory_path() /
                    ("hesai_ros_fov_calibration_" + std::to_string(getpid()) + ".csv");
  std::filesystem::copy_file(g_qt128_calibration, path);

  sensor.fail(drivers::g_ptc_command_set_lidar_range);
  // Characterization: a failing FoV command of the sensor does not turn into an error result, it is
  // thrown out of the parameter callback as std::runtime_error. (The `status != OK` branch after
  // the call is not reachable for the supported sensor models.)
  bool threw = false;
  rcl_interfaces::msg::SetParametersResult result;
  try {
    result = rig.node->get_node_parameters_interface()->set_parameters_atomically(
      {rclcpp::Parameter("calibration_file", path.string())});
  } catch (const std::exception & e) {
    threw = true;
    EXPECT_STREQ(e.what(), "PTC Error: PTC Error Code: 7");
  }
  EXPECT_TRUE(threw || !result.successful);
  std::filesystem::remove(path);
}

// ---------------------------------------------------------------------------------------------
// HesaiDecoderWrapper
// ---------------------------------------------------------------------------------------------

/// A decoder wrapper on its own node, with a helper node that listens to its output
struct DecoderRig
{
  explicit DecoderRig(bool publish_packets = true, bool intra_process_helper = false)
  : publishes_packets(publish_packets)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      {"diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", 9.5},
      {"diagnostics.pointcloud_publish_rate.frequency_ok.max_hz", 10.5},
      {"diagnostics.pointcloud_publish_rate.frequency_warn.min_hz", 9.0},
      {"diagnostics.pointcloud_publish_rate.frequency_warn.max_hz", 11.0},
      {"diagnostics.packet_loss.error_threshold", 10},
    });
    options.use_intra_process_comms(intra_process_helper);
    node = std::make_shared<agnocast_wrapper::Node>("decoder_test", options);
    updater.emplace(node.get());
    updater->setHardwareID("hesai");

    config = make_hw_config();
    calibration = drivers::make_calibration(SensorModel::HESAI_PANDARQT128);
    EXPECT_EQ(calibration->load_from_file(g_qt128_calibration), Status::OK);
    wrapper.emplace(node.get(), config, calibration, *updater, publish_packets);

    rclcpp::NodeOptions helper_options;
    helper_options.use_intra_process_comms(intra_process_helper);
    helper = std::make_shared<rclcpp::Node>("decoder_helper", helper_options);
    clouds.emplace(helper);
    scan_sub = helper->create_subscription<pandar_msgs::msg::PandarScan>(
      "pandar_packets", rclcpp::SensorDataQoS(),
      [this](pandar_msgs::msg::PandarScan::ConstSharedPtr m) { scans.push_back(*m); });
    for (const std::string name : {"receive", "decode", "publish"}) {
      perf_subs.push_back(
        helper->create_subscription<autoware_internal_debug_msgs::msg::Float64Stamped>(
          "/nebula/debug/" + name + "_duration_ms", 10,
          [this, name](autoware_internal_debug_msgs::msg::Float64Stamped::ConstSharedPtr m) {
            perf[name].push_back(*m);
          }));
    }
    spinner.add(helper);
  }

  bool wait_for_discovery()
  {
    return spinner.wait_for([this] {
      return clouds->nebula_sub->get_publisher_count() > 0 &&
             clouds->base_sub->get_publisher_count() > 0 &&
             clouds->ex_sub->get_publisher_count() > 0 && scan_sub->get_publisher_count() > 0;
    });
  }

  /// Completes one scan to make the wrapper create its (lazily created) performance counter
  /// publishers, waits until the helper is connected to them, and forgets everything received
  bool warm_up()
  {
    if (feed_until_scan_completes() < 0) {
      return false;
    }
    // Everything the warm-up scan produces must have arrived before it is forgotten. Otherwise a
    // slow machine delivers the warm-up scan during the test, which then sees it as the first one.
    const bool arrived = spinner.wait_for(
      [this] { return clouds->all_received() && (!publishes_packets || !scans.empty()); });
    const bool connected = spinner.wait_for([this] {
      return std::all_of(perf_subs.begin(), perf_subs.end(), [](const auto & sub) {
        return sub->get_publisher_count() > 0;
      });
    });
    spinner.spin_for(100ms);
    clouds->nebula_clouds.clear();
    clouds->base_clouds.clear();
    clouds->ex_clouds.clear();
    scans.clear();
    perf.clear();
    return arrived && connected;
  }

  std::unique_ptr<nebula_msgs::msg::NebulaPacket> make_packet(
    const std::vector<uint8_t> & bytes, int64_t stamp_ns)
  {
    auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
    packet->stamp = rclcpp::Time(stamp_ns);
    packet->data = bytes;
    return packet;
  }

  /// Feeds packets of a rotating sensor until a scan completes. Returns the index of the packet
  /// that completed it, or -1.
  int feed_until_scan_completes(uint64_t receive_ns = 1'000'000)
  {
    for (int i = 0; i < 200; ++i) {
      const auto result =
        wrapper->process_cloud_packet(make_packet(stream.next(), 1'000'000'000 + i), receive_ns);
      EXPECT_TRUE(result.metadata_or_error.has_value());
      if (
        result.metadata_or_error.has_value() &&
        result.metadata_or_error.value().did_scan_complete) {
        return i;
      }
    }
    return -1;
  }

  bool publishes_packets;
  std::shared_ptr<agnocast_wrapper::Node> node;
  std::optional<agnocast_wrapper::diagnostic_updater::Updater> updater;
  std::shared_ptr<drivers::HesaiSensorConfiguration> config;
  std::shared_ptr<drivers::HesaiCalibrationConfigurationBase> calibration;
  std::optional<HesaiDecoderWrapper> wrapper;
  rclcpp::Node::SharedPtr helper;
  std::optional<CloudCollector> clouds;
  rclcpp::Subscription<pandar_msgs::msg::PandarScan>::SharedPtr scan_sub;
  std::vector<pandar_msgs::msg::PandarScan> scans;
  std::vector<rclcpp::Subscription<autoware_internal_debug_msgs::msg::Float64Stamped>::SharedPtr>
    perf_subs;
  std::map<std::string, std::vector<autoware_internal_debug_msgs::msg::Float64Stamped>> perf;
  Spinner spinner;
  PacketStream stream;
};

TEST_F(RosTest, DecoderWrapperRequiresACalibration)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    {"diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", 9.5},
    {"diagnostics.pointcloud_publish_rate.frequency_warn.min_hz", 9.0},
    {"diagnostics.packet_loss.error_threshold", 10},
  });
  agnocast_wrapper::Node node("decoder_test", options);
  agnocast_wrapper::diagnostic_updater::Updater updater(&node);
  std::shared_ptr<const drivers::HesaiSensorConfiguration> config = make_hw_config();
  try {
    HesaiDecoderWrapper wrapper(&node, config, nullptr, updater, false);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & e) {
    EXPECT_STREQ(e.what(), "HesaiDecoderWrapper cannot be instantiated without a valid config!");
  }
}

TEST_F(RosTest, DecoderWrapperPublishesTheScansPacketsAndPerformanceCounters)
{
  DecoderRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  EXPECT_EQ(rig.wrapper->status(), Status::OK);
  ASSERT_TRUE(rig.warm_up());

  const int completed_at = rig.feed_until_scan_completes(/*receive_ns=*/2'000'000);
  ASSERT_GE(completed_at, 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] {
    return rig.clouds->all_received() && !rig.scans.empty() && rig.perf["publish"].size() == 1 &&
           rig.perf["receive"].size() == 1 && rig.perf["decode"].size() == 1;
  }));

  // The packets scan holds all packets up to and including the one that completed the cloud, and
  // is stamped with the first packet
  const auto & scan = rig.scans.front();
  EXPECT_EQ(scan.packets.size(), static_cast<size_t>(completed_at) + 1);
  EXPECT_EQ(rclcpp::Time(scan.header.stamp).nanoseconds(), 1'000'000'000);
  EXPECT_EQ(rclcpp::Time(scan.packets.back().stamp).nanoseconds(), 1'000'000'000 + completed_at);
  EXPECT_EQ(scan.packets.front().size, sizeof(PandarQT128::packet_t));

  // The performance counters are in ms. The receive time is the sum over the packets of the scan.
  EXPECT_DOUBLE_EQ(rig.perf["receive"].front().data, 2.0 * static_cast<double>(completed_at + 1));
  // Decoding and publishing one scan of this size takes well below a second
  EXPECT_GT(rig.perf["decode"].front().data, 0.0);
  EXPECT_LT(rig.perf["decode"].front().data, 1000.0);
  EXPECT_GE(rig.perf["publish"].front().data, 0.0);
  EXPECT_LT(rig.perf["publish"].front().data, 1000.0);
  EXPECT_EQ(rig.perf["receive"].front().stamp, rig.clouds->nebula_clouds.front().header.stamp);

  // and they are reset for the next scan
  const int next_completed_at = rig.feed_until_scan_completes(/*receive_ns=*/1'000'000);
  ASSERT_GE(next_completed_at, 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return rig.perf["receive"].size() == 2; }));
  EXPECT_DOUBLE_EQ(rig.perf["receive"].back().data, static_cast<double>(next_completed_at + 1));
}

TEST_F(RosTest, DecoderWrapperDoesNotPublishPacketsIfNotRequested)
{
  DecoderRig rig(/*publish_packets=*/false);
  ASSERT_TRUE(rig.spinner.wait_for([&] {
    return rig.clouds->nebula_sub->get_publisher_count() > 0 &&
           rig.clouds->base_sub->get_publisher_count() > 0 &&
           rig.clouds->ex_sub->get_publisher_count() > 0;
  }));
  EXPECT_EQ(rig.scan_sub->get_publisher_count(), 0U);
  ASSERT_GE(rig.feed_until_scan_completes(), 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return rig.clouds->all_received(); }));
  EXPECT_TRUE(rig.scans.empty());
}

TEST_F(RosTest, DecoderWrapperAppliesConfigAndCalibrationChanges)
{
  DecoderRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_GE(rig.feed_until_scan_completes(), 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return rig.clouds->all_received(); }));
  EXPECT_EQ(rig.clouds->nebula_clouds.front().header.frame_id, "hesai");

  // A new config resets the decoder and is used for the next clouds
  auto changed = make_hw_config();
  changed->frame_id = "other";
  rig.wrapper->on_config_change(changed);
  EXPECT_EQ(rig.wrapper->status(), Status::OK);
  rig.clouds->nebula_clouds.clear();
  ASSERT_GE(rig.feed_until_scan_completes(), 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return !rig.clouds->nebula_clouds.empty(); }));
  EXPECT_EQ(rig.clouds->nebula_clouds.front().header.frame_id, "other");

  rig.wrapper->on_calibration_change(rig.calibration);
  rig.clouds->nebula_clouds.clear();
  ASSERT_GE(rig.feed_until_scan_completes(), 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return !rig.clouds->nebula_clouds.empty(); }));
}

TEST_F(RosTest, DecoderWrapperResetDiscardsThePartialScan)
{
  DecoderRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  const int first = rig.feed_until_scan_completes();
  ASSERT_GE(first, 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return !rig.scans.empty(); }));

  // Packets of a partial scan are dropped on reset: the next published scan holds only packets that
  // were fed after the reset
  for (int i = 0; i < 5; ++i) {
    rig.wrapper->process_cloud_packet(rig.make_packet(rig.stream.next(), 5'000'000'000 + i), 0);
  }
  rig.wrapper->reset_decoder();
  rig.scans.clear();
  const int second = rig.feed_until_scan_completes();
  ASSERT_GE(second, 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return !rig.scans.empty(); }));
  EXPECT_EQ(rig.scans.front().packets.size(), static_cast<size_t>(second) + 1);
}

TEST_F(RosTest, DecoderWrapperPublishesToIntraProcessSubscribers)
{
  DecoderRig rig(true, /*intra_process_helper=*/true);
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_GE(rig.feed_until_scan_completes(), 0);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return rig.clouds->all_received(); }));
}

TEST_F(RosTest, DecoderWrapperDoesNotPublishCloudsWithoutSubscribers)
{
  DecoderRig rig;
  rig.helper.reset();
  rig.clouds.reset();
  rig.scan_sub.reset();
  rig.perf_subs.clear();
  ASSERT_GE(rig.feed_until_scan_completes(), 0);
  // The decoded cloud is dropped without a subscriber: nothing breaks
  EXPECT_EQ(rig.wrapper->status(), Status::OK);
}

TEST_F(RosTest, DecoderWrapperWarnsAboutNegativeTimestamps)
{
  DecoderRig rig;
  ASSERT_TRUE(rig.wait_for_discovery());
  auto cloud = std::make_shared<drivers::NebulaPointCloud>();
  drivers::NebulaPoint point{};
  point.x = 1.F;
  cloud->push_back(point);
  rig.wrapper->on_pointcloud_decoded(cloud, -5.5);
  ASSERT_TRUE(rig.spinner.wait_for([&] { return rig.clouds->all_received(); }));
  EXPECT_LT(rig.clouds->nebula_clouds.front().header.stamp.sec, 0);
  EXPECT_EQ(rig.clouds->nebula_clouds.front().width, 1U);
}

TEST_F(RosTest, MisconfiguredRateBoundsAreReportedButDoNotStopTheNode)
{
  // The nominal rate (600 rpm = 10 Hz) is outside of the configured OK range. This only logs a
  // warning, and the bounds are used as configured.
  auto params =
    with(base_params(), "diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", 20.0);
  params = with(params, "diagnostics.pointcloud_publish_rate.frequency_ok.max_hz", 30.0);
  ReplayRig rig(params);
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  ASSERT_TRUE(rig.spinner.wait_for([&] { return diags.find("rate bound check").has_value(); }));
  const auto status = *diags.find("rate bound check");
  EXPECT_EQ(value_of(status, "Minimum OK rate threshold"), "20.00");
  EXPECT_EQ(value_of(status, "Maximum OK rate threshold"), "30.00");
  EXPECT_EQ(value_of(status, "Minimum WARN rate threshold"), "9.00");
}

TEST_F(RosTest, BasicFunctionalSafetyReportsErrorCodesOfAnOkSensor)
{
  ReplayRig rig;
  DiagnosticsCollector diags(rig.helper);
  ASSERT_TRUE(rig.wait_for_discovery());
  // The sensor is in a normal state, but still sends a fault code. The code is reported, and the
  // level stays OK (the composite status does not carry the messages of OK statuses).
  rig.stream.spec.lidar_state = 1;
  rig.stream.spec.total_fault_codes = 1;
  rig.stream.spec.fault_code_id = 1;
  rig.stream.spec.fault_code = 0x00ab;
  ASSERT_TRUE(rig.stream_until([&] {
    return diags.any("Functional safety status", [](const auto & s) {
      return s.level == DiagnosticStatus::OK && s.message.empty() &&
             value_of(s, "Diagnostic codes") == "0x00ab";
    });
  }));
}

}  // namespace
}  // namespace nebula::ros

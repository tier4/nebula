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

#include <nebula_core_hw_interfaces/connections/socket_utils.hpp>
#include <nebula_seyond/seyond_ros_wrapper.hpp>
#include <nebula_seyond_decoders/packet_validation.hpp>
#include <nebula_seyond_decoders/seyond_packet.hpp>
#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace
{
using nebula::drivers::SeyondBlockDual;
using nebula::drivers::SeyondCalibrationData;
using nebula::drivers::SeyondCoBlockHeader;
using nebula::drivers::SeyondCoChannelPoint;
using nebula::drivers::SeyondDataPacket;
using nebula::drivers::SeyondEnBlockDual;
using nebula::drivers::SeyondFalconDataPacket;

#pragma pack(push, 1)
struct CompactReturns
{
  SeyondCoBlockHeader header{};
  SeyondCoChannelPoint points[16]{};
};
#pragma pack(pop)

template <typename Header, typename Block>
std::vector<uint8_t> wire_packet(int mode, int type, Block block, size_t returns)
{
  Header header{};
  header.common.magic_number = 0x176a;
  // The short header is protocol 1; later protocols use the full header.
  header.common.major_version = std::is_same_v<Header, SeyondFalconDataPacket> ? 1 : 4;
  header.common.ts_start_us = 1000000;
  header.type = type;
  header.multi_return_mode = mode;
  header.item_number = 1;
  header.item_size = sizeof(block.header) + returns * sizeof(block.points[0]);
  header.common.size = sizeof(header) + header.item_size;
  header.is_first_sub_frame = true;
  header.is_last_sub_frame = true;
  block.points[0].radius = 400;
  block.points[returns / 2].radius = 800;
  std::vector<uint8_t> data(header.common.size);
  std::memcpy(data.data(), &header, sizeof(header));
  std::memcpy(data.data() + sizeof(header), &block, header.item_size);
  const auto checksum = nebula::drivers::seyond_packet_checksum(data.data(), data.size());
  std::memcpy(
    data.data() + offsetof(nebula::drivers::SeyondPacketCommon, checksum), &checksum,
    sizeof(checksum));
  return data;
}

nebula_msgs::msg::NebulaPackets make_packets(const std::string & model, int mode)
{
  nebula_msgs::msg::NebulaPackets packets;
  packets.packets.emplace_back();
  auto & packet = packets.packets.back();
  packet.stamp.sec = 200;
  if (model == "FalconK") {
    packet.data =
      wire_packet<SeyondFalconDataPacket>(mode, 1, SeyondBlockDual{}, mode == 1 ? 4 : 8);
  } else if (model == "RobinW") {
    packet.data = wire_packet<SeyondDataPacket>(mode, 7, SeyondEnBlockDual{}, mode == 1 ? 4 : 8);
  } else {
    // Robin E1X streams Robin Elite compact items; Hummingbird its own compact items.
    packet.data = wire_packet<SeyondDataPacket>(
      mode, model == "RobinE1X" ? 16 : 22, CompactReturns{}, mode == 1 ? 8 : 16);
  }
  return packets;
}

/// @brief The return mode to ask this model for while decoding mode's packets.
///
/// Decoding follows the packet header's multi_return_mode, not this parameter,
/// so a HummingbirdD1 still decodes a dual-return packet while being configured
/// for the single echo its manual gives it.
const char * requested_return_mode(const std::string & model, int mode)
{
  if (model == "HummingbirdD1") return "Single";
  return mode == 1 ? "Single" : mode == 2 ? "Dual" : "StrongestFurthest";
}

class PacketToCloudTest : public ::testing::TestWithParam<std::tuple<std::string, int, bool>>
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    char path[] = "/tmp/nebula-ros-calibration-XXXXXX";
    const int fd = mkstemp(path);
    ASSERT_GE(fd, 0);
    close(fd);
    calibration_path_ = path;
    SeyondCalibrationData calibration;
    calibration.angle_hv_table.resize(10 + 192 * 256 * 4);
    ASSERT_TRUE(calibration.save_to_file(calibration_path_).has_value());
  }
  void TearDown() override
  {
    rclcpp::shutdown();
    std::remove(calibration_path_.c_str());
  }
  std::string calibration_path_;
};

TEST_P(PacketToCloudTest, GeneratedPacketsPublishAllCloudFormatsThroughRosOrPassiveUdp)
{
  const auto [model, mode, live] = GetParam();
  sockaddr_in destination{};
  destination.sin_family = AF_INET;
  destination.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  nebula::drivers::connections::SockFd reservation;
  if (live) {
    reservation =
      nebula::drivers::connections::SockFd{socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
    ASSERT_GE(reservation.get(), 0);
    ASSERT_TRUE(reservation.setsockopt(SOL_SOCKET, SO_REUSEADDR, 1).has_value());
    ASSERT_EQ(
      bind(reservation.get(), reinterpret_cast<sockaddr *>(&destination), sizeof(destination)), 0);
    socklen_t size = sizeof(destination);
    ASSERT_EQ(getsockname(reservation.get(), reinterpret_cast<sockaddr *>(&destination), &size), 0);
  }
  const auto ns = "/seyond_packet_test_" + std::to_string(getpid()) + "_" + model + "_" +
                  std::to_string(mode) + (live ? "_udp" : "_replay");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  options.append_parameter_override("launch_hw", live);
  options.append_parameter_override("setup_sensor", false);
  options.append_parameter_override("host_ip", "127.0.0.1");
  options.append_parameter_override("sensor_ip", "127.0.0.1");
  if (live)
    options.append_parameter_override("udp_port", static_cast<int>(ntohs(destination.sin_port)));
  options.append_parameter_override("sensor_model", model);
  options.append_parameter_override("frame_id", "test_lidar");
  options.append_parameter_override("use_sensor_time", true);
  options.append_parameter_override("diagnostic_updater.period", 0.05);
  options.append_parameter_override("return_mode", requested_return_mode(model, mode));
  // Compact layouts (Robin E1X, Hummingbird) need an angle table to project points.
  if (model == "RobinE1X" || model == "HummingbirdD1")
    options.append_parameter_override("calibration_file", calibration_path_);
  auto wrapper = std::make_shared<nebula::ros::SeyondRosWrapper>(options);
  // Both sockets opt into reuse; keep the port reserved until the receiver owns it.
  reservation = nebula::drivers::connections::SockFd{};
  auto probe = std::make_shared<rclcpp::Node>("packet_probe", ns);
  auto publisher = probe->create_publisher<nebula_msgs::msg::NebulaPackets>(
    "seyond_packets", rclcpp::SensorDataQoS());
  nebula_msgs::msg::NebulaPackets::SharedPtr recorded;
  auto recording = live ? probe->create_subscription<nebula_msgs::msg::NebulaPackets>(
                            "seyond_packets", rclcpp::SensorDataQoS(),
                            [&](nebula_msgs::msg::NebulaPackets::SharedPtr message) {
                              recorded = std::move(message);
                            })
                        : nullptr;
  std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> clouds(3);
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subscriptions;
  const std::vector<std::string> topics{"seyond_points", "aw_points", "aw_points_ex"};
  bool healthy_with_ignored_messages = false;
  auto diagnostics = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&](const diagnostic_msgs::msg::DiagnosticArray & message) {
      for (const auto & status : message.status) {
        if (
          status.name.find(ns) == std::string::npos ||
          status.name.find("seyond_packets") == std::string::npos)
          continue;
        uint64_t ignored = 0, unsupported = 0, invalid = 0;
        for (const auto & value : status.values) {
          if (value.key == "ignored_packets") ignored = std::stoull(value.value);
          if (value.key == "unsupported_packets") unsupported = std::stoull(value.value);
          if (value.key == "invalid_packets") invalid = std::stoull(value.value);
        }
        healthy_with_ignored_messages =
          status.level == 0 && ignored > 0 && unsupported == 0 && invalid == 0;
      }
    });
  for (size_t i = 0; i < topics.size(); ++i) {
    subscriptions.push_back(probe->create_subscription<sensor_msgs::msg::PointCloud2>(
      topics[i], rclcpp::SensorDataQoS(),
      [&, i](sensor_msgs::msg::PointCloud2::SharedPtr cloud) { clouds[i] = cloud; }));
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(wrapper->get_node_base_interface());
  executor.add_node(probe);
  auto packets = make_packets(model, mode);
  auto log_packet = packets.packets.front();
  auto * log_header = reinterpret_cast<SeyondFalconDataPacket *>(log_packet.data.data());
  log_header->type = 3;
  log_header->common.checksum =
    nebula::drivers::seyond_packet_checksum(log_packet.data.data(), log_packet.data.size());
  packets.packets.push_back(log_packet);
  const auto & packet = packets.packets.front();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  nebula::drivers::connections::SockFd sender{
    live ? socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0) : -1};
  if (live) {
    ASSERT_GE(sender.get(), 0);
  }
  while (std::chrono::steady_clock::now() < deadline &&
         (!clouds[0] || !clouds[1] || !clouds[2] || !healthy_with_ignored_messages ||
          (live && !recorded))) {
    if (live) {
      ASSERT_EQ(
        sendto(
          sender.get(), packet.data.data(), packet.data.size(), 0,
          reinterpret_cast<sockaddr *>(&destination), sizeof(destination)),
        static_cast<ssize_t>(packet.data.size()));
      ASSERT_EQ(
        sendto(
          sender.get(), log_packet.data.data(), log_packet.data.size(), 0,
          reinterpret_cast<sockaddr *>(&destination), sizeof(destination)),
        static_cast<ssize_t>(log_packet.data.size()));
    } else {
      publisher->publish(packets);
    }
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(healthy_with_ignored_messages);
  if (live) {
    ASSERT_TRUE(recorded);
    EXPECT_EQ(recorded->header.frame_id, "test_lidar");
    ASSERT_FALSE(recorded->packets.empty());
    EXPECT_EQ(recorded->header.stamp, recorded->packets.front().stamp);
    EXPECT_GT(recorded->header.stamp.sec, 0);
    EXPECT_EQ(recorded->packets.back().data, packet.data);
  }
  for (const auto & cloud : clouds) {
    ASSERT_TRUE(cloud);
    EXPECT_EQ(cloud->header.frame_id, "test_lidar");
    EXPECT_EQ(cloud->header.stamp.sec, 1);
    EXPECT_EQ(cloud->header.stamp.nanosec, 0U);
    EXPECT_EQ(cloud->width * cloud->height, 2U);
    EXPECT_EQ(cloud->data.size(), cloud->row_step * cloud->height);
    EXPECT_FALSE(cloud->fields.empty());
  }

  std::future<bool> traffic;
  if (live) {
    traffic = std::async(std::launch::async, [&] {
      for (int i = 0; i < 20; ++i) {
        if (
          sendto(
            sender.get(), packet.data.data(), packet.data.size(), 0,
            reinterpret_cast<sockaddr *>(&destination),
            sizeof(destination)) != static_cast<ssize_t>(packet.data.size()))
          return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      return true;
    });
  }
  const auto updated = wrapper->set_parameters_atomically(
    {rclcpp::Parameter("frame_id", "runtime_frame"), rclcpp::Parameter("use_sensor_time", false)});
  ASSERT_TRUE(updated.successful) << updated.reason;
  if (live) {
    ASSERT_TRUE(traffic.get());
  }
  auto complete = [&] {
    return std::all_of(clouds.begin(), clouds.end(), [](const auto & cloud) {
      return cloud && cloud->header.frame_id == "runtime_frame";
    });
  };
  const auto update_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!complete() && std::chrono::steady_clock::now() < update_deadline) {
    if (live) {
      ASSERT_EQ(
        sendto(
          sender.get(), packet.data.data(), packet.data.size(), 0,
          reinterpret_cast<sockaddr *>(&destination), sizeof(destination)),
        static_cast<ssize_t>(packet.data.size()));
    } else {
      publisher->publish(packets);
    }
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(complete());
  for (const auto & cloud : clouds) {
    EXPECT_EQ(cloud->width * cloud->height, 2U);
    if (live)
      EXPECT_GT(cloud->header.stamp.sec, 1);
    else
      EXPECT_EQ(cloud->header.stamp.sec, 200);
  }
}

INSTANTIATE_TEST_SUITE_P(
  AllModelsAndModes, PacketToCloudTest,
  ::testing::Combine(
    ::testing::Values("FalconK", "RobinW", "RobinE1X", "HummingbirdD1"), ::testing::Values(1, 2, 3),
    ::testing::Bool()));
class IntraProcessPacketToCloudTest : public PacketToCloudTest
{
};

TEST_P(IntraProcessPacketToCloudTest, EachOutputPublishesWhenItIsTheOnlyCloudSubscription)
{
  const auto [model, mode, live] = GetParam();
  ASSERT_FALSE(live);
  for (const std::string topic : {"seyond_points", "aw_points", "aw_points_ex"}) {
    const auto ns = "/seyond_intra_" + std::to_string(getpid()) + "_" + model + "_" +
                    std::to_string(mode) + "_" + topic;
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(true);
    options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    options.append_parameter_override("launch_hw", false);
    options.append_parameter_override("setup_sensor", false);
    options.append_parameter_override("sensor_model", model);
    options.append_parameter_override("frame_id", "test_lidar");
    options.append_parameter_override("use_sensor_time", true);
    options.append_parameter_override("return_mode", requested_return_mode(model, mode));
    if (model == "RobinE1X" || model == "HummingbirdD1")
      options.append_parameter_override("calibration_file", calibration_path_);
    auto wrapper = std::make_shared<nebula::ros::SeyondRosWrapper>(options);
    rclcpp::NodeOptions probe_options;
    probe_options.use_intra_process_comms(true);
    auto probe = std::make_shared<rclcpp::Node>("intra_probe", ns, probe_options);
    auto publisher = probe->create_publisher<nebula_msgs::msg::NebulaPackets>(
      "seyond_packets", rclcpp::SensorDataQoS());
    sensor_msgs::msg::PointCloud2::UniquePtr cloud;
    auto subscription = probe->create_subscription<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::PointCloud2::UniquePtr message) { cloud = std::move(message); });
    ASSERT_TRUE(subscription->get_intra_process_waitable());
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(wrapper->get_node_base_interface());
    executor.add_node(probe);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (publisher->get_intra_process_subscription_count() == 0 &&
           std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(publisher->get_intra_process_subscription_count(), 1U);
    publisher->publish(make_packets(model, mode));
    while (!cloud && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(cloud) << topic;
    EXPECT_EQ(cloud->header.frame_id, "test_lidar");
    EXPECT_EQ(cloud->header.stamp.sec, 1);
    EXPECT_EQ(cloud->width, 2U);
  }
}

INSTANTIATE_TEST_SUITE_P(
  AllModelsAndModes, IntraProcessPacketToCloudTest,
  ::testing::Combine(
    ::testing::Values("FalconK", "RobinW", "RobinE1X", "HummingbirdD1"), ::testing::Values(1, 2, 3),
    ::testing::Values(false)));

class PacketDiagnosticsTest
: public ::testing::TestWithParam<std::tuple<int, int, int, std::string>>
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_P(PacketDiagnosticsTest, ReportsWireStatusAndReturnsToHealthyAfterFaultClears)
{
  const auto [sync, lidar, level, message] = GetParam();
  const auto ns = "/seyond_diagnostics_" + std::to_string(getpid());
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  options.append_parameter_override("launch_hw", false);
  options.append_parameter_override("setup_sensor", false);
  options.append_parameter_override("sensor_model", "FalconK");
  options.append_parameter_override("time_sync", "PTP");
  options.append_parameter_override("diagnostic_updater.period", 0.02);
  auto wrapper = std::make_shared<nebula::ros::SeyondRosWrapper>(options);
  auto probe = std::make_shared<rclcpp::Node>("diagnostic_probe", ns);
  auto publisher = probe->create_publisher<nebula_msgs::msg::NebulaPackets>(
    "seyond_packets", rclcpp::SensorDataQoS());
  diagnostic_msgs::msg::DiagnosticStatus observed;
  auto subscription = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&](const diagnostic_msgs::msg::DiagnosticArray & array) {
      for (const auto & status : array.status) {
        if (status.name == ns + "/seyond_ros_wrapper: seyond_packets") observed = status;
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(wrapper->get_node_base_interface());
  executor.add_node(probe);
  auto packets = make_packets("FalconK", 1);
  const bool malformed = message == "Malformed or unsupported packets received";
  auto set_status = [&](int timestamp_sync, int lidar_status) {
    auto & data = packets.packets.front().data;
    auto * header = reinterpret_cast<SeyondFalconDataPacket *>(data.data());
    header->common.timestamp_sync_type = timestamp_sync;
    header->common.lidar_status = lidar_status;
    header->common.checksum = nebula::drivers::seyond_packet_checksum(data.data(), data.size());
  };
  auto await_status = [&](int expected_level, const std::string & expected_message) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      publisher->publish(packets);
      if (malformed && expected_level != 0) {
        auto invalid = packets;
        invalid.packets.front().data.resize(3);
        publisher->publish(invalid);
      }
      executor.spin_some();
      if (observed.level == expected_level && observed.message == expected_message) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  };
  set_status(sync, lidar);
  ASSERT_TRUE(await_status(level, message)) << observed.name << ": " << observed.message;
  set_status(7, 0);
  EXPECT_TRUE(await_status(0, "receiving data packets")) << observed.message;
}

TEST_F(PacketDiagnosticsTest, FrameSyncLockIsReportedAndOnlyJudgedWhenItWasAskedFor)
{
  // The sensor's frame-start lock is independent of its clock lock, so a
  // PTP-locked sensor that is not frame-locked must still be called out, but
  // only where frame synchronization was actually configured.
  for (const bool requested : {false, true}) {
    const auto ns = "/seyond_frame_sync_" + std::to_string(getpid()) + (requested ? "_on" : "_off");
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=" + ns});
    options.append_parameter_override("launch_hw", false);
    options.append_parameter_override("setup_sensor", false);
    // RobinW rather than HummingbirdD1: both support frame sync, but Hummingbird
    // streams compact items whose decoding needs a downloaded angle table, which
    // would fail the status ahead of the rung under test.
    options.append_parameter_override("sensor_model", "RobinW");
    options.append_parameter_override("time_sync", "PTP");
    options.append_parameter_override("frame_sync_target_time", requested ? 0 : -1);
    options.append_parameter_override("diagnostic_updater.period", 0.02);
    auto wrapper = std::make_shared<nebula::ros::SeyondRosWrapper>(options);
    auto probe = std::make_shared<rclcpp::Node>("frame_sync_probe", ns);
    auto publisher = probe->create_publisher<nebula_msgs::msg::NebulaPackets>(
      "seyond_packets", rclcpp::SensorDataQoS());
    diagnostic_msgs::msg::DiagnosticStatus observed;
    auto subscription = probe->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10, [&](const diagnostic_msgs::msg::DiagnosticArray & array) {
        for (const auto & status : array.status) {
          if (status.name == ns + "/seyond_ros_wrapper: seyond_packets") observed = status;
        }
      });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(wrapper->get_node_base_interface());
    executor.add_node(probe);

    auto packets = make_packets("RobinW", 1);
    auto set_lock = [&](bool locked) {
      auto & data = packets.packets.front().data;
      auto * header = reinterpret_cast<SeyondFalconDataPacket *>(data.data());
      header->common.timestamp_sync_type = 7;
      header->frame_sync_locked = locked;
      header->common.checksum = nebula::drivers::seyond_packet_checksum(data.data(), data.size());
    };
    auto await_status = [&](int expected_level, const std::string & expected_message) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (std::chrono::steady_clock::now() < deadline) {
        publisher->publish(packets);
        executor.spin_some();
        if (observed.level == expected_level && observed.message == expected_message) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      return false;
    };

    set_lock(false);
    const char * unlocked_message =
      requested ? "Frame synchronization configured but not locked" : "receiving data packets";
    ASSERT_TRUE(await_status(requested ? 1 : 0, unlocked_message))
      << "requested=" << requested << ' ' << observed.message;

    // The flag itself is published either way, so it can be watched before it
    // is being enforced. Wait for the value rather than reading whichever status
    // last arrived: with nothing being enforced the summary never changes, so a
    // status published before the lock was set would still satisfy the message.
    auto await_locked_value = [&](const char * expected) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while (std::chrono::steady_clock::now() < deadline) {
        publisher->publish(packets);
        executor.spin_some();
        const auto key = std::find_if(
          observed.values.begin(), observed.values.end(),
          [](const diagnostic_msgs::msg::KeyValue & value) {
            return value.key == "frame_sync_locked";
          });
        if (key != observed.values.end() && key->value == expected) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      return false;
    };
    EXPECT_TRUE(await_locked_value("False")) << "requested=" << requested;

    set_lock(true);
    ASSERT_TRUE(await_status(0, "receiving data packets")) << observed.message;
    EXPECT_TRUE(await_locked_value("True")) << "requested=" << requested;
  }
}

INSTANTIATE_TEST_SUITE_P(
  WireStates, PacketDiagnosticsTest,
  ::testing::Values(
    std::make_tuple(6, 0, 1, "PTP initializing"), std::make_tuple(8, 0, 1, "PTP unlocked"),
    std::make_tuple(14, 0, 1, "PTP lost"), std::make_tuple(0, 0, 1, "PTP not active"),
    std::make_tuple(7, 3, 2, "LiDAR reports failed status"),
    std::make_tuple(7, 0, 1, "Malformed or unsupported packets received")));
}  // namespace

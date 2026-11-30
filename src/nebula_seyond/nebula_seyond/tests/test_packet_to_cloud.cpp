// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include <nebula_core_hw_interfaces/connections/socket_utils.hpp>
#include <nebula_seyond/seyond_ros_wrapper.hpp>
#include <nebula_seyond_decoders/packet_validation.hpp>
#include <nebula_seyond_decoders/seyond_packet.hpp>
#include <rclcpp/rclcpp.hpp>

#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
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
  header.common.major_version = 4;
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
  options.append_parameter_override(
    "return_mode", mode == 1   ? "Single"
                   : mode == 2 ? "Dual"
                               : "StrongestFurthest");
  if (model == "HummingbirdD1")
    options.append_parameter_override("calibration_file", calibration_path_);
  auto wrapper = std::make_shared<nebula::ros::SeyondRosWrapper>(options);
  // Both sockets opt into reuse; keep the port reserved until the receiver owns it.
  reservation = nebula::drivers::connections::SockFd{};
  auto probe = std::make_shared<rclcpp::Node>("packet_probe", ns);
  auto publisher = probe->create_publisher<nebula_msgs::msg::NebulaPackets>(
    "seyond_packets", rclcpp::SensorDataQoS());
  std::vector<sensor_msgs::msg::PointCloud2::SharedPtr> clouds(3);
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subscriptions;
  const std::vector<std::string> topics{"seyond_points", "aw_points", "aw_points_ex"};
  for (size_t i = 0; i < topics.size(); ++i) {
    subscriptions.push_back(probe->create_subscription<sensor_msgs::msg::PointCloud2>(
      topics[i], rclcpp::SensorDataQoS(),
      [&, i](sensor_msgs::msg::PointCloud2::SharedPtr cloud) { clouds[i] = cloud; }));
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(wrapper->get_node_base_interface());
  executor.add_node(probe);
  nebula_msgs::msg::NebulaPackets packets;
  packets.packets.emplace_back();
  auto & packet = packets.packets.back();
  packet.stamp.sec = 200;
  if (model == "FalconK") {
    packet.data =
      wire_packet<SeyondFalconDataPacket>(mode, 1, SeyondBlockDual{}, mode == 1 ? 4 : 8);
  } else if (model == "HummingbirdD1") {
    packet.data = wire_packet<SeyondDataPacket>(mode, 22, CompactReturns{}, mode == 1 ? 8 : 16);
  } else {
    packet.data = wire_packet<SeyondDataPacket>(
      mode, model == "RobinW" ? 7 : 5, SeyondEnBlockDual{}, mode == 1 ? 4 : 8);
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  nebula::drivers::connections::SockFd sender{
    live ? socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0) : -1};
  if (live) {
    ASSERT_GE(sender.get(), 0);
  }
  while (std::chrono::steady_clock::now() < deadline && (!clouds[0] || !clouds[1] || !clouds[2])) {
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
  for (const auto & cloud : clouds) {
    ASSERT_TRUE(cloud);
    EXPECT_EQ(cloud->header.frame_id, "test_lidar");
    EXPECT_EQ(cloud->header.stamp.sec, 1);
    EXPECT_EQ(cloud->header.stamp.nanosec, 0U);
    EXPECT_EQ(cloud->width * cloud->height, 2U);
    EXPECT_EQ(cloud->data.size(), cloud->row_step * cloud->height);
    EXPECT_FALSE(cloud->fields.empty());
  }
}

INSTANTIATE_TEST_SUITE_P(
  AllModelsAndModes, PacketToCloudTest,
  ::testing::Combine(
    ::testing::Values("FalconK", "RobinW", "RobinE1X", "HummingbirdD1"), ::testing::Values(1, 2, 3),
    ::testing::Bool()));
}  // namespace

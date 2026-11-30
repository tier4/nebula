// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include <nebula_core_ros/rclcpp_logger.hpp>
#include <nebula_robosense/decoder_wrapper.hpp>
#include <nebula_robosense/robosense_ros_wrapper.hpp>
#include <nebula_robosense_decoders/decoders/e1.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>

#include <robosense_msgs/msg/robosense_packet.hpp>

#include <fcntl.h>
#include <gtest/gtest.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <thread>

namespace
{
class RobosenseContractTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // Hold a cross-process lease: concurrent test binaries must not share DDS discovery.
    for (size_t offset = 0; offset < 101; ++offset) {
      const size_t domain = 1 + (static_cast<size_t>(getpid()) + offset) % 101;
      const auto path = "/tmp/nebula-test-domain-" + std::to_string(getuid()) + "-" +
                        std::to_string(domain) + ".lock";
      const int fd = open(path.c_str(), O_CREAT | O_RDWR | O_CLOEXEC | O_NOFOLLOW, 0600);
      if (fd < 0) continue;
      if (flock(fd, LOCK_EX | LOCK_NB) == 0) {
        domain_fd_ = fd;
        domain_id_ = domain;
        break;
      }
      close(fd);
    }
    ASSERT_GE(domain_fd_, 0) << "No isolated ROS test domain available";
  }
  static void TearDownTestSuite()
  {
    if (domain_fd_ >= 0) close(domain_fd_);
    domain_fd_ = -1;
  }
  void SetUp() override
  {
    ASSERT_GE(domain_fd_, 0);
    rclcpp::InitOptions options;
    options.set_domain_id(domain_id_);
    rclcpp::init(0, nullptr, options);
    RecordProperty("ros_domain_id", std::to_string(domain_id_));
  }
  void TearDown() override { rclcpp::shutdown(); }

  template <typename Query, typename Ready>
  static auto wait_for_graph(Query query, Ready ready)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    auto topics = query();
    while (!ready(topics) && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      topics = query();
    }
    return topics;
  }

  inline static int domain_fd_{-1};
  inline static size_t domain_id_{0};
};

TEST_F(RobosenseContractTest, LegacyPacketRetainsFixedArrayAndCdrLayout)
{
  using Packet = robosense_msgs::msg::RobosensePacket;
  static_assert(std::tuple_size<Packet::_data_type>::value == 1248);
  Packet packet;
  packet.stamp.sec = 42;
  packet.data.front() = 17;
  packet.data.back() = 23;
  rclcpp::SerializedMessage bytes;
  rclcpp::Serialization<Packet> serializer;
  serializer.serialize_message(&packet, &bytes);
  // CDR encapsulation (4), Time (8), fixed payload (1248); no sequence-length field.
  EXPECT_EQ(bytes.get_rcl_serialized_message().buffer_length, 1260U);
  Packet restored;
  serializer.deserialize_message(&bytes, &restored);
  EXPECT_EQ(restored, packet);
}

TEST_F(RobosenseContractTest, NamespacedReplayTopicsRetainMechanicalTypes)
{
  for (const std::string model : {"Helios", "Bpearl", "E1", "EM4", "EMX"}) {
    const auto suffix_id = std::to_string(getpid()) + "_" + model;
    const auto ns = "/packet_contract_" + suffix_id;
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file",
       std::string(TEST_ROBOSENSE_CONFIG_DIR) + "/" + model + ".param.yaml", "-r", "__ns:=" + ns,
       "-r", "__node:=packet_contract_" + suffix_id});
    options.append_parameter_override("launch_hw", false);
    auto node = std::make_shared<nebula::ros::RobosenseRosWrapper>(options);
    const bool directional = model != "Helios" && model != "Bpearl";
    const std::string suffix = directional ? "_extended" : "";
    const std::map<std::string, std::string> expected_topics{
      {ns + "/robosense_packets" + suffix,
       directional ? "nebula_msgs/msg/NebulaPackets" : "robosense_msgs/msg/RobosenseScan"},
      {ns + "/robosense_info_packets" + suffix,
       directional ? "nebula_msgs/msg/NebulaPacket" : "robosense_msgs/msg/RobosenseInfoPacket"}};
    const auto expected = [&](const auto & topics) {
      return std::all_of(expected_topics.begin(), expected_topics.end(), [&](const auto & entry) {
        const auto it = topics.find(entry.first);
        return it != topics.end() &&
               std::find(it->second.begin(), it->second.end(), entry.second) != it->second.end();
      });
    };
    const auto topics = wait_for_graph(
      [&] {
        return node->get_node_graph_interface()->get_subscriber_names_and_types_by_node(
          node->get_name(), node->get_namespace());
      },
      expected);
    ASSERT_TRUE(expected(topics)) << "Replay endpoints did not appear before the deadline for "
                                  << model;
    for (const auto & name : {"robosense_packets", "robosense_info_packets"}) {
      EXPECT_EQ(topics.count("/" + std::string(name)), 0U);
    }
  }
}

std::shared_ptr<nebula::drivers::RobosenseSensorConfiguration> configuration(
  nebula::drivers::SensorModel model)
{
  auto config = std::make_shared<nebula::drivers::RobosenseSensorConfiguration>();
  config->sensor_model = model;
  config->frame_id = "contract_lidar";
  config->use_sensor_time = true;
  config->return_mode = nebula::drivers::ReturnMode::SINGLE_STRONGEST;
  return config;
}

TEST_F(RobosenseContractTest, NamespacedRecordingPublishersMatchReplayTopics)
{
  using nebula::drivers::SensorModel;
  for (auto model :
       {SensorModel::ROBOSENSE_HELIOS, SensorModel::ROBOSENSE_E1, SensorModel::ROBOSENSE_EM4,
        SensorModel::ROBOSENSE_EMX}) {
    const auto suffix_id = std::to_string(getpid()) + "_" + std::to_string(static_cast<int>(model));
    const auto ns = "/recording_contract_" + suffix_id;
    auto node = std::make_shared<rclcpp::Node>("publisher_contract_" + suffix_id, ns);
    auto logger = std::make_shared<nebula::drivers::loggers::RclcppLogger>(node->get_logger());
    auto hw = std::make_shared<nebula::drivers::RobosenseHwInterface>(logger);
    auto calibration = std::make_shared<nebula::drivers::RobosenseCalibrationConfiguration>();
    calibration->set_channel_size(
      model == SensorModel::ROBOSENSE_EM4   ? 520
      : model == SensorModel::ROBOSENSE_EMX ? 192
      : model == SensorModel::ROBOSENSE_E1  ? 128
                                            : 32);
    calibration->create_corrected_channels();
    nebula::ros::RobosenseDecoderWrapper wrapper(node.get(), hw, configuration(model), calibration);
    const bool directional = nebula::drivers::is_directional_robosense(model);
    const std::string topic = directional ? "robosense_packets_extended" : "robosense_packets";
    const std::string type =
      directional ? "nebula_msgs/msg/NebulaPackets" : "robosense_msgs/msg/RobosenseScan";
    const auto topics = wait_for_graph(
      [&] {
        return node->get_node_graph_interface()->get_publisher_names_and_types_by_node(
          node->get_name(), node->get_namespace());
      },
      [&](const auto & value) {
        const auto it = value.find(ns + "/" + topic);
        return it != value.end() &&
               std::find(it->second.begin(), it->second.end(), type) != it->second.end();
      });
    const auto it = topics.find(ns + "/" + topic);
    ASSERT_NE(it, topics.end());
    EXPECT_NE(std::find(it->second.begin(), it->second.end(), type), it->second.end());
  }
}

std::unique_ptr<nebula_msgs::msg::NebulaPacket> e1_packet(uint16_t sequence)
{
  nebula::drivers::E1::packet_t raw{};
  const uint8_t magic[]{0x55, 0xaa, 0x5a, 0xa5};
  std::memcpy(&raw.header, magic, sizeof(magic));
  raw.header.pkt_seq = sequence;
  raw.header.return_mode = 4;
  raw.header.timestamp.seconds = 100;
  for (auto & block : raw.body.blocks) {
    block.units[0].distance = 200;
    block.units[0].x = 32767;
  }
  auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  packet->stamp.sec = 100;
  packet->data.resize(sizeof(raw));
  std::memcpy(packet->data.data(), &raw, sizeof(raw));
  return packet;
}

TEST_F(RobosenseContractTest, LatePointSubscriberReceivesTheCompleteBufferedFrame)
{
  auto node = std::make_shared<rclcpp::Node>(
    "late_subscriber_contract_" + std::to_string(getpid()), "/late_subscriber");
  nebula::ros::RobosenseDecoderWrapper wrapper(
    node.get(), nullptr, configuration(nebula::drivers::SensorModel::ROBOSENSE_E1), nullptr);
  for (uint16_t sequence = 1; sequence <= 20; ++sequence)
    wrapper.process_cloud_packet(e1_packet(sequence));
  sensor_msgs::msg::PointCloud2::SharedPtr cloud;
  auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "robosense_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr value) { cloud = value; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GT(sub->get_publisher_count(), 0U);
  wrapper.process_cloud_packet(e1_packet(1));
  while (!cloud && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(cloud);
  EXPECT_EQ(cloud->width * cloud->height, 20U * 96U);
  EXPECT_EQ(cloud->header.frame_id, "contract_lidar");
}
}  // namespace

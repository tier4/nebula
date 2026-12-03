// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include <nebula_core_ros/rclcpp_logger.hpp>
#include <nebula_robosense/decoder_wrapper.hpp>
#include <nebula_robosense/hw_monitor_wrapper.hpp>
#include <nebula_robosense/robosense_ros_wrapper.hpp>
#include <nebula_robosense_decoders/decoders/bpearl_v3.hpp>
#include <nebula_robosense_decoders/decoders/bpearl_v4.hpp>
#include <nebula_robosense_decoders/decoders/e1.hpp>
#include <nebula_robosense_decoders/decoders/em4.hpp>
#include <nebula_robosense_decoders/decoders/emx.hpp>
#include <nebula_robosense_decoders/decoders/helios.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <robosense_msgs/msg/robosense_packet.hpp>

#include <arpa/inet.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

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

TEST_F(RobosenseContractTest, MechanicalParametersRemainRequired)
{
  for (const std::string missing : {"gnss_port", "scan_phase", "dual_return_distance_threshold"}) {
    std::vector<rclcpp::Parameter> parameters{{"sensor_model", "Helios"},
                                              {"return_mode", "Strongest"},
                                              {"frame_id", "lidar"},
                                              {"host_ip", "127.0.0.1"},
                                              {"sensor_ip", "127.0.0.1"},
                                              {"data_port", 6699},
                                              {"gnss_port", 7788},
                                              {"scan_phase", 0.0},
                                              {"dual_return_distance_threshold", 0.1},
                                              {"launch_hw", false}};
    parameters.erase(
      std::remove_if(
        parameters.begin(), parameters.end(),
        [&](const auto & parameter) { return parameter.get_name() == missing; }),
      parameters.end());
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    EXPECT_THROW(nebula::ros::RobosenseRosWrapper node(options), std::exception) << missing;
  }
}

TEST_F(RobosenseContractTest, InfoPortAliasRequiresAgreementAndDirectionalDefaultsRemainUsable)
{
  const std::vector<rclcpp::Parameter> parameters{
    {"sensor_model", "E1"},   {"return_mode", "Strongest"}, {"frame_id", "lidar"},
    {"host_ip", "127.0.0.1"}, {"sensor_ip", "127.0.0.2"},   {"data_port", 6699},
    {"launch_hw", false}};
  for (const auto legacy : {false, true}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    if (legacy) options.append_parameter_override("gnss_port", 7788);
    auto node = std::make_shared<nebula::ros::RobosenseRosWrapper>(options);
    EXPECT_EQ(node->get_parameter(legacy ? "gnss_port" : "info_port").as_int(), 7788);
  }
  for (const auto port : {7788, 7789}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    options.append_parameter_override("info_port", 7788);
    options.append_parameter_override("gnss_port", port);
    if (port == 7788) {
      EXPECT_NO_THROW(nebula::ros::RobosenseRosWrapper node(options));
    } else {
      EXPECT_THROW(nebula::ros::RobosenseRosWrapper node(options), std::runtime_error);
    }
  }
}

TEST_F(RobosenseContractTest, MonitorPublishesFreshAndStaleSensorDiagnostics)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("diag_span", 100);
  auto node = std::make_shared<rclcpp::Node>("monitor_contract", options);
  std::shared_ptr<const nebula::drivers::RobosenseSensorConfiguration> config =
    std::make_shared<nebula::drivers::RobosenseSensorConfiguration>();
  nebula::ros::RobosenseHwMonitorWrapper monitor(node.get(), config);
  std::vector<diagnostic_msgs::msg::DiagnosticStatus> statuses;
  auto subscription = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", 10, [&](const diagnostic_msgs::msg::DiagnosticArray & message) {
      for (const auto & status : message.status) {
        if (status.name.find("robosense_status") != std::string::npos) statuses.push_back(status);
      }
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (statuses.empty() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_FALSE(statuses.empty());
  EXPECT_EQ(statuses.back().level, diagnostic_msgs::msg::DiagnosticStatus::STALE);
  statuses.clear();
  while (
    (statuses.empty() || statuses.back().level != diagnostic_msgs::msg::DiagnosticStatus::OK) &&
    std::chrono::steady_clock::now() < deadline) {
    monitor.diagnostics_callback({{"sync_status", "success"}, {"serial_number", "fixture"}});
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_FALSE(statuses.empty());
  EXPECT_EQ(statuses.back().level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_TRUE(
    std::any_of(
      statuses.back().values.begin(), statuses.back().values.end(),
      [](const auto & value) { return value.key == "serial_number" && value.value == "fixture"; }));
}

template <typename Sensor>
robosense_msgs::msg::RobosenseInfoPacket mechanical_info()
{
  typename Sensor::info_t raw{};
  raw.return_mode = 5;  // Last, deliberately different from the Strongest configuration.
  raw.ethernet.dest_pc_ip.first_octet = 192;
  raw.ethernet.dest_pc_ip.second_octet = 168;
  raw.ethernet.dest_pc_ip.third_octet = 200;
  raw.ethernet.dest_pc_ip.fourth_octet = 2;
  robosense_msgs::msg::RobosenseInfoPacket message;
  static_assert(sizeof(raw) <= std::tuple_size<decltype(message.packet.data)>::value);
  std::memcpy(message.packet.data.data(), &raw, sizeof(raw));
  return message;
}

template <typename Sensor>
std::unique_ptr<nebula_msgs::msg::NebulaPacket> mechanical_packet(uint16_t azimuth);

TEST_F(RobosenseContractTest, MechanicalReplayReportsStartupDiagnosticsAndPublishesClouds)
{
  for (const std::string model : {"Helios", "Bpearl"}) {
    const auto suffix = model + "_" + std::to_string(getpid());
    const auto ns = "/mechanical_replay_" + suffix;
    std::vector<std::string> messages;
    std::string logger_name;
    auto observer = std::make_shared<rclcpp::Node>("observer_" + suffix, ns);
    auto logs = observer->create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", rclcpp::QoS(100).reliable(), [&](const rcl_interfaces::msg::Log & log) {
        if (log.name == logger_name) messages.push_back(log.msg);
      });
    rclcpp::NodeOptions options;
    options.arguments(
      {"--ros-args", "--params-file",
       std::string(TEST_ROBOSENSE_CONFIG_DIR) + "/" + model + ".param.yaml", "-r", "__ns:=" + ns,
       "-r", "__node:=decoder_" + suffix});
    options.append_parameter_override("launch_hw", false);
    options.append_parameter_override("return_mode", "Strongest");
    auto node = std::make_shared<nebula::ros::RobosenseRosWrapper>(options);
    logger_name = node->get_logger().get_name();
    auto publisher = observer->create_publisher<robosense_msgs::msg::RobosenseInfoPacket>(
      "robosense_info_packets", 10);
    auto scan_publisher = observer->create_publisher<robosense_msgs::msg::RobosenseScan>(
      "robosense_packets", rclcpp::SensorDataQoS());
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    auto points = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
      "robosense_points", rclcpp::SensorDataQoS(),
      [&](sensor_msgs::msg::PointCloud2::SharedPtr value) { cloud = value; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(observer);
    executor.add_node(node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    const auto ready = [&] {
      const auto endpoints = observer->get_publishers_info_by_topic("/rosout");
      return publisher->get_subscription_count() > 0 &&
             scan_publisher->get_subscription_count() > 0 &&
             std::any_of(endpoints.begin(), endpoints.end(), [&](const auto & endpoint) {
               return endpoint.node_name() == node->get_name();
             });
    };
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(ready()) << model;
    publisher->publish(
      model == "Helios" ? mechanical_info<nebula::drivers::Helios>()
                        : mechanical_info<nebula::drivers::BpearlV4>());
    const auto count = [&](const std::string & text) {
      return std::count_if(messages.begin(), messages.end(), [&](const auto & message) {
        return message.find(text) != std::string::npos;
      });
    };
    const auto reported = [&] {
      return count("Return mode mismatch") && count("Network config mismatch") &&
             count("Sensor time sync") && count("Initialized decoder wrapper");
    };
    while (!reported() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(reported()) << model;
    EXPECT_EQ(count("Return mode mismatch"), 1);
    EXPECT_EQ(count("Network config mismatch"), 1);
    EXPECT_EQ(count("Sensor time sync"), 1);
    EXPECT_EQ(count("Applied calibration from info packets"), 0);
    while (points->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_GT(points->get_publisher_count(), 0U);
    robosense_msgs::msg::RobosenseScan scan;
    for (const uint16_t azimuth : {100, 35900, 0}) {
      const auto packet = model == "Helios" ? mechanical_packet<nebula::drivers::Helios>(azimuth)
                                            : mechanical_packet<nebula::drivers::BpearlV4>(azimuth);
      robosense_msgs::msg::RobosensePacket legacy;
      legacy.stamp = packet->stamp;
      ASSERT_EQ(packet->data.size(), legacy.data.size());
      std::copy(packet->data.begin(), packet->data.end(), legacy.data.begin());
      scan.packets.push_back(legacy);
    }
    scan_publisher->publish(scan);
    while (!cloud && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(cloud);
    EXPECT_GT(cloud->width * cloud->height, 0U);
    EXPECT_EQ(cloud->header.frame_id, "robosense");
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

class LoopbackSender
{
public:
  LoopbackSender()
  {
    fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd_ < 0) throw std::runtime_error("Cannot create loopback sender");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    inet_pton(AF_INET, "127.0.0.2", &address.sin_addr);
    if (bind(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
      close(fd_);
      throw std::runtime_error("Cannot bind loopback sender");
    }
    socklen_t size = sizeof(address);
    if (getsockname(fd_, reinterpret_cast<sockaddr *>(&address), &size) != 0) {
      close(fd_);
      throw std::runtime_error("Cannot read loopback sender port");
    }
    port_ = ntohs(address.sin_port);
  }
  ~LoopbackSender() { close(fd_); }
  LoopbackSender(const LoopbackSender &) = delete;
  LoopbackSender & operator=(const LoopbackSender &) = delete;
  uint16_t port() const { return port_; }
  void send(uint16_t port, const std::vector<uint8_t> & bytes) const
  {
    sockaddr_in destination{};
    destination.sin_family = AF_INET;
    destination.sin_port = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &destination.sin_addr);
    ASSERT_EQ(
      sendto(
        fd_, bytes.data(), bytes.size(), 0, reinterpret_cast<sockaddr *>(&destination),
        sizeof(destination)),
      static_cast<ssize_t>(bytes.size()));
  }

private:
  int fd_;
  uint16_t port_;
};

template <typename Packet>
std::vector<uint8_t> packet_bytes(const Packet & packet)
{
  std::vector<uint8_t> bytes(sizeof(packet));
  std::memcpy(bytes.data(), &packet, sizeof(packet));
  return bytes;
}

template <typename Sensor>
void expect_directional_ros_session(const std::string & model, bool live)
{
  SCOPED_TRACE(model + (live ? " live" : " replay"));
  LoopbackSender data_sender, info_sender;
  const std::string ns = "/session_" + model + (live ? "_live" : "_replay");
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  options.parameter_overrides(
    {{"sensor_model", model},
     {"return_mode", "Strongest"},
     {"frame_id", "session_lidar"},
     {"host_ip", "127.0.0.1"},
     {"sensor_ip", "127.0.0.2"},
     {"data_port", static_cast<int>(data_sender.port())},
     {"info_port", static_cast<int>(info_sender.port())},
     {"diag_span", 1000},
     {"launch_hw", live}});
  auto node = std::make_shared<nebula::ros::RobosenseRosWrapper>(options);
  auto observer = std::make_shared<rclcpp::Node>("observer", ns);
  sensor_msgs::msg::PointCloud2::SharedPtr cloud;
  auto points = observer->create_subscription<sensor_msgs::msg::PointCloud2>(
    "robosense_points", rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::PointCloud2::SharedPtr value) { cloud = value; });
  bool calibrated = false;
  auto logs = observer->create_subscription<rcl_interfaces::msg::Log>(
    "/rosout", 100, [&](const rcl_interfaces::msg::Log & record) {
      if (
        record.name == node->get_logger().get_name() &&
        record.msg.find("Applied calibration from info packets") != std::string::npos)
        calibrated = true;
    });
  size_t info_received = 0;
  auto info_subscription = live
                             ? observer->create_subscription<nebula_msgs::msg::NebulaPacket>(
                                 "robosense_info_packets_extended", 10,
                                 [&](const nebula_msgs::msg::NebulaPacket &) { ++info_received; })
                             : nullptr;
  auto info_publisher = !live ? observer->create_publisher<nebula_msgs::msg::NebulaPacket>(
                                  "robosense_info_packets_extended", 10)
                              : nullptr;
  auto packets_publisher = !live ? observer->create_publisher<nebula_msgs::msg::NebulaPackets>(
                                     "robosense_packets_extended", rclcpp::SensorDataQoS())
                                 : nullptr;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  executor.add_node(observer);
  const auto await = [&](auto ready) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return ready();
  };
  ASSERT_TRUE(await([&] {
    return points->get_publisher_count() > 0 && logs->get_publisher_count() > 0 &&
           (live ? info_subscription->get_publisher_count() > 0
                 : info_publisher->get_subscription_count() > 0 &&
                     packets_publisher->get_subscription_count() > 0);
  }));
  const auto send_info = [&](const auto & raw) {
    const auto bytes = packet_bytes(raw);
    if (live) {
      info_sender.send(info_sender.port(), bytes);
    } else {
      nebula_msgs::msg::NebulaPacket message;
      message.data = bytes;
      info_publisher->publish(message);
    }
  };
  if constexpr (std::is_same_v<Sensor, nebula::drivers::E1>) {
    nebula::drivers::robosense_packet::e1::InfoPacket status{};
    status.time_mode = 3;
    status.time_sync_status = 1;
    send_info(status);
  } else if constexpr (std::is_same_v<Sensor, nebula::drivers::EM4>) {
    nebula::drivers::robosense_packet::em4::InfoPacket status{};
    status.wave_mode = 4;
    status.time_sync_status = 1;
    send_info(status);
    send_info(nebula::drivers::robosense_packet::em4::InfoPacket2{});
  } else {
    nebula::drivers::robosense_packet::emx::InfoPacket256 status{};
    status.return_mode = 4;
    status.time_sync_status = 1;
    send_info(status);
    send_info(nebula::drivers::robosense_packet::emx::InfoPacket2{});
  }
  ASSERT_TRUE(
    await([&] { return calibrated && (!live || info_received >= (model == "E1" ? 1U : 2U)); }));
  const auto changed = node->set_parameters_atomically(
    {{"frame_id", "updated_lidar"}, {"dual_return_distance_threshold", 0.2}});
  ASSERT_TRUE(changed.successful) << changed.reason;
  // Calibration replacement creates a new publisher; wait for its DDS endpoint as well.
  ASSERT_TRUE(await([&] { return points->get_publisher_count() > 0; }));
  nebula_msgs::msg::NebulaPackets batch;
  for (uint16_t index = 1; index <= 21; ++index) {
    typename Sensor::packet_t raw{};
    const uint8_t magic[]{0x55, 0xaa, 0x5a, 0xa5};
    std::memcpy(&raw.header, magic, sizeof(magic));
    raw.header.pkt_seq = index == 21 ? 1 : index;
    raw.header.return_mode = 4;
    raw.header.timestamp.seconds = 100;
    for (auto & block : raw.body.blocks) {
      block.units[0].distance = 400;
      if constexpr (std::is_same_v<Sensor, nebula::drivers::E1>) block.units[0].x = 32767;
    }
    nebula_msgs::msg::NebulaPacket message;
    message.stamp.sec = 100;
    message.data = packet_bytes(raw);
    if (live)
      data_sender.send(data_sender.port(), message.data);
    else
      batch.packets.push_back(message);
  }
  if (!live) packets_publisher->publish(batch);
  ASSERT_TRUE(await([&] { return static_cast<bool>(cloud); }));
  EXPECT_EQ(cloud->header.frame_id, "updated_lidar");
  EXPECT_EQ(cloud->header.stamp.sec, 100);
  EXPECT_EQ(cloud->width * cloud->height, 20U * Sensor::packet_t::n_blocks);
}

TEST_F(RobosenseContractTest, DirectionalLiveAndReplaySessionsProduceCalibratedClouds)
{
  for (const bool live : {false, true}) {
    expect_directional_ros_session<nebula::drivers::E1>("E1", live);
    expect_directional_ros_session<nebula::drivers::EM4>("EM4", live);
    expect_directional_ros_session<nebula::drivers::EMX>("EMX", live);
  }
}

template <typename Sensor>
std::unique_ptr<nebula_msgs::msg::NebulaPacket> mechanical_packet(uint16_t azimuth)
{
  typename Sensor::packet_t raw{};
  if constexpr (std::is_same_v<Sensor, nebula::drivers::BpearlV3>) {
    raw.header.timestamp.year = 24;
    raw.header.timestamp.month = 1;
    raw.header.timestamp.day = 1;
  } else {
    raw.header.timestamp.seconds = 100;
  }
  for (auto & block : raw.body.blocks) {
    block.azimuth = azimuth;
    for (auto & unit : block.units) {
      unit.distance = 400;
      unit.reflectivity = 42;
    }
  }
  auto packet = std::make_unique<nebula_msgs::msg::NebulaPacket>();
  packet->stamp.sec = 100;
  packet->data.resize(sizeof(raw));
  std::memcpy(packet->data.data(), &raw, sizeof(raw));
  return packet;
}

TEST_F(RobosenseContractTest, RecordingPublishesBothPacketContractsAndAllCloudFormats)
{
  using nebula::drivers::SensorModel;
  for (const auto model :
       {SensorModel::ROBOSENSE_HELIOS, SensorModel::ROBOSENSE_BPEARL_V3,
        SensorModel::ROBOSENSE_BPEARL_V4, SensorModel::ROBOSENSE_E1}) {
    auto node = std::make_shared<rclcpp::Node>("recording_data", "/recording_data");
    auto logger = std::make_shared<nebula::drivers::loggers::RclcppLogger>(node->get_logger());
    auto hw = std::make_shared<nebula::drivers::RobosenseHwInterface>(logger);
    auto calibration = std::make_shared<nebula::drivers::RobosenseCalibrationConfiguration>();
    calibration->set_channel_size(32);
    for (auto & correction : calibration->calibration) {
      correction.elevation = 0;
      correction.azimuth = 0;
    }
    calibration->create_corrected_channels();
    nebula::ros::RobosenseDecoderWrapper wrapper(node.get(), hw, configuration(model), calibration);
    std::vector<sensor_msgs::msg::PointCloud2> clouds;
    std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subscriptions;
    for (const auto topic : {"robosense_points", "aw_points", "aw_points_ex"}) {
      subscriptions.push_back(node->create_subscription<sensor_msgs::msg::PointCloud2>(
        topic, rclcpp::SensorDataQoS(),
        [&](const sensor_msgs::msg::PointCloud2 & value) { clouds.push_back(value); }));
    }
    size_t recorded_packets = 0;
    rclcpp::SubscriptionBase::SharedPtr packets;
    if (model == SensorModel::ROBOSENSE_E1) {
      packets = node->create_subscription<nebula_msgs::msg::NebulaPackets>(
        "robosense_packets_extended", rclcpp::SensorDataQoS(),
        [&](const nebula_msgs::msg::NebulaPackets & message) {
          recorded_packets += message.packets.size();
          EXPECT_EQ(message.packets.front().stamp.sec, 100);
        });
    } else {
      packets = node->create_subscription<robosense_msgs::msg::RobosenseScan>(
        "robosense_packets", rclcpp::SensorDataQoS(),
        [&](const robosense_msgs::msg::RobosenseScan & message) {
          recorded_packets += message.packets.size();
          EXPECT_EQ(message.packets.front().stamp.sec, 100);
        });
    }
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    const auto ready = [&] {
      return packets->get_publisher_count() > 0 &&
             std::all_of(subscriptions.begin(), subscriptions.end(), [](const auto & sub) {
               return sub->get_publisher_count() > 0;
             });
    };
    while (!ready() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(ready());
    const auto emit = [&](uint16_t phase) {
      if (model == SensorModel::ROBOSENSE_E1)
        wrapper.process_cloud_packet(e1_packet(phase));
      else if (model == SensorModel::ROBOSENSE_HELIOS)
        wrapper.process_cloud_packet(mechanical_packet<nebula::drivers::Helios>(phase));
      else if (model == SensorModel::ROBOSENSE_BPEARL_V3)
        wrapper.process_cloud_packet(mechanical_packet<nebula::drivers::BpearlV3>(phase));
      else
        wrapper.process_cloud_packet(mechanical_packet<nebula::drivers::BpearlV4>(phase));
    };
    if (model == SensorModel::ROBOSENSE_E1) {
      for (uint16_t sequence = 1; sequence <= 20; ++sequence) emit(sequence);
      emit(1);
    } else {
      emit(100);
      emit(35900);
      emit(0);
    }
    while ((clouds.size() < 3 || recorded_packets == 0) &&
           std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(clouds.size(), 3U) << static_cast<int>(model);
    EXPECT_GT(recorded_packets, 0U);
    for (const auto & cloud : clouds) {
      EXPECT_GT(cloud.width * cloud.height, 0U);
      EXPECT_EQ(cloud.header.frame_id, "contract_lidar");
    }
  }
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

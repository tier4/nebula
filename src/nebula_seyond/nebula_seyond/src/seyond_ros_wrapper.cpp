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

#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <nebula_seyond/hw_interface_wrapper.hpp>
#include <nebula_seyond/hw_monitor_wrapper.hpp>
#include <nebula_seyond/seyond_ros_wrapper.hpp>
#include <nebula_seyond_decoders/seyond_decoder_settings.hpp>
#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <boost/format.hpp>

#include <algorithm>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nebula::ros
{

namespace
{
// SDK 3.103.8 InnoTimestampSyncType / InnoLidarStatus wire values.
constexpr uint8_t k_ptp_initializing = 6;
constexpr uint8_t k_ptp_locked = 7;
constexpr uint8_t k_ptp_unlocked = 8;
constexpr uint8_t k_ptp_lost = 14;
constexpr uint8_t k_lidar_failed = 3;
// Bound raw recording buffers even when no frame completes (~5 MiB at the 10 kB UDP MTU).
constexpr size_t k_max_recorded_packets = 512;

builtin_interfaces::msg::Time clamp_ros_time(uint64_t timestamp_ns)
{
  builtin_interfaces::msg::Time stamp{};
  const uint64_t max_ros_time_ns =
    static_cast<uint64_t>(std::numeric_limits<int32_t>::max()) * 1000000000ULL + 999999999ULL;
  const uint64_t clamped_timestamp_ns = std::min(timestamp_ns, max_ros_time_ns);
  stamp.sec = static_cast<int32_t>(clamped_timestamp_ns / 1000000000ULL);
  stamp.nanosec = static_cast<uint32_t>(clamped_timestamp_ns % 1000000000ULL);
  return stamp;
}

nebula::drivers::SeyondCalibrationData load_calibration_file_or_throw(
  const std::string & calibration_file)
{
  auto calibration_or_error =
    nebula::drivers::SeyondCalibrationData::load_from_file(calibration_file);
  if (!calibration_or_error.has_value()) {
    throw std::runtime_error(
      "Failed to load Seyond calibration file '" + calibration_file +
      "': " + calibration_or_error.error().message);
  }
  return calibration_or_error.value();
}

void save_calibration_if_missing(
  const rclcpp::Logger & logger, const nebula::drivers::SeyondCalibrationData & calibration,
  const std::string & calibration_file)
{
  if (calibration_file.empty()) {
    return;
  }

  const std::filesystem::path calibration_path{calibration_file};
  std::error_code error;
  if (std::filesystem::exists(calibration_path, error)) {
    return;
  }
  if (error) {
    RCLCPP_WARN(
      logger, "Could not check Seyond calibration file '%s': %s", calibration_file.c_str(),
      error.message().c_str());
    return;
  }

  if (
    calibration.angle_hv_table.empty() && calibration.geo_yaml.empty() &&
    calibration.sn_yaml.empty() && calibration.v_angle_offset == 0.0) {
    RCLCPP_WARN(
      logger,
      "Seyond calibration file '%s' does not exist, but fetched calibration is empty. Not saving.",
      calibration_file.c_str());
    return;
  }

  const auto parent_path = calibration_path.parent_path();
  if (!parent_path.empty()) {
    std::filesystem::create_directories(parent_path, error);
    if (error) {
      RCLCPP_WARN(
        logger, "Could not create Seyond calibration directory '%s': %s",
        parent_path.string().c_str(), error.message().c_str());
      return;
    }
  }

  auto save_result = calibration.save_to_file(calibration_file);
  if (!save_result.has_value()) {
    RCLCPP_WARN(
      logger, "Failed to save Seyond calibration file '%s': %s", calibration_file.c_str(),
      save_result.error().message.c_str());
    return;
  }

  RCLCPP_INFO(
    logger, "Saved Seyond calibration fetched from sensor to '%s'", calibration_file.c_str());
}

}  // namespace

SeyondRosWrapper::SeyondRosWrapper(const rclcpp::NodeOptions & options)
: nebula::agnocast_wrapper::Node("seyond_ros_wrapper", options),
  diagnostic_updater_((declare_parameter<bool>("diagnostic_updater.use_fqn", true), this))
{
  declare_parameters();
  get_parameters();

  diagnostic_updater_.setHardwareID(config_.connection.sensor_ip);

  cloud_pub_ =
    create_publisher<sensor_msgs::msg::PointCloud2>("seyond_points", rclcpp::SensorDataQoS());
  aw_points_pub_ =
    create_publisher<sensor_msgs::msg::PointCloud2>("aw_points", rclcpp::SensorDataQoS());
  aw_points_ex_pub_ =
    create_publisher<sensor_msgs::msg::PointCloud2>("aw_points_ex", rclcpp::SensorDataQoS());
  packets_pub_ =
    create_publisher<nebula_msgs::msg::NebulaPackets>("seyond_packets", rclcpp::SensorDataQoS());

  current_packets_msg_ = std::make_unique<nebula_msgs::msg::NebulaPackets>();
  current_packets_msg_->header.frame_id = config_.frame_id;

  nebula::drivers::SeyondCalibrationData calibration{};
  std::string calibration_source{"defaults"};

  if (launch_hw_) {
    auto config_ptr = std::make_shared<const nebula::drivers::SeyondSensorConfiguration>(config_);
    try {
      hw_interface_wrapper_ = std::make_unique<SeyondHwInterfaceWrapper>(this, config_ptr);
      hw_interface_ = hw_interface_wrapper_->hw_interface();
      hw_interface_->register_scan_callback(
        std::bind(
          &SeyondRosWrapper::receive_packet_callback, this, std::placeholders::_1,
          std::placeholders::_2));
      if (config_.setup_sensor) {
        hw_monitor_wrapper_ = std::make_unique<SeyondHwMonitorWrapper>(
          this, diagnostic_updater_, hw_interface_, config_ptr);
      }
      calibration = *hw_interface_wrapper_->calibration();
      if (
        calibration.angle_hv_table.empty() && !calibration_file_.empty() &&
        std::filesystem::exists(calibration_file_)) {
        calibration = load_calibration_file_or_throw(calibration_file_);
        calibration_source = calibration_file_;
      }
      if (calibration_source == "defaults") {
        calibration_source = config_.setup_sensor ? "sensor" : "defaults (passive UDP)";
      }
      if (config_.setup_sensor)
        save_calibration_if_missing(get_logger(), calibration, calibration_file_);
    } catch (const std::exception & ex) {
      throw std::runtime_error(
        std::string("Failed to initialize Seyond hardware wrappers: ") + ex.what());
    }
  } else {
    RCLCPP_INFO(get_logger(), "Hardware connection disabled");
    packets_sub_ = create_subscription<nebula_msgs::msg::NebulaPackets>(
      "seyond_packets", rclcpp::SensorDataQoS(),
      std::bind(&SeyondRosWrapper::receive_packets_ros_callback, this, std::placeholders::_1));

    if (!calibration_file_.empty()) {
      calibration = load_calibration_file_or_throw(calibration_file_);
      calibration_source = calibration_file_;
    }
  }

  RCLCPP_INFO(
    get_logger(),
    "Seyond calibration source: %s, angle_hv_table_bytes=%zu, geo_yaml_bytes=%zu, "
    "sn_yaml_bytes=%zu, v_angle_offset=%.3f",
    calibration_source.c_str(), calibration.angle_hv_table.size(), calibration.geo_yaml.size(),
    calibration.sn_yaml.size(), calibration.v_angle_offset);
  if (
    (config_.sensor_model == nebula::drivers::SeyondSensorModel::ROBIN_W ||
     config_.sensor_model == nebula::drivers::SeyondSensorModel::ROBIN_E1X ||
     config_.sensor_model == nebula::drivers::SeyondSensorModel::HUMMINGBIRD_D1) &&
    calibration.angle_hv_table.empty()) {
    RCLCPP_WARN(
      get_logger(),
      "Seyond anglehv calibration table is empty. Compact point packets will be rejected; "
      "enhanced packets carry beam angles and remain decodable.");
  }

  decoder_ = std::make_unique<nebula::drivers::SeyondDecoder>(
    config_,
    std::bind(&SeyondRosWrapper::publish_cloud, this, std::placeholders::_1, std::placeholders::_2),
    calibration);
  diagnostic_updater_.add("seyond_packets", this, &SeyondRosWrapper::diagnose_packets);

  if (launch_hw_ && hw_interface_) {
    auto status = hw_interface_->sensor_interface_start();
    if (status != nebula::Status::OK) {
      throw std::runtime_error(
        "Failed to start Seyond hardware interface: " + (boost::format("%1%") % status).str());
    } else {
      RCLCPP_INFO(get_logger(), "Seyond hardware interface started successfully");
      const auto state = hw_interface_->receive_state();
      if (!state.control_plane_message.empty()) {
        RCLCPP_WARN(get_logger(), "%s", state.control_plane_message.c_str());
      }
    }
  }
}

SeyondRosWrapper::~SeyondRosWrapper()
{
  if (hw_interface_) hw_interface_->sensor_interface_stop();
  hw_monitor_wrapper_.reset();
}

void SeyondRosWrapper::diagnose_packets(diagnostic_updater::DiagnosticStatusWrapper & diagnostics)
{
  if (hw_interface_) {
    const auto state = hw_interface_->receive_state();
    diagnostics.add("passive_udp", state.passive);
    diagnostics.add("receive_destination_ip", state.destination_ip);
    diagnostics.add("destination_from_sensor", state.destination_from_sensor);
    diagnostics.add("control_plane", state.control_plane_message);
  }
  const auto & telemetry = decoder_->telemetry();
  const auto count = telemetry.packets.load();
  const auto current_time = std::chrono::steady_clock::now();
  const double elapsed =
    std::chrono::duration<double>(current_time - previous_diagnostic_time_).count();
  const auto delta = count - previous_packet_count_;
  diagnostics.add("packets", count);
  diagnostics.add("packet_rate_hz", elapsed > 0 ? delta / elapsed : 0.0);
  diagnostics.add("invalid_packets", telemetry.invalid_packets.load());
  diagnostics.add("unsupported_packets", telemetry.unsupported_packets.load());
  diagnostics.add("sequence_gap_estimate", telemetry.sequence_gaps.load());
  diagnostics.add("missing_calibration_packets", telemetry.missing_calibration_packets.load());
  const auto sync_type = telemetry.timestamp_sync_type.load();
  diagnostics.add("timestamp_sync_type", static_cast<int>(sync_type));
  diagnostics.add("ptp_locked", sync_type == k_ptp_locked);
  diagnostics.add("discarded_scans", telemetry.discarded_scans.load());
  previous_packet_count_ = count;
  previous_diagnostic_time_ = current_time;
  using Level = diagnostic_msgs::msg::DiagnosticStatus;
  if (delta == 0) {
    diagnostics.summary(Level::STALE, "no data packets received in diagnostic interval");
  } else if (telemetry.lidar_status.load() == k_lidar_failed) {
    diagnostics.summary(Level::ERROR, "LiDAR reports failed status");
  } else if (telemetry.missing_calibration_packets.load() != 0) {
    diagnostics.summary(Level::ERROR, "compact packets require a valid model angle table");
  } else if (
    config_.sync_mode == nebula::drivers::SeyondSyncMode::PTP && sync_type != k_ptp_locked) {
    const char * state = sync_type == k_ptp_initializing ? "PTP initializing"
                         : sync_type == k_ptp_unlocked   ? "PTP unlocked"
                         : sync_type == k_ptp_lost       ? "PTP lost"
                                                         : "PTP not active";
    diagnostics.summary(Level::WARN, state);
  } else {
    diagnostics.summary(Level::OK, "receiving data packets");
  }
}

void SeyondRosWrapper::receive_packet_callback(
  std::vector<uint8_t> & packet,
  const nebula::drivers::connections::UdpSocket::RxMetadata & metadata)
{
  const bool has_packets_sub = packets_pub_->get_subscription_count() > 0 ||
                               packets_pub_->get_intra_process_subscription_count() > 0;

  if (has_packets_sub) {
    nebula_msgs::msg::NebulaPacket packet_msg;
    packet_msg.stamp = clamp_ros_time(metadata.timestamp_ns.value_or(0));
    packet_msg.data = packet;

    if (current_packets_msg_->packets.empty()) {
      current_packets_msg_->header.stamp = packet_msg.stamp;
    }
    current_packets_msg_->packets.emplace_back(std::move(packet_msg));
  }

  auto result = decoder_->unpack(packet, metadata.timestamp_ns.value_or(now().nanoseconds()));
  // Bound raw recording even if all points are filtered or layouts are unsupported.
  if (result.scan_complete || current_packets_msg_->packets.size() >= k_max_recorded_packets) {
    if (has_packets_sub && !current_packets_msg_->packets.empty()) {
      packets_pub_->publish(*current_packets_msg_);
    }
    current_packets_msg_ = std::make_unique<nebula_msgs::msg::NebulaPackets>();
    current_packets_msg_->header.frame_id = config_.frame_id;
  }
}

void SeyondRosWrapper::receive_packets_ros_callback(
  NEBULA_MESSAGE_CONST_SHARED_PTR(nebula_msgs::msg::NebulaPackets) packets_msg)
{
  for (auto & packet : packets_msg->packets) {
    decoder_->unpack(packet.data, static_cast<uint64_t>(rclcpp::Time(packet.stamp).nanoseconds()));
  }
}

void SeyondRosWrapper::publish_cloud(
  nebula::drivers::NebulaPointCloudPtr cloud, uint64_t base_timestamp_ns)
{
  if (!cloud || cloud->empty()) {
    return;
  }

  if (
    cloud_pub_->get_subscription_count() == 0 &&
    cloud_pub_->get_intra_process_subscription_count() == 0 &&
    aw_points_pub_->get_subscription_count() == 0 &&
    aw_points_ex_pub_->get_subscription_count() == 0) {
    return;
  }

  auto ros_msg = nebula::ros::to_ros_msg(cloud);

  ros_msg.header.frame_id = config_.frame_id;

  // Decoder selects sensor or recorded/received host scan origin, never publication time.
  ros_msg.header.stamp = clamp_ros_time(base_timestamp_ns);
  if (aw_points_pub_->get_subscription_count() > 0) {
    auto msg =
      nebula::ros::to_ros_msg(nebula::drivers::convert_point_xyzircaedt_to_point_xyzir(*cloud));
    msg.header = ros_msg.header;
    aw_points_pub_->publish(msg);
  }
  if (aw_points_ex_pub_->get_subscription_count() > 0) {
    auto msg = nebula::ros::to_ros_msg(
      nebula::drivers::convert_point_xyzircaedt_to_point_xyziradt(
        *cloud, static_cast<double>(base_timestamp_ns) / 1e9));
    msg.header = ros_msg.header;
    aw_points_ex_pub_->publish(msg);
  }

  cloud_pub_->publish(ros_msg);
}

void SeyondRosWrapper::declare_parameters()
{
  declare_parameter<bool>("launch_hw", true);
  declare_parameter<std::string>("sensor_model", "FalconK");
  declare_parameter<std::string>("host_ip", "172.168.1.100");
  declare_parameter<std::string>("multicast_ip", "");
  declare_parameter<std::string>("sensor_ip", "172.168.1.10");
  declare_parameter<std::string>("netmask", "255.255.255.0");
  declare_parameter<std::string>("gateway", "0.0.0.0");
  declare_parameter<int>("udp_port", 8010);
  declare_parameter<int>("udp_message_port", 8010);
  declare_parameter<int>("udp_status_port", 8010);
  declare_parameter<int>("udp_source_port", 0);
  declare_parameter<bool>("use_sensor_time", false);
  declare_parameter<std::string>("frame_id", "seyond");
  declare_parameter<bool>("setup_sensor", true);
  declare_parameter<std::string>("return_mode", "Single");
  declare_parameter<std::string>("reflectance_mode", "Reflectivity");
  declare_parameter<std::string>("time_sync", "Host");
  declare_parameter<double>("frame_rate", 0.0);
  declare_parameter<double>("horizontal_roi", 10000.0);
  declare_parameter<double>("vertical_roi", 10000.0);
  declare_parameter<std::string>("calibration_file", "");
}

void SeyondRosWrapper::get_parameters()
{
  launch_hw_ = get_parameter("launch_hw").as_bool();

  std::string model_str = get_parameter("sensor_model").as_string();
  config_.sensor_model = nebula::drivers::seyond_sensor_model_from_string(model_str);
  if (config_.sensor_model == nebula::drivers::SeyondSensorModel::UNKNOWN) {
    throw std::invalid_argument("Unknown Seyond sensor model: " + model_str);
  }

  config_.connection.host_ip = get_parameter("host_ip").as_string();
  config_.connection.multicast_ip = get_parameter("multicast_ip").as_string();
  config_.connection.sensor_ip = get_parameter("sensor_ip").as_string();
  config_.connection.netmask = get_parameter("netmask").as_string();
  config_.connection.gateway = get_parameter("gateway").as_string();
  for (const auto & name : {"udp_port", "udp_message_port", "udp_status_port", "udp_source_port"}) {
    const auto value = get_parameter(name).as_int();
    if (value < (std::string(name) == "udp_port" ? 1 : 0) || value > 65535) {
      throw std::invalid_argument(std::string("Invalid Seyond UDP port: ") + name);
    }
  }
  config_.connection.udp_port = static_cast<uint16_t>(get_parameter("udp_port").as_int());
  config_.connection.udp_message_port =
    static_cast<uint16_t>(get_parameter("udp_message_port").as_int());
  config_.connection.udp_status_port =
    static_cast<uint16_t>(get_parameter("udp_status_port").as_int());
  config_.connection.udp_source_port =
    static_cast<uint16_t>(get_parameter("udp_source_port").as_int());
  config_.use_sensor_time = get_parameter("use_sensor_time").as_bool();
  config_.frame_id = get_parameter("frame_id").as_string();
  config_.setup_sensor = get_parameter("setup_sensor").as_bool();
  config_.return_mode =
    nebula::drivers::return_mode_from_string_seyond(get_parameter("return_mode").as_string());
  if (config_.return_mode == nebula::drivers::ReturnMode::UNKNOWN) {
    throw std::invalid_argument("Invalid Seyond return_mode");
  }
  config_.reflectance_mode = nebula::drivers::reflectance_mode_from_string_seyond(
    get_parameter("reflectance_mode").as_string());
  config_.sync_mode =
    nebula::drivers::sync_mode_from_string_seyond(get_parameter("time_sync").as_string());
  config_.frame_rate = get_parameter("frame_rate").as_double();
  config_.horizontal_roi = get_parameter("horizontal_roi").as_double();
  config_.vertical_roi = get_parameter("vertical_roi").as_double();
  calibration_file_ = get_parameter("calibration_file").as_string();
  const auto validation = nebula::drivers::validate_decoder_settings(config_);
  if (!validation.has_value()) throw std::invalid_argument(validation.error());
}

}  // namespace nebula::ros

RCLCPP_COMPONENTS_REGISTER_NODE(nebula::ros::SeyondRosWrapper)

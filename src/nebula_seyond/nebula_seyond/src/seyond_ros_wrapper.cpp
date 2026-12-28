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

#include <nebula_core_common/util/string_conversions.hpp>
#include <nebula_core_ros/parameter_descriptors.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <nebula_seyond/hw_interface_wrapper.hpp>
#include <nebula_seyond/hw_monitor_wrapper.hpp>
#include <nebula_seyond/seyond_ros_wrapper.hpp>
#include <nebula_seyond_decoders/seyond_decoder_settings.hpp>
#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <boost/format.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace nebula::ros
{

namespace
{
// Vendor InnoTimestampSyncType / InnoLidarStatus wire values.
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

  auto save_result = calibration.save_to_file(calibration_file, false);
  if (!save_result.has_value()) {
    RCLCPP_WARN(
      logger, "Failed to save Seyond calibration file '%s': %s", calibration_file.c_str(),
      save_result.error().message.c_str());
    return;
  }

  RCLCPP_INFO(
    logger, "Saved Seyond calibration fetched from sensor to '%s'", calibration_file.c_str());
}

bool usable_calibration(
  const nebula::drivers::SeyondSensorConfiguration & config,
  const nebula::drivers::SeyondCalibrationData & calibration)
{
  try {
    nebula::drivers::SeyondDecoder probe(config, [](auto, uint64_t) {}, calibration);
    return config.sensor_model == nebula::drivers::SeyondSensorModel::FALCON_K ||
           probe.has_compact_calibration();
  } catch (const std::invalid_argument &) {
    return false;
  }
}

nebula::drivers::SeyondCalibrationData select_calibration(
  const nebula::drivers::SeyondSensorConfiguration & config,
  nebula::drivers::SeyondCalibrationData fetched, const std::string & file, std::string & source)
{
  if (!usable_calibration(config, fetched) && !file.empty() && std::filesystem::exists(file)) {
    auto local = load_calibration_file_or_throw(file);
    if (!usable_calibration(config, local)) {
      throw std::invalid_argument("Local Seyond calibration is invalid for the selected model");
    }
    source = file;
    return local;
  }
  return fetched;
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
      const auto registered = hw_interface_->register_scan_callback(
        std::bind(
          &SeyondRosWrapper::receive_packet_callback, this, std::placeholders::_1,
          std::placeholders::_2));
      if (registered != Status::OK) {
        throw std::runtime_error(
          "Could not register the packet callback: " + util::to_string(registered));
      }
      if (config_.setup_sensor) {
        hw_monitor_wrapper_ = std::make_unique<SeyondHwMonitorWrapper>(
          this, diagnostic_updater_, hw_interface_, config_ptr);
      }
      calibration = select_calibration(
        config_, *hw_interface_wrapper_->calibration(), calibration_file_, calibration_source);
      if (calibration_source == "defaults") {
        calibration_source = config_.setup_sensor ? "sensor" : "defaults (passive UDP)";
      }
      if (config_.setup_sensor && usable_calibration(config_, calibration))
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

  calibration_ = std::move(calibration);
  decoder_ = std::make_unique<nebula::drivers::SeyondDecoder>(
    config_,
    std::bind(&SeyondRosWrapper::publish_cloud, this, std::placeholders::_1, std::placeholders::_2),
    calibration_);
  diagnostic_updater_.add("seyond_packets", this, &SeyondRosWrapper::diagnose_packets);
  parameter_event_cb_ = add_on_set_parameters_callback(
    std::bind(&SeyondRosWrapper::on_parameter_change, this, std::placeholders::_1));
  recovery_service_ = create_service<std_srvs::srv::Trigger>(
    "~/recover", [this](
                   std::shared_ptr<std_srvs::srv::Trigger::Request>,
                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      recover(std::move(response));
    });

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
  std::lock_guard lock(processing_mutex_);
  diagnostics.add("reconfiguration_dropped_packets", reconfiguration_dropped_packets_);
  if (configuration_failed_ || reconfiguring_) {
    diagnostics.summary(
      configuration_failed_ ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                            : diagnostic_msgs::msg::DiagnosticStatus::WARN,
      configuration_failed_ ? "Device configuration failed; decoding paused, call ~/recover"
      : recovering_         ? "Recovering sensor; awaiting a valid cloud"
                            : "Reconfiguring sensor; decoding paused");
    return;
  }
  if (hw_interface_) {
    const auto state = hw_interface_->receive_state();
    diagnostics.add("passive_udp", state.passive);
    diagnostics.add("receive_destination_ip", state.destination_ip);
    diagnostics.add("destination_from_sensor", state.destination_from_sensor);
    diagnostics.add("control_plane", state.control_plane_message);
  }
  const auto & telemetry = decoder_->telemetry();
  const auto count = telemetry.packets.load();
  const auto rejected = telemetry.invalid_packets.load() + telemetry.unsupported_packets.load();
  const auto rejected_delta = rejected - previous_rejected_packet_count_;
  const auto current_time = std::chrono::steady_clock::now();
  const double elapsed =
    std::chrono::duration<double>(current_time - previous_diagnostic_time_).count();
  const auto delta = count - previous_packet_count_;
  diagnostics.add("packets", count);
  diagnostics.add("packet_rate_hz", elapsed > 0 ? delta / elapsed : 0.0);
  diagnostics.add("invalid_packets", telemetry.invalid_packets.load());
  diagnostics.add("unsupported_packets", telemetry.unsupported_packets.load());
  diagnostics.add("ignored_packets", telemetry.ignored_packets.load());
  diagnostics.add("sequence_gap_estimate", telemetry.sequence_gaps.load());
  diagnostics.add("missing_calibration_packets", telemetry.missing_calibration_packets.load());
  const auto sync_type = telemetry.timestamp_sync_type.load();
  diagnostics.add("timestamp_sync_type", static_cast<int>(sync_type));
  diagnostics.add("ptp_locked", sync_type == k_ptp_locked);
  // The sensor's frame-start lock is independent of its clock lock, so it is
  // reported separately and only judged where frame sync was actually asked for.
  const bool frame_sync_requested =
    config_.frame_sync.target_time != nebula::drivers::k_seyond_frame_sync_unchanged;
  const bool frame_sync_locked = telemetry.frame_sync_locked.load();
  diagnostics.add("frame_sync_locked", frame_sync_locked);
  diagnostics.add("discarded_scans", telemetry.discarded_scans.load());
  previous_packet_count_ = count;
  previous_rejected_packet_count_ = rejected;
  previous_diagnostic_time_ = current_time;
  using Level = diagnostic_msgs::msg::DiagnosticStatus;
  if (delta == 0) {
    diagnostics.summary(
      rejected_delta ? Level::ERROR : Level::STALE,
      rejected_delta ? "Only malformed packets received in diagnostic interval"
                     : "no data packets received in diagnostic interval");
  } else if (telemetry.lidar_status.load() == k_lidar_failed) {
    diagnostics.summary(Level::ERROR, "LiDAR reports failed status");
  } else if (telemetry.missing_calibration_packets.load() != 0) {
    diagnostics.summary(Level::ERROR, "compact packets require a valid model angle table");
  } else if (rejected_delta != 0) {
    diagnostics.summary(Level::WARN, "Malformed or unsupported packets received");
  } else if (
    config_.sync_mode == nebula::drivers::SeyondSyncMode::PTP && sync_type != k_ptp_locked) {
    const char * state = sync_type == k_ptp_initializing ? "PTP initializing"
                         : sync_type == k_ptp_unlocked   ? "PTP unlocked"
                         : sync_type == k_ptp_lost       ? "PTP lost"
                                                         : "PTP not active";
    diagnostics.summary(Level::WARN, state);
  } else if (frame_sync_requested && !frame_sync_locked) {
    diagnostics.summary(Level::WARN, "Frame synchronization configured but not locked");
  } else {
    diagnostics.summary(Level::OK, "receiving data packets");
  }
}

void SeyondRosWrapper::receive_packet_callback(
  std::vector<uint8_t> & packet,
  const nebula::drivers::connections::UdpSocket::RxMetadata & metadata)
{
  std::lock_guard lock(processing_mutex_);
  if ((reconfiguring_ && !recovering_) || configuration_failed_) {
    ++reconfiguration_dropped_packets_;
    return;
  }
  const bool has_packets_sub =
    !recovering_ && (packets_pub_->get_subscription_count() > 0 ||
                     packets_pub_->get_intra_process_subscription_count() > 0);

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
  std::lock_guard lock(processing_mutex_);
  if (reconfiguring_ || configuration_failed_) {
    reconfiguration_dropped_packets_ += packets_msg->packets.size();
    return;
  }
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
  if (recovering_) {
    recovery_ready_ = true;
    recovery_condition_.notify_one();
    return;
  }

  // Decoder selects sensor or recorded/received host scan origin, never publication time.
  const auto stamp = clamp_ros_time(base_timestamp_ns);
  if (
    aw_points_pub_->get_subscription_count() > 0 ||
    aw_points_pub_->get_intra_process_subscription_count() > 0) {
    auto msg =
      nebula::ros::to_ros_msg(nebula::drivers::convert_point_xyzircaedt_to_point_xyzir(*cloud));
    msg.header.frame_id = config_.frame_id;
    msg.header.stamp = stamp;
    aw_points_pub_->publish(msg);
  }
  if (
    aw_points_ex_pub_->get_subscription_count() > 0 ||
    aw_points_ex_pub_->get_intra_process_subscription_count() > 0) {
    auto msg = nebula::ros::to_ros_msg(
      nebula::drivers::convert_point_xyzircaedt_to_point_xyziradt(
        *cloud, static_cast<double>(base_timestamp_ns) / 1e9));
    msg.header.frame_id = config_.frame_id;
    msg.header.stamp = stamp;
    aw_points_ex_pub_->publish(msg);
  }

  if (
    cloud_pub_->get_subscription_count() > 0 ||
    cloud_pub_->get_intra_process_subscription_count() > 0) {
    auto msg = nebula::ros::to_ros_msg(cloud);
    msg.header.frame_id = config_.frame_id;
    msg.header.stamp = stamp;
    cloud_pub_->publish(msg);
  }
}

rcl_interfaces::msg::SetParametersResult SeyondRosWrapper::on_parameter_change(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  std::lock_guard config_lock(config_mutex_);
  std::unique_lock processing_lock(processing_mutex_);
  bool device_update_started = false;
  try {
    std::unordered_set<std::string> names;
    for (const auto & parameter : parameters) {
      if (!names.insert(parameter.get_name()).second) {
        throw std::invalid_argument("Duplicate parameter: " + parameter.get_name());
      }
    }
    if (configuration_failed_) {
      throw std::runtime_error(
        "Previous device reconfiguration failed; call ~/recover or restart the node");
    }
    auto candidate = config_;
    std::string value;
    if (get_param(parameters, "return_mode", value)) {
      candidate.return_mode = nebula::drivers::return_mode_from_string_seyond(value);
    }
    if (get_param(parameters, "reflectance_mode", value)) {
      candidate.reflectance_mode = nebula::drivers::reflectance_mode_from_string_seyond(value);
    }
    if (get_param(parameters, "time_sync", value)) {
      candidate.sync_mode = nebula::drivers::sync_mode_from_string_seyond(value);
    }
    get_param(parameters, "frame_id", candidate.frame_id);
    get_param(parameters, "use_sensor_time", candidate.use_sensor_time);
    get_param(parameters, "frame_rate", candidate.frame_rate);
    get_param(parameters, "horizontal_roi", candidate.horizontal_roi);
    get_param(parameters, "vertical_roi", candidate.vertical_roi);
    int64_t frame_sync_target_time = candidate.frame_sync.target_time;
    if (get_param(parameters, "frame_sync_target_time", frame_sync_target_time)) {
      if (
        frame_sync_target_time < nebula::drivers::k_seyond_frame_sync_unchanged ||
        frame_sync_target_time > nebula::drivers::k_seyond_frame_sync_max_target_time) {
        throw std::invalid_argument("frame_sync_target_time must be -1, or 0 to 99");
      }
      candidate.frame_sync.target_time = static_cast<int>(frame_sync_target_time);
    }
    get_param(parameters, "frame_sync_h_angle", candidate.frame_sync.h_angle);
    get_param(parameters, "frame_sync_v_angle", candidate.frame_sync.v_angle);
    get_param(parameters, "frame_sync_precision", candidate.frame_sync.precision);
    if (!nebula::drivers::valid_seyond_control_settings(candidate)) {
      throw std::invalid_argument("Invalid Seyond control settings");
    }
    const auto validation = nebula::drivers::validate_decoder_settings(candidate);
    if (!validation.has_value()) throw std::invalid_argument(validation.error());
    if (nlohmann::json(candidate) == nlohmann::json(config_)) {
      result.successful = true;
      return result;
    }

    // Allocate/validate before touching the device; commit uses only swaps after I/O.
    auto replacement = std::make_unique<nebula::drivers::SeyondDecoder>(
      candidate,
      std::bind(
        &SeyondRosWrapper::publish_cloud, this, std::placeholders::_1, std::placeholders::_2),
      calibration_);
    auto packets = std::make_unique<nebula_msgs::msg::NebulaPackets>();
    packets->header.frame_id = candidate.frame_id;
    auto config = std::make_shared<const nebula::drivers::SeyondSensorConfiguration>(candidate);
    if (hw_interface_wrapper_) {
      reconfiguring_ = true;
      device_update_started = candidate.setup_sensor;
      processing_lock.unlock();
      const auto status = hw_interface_wrapper_->on_config_change(config);
      processing_lock.lock();
      if (status != nebula::Status::OK) {
        throw std::runtime_error(
          "Seyond device reconfiguration failed: " + (boost::format("%1%") % status).str());
      }
    }
    if (hw_monitor_wrapper_) hw_monitor_wrapper_->on_config_change(config);
    std::swap(config_, candidate);
    decoder_.swap(replacement);
    current_packets_msg_.swap(packets);
    previous_packet_count_ = 0;
    previous_rejected_packet_count_ = 0;
    previous_diagnostic_time_ = std::chrono::steady_clock::now();
    reconfiguring_ = false;
    result.successful = true;
  } catch (const std::exception & error) {
    if (!processing_lock.owns_lock()) processing_lock.lock();
    reconfiguring_ = false;
    configuration_failed_ = configuration_failed_ || device_update_started;
    result.successful = false;
    result.reason = error.what();
    if (configuration_failed_) result.reason += "; decoding paused, recover or restart required";
    RCLCPP_WARN(get_logger(), "%s", result.reason.c_str());
  }
  return result;
}

void SeyondRosWrapper::recover(std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::unique_lock config_lock(config_mutex_, std::try_to_lock);
  if (!config_lock.owns_lock()) {
    response->message = "Another configuration/recovery operation is active";
    return;
  }
  std::unique_lock processing_lock(processing_mutex_);
  if (!hw_interface_wrapper_) {
    response->message = "Recovery requires a live UDP driver, not topic replay";
    return;
  }
  reconfiguring_ = true;
  recovering_ = false;
  recovery_ready_ = false;
  processing_lock.unlock();
  try {
    const auto status = hw_interface_wrapper_->recover();
    if (status != nebula::Status::OK) {
      throw std::runtime_error("Sensor setup failed: " + (boost::format("%1%") % status).str());
    }
    std::string source;
    auto calibration =
      config_.setup_sensor
        ? select_calibration(
            config_, *hw_interface_wrapper_->calibration(), calibration_file_, source)
      : calibration_file_.empty() ? calibration_
                                  : load_calibration_file_or_throw(calibration_file_);
    auto replacement = std::make_unique<nebula::drivers::SeyondDecoder>(
      config_,
      std::bind(
        &SeyondRosWrapper::publish_cloud, this, std::placeholders::_1, std::placeholders::_2),
      calibration);
    auto packets = std::make_unique<nebula_msgs::msg::NebulaPackets>();
    packets->header.frame_id = config_.frame_id;
    processing_lock.lock();
    std::swap(calibration_, calibration);
    decoder_.swap(replacement);
    current_packets_msg_.swap(packets);
    configuration_failed_ = false;
    recovering_ = true;
    processing_lock.unlock();
    if (hw_interface_->sensor_interface_start() != nebula::Status::OK) {
      throw std::runtime_error("UDP receiver restart failed");
    }
    processing_lock.lock();
    if (!recovery_condition_.wait_for(
          processing_lock, std::chrono::duration<double>(recovery_timeout_),
          [this] { return recovery_ready_; })) {
      throw std::runtime_error("No valid decoded cloud before the recovery deadline");
    }
    // Warm-up packets/clouds are deliberately not published or recorded.
    current_packets_msg_->packets.clear();
    previous_packet_count_ = 0;
    previous_rejected_packet_count_ = 0;
    previous_diagnostic_time_ = std::chrono::steady_clock::now();
    reconfiguring_ = false;
    recovering_ = false;
    response->success = true;
    response->message = "UDP reception and decoding resumed with the committed configuration";
  } catch (const std::exception & error) {
    if (!processing_lock.owns_lock()) processing_lock.lock();
    configuration_failed_ = true;
    reconfiguring_ = false;
    recovering_ = false;
    processing_lock.unlock();
    response->message = error.what();
    try {
      if (hw_interface_->sensor_interface_stop() != nebula::Status::OK)
        response->message += "; receiver shutdown reported an error";
    } catch (const std::exception & stop_error) {
      response->message += std::string("; receiver shutdown failed: ") + stop_error.what();
    }
    RCLCPP_ERROR(get_logger(), "Recovery failed: %s", response->message.c_str());
  }
}

void SeyondRosWrapper::declare_parameters()
{
  const auto descriptor = param_read_only();
  declare_parameter<bool>("launch_hw", true, descriptor);
  declare_parameter<std::string>("sensor_model", "FalconK", descriptor);
  declare_parameter<std::string>("host_ip", "172.168.1.100", descriptor);
  declare_parameter<std::string>("multicast_ip", "", descriptor);
  declare_parameter<std::string>("sensor_ip", "172.168.1.10", descriptor);
  declare_parameter<std::string>("netmask", "255.255.255.0", descriptor);
  declare_parameter<std::string>("gateway", "", descriptor);
  declare_parameter<int>("udp_port", 8010, descriptor);
  declare_parameter<int>("udp_message_port", 8010, descriptor);
  declare_parameter<int>("udp_status_port", 8010, descriptor);
  declare_parameter<int>("udp_source_port", 0, descriptor);
  declare_parameter<bool>("use_sensor_time", false, param_read_write());
  declare_parameter<std::string>("frame_id", "seyond", param_read_write());
  declare_parameter<bool>("setup_sensor", true, descriptor);
  declare_parameter<bool>("retry_hw", true, descriptor);
  declare_parameter<std::string>("return_mode", "Single", param_read_write());
  declare_parameter<std::string>("reflectance_mode", "Reflectivity", param_read_write());
  declare_parameter<std::string>("time_sync", "Host", param_read_write());
  declare_parameter<double>("frame_rate", 0.0, param_read_write());
  declare_parameter<double>("horizontal_roi", 10000.0, param_read_write());
  declare_parameter<double>("vertical_roi", 10000.0, param_read_write());
  declare_parameter<int>("frame_sync_target_time", -1, param_read_write());
  declare_parameter<double>("frame_sync_h_angle", 0.0, param_read_write());
  declare_parameter<double>("frame_sync_v_angle", 0.0, param_read_write());
  declare_parameter<double>("frame_sync_precision", 0.5, param_read_write());
  declare_parameter<std::string>("calibration_file", "", descriptor);
  declare_parameter<int>("diag_span", 1000, descriptor);
  declare_parameter<double>("recovery_timeout", 10.0, descriptor);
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
  const auto target_time = get_parameter("frame_sync_target_time").as_int();
  if (
    target_time < nebula::drivers::k_seyond_frame_sync_unchanged ||
    target_time > nebula::drivers::k_seyond_frame_sync_max_target_time) {
    throw std::invalid_argument("frame_sync_target_time must be -1 to leave it alone, or 0 to 99");
  }
  config_.frame_sync.target_time = static_cast<int>(target_time);
  config_.frame_sync.h_angle = get_parameter("frame_sync_h_angle").as_double();
  config_.frame_sync.v_angle = get_parameter("frame_sync_v_angle").as_double();
  config_.frame_sync.precision = get_parameter("frame_sync_precision").as_double();
  if (!nebula::drivers::valid_seyond_control_settings(config_)) {
    throw std::invalid_argument("Invalid Seyond control settings");
  }
  calibration_file_ = get_parameter("calibration_file").as_string();
  recovery_timeout_ = get_parameter("recovery_timeout").as_double();
  if (!std::isfinite(recovery_timeout_) || recovery_timeout_ <= 0 || recovery_timeout_ > 120) {
    throw std::invalid_argument("recovery_timeout must be in (0, 120] seconds");
  }
  const auto span = get_parameter("diag_span").as_int();
  if (span <= 0 || span > 65535) {
    throw std::invalid_argument("Seyond diag_span must be between 1 and 65535 milliseconds");
  }
  const auto validation = nebula::drivers::validate_decoder_settings(config_);
  if (!validation.has_value()) throw std::invalid_argument(validation.error());
}

}  // namespace nebula::ros

RCLCPP_COMPONENTS_REGISTER_NODE(nebula::ros::SeyondRosWrapper)

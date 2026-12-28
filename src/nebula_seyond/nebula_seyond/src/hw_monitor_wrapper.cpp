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

#include "nebula_seyond/hw_monitor_wrapper.hpp"

#include <rclcpp/duration.hpp>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace nebula::ros
{

SeyondHwMonitorWrapper::SeyondHwMonitorWrapper(
  nebula::agnocast_wrapper::Node * const parent_node,
  nebula::agnocast_wrapper::diagnostic_updater::Updater & diagnostic_updater,
  const std::shared_ptr<nebula::drivers::SeyondHwInterface> & hw_interface,
  const std::shared_ptr<const nebula::drivers::SeyondSensorConfiguration> & config)
: logger_(parent_node->get_logger().get_child("HwMonitor")),
  status_(Status::NOT_INITIALIZED),
  hw_interface_(hw_interface),
  config_(config),
  parent_node_(parent_node)
{
  const auto span = parent_node->get_parameter("diag_span").as_int();
  diag_span_ms_ = static_cast<uint16_t>(span);
  initialize_diagnostics(diagnostic_updater);
}

void SeyondHwMonitorWrapper::on_config_change(
  const std::shared_ptr<const nebula::drivers::SeyondSensorConfiguration> & new_config)
{
  std::scoped_lock lock(mutex_);
  config_ = new_config;
}

nebula::Status SeyondHwMonitorWrapper::status() const
{
  std::scoped_lock lock(mutex_);
  return status_;
}

void SeyondHwMonitorWrapper::initialize_diagnostics(
  nebula::agnocast_wrapper::diagnostic_updater::Updater & diagnostic_updater)
{
  diagnostic_updater.add("seyond_connection", this, &SeyondHwMonitorWrapper::check_connection);
  diagnostic_updater.add(
    "seyond_configuration", this, &SeyondHwMonitorWrapper::check_configuration);

  // The executor only publishes the latest snapshot; the sensor is polled on
  // its own thread, where each query may wait for its full timeout.
  poller_ = std::thread([this] { poll_sensor(); });
  auto publish = [&diagnostic_updater]() { diagnostic_updater.force_update(); };
  fetch_diagnostics_timer_ =
    parent_node_->create_wall_timer(std::chrono::milliseconds(diag_span_ms_), std::move(publish));
}

SeyondHwMonitorWrapper::~SeyondHwMonitorWrapper()
{
  {
    std::scoped_lock lock(poll_mutex_);
    stop_polling_ = true;
  }
  poll_wakeup_.notify_all();
  if (poller_.joinable()) poller_.join();
}

void SeyondHwMonitorWrapper::poll_sensor()
{
  std::unique_lock lock(poll_mutex_);
  while (!stop_polling_) {
    lock.unlock();
    fetch_diagnostics();
    lock.lock();
    poll_wakeup_.wait_for(
      lock, std::chrono::milliseconds(diag_span_ms_), [this] { return stop_polling_; });
  }
}

void SeyondHwMonitorWrapper::fetch_diagnostics()
{
  MonitorSnapshot snapshot;
  std::string value;
  bool any_success = false;
  std::string first_error;

  auto fetch_attribute = [this, &value, &any_success, &first_error](
                           const std::string & name, std::string & target) {
    value.clear();
    auto status = hw_interface_->get_attribute(name, value);
    if (status == Status::OK) {
      target = value;
      any_success = true;
      return;
    }
    if (first_error.empty()) {
      first_error = name + " fetch failed";
    }
  };

  fetch_attribute("udp_ports_ip", snapshot.udp_ports_ip);
  fetch_attribute("return_mode", snapshot.return_mode);
  fetch_attribute("reflectance_mode", snapshot.reflectance_mode);
  fetch_attribute("frame_rate", snapshot.frame_rate);
  fetch_attribute("v_angle_offset", snapshot.v_angle_offset);
  // Configuration and measured lock state are deliberately separate diagnostics.
  auto sync_config_status = hw_interface_->get_time_sync_configuration(snapshot.time_sync_config);
  auto sync_status = hw_interface_->get_attribute("time_sync_check", snapshot.time_sync_status);
  if (sync_config_status != Status::OK) snapshot.time_sync_config = "unavailable";
  if (sync_status != Status::OK) snapshot.time_sync_status = "unavailable";

  std::scoped_lock lock(mutex_);
  if (any_success) {
    snapshot_ = std::move(snapshot);
    last_error_ = first_error;
    last_update_time_ = parent_node_->get_clock()->now();
    status_ = Status::OK;
  } else {
    last_error_ = first_error.empty() ? std::string{"no diagnostics available"} : first_error;
    status_ = Status::HTTP_CONNECTION_ERROR;
  }
}

void SeyondHwMonitorWrapper::check_connection(
  diagnostic_updater::DiagnosticStatusWrapper & diagnostics)
{
  std::scoped_lock lock(mutex_);

  if (!last_update_time_) {
    diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE, "no diagnostics yet");
    return;
  }

  if (status_ != Status::OK) {
    diagnostics.add("error", last_error_);
    diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "sensor unreachable");
    return;
  }

  diagnostics.add("sensor_ip", config_ ? config_->connection.sensor_ip : std::string{});
  diagnostics.add("udp_ports_ip", snapshot_.udp_ports_ip);

  if (is_stale(*last_update_time_)) {
    diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE, "diagnostics stale");
    return;
  }

  diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "sensor reachable");
}

void SeyondHwMonitorWrapper::check_configuration(
  diagnostic_updater::DiagnosticStatusWrapper & diagnostics)
{
  std::scoped_lock lock(mutex_);

  if (!config_) {
    diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "missing configuration");
    return;
  }

  diagnostics.add("target_sensor_ip", config_->connection.sensor_ip);
  diagnostics.add("target_host_ip", config_->connection.host_ip);
  diagnostics.add("target_udp_port", std::to_string(config_->connection.udp_port));
  diagnostics.add("target_udp_message_port", std::to_string(config_->connection.udp_message_port));
  diagnostics.add("target_udp_status_port", std::to_string(config_->connection.udp_status_port));
  diagnostics.add("current_udp_ports_ip", snapshot_.udp_ports_ip);
  diagnostics.add("current_return_mode", snapshot_.return_mode);
  diagnostics.add("current_reflectance_mode", snapshot_.reflectance_mode);
  diagnostics.add("current_frame_rate", snapshot_.frame_rate);
  diagnostics.add("current_v_angle_offset", snapshot_.v_angle_offset);
  diagnostics.add("time_sync_configuration", snapshot_.time_sync_config);
  diagnostics.add("time_sync_check_raw", snapshot_.time_sync_status);

  if (status_ != Status::OK) {
    diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "using cached data");
    return;
  }

  if (!last_error_.empty()) {
    diagnostics.add("error", last_error_);
    diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "partial diagnostics");
    return;
  }
  diagnostics.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "configuration fetched");
}

bool SeyondHwMonitorWrapper::is_stale(const rclcpp::Time & stamp) const
{
  const auto elapsed = parent_node_->get_clock()->now() - stamp;
  return elapsed > rclcpp::Duration::from_seconds((2.0 * diag_span_ms_) / 1000.0);
}

}  // namespace nebula::ros

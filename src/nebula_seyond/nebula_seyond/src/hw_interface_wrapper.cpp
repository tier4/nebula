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

#include "nebula_seyond/hw_interface_wrapper.hpp"

#include <nebula_core_common/util/string_conversions.hpp>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace nebula::ros
{

namespace
{
/// Back-off between sensor configuration attempts.
constexpr auto g_hw_retry_delay = std::chrono::milliseconds(8000);
/// Configuration attempts when retry_hw is enabled.
constexpr int g_hw_config_max_attempts = 5;
}  // namespace

SeyondHwInterfaceWrapper::SeyondHwInterfaceWrapper(
  nebula::agnocast_wrapper::Node * const parent_node,
  const std::shared_ptr<const nebula::drivers::SeyondSensorConfiguration> & config)
: config_(config),
  calibration_(std::make_shared<nebula::drivers::SeyondCalibrationData>()),
  logger_(parent_node->get_logger().get_child("HwInterfaceWrapper")),
  status_(Status::NOT_INITIALIZED)
{
  if (!config_) {
    throw std::runtime_error("SeyondHwInterfaceWrapper requires a valid sensor configuration");
  }

  hw_interface_ = std::make_shared<nebula::drivers::SeyondHwInterface>(*config_);

  if (config_->setup_sensor) {
    // A sensor can take several seconds to answer after power-on; retry a
    // bounded number of times when retry_hw is set, as the Hesai driver does.
    const bool retry = parent_node->get_parameter("retry_hw").as_bool();
    const int attempts = retry ? g_hw_config_max_attempts : 1;
    for (int attempt = 1;; ++attempt) {
      status_ = hw_interface_->setup_sensor(*config_);
      if (status_ == Status::OK) break;
      if (attempt >= attempts) {
        throw std::runtime_error(
          "Failed to configure Seyond sensor after " + std::to_string(attempt) +
          " attempt(s): " + util::to_string(status_));
      }
      RCLCPP_WARN_STREAM(
        logger_,
        status_ << ". Retrying sensor configuration (" << attempt << '/' << attempts << ")");
      std::this_thread::sleep_for(g_hw_retry_delay);
    }
  }

  if (config_->setup_sensor) {
    auto calibration_or_error = hw_interface_->get_calibration();
    if (calibration_or_error.has_value()) {
      *calibration_ = calibration_or_error.value();
    } else {
      RCLCPP_WARN(logger_, "Failed to fetch calibration from sensor. Using defaults.");
    }
  }

  status_ = Status::OK;
}

nebula::Status SeyondHwInterfaceWrapper::on_config_change(
  const std::shared_ptr<const nebula::drivers::SeyondSensorConfiguration> & new_config)
{
  if (!new_config) return Status::SENSOR_CONFIG_ERROR;
  status_ =
    new_config->setup_sensor ? hw_interface_->apply_measurement_settings(*new_config) : Status::OK;
  if (status_ == Status::OK) config_ = new_config;
  return status_;
}

nebula::Status SeyondHwInterfaceWrapper::recover()
{
  status_ = hw_interface_->sensor_interface_stop();
  if (status_ != Status::OK) return status_;
  if (!config_->setup_sensor) return Status::OK;
  status_ = hw_interface_->setup_sensor(*config_);
  if (status_ != Status::OK) return status_;
  auto calibration = hw_interface_->get_calibration();
  if (!calibration.has_value()) return status_ = Status::SENSOR_CONFIG_ERROR;
  calibration_ =
    std::make_shared<nebula::drivers::SeyondCalibrationData>(std::move(calibration.value()));
  return status_;
}

nebula::Status SeyondHwInterfaceWrapper::status() const
{
  return status_;
}

std::shared_ptr<nebula::drivers::SeyondHwInterface> SeyondHwInterfaceWrapper::hw_interface() const
{
  return hw_interface_;
}

std::shared_ptr<const nebula::drivers::SeyondCalibrationData>
SeyondHwInterfaceWrapper::calibration() const
{
  return calibration_;
}

}  // namespace nebula::ros

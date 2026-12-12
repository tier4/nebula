// Copyright 2026 TIER IV, Inc.

#include "nebula_seyond/hw_interface_wrapper.hpp"

#include <memory>
#include <stdexcept>
#include <utility>

namespace nebula::ros
{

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
    status_ = hw_interface_->setup_sensor(*config_);
    if (status_ != Status::OK) {
      throw std::runtime_error("Failed to configure Seyond sensor");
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

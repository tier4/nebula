// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <nebula_core_common/util/expected.hpp>
#include <nebula_robosense_common/robosense_common.hpp>

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <variant>

namespace nebula::drivers
{
/// Validate decoding settings only; network endpoints are not needed for offline use.
inline util::expected<std::monostate, std::string> validate_decoder_settings(
  const RobosenseSensorConfiguration & config)
{
  switch (config.sensor_model) {
    case SensorModel::ROBOSENSE_BPEARL_V3:
    case SensorModel::ROBOSENSE_BPEARL_V4:
    case SensorModel::ROBOSENSE_HELIOS:
    case SensorModel::ROBOSENSE_E1:
    case SensorModel::ROBOSENSE_EM4:
    case SensorModel::ROBOSENSE_EMX:
      break;
    default:
      return std::string("Unsupported Robosense sensor model.");
  }
  if (config.frame_id.empty()) return std::string("frame_id must not be empty.");
  if (
    config.return_mode != ReturnMode::DUAL && config.return_mode != ReturnMode::SINGLE_FIRST &&
    config.return_mode != ReturnMode::SINGLE_LAST &&
    config.return_mode != ReturnMode::SINGLE_STRONGEST) {
    return std::string("Unsupported Robosense return mode.");
  }
  if (
    config.sensor_model == SensorModel::ROBOSENSE_E1 &&
    config.return_mode != ReturnMode::SINGLE_STRONGEST) {
    return std::string("E1 supports strongest return only.");
  }
  if (
    !std::isfinite(config.dual_return_distance_threshold) ||
    config.dual_return_distance_threshold < 0) {
    return std::string("dual_return_distance_threshold must be finite and nonnegative.");
  }
  if (!std::isfinite(config.scan_phase) || config.scan_phase < 0 || config.scan_phase > 360) {
    return std::string("scan_phase must be between 0 and 360 degrees.");
  }
  return std::monostate{};
}

/// Nominal calibration, not a replacement for device-specific DIFOP calibration.
inline std::shared_ptr<RobosenseCalibrationConfiguration> make_directional_calibration(
  SensorModel model)
{
  auto calibration = std::make_shared<RobosenseCalibrationConfiguration>();
  switch (model) {
    case SensorModel::ROBOSENSE_E1:
      calibration->set_channel_size(128);
      break;
    case SensorModel::ROBOSENSE_EM4:
      calibration->set_channel_size(520);
      break;
    case SensorModel::ROBOSENSE_EMX:
      calibration->set_channel_size(192);
      break;
    default:
      throw std::invalid_argument("Not a directional Robosense model");
  }
  return calibration;
}

inline bool directional_calibration_ready(
  SensorModel model, const RobosenseCalibrationConfiguration & calibration)
{
  if (model == SensorModel::ROBOSENSE_EMX) {
    return calibration.half_vcsel_yaw_offset.size() == 24 &&
           calibration.pixel_pitch.size() == 192 && calibration.surface_pitch_offset.size() == 2;
  }
  if (model == SensorModel::ROBOSENSE_EM4) {
    return calibration.half_vcsel_yaw_offset.size() == 26 &&
           calibration.pixel_pitch.size() == 520 && calibration.surface_pitch_offset.size() == 4;
  }
  return model == SensorModel::ROBOSENSE_E1 || model == SensorModel::ROBOSENSE_BPEARL_V3 ||
         model == SensorModel::ROBOSENSE_BPEARL_V4 || model == SensorModel::ROBOSENSE_HELIOS;
}
}  // namespace nebula::drivers

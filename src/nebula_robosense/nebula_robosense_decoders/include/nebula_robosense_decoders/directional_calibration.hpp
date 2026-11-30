// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <nebula_robosense_common/robosense_common.hpp>

#include <memory>
#include <stdexcept>

namespace nebula::drivers
{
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

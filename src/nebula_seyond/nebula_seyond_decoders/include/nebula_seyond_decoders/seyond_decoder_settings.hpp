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

#ifndef NEBULA_SEYOND_DECODERS__SEYOND_DECODER_SETTINGS_HPP_
#define NEBULA_SEYOND_DECODERS__SEYOND_DECODER_SETTINGS_HPP_

#include <nebula_core_common/util/expected.hpp>
#include <nebula_seyond_common/seyond_configuration.hpp>

#include <cmath>
#include <string>
#include <variant>

namespace nebula::drivers
{
/// Validate decoding settings without requiring device control or ROS parameters.
inline util::expected<std::monostate, std::string> validate_decoder_settings(
  const SeyondSensorConfiguration & config)
{
  switch (config.sensor_model) {
    case SeyondSensorModel::FALCON_K:
    case SeyondSensorModel::ROBIN_W:
    case SeyondSensorModel::ROBIN_E1X:
    case SeyondSensorModel::HUMMINGBIRD_D1:
      break;
    default:
      return std::string("Unsupported Seyond sensor model.");
  }
  if (config.frame_id.empty()) return std::string("frame_id must not be empty.");
  if (
    config.return_mode != ReturnMode::STRONGEST && config.return_mode != ReturnMode::DUAL &&
    config.return_mode != ReturnMode::DUAL_LAST_STRONGEST) {
    return std::string("Unsupported Seyond return mode.");
  }
  if (
    config.reflectance_mode != SeyondReflectanceMode::NONE &&
    config.reflectance_mode != SeyondReflectanceMode::INTENSITY &&
    config.reflectance_mode != SeyondReflectanceMode::REFLECTIVITY) {
    return std::string("Unsupported Seyond reflectance mode.");
  }
  for (const float angle :
       {config.fov.azimuth.start, config.fov.azimuth.end, config.fov.elevation.start,
        config.fov.elevation.end}) {
    if (!std::isfinite(angle) || angle < -360 || angle > 360) {
      return std::string("Field-of-view angles must be finite and between -360 and 360 degrees.");
    }
  }
  return std::monostate{};
}
}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_DECODERS__SEYOND_DECODER_SETTINGS_HPP_

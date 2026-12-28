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

#ifndef NEBULA_SEYOND_COMMON__SEYOND_COMMON_HPP_
#define NEBULA_SEYOND_COMMON__SEYOND_COMMON_HPP_

#include <nebula_core_common/nebula_common.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>

namespace nebula::drivers
{

/// @brief Sensor model types for Seyond LiDARs
enum class SeyondSensorModel : uint8_t {
  UNKNOWN = 0,
  FALCON_K,
  ROBIN_W,
  ROBIN_E1X,
  HUMMINGBIRD_D1
};

/// @brief Convert SeyondSensorModel enum to string
inline std::ostream & operator<<(std::ostream & os, const SeyondSensorModel & model)
{
  switch (model) {
    case SeyondSensorModel::FALCON_K:
      os << "FalconK";
      break;
    case SeyondSensorModel::ROBIN_W:
      os << "RobinW";
      break;
    case SeyondSensorModel::ROBIN_E1X:
      os << "RobinE1X";
      break;
    case SeyondSensorModel::HUMMINGBIRD_D1:
      os << "HummingbirdD1";
      break;
    default:
      os << "Unknown";
      break;
  }
  return os;
}

/// @brief Reflectance mode types for Seyond LiDARs
enum class SeyondReflectanceMode : uint8_t { NONE = 0, INTENSITY = 1, REFLECTIVITY = 2 };

/// @brief Sync mode types for Seyond LiDARs
enum class SeyondSyncMode : uint8_t { HOST = 0, PTP = 1, GPS = 2, EXTERNAL_FILE = 3, NTP = 4 };

/// @brief The ROI centre value that leaves the sensor's region of interest alone.
constexpr double k_seyond_roi_unchanged = 10000.0;

/// @brief The frame-sync target time that leaves the sensor's frame synchronization alone.
///
/// Frame synchronization is persistent device state, so the driver must be able to
/// say nothing about it rather than impose a default on a sensor already configured.
constexpr int k_seyond_frame_sync_unchanged = -1;

/// @brief Highest target time the vendor accepts, in milliseconds.
///
/// The frame start locks to this millisecond of every 100 ms window, so the value
/// is one period short of a full window: 0 gives 100 ms, 200 ms, ..., and 50 gives
/// 50 ms, 150 ms, ....
constexpr int k_seyond_frame_sync_max_target_time = 99;

/// @brief Highest frame-sync tolerance the vendor accepts, in milliseconds.
constexpr double k_seyond_frame_sync_max_precision_ms = 3.0;

/// @brief Sanity bound on a frame-sync lock angle, in degrees.
///
/// Not a published device limit: no model documents the travel of this angle. It
/// only rejects values that cannot name a direction at all.
constexpr double k_seyond_frame_sync_max_abs_angle = 180.0;

/// @brief What one Seyond model's published documentation says it accepts.
///
/// The control plane acknowledges settings the hardware never honours, so these
/// bounds are enforced before a command is sent rather than inferred from the
/// reply. Nothing here comes from the SDK's model-independent enumerations: those
/// describe the SDK's own range of support, not any one sensor's.
struct SeyondModelCapabilities
{
  double min_frame_rate;  ///< Lowest explicit rate in Hz; zero always leaves the rate alone.
  double max_frame_rate;  ///< Highest explicit rate in Hz.
  bool dual_return;       ///< Whether the model reports a second return at all.
  bool ntp;               ///< Host and PTP/gPTP are universal; only FalconK also documents NTP.
  bool frame_sync;        ///< Whether the vendor documents frame-start synchronization for it.
  /// Published ROI centre travel in degrees, or infinity where the model has an
  /// ROI but publishes no limit for it. Never a value this driver invented.
  double max_abs_horizontal_roi;
  double max_abs_vertical_roi;
};

/// @brief The published limits for one model.
///
/// FalconK: Falcon Kinetic datasheet, "Frame rate 10 FPS". Neighbouring rows of
/// that table say "configurable" where a figure is adjustable and this one does
/// not, so 10 FPS is the published rate. The SDK's lidar_util bounds its
/// set_framerate at 5-20 Hz, but that is one tool's clamp on the shared
/// motor/galvo_framerate key, published for no particular model, so it does not
/// widen what this sensor's own datasheet gives. ROI travel is from that
/// manual's 3.3.5: horizontal [-20, 20], vertical [-6, 6]. Time synchronization
/// is NTP, PTP and gPTP.
/// RobinW: Robin-W (B Sample) datasheet, 10 to 20 FPS, gPTP only.
/// RobinE1X: Robin E1X Plus manual, 10 Hz, single and dual returns, gPTP/PTP.
/// HummingbirdD1: Hummingbird D1 manual, 10 FPS, "Echo Mode: Single Echo",
/// gPTP/PTP.
///
/// Every model's wire format carries an ROI centre and a per-point in_roi flag,
/// so the feature exists throughout; FalconK is the only model whose travel is
/// published, and no bound is guessed for the rest. No model's documentation
/// describes GPS or file-backed time synchronization.
///
/// Frame synchronization is vendor correspondence rather than datasheet: Seyond's
/// "Robin W and HD1 Frame Sync" test report of 2026-09-18 covers RobinW and
/// HummingbirdD1, and Seyond confirmed and demonstrated RobinE1X in December 2026.
/// FalconK is left out because no source describes it for that model, not because
/// it is known to lack the feature.
inline SeyondModelCapabilities seyond_model_capabilities(SeyondSensorModel model)
{
  constexpr double unpublished = std::numeric_limits<double>::infinity();
  // {min_frame_rate, max_frame_rate, dual_return, ntp, frame_sync, h_roi, v_roi}
  switch (model) {
    case SeyondSensorModel::FALCON_K:
      return {10.0, 10.0, true, true, false, 20.0, 6.0};
    case SeyondSensorModel::ROBIN_W:
      return {10.0, 20.0, true, false, true, unpublished, unpublished};
    case SeyondSensorModel::ROBIN_E1X:
      return {10.0, 10.0, true, false, true, unpublished, unpublished};
    case SeyondSensorModel::HUMMINGBIRD_D1:
      return {10.0, 10.0, false, false, true, unpublished, unpublished};
    default:
      return {0.0, 0.0, false, false, false, 0.0, 0.0};
  }
}

/// @brief Whether one ROI centre angle may be sent to a model.
inline bool valid_seyond_roi_angle(double angle, double max_abs)
{
  if (angle == k_seyond_roi_unchanged) return true;
  return std::isfinite(angle) && std::abs(angle) <= max_abs;
}

/// @brief Convert sensor name to SeyondSensorModel enum
inline SeyondSensorModel seyond_sensor_model_from_string(const std::string & model_str)
{
  if (model_str == "FalconK" || model_str == "falcon_k") return SeyondSensorModel::FALCON_K;
  if (model_str == "RobinW" || model_str == "robin_w") return SeyondSensorModel::ROBIN_W;
  if (model_str == "RobinE1X" || model_str == "robin_e1x") return SeyondSensorModel::ROBIN_E1X;
  if (model_str == "HummingbirdD1" || model_str == "hummingbird_d1")
    return SeyondSensorModel::HUMMINGBIRD_D1;
  return SeyondSensorModel::UNKNOWN;
}

/// @brief Convert return mode name to ReturnMode enum
inline ReturnMode return_mode_from_string_seyond(const std::string & return_mode)
{
  if (return_mode == "Single" || return_mode == "1") return ReturnMode::STRONGEST;
  if (return_mode == "Dual" || return_mode == "2") return ReturnMode::DUAL;
  if (return_mode == "StrongestFurthest" || return_mode == "3") {
    return ReturnMode::DUAL_LAST_STRONGEST;
  }
  return ReturnMode::UNKNOWN;
}

/// @brief Convert reflectance mode name to SeyondReflectanceMode enum
inline SeyondReflectanceMode reflectance_mode_from_string_seyond(
  const std::string & reflectance_mode)
{
  if (reflectance_mode == "Intensity") return SeyondReflectanceMode::INTENSITY;
  if (reflectance_mode == "Reflectivity") return SeyondReflectanceMode::REFLECTIVITY;
  if (reflectance_mode == "None") return SeyondReflectanceMode::NONE;
  throw std::invalid_argument("Unknown Seyond reflectance mode: " + reflectance_mode);
}

/// @brief Convert sync mode name to SeyondSyncMode enum
inline SeyondSyncMode sync_mode_from_string_seyond(const std::string & sync_mode)
{
  if (sync_mode == "Host") return SeyondSyncMode::HOST;
  if (sync_mode == "PTP") return SeyondSyncMode::PTP;
  if (sync_mode == "GPS") return SeyondSyncMode::GPS;
  if (sync_mode == "File") return SeyondSyncMode::EXTERNAL_FILE;
  if (sync_mode == "NTP") return SeyondSyncMode::NTP;
  throw std::invalid_argument("Unknown Seyond time synchronization mode: " + sync_mode);
}

}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_COMMON__SEYOND_COMMON_HPP_

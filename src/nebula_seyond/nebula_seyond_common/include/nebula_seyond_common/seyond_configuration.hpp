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

#ifndef NEBULA_SEYOND_COMMON__SEYOND_CONFIGURATION_HPP_
#define NEBULA_SEYOND_COMMON__SEYOND_CONFIGURATION_HPP_

#include <nebula_core_decoders/angles.hpp>
#include <nebula_seyond_common/seyond_common.hpp>
#include <nlohmann/json.hpp>

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace nebula::drivers
{

inline int64_t seyond_checked_json_integer(const nlohmann::json & j, int64_t min, int64_t max)
{
  if (
    !j.is_number_integer() ||
    (j.is_number_unsigned() && j.get<uint64_t>() > static_cast<uint64_t>(max))) {
    throw std::invalid_argument("Invalid Seyond integer configuration value");
  }
  const auto value = j.get<int64_t>();
  if (value < min || value > max) throw std::invalid_argument("Seyond configuration out of range");
  return value;
}

/// @brief Network endpoint settings used by the Seyond driver.
struct SeyondConnectionConfiguration
{
  std::string host_ip;
  std::string sensor_ip;
  std::string netmask;
  std::string gateway;
  uint16_t udp_port{8010};
  uint16_t udp_message_port{8010};
  uint16_t udp_status_port{8010};
  uint16_t udp_source_port{0};  ///< Optional multicast sender filter; zero accepts any source port.
  std::string multicast_ip{};
};

/// @brief Serialize SeyondConnectionConfiguration to JSON.
inline void to_json(nlohmann::json & j, const SeyondConnectionConfiguration & config)
{
  j["host_ip"] = config.host_ip;
  j["sensor_ip"] = config.sensor_ip;
  j["netmask"] = config.netmask;
  j["gateway"] = config.gateway;
  j["udp_port"] = config.udp_port;
  j["udp_message_port"] = config.udp_message_port;
  j["udp_status_port"] = config.udp_status_port;
  j["udp_source_port"] = config.udp_source_port;
  j["multicast_ip"] = config.multicast_ip;
}

/// @brief Deserialize SeyondConnectionConfiguration from JSON.
inline void from_json(const nlohmann::json & j, SeyondConnectionConfiguration & config)
{
  j.at("host_ip").get_to(config.host_ip);
  j.at("sensor_ip").get_to(config.sensor_ip);
  if (j.contains("netmask")) j.at("netmask").get_to(config.netmask);
  if (j.contains("gateway")) j.at("gateway").get_to(config.gateway);
  if (j.contains("multicast_ip")) j.at("multicast_ip").get_to(config.multicast_ip);
  config.udp_port = static_cast<uint16_t>(seyond_checked_json_integer(j.at("udp_port"), 1, 65535));
  if (j.contains("udp_message_port"))
    config.udp_message_port =
      static_cast<uint16_t>(seyond_checked_json_integer(j.at("udp_message_port"), 0, 65535));
  if (j.contains("udp_status_port"))
    config.udp_status_port =
      static_cast<uint16_t>(seyond_checked_json_integer(j.at("udp_status_port"), 0, 65535));
  if (j.contains("udp_source_port"))
    config.udp_source_port =
      static_cast<uint16_t>(seyond_checked_json_integer(j.at("udp_source_port"), 0, 65535));
}

/// @brief Frame-start synchronization settings.
///
/// The sensor locks the start of every frame to `target_time` milliseconds past
/// each 100 ms boundary of its own clock, which is PTP time once PTP is locked.
/// Several sensors given the same target time therefore start their frames
/// together, which is what makes their clouds combinable.
///
/// A frame's timestamp is the moment its first column is scanned, at the leading
/// edge of the field of view, but the lock is applied where the scan crosses
/// `h_angle`/`v_angle`. Aligning the timestamp itself therefore means naming the
/// leading edge: Seyond measured a 65.8 ms offset on a RobinE1X left at the
/// factory default of 0 degrees, and none once it was told -60.
struct SeyondFrameSyncConfiguration
{
  /// Milliseconds past each 100 ms boundary, or k_seyond_frame_sync_unchanged.
  int target_time{k_seyond_frame_sync_unchanged};
  double h_angle{0.0};    ///< Horizontal angle the lock is applied at, in degrees.
  double v_angle{0.0};    ///< Vertical angle the lock is applied at, in degrees.
  double precision{0.5};  ///< Tolerance in milliseconds; the vendor's recommended default.
};

/// @brief Whether frame-sync settings may be sent to a model.
///
/// Leaving frame synchronization alone is always valid, including for a model
/// with no support for it, because nothing is then sent.
inline bool valid_seyond_frame_sync(
  const SeyondFrameSyncConfiguration & frame_sync, bool model_supports_frame_sync)
{
  if (frame_sync.target_time == k_seyond_frame_sync_unchanged) return true;
  if (!model_supports_frame_sync) return false;
  if (frame_sync.target_time < 0 || frame_sync.target_time > k_seyond_frame_sync_max_target_time) {
    return false;
  }
  const auto angle_ok = [](double angle) {
    return std::isfinite(angle) && std::abs(angle) <= k_seyond_frame_sync_max_abs_angle;
  };
  return angle_ok(frame_sync.h_angle) && angle_ok(frame_sync.v_angle) &&
         std::isfinite(frame_sync.precision) && frame_sync.precision > 0.0 &&
         frame_sync.precision <= k_seyond_frame_sync_max_precision_ms;
}

/// @brief Serialize SeyondFrameSyncConfiguration to JSON.
inline void to_json(nlohmann::json & j, const SeyondFrameSyncConfiguration & frame_sync)
{
  j["target_time"] = frame_sync.target_time;
  j["h_angle"] = frame_sync.h_angle;
  j["v_angle"] = frame_sync.v_angle;
  j["precision"] = frame_sync.precision;
}

/// @brief Deserialize SeyondFrameSyncConfiguration from JSON.
inline void from_json(const nlohmann::json & j, SeyondFrameSyncConfiguration & frame_sync)
{
  if (j.contains("target_time")) {
    frame_sync.target_time = static_cast<int>(seyond_checked_json_integer(
      j.at("target_time"), k_seyond_frame_sync_unchanged, k_seyond_frame_sync_max_target_time));
  }
  if (j.contains("h_angle")) j.at("h_angle").get_to(frame_sync.h_angle);
  if (j.contains("v_angle")) j.at("v_angle").get_to(frame_sync.v_angle);
  if (j.contains("precision")) j.at("precision").get_to(frame_sync.precision);
}

/// @brief Sensor-specific configuration for Seyond LiDARs
struct SeyondSensorConfiguration
{
  SeyondSensorModel sensor_model{SeyondSensorModel::UNKNOWN};
  SeyondConnectionConfiguration connection;
  FieldOfView<float, Degrees> fov{};
  bool use_sensor_time{false};
  std::string frame_id{"seyond"};
  bool setup_sensor{true};
  ReturnMode return_mode{ReturnMode::STRONGEST};
  SeyondReflectanceMode reflectance_mode{SeyondReflectanceMode::REFLECTIVITY};
  SeyondSyncMode sync_mode{SeyondSyncMode::HOST};
  double frame_rate{0.0};
  double horizontal_roi{k_seyond_roi_unchanged};
  double vertical_roi{k_seyond_roi_unchanged};
  SeyondFrameSyncConfiguration frame_sync{};
};

/// Shared control contract, enforced against what the configured model publishes.
///
/// A sensor acknowledges settings it then ignores, so an unsupported value is
/// refused here rather than sent and believed. Zero frame rate and the ROI
/// sentinel leave the device as it is; see seyond_model_capabilities() for the
/// source of every bound.
inline bool valid_seyond_control_settings(const SeyondSensorConfiguration & config)
{
  const auto caps = seyond_model_capabilities(config.sensor_model);
  if (caps.min_frame_rate <= 0.0) return false;

  const bool return_mode_ok =
    config.return_mode == ReturnMode::STRONGEST ||
    (caps.dual_return && (config.return_mode == ReturnMode::DUAL ||
                          config.return_mode == ReturnMode::DUAL_LAST_STRONGEST));

  const bool sync_mode_ok = config.sync_mode == SeyondSyncMode::HOST ||
                            config.sync_mode == SeyondSyncMode::PTP ||
                            (caps.ntp && config.sync_mode == SeyondSyncMode::NTP);

  const bool frame_rate_ok = config.frame_rate == 0 || (config.frame_rate >= caps.min_frame_rate &&
                                                        config.frame_rate <= caps.max_frame_rate);

  return return_mode_ok && sync_mode_ok && frame_rate_ok &&
         (config.reflectance_mode == SeyondReflectanceMode::NONE ||
          config.reflectance_mode == SeyondReflectanceMode::INTENSITY ||
          config.reflectance_mode == SeyondReflectanceMode::REFLECTIVITY) &&
         valid_seyond_roi_angle(config.horizontal_roi, caps.max_abs_horizontal_roi) &&
         valid_seyond_roi_angle(config.vertical_roi, caps.max_abs_vertical_roi) &&
         valid_seyond_frame_sync(config.frame_sync, caps.frame_sync);
}

/// @brief Serialize SeyondSensorConfiguration to JSON.
inline void to_json(nlohmann::json & j, const SeyondSensorConfiguration & config)
{
  j["sensor_model"] = static_cast<uint8_t>(config.sensor_model);
  j["connection"] = config.connection;
  j["use_sensor_time"] = config.use_sensor_time;
  j["frame_id"] = config.frame_id;
  j["setup_sensor"] = config.setup_sensor;
  j["return_mode"] = static_cast<uint8_t>(config.return_mode);
  j["reflectance_mode"] = static_cast<uint8_t>(config.reflectance_mode);
  j["sync_mode"] = static_cast<uint8_t>(config.sync_mode);
  j["frame_rate"] = config.frame_rate;
  j["horizontal_roi"] = config.horizontal_roi;
  j["vertical_roi"] = config.vertical_roi;
  j["frame_sync"] = config.frame_sync;

  nlohmann::json azimuth_fov;
  azimuth_fov["min_deg"] = config.fov.azimuth.start;
  azimuth_fov["max_deg"] = config.fov.azimuth.end;

  nlohmann::json elevation_fov;
  elevation_fov["min_deg"] = config.fov.elevation.start;
  elevation_fov["max_deg"] = config.fov.elevation.end;

  j["fov"] = {{"azimuth", azimuth_fov}, {"elevation", elevation_fov}};
}

/// @brief Parse SeyondSensorConfiguration from JSON.
inline void from_json(const nlohmann::json & j, SeyondSensorConfiguration & config)
{
  config.sensor_model =
    static_cast<SeyondSensorModel>(seyond_checked_json_integer(j.at("sensor_model"), 1, 4));
  j.at("connection").get_to(config.connection);
  j.at("use_sensor_time").get_to(config.use_sensor_time);
  j.at("frame_id").get_to(config.frame_id);
  j.at("setup_sensor").get_to(config.setup_sensor);
  if (j.contains("return_mode")) {
    const auto value = seyond_checked_json_integer(j.at("return_mode"), 0, 255);
    config.return_mode = static_cast<ReturnMode>(value);
    if (
      config.return_mode != ReturnMode::STRONGEST && config.return_mode != ReturnMode::DUAL &&
      config.return_mode != ReturnMode::DUAL_LAST_STRONGEST) {
      throw std::invalid_argument("Unsupported Seyond return mode");
    }
  }
  if (j.contains("reflectance_mode")) {
    config.reflectance_mode = static_cast<SeyondReflectanceMode>(
      seyond_checked_json_integer(j.at("reflectance_mode"), 0, 2));
  }
  if (j.contains("sync_mode")) {
    config.sync_mode =
      static_cast<SeyondSyncMode>(seyond_checked_json_integer(j.at("sync_mode"), 0, 4));
  }
  if (j.contains("frame_rate")) j.at("frame_rate").get_to(config.frame_rate);
  if (j.contains("horizontal_roi")) j.at("horizontal_roi").get_to(config.horizontal_roi);
  if (j.contains("vertical_roi")) j.at("vertical_roi").get_to(config.vertical_roi);
  if (j.contains("frame_sync")) j.at("frame_sync").get_to(config.frame_sync);

  const auto & fov_json = j.at("fov");
  const auto & azimuth_fov = fov_json.at("azimuth");
  azimuth_fov.at("min_deg").get_to(config.fov.azimuth.start);
  azimuth_fov.at("max_deg").get_to(config.fov.azimuth.end);

  const auto & elevation_fov = fov_json.at("elevation");
  elevation_fov.at("min_deg").get_to(config.fov.elevation.start);
  elevation_fov.at("max_deg").get_to(config.fov.elevation.end);
  if (!valid_seyond_control_settings(config)) {
    throw std::invalid_argument("Invalid Seyond control settings");
  }
}

}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_COMMON__SEYOND_CONFIGURATION_HPP_

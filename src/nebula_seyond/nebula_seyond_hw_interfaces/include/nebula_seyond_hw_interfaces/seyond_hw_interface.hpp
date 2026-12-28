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

#ifndef NEBULA_SEYOND_HW_INTERFACES__SEYOND_HW_INTERFACE_HPP_
#define NEBULA_SEYOND_HW_INTERFACES__SEYOND_HW_INTERFACE_HPP_

#include <nebula_core_common/nebula_status.hpp>
#include <nebula_core_hw_interfaces/connections/http_client.hpp>
#include <nebula_core_hw_interfaces/connections/tcp.hpp>
#include <nebula_core_hw_interfaces/connections/udp.hpp>
#include <nebula_seyond_common/seyond_calibration_data.hpp>
#include <nebula_seyond_common/seyond_configuration.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace nebula::drivers
{

struct SeyondControlPorts
{
  uint16_t http{8010};
  uint16_t tcp{8002};
  std::chrono::milliseconds download_timeout{10000};
};

struct SeyondReceiveState
{
  std::string destination_ip;
  bool passive{false};
  bool destination_from_sensor{false};
  std::string control_plane_message;
};

/// @brief Receives raw Seyond packets and forwards them to a registered callback.
/// Blocking control/lifecycle calls belong to the control thread, never the UDP callback.
/// Stop callers/monitoring before destruction; receive_state() is callback-safe.
class SeyondHwInterface
{
public:
  explicit SeyondHwInterface(
    const SeyondSensorConfiguration & config, SeyondControlPorts ports = {});
  /// Destruction joins the receiver; callback-thread destruction fails with a diagnostic.
  ~SeyondHwInterface();

  /// @brief Initialize the hardware interface and start receiving packets.
  Status sensor_interface_start();

  /// @brief Stop receiving packets and close the interface.
  /// Callback-thread calls are rejected before acquiring the lifecycle mutex.
  /// Unexpected join failures propagate; ownership is retained for a control-thread retry.
  Status sensor_interface_stop();

  /// @brief Register a callback for incoming UDP packets.
  /// Call before start, from the lifecycle thread (not from a packet callback).
  Status register_scan_callback(connections::UdpSocket::callback_t scan_callback);
  SeyondReceiveState receive_state() const;

  /// @brief Configure a sensor attribute via HTTP.
  Status set_attribute(const std::string & name, const std::string & value);

  /// @brief Get a sensor attribute via HTTP.
  Status get_attribute(const std::string & name, std::string & response);

  Status get_time_sync_configuration(std::string & response);

  /// @brief Fetch calibration data from the sensor; serializes with setup/start/stop.
  /// Blocking: multiple bounded requests/download attempts can delay stop for tens of seconds.
  util::expected<SeyondCalibrationData, SeyondCalibrationData::Error> get_calibration();

  /// @brief Configure while stopped. Concurrent start/stop/setup calls serialize.
  Status setup_sensor(const SeyondSensorConfiguration & config);

  /// Apply changed measurement settings without restarting UDP or rewriting networking.
  /// Device writes are not transactional; failures may leave partially applied settings.
  Status apply_measurement_settings(const SeyondSensorConfiguration & config);

private:
  std::shared_ptr<connections::HttpClient> control_client() const;
  Status send_raw_command(
    const std::string & command, std::string * response = nullptr, int timeout_ms = 2000);
  Status set_network(
    const std::string & sensor_ip, const std::string & netmask, const std::string & gateway);
  Status set_reflectance_mode(SeyondReflectanceMode reflectance_mode);
  Status set_return_mode(ReturnMode return_mode);
  static std::optional<int> return_mode_value(ReturnMode return_mode);
  static bool is_contiguous_netmask(const std::string & netmask);
  /// Bring netmask and gateway to the configuration without writing blind.
  Status ensure_network(const SeyondConnectionConfiguration & connection);
  Status set_time_sync(SeyondSyncMode sync_mode);
  Status set_frame_rate(double frame_rate);
  /// Send a command whose value the firmware must receive exactly as written.
  Status set_attribute_unencoded(const std::string & name, const std::string & value);
  /// Write frame-start synchronization through the vendor's one HTTP command.
  Status set_frame_sync(const SeyondFrameSyncConfiguration & frame_sync);
  /// Whether the sensor already reports the frame synchronization being asked for.
  bool frame_sync_matches(SeyondSensorModel model, const SeyondFrameSyncConfiguration & frame_sync);
  bool requires_direct_start_command() const;
  std::string build_udp_ports_ip_value(const SeyondConnectionConfiguration & config) const;
  Status download_binary_file(const std::string & command, std::vector<uint8_t> & output);

  SeyondSensorConfiguration sensor_config_;
  const SeyondControlPorts control_ports_;
  connections::UdpSocket::callback_t scan_callback_;
  std::optional<connections::UdpSocket> udp_socket_;
  std::shared_ptr<connections::HttpClient> http_client_;
  std::unique_ptr<connections::TcpSocket> streaming_control_socket_;
  std::mutex interface_mutex_;
  mutable std::mutex control_mutex_;
  mutable std::mutex receive_state_mutex_;
  SeyondReceiveState receive_state_;
};

}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_HW_INTERFACES__SEYOND_HW_INTERFACE_HPP_

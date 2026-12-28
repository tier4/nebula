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

#include "receiver_lifecycle.hpp"
#include "sensor_state.hpp"

#include <nebula_seyond_hw_interfaces/seyond_hw_interface.hpp>

#include <arpa/inet.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace nebula::drivers
{
namespace
{
constexpr size_t k_seyond_udp_mtu = 10000;
constexpr size_t k_seyond_udp_socket_buffer_size = 4 * 1024 * 1024;
constexpr size_t k_seyond_destination_ip_index = 3;
constexpr size_t k_max_http_response_bytes = 16 * 1024 * 1024 + 16384;

thread_local const SeyondHwInterface * callback_interface = nullptr;

struct CallbackScope
{
  explicit CallbackScope(const SeyondHwInterface * interface)
  : previous(std::exchange(callback_interface, interface))
  {
  }
  ~CallbackScope() { callback_interface = previous; }
  const SeyondHwInterface * previous;
};

std::optional<std::array<uint8_t, 4>> parse_ipv4_octets(const std::string & ip)
{
  in_addr addr{};
  if (inet_pton(AF_INET, ip.c_str(), &addr) != 1) {
    return std::nullopt;
  }

  const auto * bytes = reinterpret_cast<const uint8_t *>(&addr.s_addr);
  return std::array<uint8_t, 4>{bytes[0], bytes[1], bytes[2], bytes[3]};
}

// Commas delimit vendor attribute values. Preserve them only in values so older
// firmware need not URL-decode list syntax; query/request delimiters remain escaped.
std::string encode_query_component(const std::string & value, bool preserve_commas = false)
{
  constexpr char hex[] = "0123456789ABCDEF";
  std::string encoded;
  for (unsigned char byte : value) {
    if (
      (byte >= 'a' && byte <= 'z') || (byte >= 'A' && byte <= 'Z') ||
      (byte >= '0' && byte <= '9') || byte == '-' || byte == '_' || byte == '.' || byte == '~' ||
      (preserve_commas && byte == ',')) {
      encoded.push_back(static_cast<char>(byte));
    } else {
      encoded.push_back('%');
      encoded.push_back(hex[byte >> 4]);
      encoded.push_back(hex[byte & 15]);
    }
  }
  return encoded;
}

std::vector<uint8_t> receive_before(
  connections::TcpSocket & socket, std::chrono::steady_clock::time_point deadline)
{
  const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
    deadline - std::chrono::steady_clock::now());
  if (remaining.count() <= 0) throw std::runtime_error("Sensor response deadline exceeded");
  return socket.receive(std::min(remaining, std::chrono::milliseconds(2000)));
}

/// @brief The TCP config section and keys one model reports frame sync under.
///
/// HummingbirdD1 answers under "frame_sync" using the same field names as the
/// HTTP setter; RobinW and RobinE1X answer under "frame_sync_w" with their own.
/// The section cannot be inferred from one model: Seyond confirmed on 2026-12-26
/// that a RobinE1X rejects "get_i_config frame_sync" as an invalid command.
/// Models absent here have no documented frame synchronization, so nothing is
/// read or written for them.
struct FrameSyncKeys
{
  const char * section;
  const char * target_time;
  const char * h_angle;
  const char * v_angle;
  const char * precision;
};

std::optional<FrameSyncKeys> frame_sync_keys(SeyondSensorModel model)
{
  switch (model) {
    case SeyondSensorModel::HUMMINGBIRD_D1:
      return FrameSyncKeys{"frame_sync", "target_time", "h_angle", "v_angle", "precision"};
    case SeyondSensorModel::ROBIN_W:
    case SeyondSensorModel::ROBIN_E1X:
      return FrameSyncKeys{"frame_sync_w", "time_stamp", "hangle", "vangle", "precision"};
    default:
      return std::nullopt;
  }
}

std::string format_double(double value)
{
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << value;
  return stream.str();
}

bool is_error_reply(const std::string & reply)
{
  std::istringstream words(reply);
  std::string first;
  words >> first;
  std::transform(first.begin(), first.end(), first.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return first.rfind("error", 0) == 0 || first.rfind("fail", 0) == 0;
}
}  // namespace

SeyondHwInterface::SeyondHwInterface(
  const SeyondSensorConfiguration & config, SeyondControlPorts ports)
: sensor_config_(config), control_ports_(ports)
{
  if (control_ports_.download_timeout.count() <= 0) {
    throw std::invalid_argument("Calibration download timeout must be positive");
  }
  http_client_ = std::make_shared<connections::HttpClient>(
    sensor_config_.connection.sensor_ip, control_ports_.http);
}

SeyondHwInterface::~SeyondHwInterface()
{
  if (callback_interface == this) {
    std::fputs("SeyondHwInterface cannot be destroyed from its UDP callback\n", stderr);
    std::terminate();
  }
  try {
    sensor_interface_stop();
  } catch (const std::exception & error) {
    std::fprintf(stderr, "SeyondHwInterface receiver shutdown failed: %s\n", error.what());
    std::terminate();
  }
}

std::shared_ptr<connections::HttpClient> SeyondHwInterface::control_client() const
{
  std::lock_guard lock(control_mutex_);
  return http_client_;
}

bool SeyondHwInterface::requires_direct_start_command() const
{
  return sensor_config_.sensor_model == SeyondSensorModel::ROBIN_W ||
         sensor_config_.sensor_model == SeyondSensorModel::ROBIN_E1X ||
         sensor_config_.sensor_model == SeyondSensorModel::FALCON_K;
}

std::string SeyondHwInterface::build_udp_ports_ip_value(
  const SeyondConnectionConfiguration & config) const
{
  std::ostringstream network_val;
  network_val << config.udp_port << ',' << config.udp_message_port << ',' << config.udp_status_port;

  return network_val.str();
}

Status SeyondHwInterface::download_binary_file(
  const std::string & command, std::vector<uint8_t> & output)
{
  output.clear();

  try {
    const auto deadline = std::chrono::steady_clock::now() + control_ports_.download_timeout;
    auto socket =
      connections::TcpSocket::Builder(sensor_config_.connection.sensor_ip, control_ports_.tcp)
        .set_connect_timeout(
          static_cast<int>(std::min<int64_t>(2000, control_ports_.download_timeout.count())))
        .connect();

    std::string wire_command = command + "\n";
    socket.send(std::vector<uint8_t>(wire_command.begin(), wire_command.end()));

    // Read 4-byte big-endian length prefix
    std::vector<uint8_t> header;
    while (header.size() < 4) {
      auto chunk = receive_before(socket, deadline);
      if (chunk.empty()) return Status::ERROR_1;
      header.insert(header.end(), chunk.begin(), chunk.end());
    }

    uint32_t length = (static_cast<uint32_t>(header[0]) << 24) |
                      (static_cast<uint32_t>(header[1]) << 16) |
                      (static_cast<uint32_t>(header[2]) << 8) | static_cast<uint32_t>(header[3]);
    if (length == 0 || length > 16 * 1024 * 1024) {
      return Status::ERROR_1;
    }

    output.reserve(length);

    // Remaining data in first chunk
    if (header.size() > 4) {
      const auto payload_end =
        header.begin() + 4 + std::min<size_t>(length, static_cast<size_t>(header.size() - 4));
      output.insert(output.end(), header.begin() + 4, payload_end);
    }

    while (output.size() < length) {
      auto chunk = receive_before(socket, deadline);
      if (chunk.empty()) {
        output.clear();
        return Status::ERROR_1;
      }

      const auto remaining = length - output.size();
      output.insert(
        output.end(), chunk.begin(), chunk.begin() + std::min<size_t>(remaining, chunk.size()));
    }

    if (output.size() != length) {
      output.clear();
      return Status::ERROR_1;
    }

    return Status::OK;
  } catch (const std::exception &) {
    output.clear();
    return Status::ERROR_1;
  }
}
Status SeyondHwInterface::sensor_interface_start()
{
  if (callback_interface == this) return Status::SENSOR_CONFIG_ERROR;
  std::lock_guard<std::mutex> lock(interface_mutex_);

  if (!scan_callback_) {
    return Status::NOT_INITIALIZED;
  }

  if (udp_socket_) {
    return Status::OK;
  }

  SeyondReceiveState state;
  try {
    state.passive = !sensor_config_.setup_sensor;
    state.destination_ip = sensor_config_.connection.multicast_ip.empty()
                             ? sensor_config_.connection.host_ip
                             : sensor_config_.connection.multicast_ip;
    if (sensor_config_.setup_sensor && sensor_config_.connection.multicast_ip.empty()) {
      std::string response;
      const auto status = get_attribute("udp_ports_ip", response);
      std::stringstream fields(response);
      std::string destination;
      for (size_t index = 0; index <= k_seyond_destination_ip_index; ++index) {
        if (!std::getline(fields, destination, ',')) destination.clear();
      }
      std::istringstream value(destination);
      value >> destination;
      if (status == Status::OK && parse_ipv4_octets(destination)) {
        state.destination_ip = destination;
        state.destination_from_sensor = true;
        const auto & host_ip = sensor_config_.connection.host_ip;
        const auto destination_octets = parse_ipv4_octets(destination);
        const bool broadcast = destination_octets && (*destination_octets)[3] == 255;
        if (destination != host_ip && host_ip != "0.0.0.0" && !broadcast) {
          // Setup does not move the sensor's destination; say so instead of going quiet.
          state.control_plane_message = "Sensor streams to " + destination + ", not host_ip " +
                                        host_ip +
                                        "; no packets arrive unless this host owns that address";
        }
      } else {
        state.control_plane_message =
          "Destination query unavailable or malformed; using configured receive endpoint";
      }
    } else if (!sensor_config_.setup_sensor) {
      state.control_plane_message = "Passive UDP reception; sensor control disabled";
    }

    const auto & destination_ip = state.destination_ip;
    const auto octets = parse_ipv4_octets(destination_ip);
    const bool is_multicast = octets && (*octets)[0] >= 224 && (*octets)[0] <= 239;
    if (!sensor_config_.connection.multicast_ip.empty() && !is_multicast) {
      return Status::SENSOR_CONFIG_ERROR;
    }

    std::string host_ip = sensor_config_.connection.host_ip;
    uint16_t port = sensor_config_.connection.udp_port;
    connections::UdpSocket::Builder builder{host_ip, port};
    builder.set_mtu(k_seyond_udp_mtu).set_socket_buffer_size(k_seyond_udp_socket_buffer_size);
    if (is_multicast) {
      builder.join_multicast_group(destination_ip);
    }
    // A controlled sensor is known, so accept only its packets, as the other
    // vendors' receivers do. Passive reception stays open to any sender so a
    // capture can be replayed from this host.
    if (is_multicast || sensor_config_.setup_sensor) {
      builder.limit_to_sender_endpoint(
        sensor_config_.connection.sensor_ip, sensor_config_.connection.udp_source_port);
    } else {
      builder.limit_to_sender_port(sensor_config_.connection.udp_source_port);
    }

    udp_socket_.emplace(std::move(builder).bind());
  } catch (const std::exception &) {
    return Status::UDP_CONNECTION_ERROR;
  }

  if (sensor_config_.setup_sensor && requires_direct_start_command()) {
    try {
      streaming_control_socket_ = std::make_unique<connections::TcpSocket>(
        connections::TcpSocket::Builder(sensor_config_.connection.sensor_ip, control_ports_.tcp)
          .set_connect_timeout(2000)
          .set_buffer_size(4096)
          .connect());

      std::string start_cmd = "start\n";
      streaming_control_socket_->send(std::vector<uint8_t>(start_cmd.begin(), start_cmd.end()));

      std::string direct_cmd =
        "start direct " + std::to_string(sensor_config_.connection.udp_port) + '\n';
      streaming_control_socket_->send(std::vector<uint8_t>(direct_cmd.begin(), direct_cmd.end()));
    } catch (const std::exception &) {
      streaming_control_socket_.reset();
      udp_socket_.reset();
      return Status::ERROR_1;
    }
  }
  try {
    udp_socket_->subscribe([this](auto & data, const auto & metadata) {
      CallbackScope scope(this);
      scan_callback_(data, metadata);
    });
  } catch (const std::exception &) {
    streaming_control_socket_.reset();
    udp_socket_.reset();
    return Status::UDP_CONNECTION_ERROR;
  }
  {
    std::lock_guard state_lock(receive_state_mutex_);
    receive_state_ = std::move(state);
  }
  return Status::OK;
}

Status SeyondHwInterface::sensor_interface_stop()
{
  if (callback_interface == this) return Status::SENSOR_CONFIG_ERROR;
  std::lock_guard<std::mutex> lock(interface_mutex_);
  Status status = Status::OK;

  // Always close the control connection, even if sending stop or joining UDP fails.
  if (streaming_control_socket_) {
    try {
      const std::string stop_cmd = "stop\n";
      streaming_control_socket_->send(std::vector<uint8_t>(stop_cmd.begin(), stop_cmd.end()));
    } catch (const std::exception &) {
      status = Status::ERROR_1;
    }
    streaming_control_socket_.reset();
  }
  if (udp_socket_) {
    // A failed join is exceptional, not a stopped receiver. Retain ownership so
    // a control-thread caller can retry; destruction reports failure explicitly.
    detail::stop_receiver(udp_socket_);
  }
  {
    std::lock_guard state_lock(receive_state_mutex_);
    receive_state_ = {};
  }
  return status;
}

Status SeyondHwInterface::register_scan_callback(connections::UdpSocket::callback_t scan_callback)
{
  if (callback_interface == this) return Status::SENSOR_CONFIG_ERROR;
  std::lock_guard lock(interface_mutex_);
  if (!scan_callback || udp_socket_) {
    return Status::SENSOR_CONFIG_ERROR;
  }

  scan_callback_ = std::move(scan_callback);
  return Status::OK;
}

SeyondReceiveState SeyondHwInterface::receive_state() const
{
  // Reading diagnostics from a packet callback must not acquire the stop/join mutex.
  std::lock_guard lock(receive_state_mutex_);
  return receive_state_;
}

Status SeyondHwInterface::set_attribute(const std::string & name, const std::string & value)
{
  try {
    std::string endpoint =
      "/command/?set_" + encode_query_component(name) + "=" + encode_query_component(value, true);
    const auto reply = control_client()->get(endpoint, 500, k_max_http_response_bytes, true);
    return is_error_reply(reply) ? Status::SENSOR_CONFIG_ERROR : Status::OK;
  } catch (const std::exception &) {
    return Status::HTTP_CONNECTION_ERROR;
  }
}

Status SeyondHwInterface::get_attribute(const std::string & name, std::string & response)
{
  response.clear();
  try {
    std::string endpoint = "/command/?get_" + encode_query_component(name);
    response = control_client()->get(endpoint, 500, k_max_http_response_bytes, true);
    return Status::OK;
  } catch (const std::exception &) {
    return Status::HTTP_CONNECTION_ERROR;
  }
}

Status SeyondHwInterface::send_raw_command(
  const std::string & command, std::string * response, int timeout_ms)
{
  try {
    std::string sensor_ip;
    {
      std::lock_guard lock(control_mutex_);
      sensor_ip = sensor_config_.connection.sensor_ip;
    }
    auto socket = connections::TcpSocket::Builder(sensor_ip, control_ports_.tcp)
                    .set_connect_timeout(timeout_ms)
                    .set_buffer_size(4096)
                    .connect();

    std::string wire_command = command + "\n";
    socket.send(std::vector<uint8_t>(wire_command.begin(), wire_command.end()));

    std::string reply;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true) {
      try {
        auto chunk = receive_before(socket, deadline);
        if (chunk.empty() || reply.size() + chunk.size() > 1024 * 1024) {
          return Status::ERROR_1;
        }
        reply.append(reinterpret_cast<const char *>(chunk.data()), chunk.size());
        if (reply.find("\n\n") != std::string::npos) {
          break;
        }
      } catch (const std::exception &) {
        if (!reply.empty()) {
          break;
        }
        return Status::ERROR_1;
      }
    }

    while (reply.size() >= 2 && reply.substr(reply.size() - 2) == "\n\n") {
      reply.resize(reply.size() - 2);
    }
    while (!reply.empty() && (reply.back() == '\n' || reply.back() == '\r')) {
      reply.pop_back();
    }

    if (is_error_reply(reply)) return Status::SENSOR_CONFIG_ERROR;
    if (response) {
      *response = reply;
    }
    return Status::OK;
  } catch (const std::exception &) {
    return Status::ERROR_1;
  }
}

bool SeyondHwInterface::is_contiguous_netmask(const std::string & netmask)
{
  const auto octets = parse_ipv4_octets(netmask);
  if (!octets) return false;
  uint32_t mask = 0;
  for (const auto octet : *octets) mask = (mask << 8) | octet;
  const uint32_t inverse_mask = ~mask;
  return (inverse_mask & (inverse_mask + 1U)) == 0;
}

Status SeyondHwInterface::set_network(
  const std::string & sensor_ip, const std::string & netmask, const std::string & gateway)
{
  const auto source_ip = parse_ipv4_octets(sensor_ip);
  const auto network_mask = parse_ipv4_octets(netmask);
  const auto gateway_ip = parse_ipv4_octets(gateway.empty() ? std::string{"0.0.0.0"} : gateway);
  if (!source_ip || !network_mask || !gateway_ip) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  if (!is_contiguous_netmask(netmask)) return Status::SENSOR_CONFIG_ERROR;

  std::ostringstream command;
  command << "set_network " << static_cast<int>((*source_ip)[0]) << ' '
          << static_cast<int>((*source_ip)[1]) << ' ' << static_cast<int>((*source_ip)[2]) << ' '
          << static_cast<int>((*source_ip)[3]) << ' ' << static_cast<int>((*network_mask)[0]) << ' '
          << static_cast<int>((*network_mask)[1]) << ' ' << static_cast<int>((*network_mask)[2])
          << ' ' << static_cast<int>((*network_mask)[3]) << ' '
          << static_cast<int>((*gateway_ip)[0]) << ' ' << static_cast<int>((*gateway_ip)[1]) << ' '
          << static_cast<int>((*gateway_ip)[2]) << ' ' << static_cast<int>((*gateway_ip)[3]);
  return send_raw_command(command.str());
}

Status SeyondHwInterface::set_frame_rate(double frame_rate)
{
  if (!std::isfinite(frame_rate) || frame_rate <= 0.0) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  // The vendor SDK keeps every model's rate here: lidar_util writes
  // "set_i_config motor galvo_framerate", and LidarCommunication::get_frame_rate
  // reads galvo_framerate out of the running mode's section, which is "motor" in
  // WORK_NORMAL. No SDK source and no manual names any other key.
  return send_raw_command("set_i_config motor galvo_framerate " + format_double(frame_rate));
}

Status SeyondHwInterface::set_attribute_unencoded(
  const std::string & name, const std::string & value)
{
  // Percent-encoding a value is correct HTTP, but this firmware is known not to
  // rely on decoding it: set_attribute already preserves the commas in list
  // values "so older firmware need not URL-decode list syntax". The one
  // frame-sync command Seyond demonstrated is literal JSON in the query string,
  // so it is sent exactly as given. Anything that could end the request line
  // early is refused rather than escaped, since escaping is the thing in doubt.
  if (value.find_first_of(" \t\r\n#&") != std::string::npos) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  try {
    const auto reply = control_client()->get(
      "/command/?set_" + encode_query_component(name) + "=" + value, 500, k_max_http_response_bytes,
      true);
    return is_error_reply(reply) ? Status::SENSOR_CONFIG_ERROR : Status::OK;
  } catch (const std::exception &) {
    return Status::HTTP_CONNECTION_ERROR;
  }
}

Status SeyondHwInterface::set_frame_sync(const SeyondFrameSyncConfiguration & frame_sync)
{
  // One HTTP command carries every field and names them the same way for every
  // model, unlike the per-model TCP sections. Seyond recommended this path after
  // writing the horizontal angle over TCP was shown to have no effect on a
  // RobinE1X. "save" is what keeps the setting across a power cycle, which is
  // the whole point for sensors whose clouds are combined.
  nlohmann::json request;
  request["target_time"] = frame_sync.target_time;
  request["h_angle"] = frame_sync.h_angle;
  request["v_angle"] = frame_sync.v_angle;
  request["precision"] = frame_sync.precision;
  request["save"] = 1;
  return set_attribute_unencoded("target_sync", request.dump());
}

bool SeyondHwInterface::frame_sync_matches(
  SeyondSensorModel model, const SeyondFrameSyncConfiguration & frame_sync)
{
  const auto keys = frame_sync_keys(model);
  if (!keys) return false;
  // One read of the whole section, which is the form the vendor documents, then
  // every field is compared out of that single reply.
  std::string reply;
  if (send_raw_command(std::string("get_i_config ") + keys->section, &reply) != Status::OK) {
    return false;
  }
  const auto matches = [&](const char * key, const std::string & desired) {
    const auto reported = detail::parse_i_config_value(reply, keys->section, key);
    return reported && detail::setting_matches(*reported, desired);
  };
  // A sensor with frame sync switched off reports the right angles and still is
  // not synchronized, so "enable" is part of the comparison even though no
  // verified command writes it on its own; a mismatch here simply rewrites.
  return matches("enable", "1") &&
         matches(keys->target_time, std::to_string(frame_sync.target_time)) &&
         matches(keys->h_angle, format_double(frame_sync.h_angle)) &&
         matches(keys->v_angle, format_double(frame_sync.v_angle)) &&
         matches(keys->precision, format_double(frame_sync.precision));
}

Status SeyondHwInterface::set_time_sync(SeyondSyncMode sync_mode)
{
  return send_raw_command(
    "set_i_config time time_stamping " + std::to_string(static_cast<int>(sync_mode)));
}

Status SeyondHwInterface::get_time_sync_configuration(std::string & response)
{
  response.clear();
  return send_raw_command("get_i_config time time_stamping", &response);
}

Status SeyondHwInterface::set_reflectance_mode(SeyondReflectanceMode reflectance_mode)
{
  return set_attribute("reflectance_mode", std::to_string(static_cast<int>(reflectance_mode)));
}

Status SeyondHwInterface::set_return_mode(ReturnMode return_mode)
{
  const auto value = return_mode_value(return_mode);
  if (!value) return Status::SENSOR_CONFIG_ERROR;
  return set_attribute("return_mode", std::to_string(*value));
}

std::optional<int> SeyondHwInterface::return_mode_value(ReturnMode return_mode)
{
  switch (return_mode) {
    case ReturnMode::STRONGEST:
      return 1;
    case ReturnMode::DUAL:
      return 2;
    case ReturnMode::DUAL_LAST_STRONGEST:
      return 3;
    default:
      return std::nullopt;
  }
}

Status SeyondHwInterface::ensure_network(const SeyondConnectionConfiguration & connection)
{
  // The network block is persistent and governs how the sensor is reached, so
  // it is never written blind: if the current values cannot be read, leave them.
  std::string reply;
  if (send_raw_command("get_network", &reply) != Status::OK) return Status::OK;
  const auto current = detail::parse_network_reply(reply);
  if (!current) return Status::OK;

  // An unset gateway means "keep the sensor's"; it never clears one.
  const auto & gateway = connection.gateway.empty() ? current->gateway : connection.gateway;
  if (current->netmask == connection.netmask && current->gateway == gateway) {
    return Status::OK;
  }
  return set_network(connection.sensor_ip, connection.netmask, gateway);
}
util::expected<SeyondCalibrationData, SeyondCalibrationData::Error>
SeyondHwInterface::get_calibration()
{
  if (callback_interface == this) {
    return SeyondCalibrationData::Error{
      SeyondCalibrationData::ErrorCode::INVALID_CONTENT,
      "Calibration retrieval is not allowed from the UDP callback"};
  }
  std::lock_guard lifecycle_lock(interface_mutex_);
  SeyondCalibrationData calibration;
  std::string response;

  auto status = get_attribute("v_angle_offset", response);
  if (status == Status::OK) {
    try {
      const auto offset = std::stod(response);
      if (std::isfinite(offset)) calibration.v_angle_offset = offset;
    } catch (const std::exception &) {
    }
  }

  if (
    sensor_config_.sensor_model == SeyondSensorModel::ROBIN_W ||
    sensor_config_.sensor_model == SeyondSensorModel::ROBIN_E1X ||
    sensor_config_.sensor_model == SeyondSensorModel::HUMMINGBIRD_D1) {
    try {
      std::string table_response =
        control_client()->get("/command/?get_anglehv_table", 2000, k_max_http_response_bytes, true);
      calibration.angle_hv_table.assign(table_response.begin(), table_response.end());
      calibration.normalize_angle_hv_table();
    } catch (const std::exception &) {
    }
    if (
      sensor_config_.sensor_model == SeyondSensorModel::ROBIN_E1X ||
      sensor_config_.sensor_model == SeyondSensorModel::HUMMINGBIRD_D1) {
      if (download_binary_file("download_cal_file 0", calibration.geo_yaml) != Status::OK) {
        download_binary_file("get_geo_yaml", calibration.geo_yaml);
      }
      download_binary_file("download_cal_file 1", calibration.sn_yaml);
    }
  }

  return calibration;
}

Status SeyondHwInterface::apply_measurement_settings(const SeyondSensorConfiguration & config)
{
  if (callback_interface == this) return Status::SENSOR_CONFIG_ERROR;
  std::lock_guard lifecycle_lock(interface_mutex_);
  if (
    !valid_seyond_control_settings(config) || config.sensor_model != sensor_config_.sensor_model ||
    nlohmann::json(config.connection) != nlohmann::json(sensor_config_.connection)) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  Status status = Status::OK;
  if (config.return_mode != sensor_config_.return_mode) {
    status = set_return_mode(config.return_mode);
    if (status != Status::OK) return status;
  }
  if (config.reflectance_mode != sensor_config_.reflectance_mode) {
    status = set_reflectance_mode(config.reflectance_mode);
    if (status != Status::OK) return status;
  }
  if (config.sync_mode != sensor_config_.sync_mode) {
    status = set_time_sync(config.sync_mode);
    if (status != Status::OK) return status;
  }
  if (config.frame_rate != sensor_config_.frame_rate && config.frame_rate > 0) {
    status = set_frame_rate(config.frame_rate);
    if (status != Status::OK) return status;
  }
  if (
    config.horizontal_roi != sensor_config_.horizontal_roi ||
    config.vertical_roi != sensor_config_.vertical_roi) {
    status = set_attribute(
      "roi", format_double(config.horizontal_roi) + ',' + format_double(config.vertical_roi));
    if (status != Status::OK) return status;
  }
  if (
    config.frame_sync.target_time != k_seyond_frame_sync_unchanged &&
    nlohmann::json(config.frame_sync) != nlohmann::json(sensor_config_.frame_sync)) {
    status = set_frame_sync(config.frame_sync);
    if (status != Status::OK) return status;
  }
  std::lock_guard control_lock(control_mutex_);
  sensor_config_.return_mode = config.return_mode;
  sensor_config_.reflectance_mode = config.reflectance_mode;
  sensor_config_.sync_mode = config.sync_mode;
  sensor_config_.frame_rate = config.frame_rate;
  sensor_config_.horizontal_roi = config.horizontal_roi;
  sensor_config_.vertical_roi = config.vertical_roi;
  sensor_config_.frame_sync = config.frame_sync;
  return status;
}

Status SeyondHwInterface::setup_sensor(const SeyondSensorConfiguration & config)
{
  if (callback_interface == this) return Status::SENSOR_CONFIG_ERROR;
  std::lock_guard lifecycle_lock(interface_mutex_);
  if (udp_socket_) return Status::SENSOR_CONFIG_ERROR;
  if (
    !parse_ipv4_octets(config.connection.sensor_ip) ||
    !parse_ipv4_octets(config.connection.host_ip) ||
    !is_contiguous_netmask(config.connection.netmask) ||
    (!config.connection.gateway.empty() && !parse_ipv4_octets(config.connection.gateway))) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  if (!valid_seyond_control_settings(config)) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  {
    std::lock_guard control_lock(control_mutex_);
    auto client =
      std::make_shared<connections::HttpClient>(config.connection.sensor_ip, control_ports_.http);
    sensor_config_ = config;
    http_client_ = std::move(client);
  }

  // Read each setting first and write only what differs, so a restart does not
  // rewrite persistent sensor state that is already right.
  const auto ensure_attribute = [this](
                                  const std::string & name, const std::string & value) -> Status {
    std::string reported;
    if (get_attribute(name, reported) == Status::OK && detail::setting_matches(reported, value)) {
      return Status{Status::OK};
    }
    return set_attribute(name, value);
  };
  const auto i_config_matches =
    [this](const std::string & section, const std::string & key, const std::string & value) {
      std::string reply;
      if (send_raw_command("get_i_config " + section + ' ' + key, &reply) != Status::OK) {
        return false;
      }
      const auto reported = detail::parse_i_config_value(reply, section, key);
      return reported && detail::setting_matches(*reported, value);
    };

  auto status = ensure_network(config.connection);
  if (status != Status::OK) {
    return status;
  }

  status = ensure_attribute("udp_ports_ip", build_udp_ports_ip_value(config.connection));
  if (status != Status::OK) {
    return status;
  }

  status =
    ensure_attribute("reflectance_mode", std::to_string(static_cast<int>(config.reflectance_mode)));
  if (status != Status::OK) {
    return status;
  }

  const auto return_value = return_mode_value(config.return_mode);
  if (!return_value) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  status = ensure_attribute("return_mode", std::to_string(*return_value));
  if (status != Status::OK) {
    return status;
  }

  if (!i_config_matches(
        "time", "time_stamping", std::to_string(static_cast<int>(config.sync_mode)))) {
    status = set_time_sync(config.sync_mode);
    if (status != Status::OK) {
      return status;
    }
  }

  if (
    config.frame_rate > 0.0 &&
    !i_config_matches("motor", "galvo_framerate", format_double(config.frame_rate))) {
    status = set_frame_rate(config.frame_rate);
    if (status != Status::OK) {
      return status;
    }
  }

  if (
    config.horizontal_roi != k_seyond_roi_unchanged ||
    config.vertical_roi != k_seyond_roi_unchanged) {
    std::ostringstream roi_val;
    roi_val << format_double(config.horizontal_roi) << ',' << format_double(config.vertical_roi);
    status = ensure_attribute("roi", roi_val.str());
    if (status != Status::OK) {
      return status;
    }
  }

  if (
    config.frame_sync.target_time != k_seyond_frame_sync_unchanged &&
    !frame_sync_matches(config.sensor_model, config.frame_sync)) {
    status = set_frame_sync(config.frame_sync);
    if (status != Status::OK) {
      return status;
    }
  }

  status = ensure_attribute("enabled", "1");
  if (status != Status::OK) {
    return status;
  }

  status = ensure_attribute("mode", "3");
  if (status != Status::OK) {
    return status;
  }

  return Status::OK;
}

}  // namespace nebula::drivers

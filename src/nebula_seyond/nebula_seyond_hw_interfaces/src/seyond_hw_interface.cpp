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
      builder.join_multicast_group(destination_ip)
        .limit_to_sender_endpoint(
          sensor_config_.connection.sensor_ip, sensor_config_.connection.udp_source_port);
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

Status SeyondHwInterface::set_network(
  const std::string & sensor_ip, const std::string & netmask, const std::string & gateway)
{
  const auto source_ip = parse_ipv4_octets(sensor_ip);
  const auto network_mask = parse_ipv4_octets(netmask);
  const auto gateway_ip = parse_ipv4_octets(gateway.empty() ? std::string{"0.0.0.0"} : gateway);
  if (!source_ip || !network_mask || !gateway_ip) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  uint32_t mask = 0;
  for (const auto octet : *network_mask) mask = (mask << 8) | octet;
  const uint32_t inverse_mask = ~mask;
  if ((inverse_mask & (inverse_mask + 1U)) != 0) return Status::SENSOR_CONFIG_ERROR;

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
  int return_val = 0;
  switch (return_mode) {
    case ReturnMode::STRONGEST:
      return_val = 1;
      break;
    case ReturnMode::DUAL:
      return_val = 2;
      break;
    case ReturnMode::DUAL_LAST_STRONGEST:
      return_val = 3;
      break;
    default:
      return Status::SENSOR_CONFIG_ERROR;
  }
  return set_attribute("return_mode", std::to_string(return_val));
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
  std::lock_guard control_lock(control_mutex_);
  sensor_config_.return_mode = config.return_mode;
  sensor_config_.reflectance_mode = config.reflectance_mode;
  sensor_config_.sync_mode = config.sync_mode;
  sensor_config_.frame_rate = config.frame_rate;
  sensor_config_.horizontal_roi = config.horizontal_roi;
  sensor_config_.vertical_roi = config.vertical_roi;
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
    !parse_ipv4_octets(config.connection.netmask) ||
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

  auto status = set_network(
    config.connection.sensor_ip, config.connection.netmask,
    config.connection.gateway.empty() ? std::string{"0.0.0.0"} : config.connection.gateway);
  if (status != Status::OK) {
    return status;
  }

  status = set_attribute("udp_ports_ip", build_udp_ports_ip_value(config.connection));
  if (status != Status::OK) {
    return status;
  }

  status = set_reflectance_mode(config.reflectance_mode);
  if (status != Status::OK) {
    return status;
  }

  status = set_return_mode(config.return_mode);
  if (status != Status::OK) {
    return status;
  }

  status = set_time_sync(config.sync_mode);
  if (status != Status::OK) {
    return status;
  }

  if (config.frame_rate > 0.0) {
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
    status = set_attribute("roi", roi_val.str());
    if (status != Status::OK) {
      return status;
    }
  }

  status = set_attribute("enabled", "1");
  if (status != Status::OK) {
    return status;
  }

  status = set_attribute("mode", "3");
  if (status != Status::OK) {
    return status;
  }

  return Status::OK;
}

}  // namespace nebula::drivers

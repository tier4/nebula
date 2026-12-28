// Copyright 2024 TIER IV, Inc.

#include "nebula_hesai_hw_interfaces/hesai_hw_interface.hpp"

#include "nebula_core_common/loggers/logger.hpp"
#include "nebula_core_common/nebula_common.hpp"
#include "nebula_core_common/nebula_status.hpp"
#include "nebula_core_hw_interfaces/connections/udp.hpp"
#include "nebula_hesai_common/hesai_common.hpp"
#include "nebula_hesai_common/hesai_status.hpp"
#include "nebula_hesai_hw_interfaces/hesai_cmd_response.hpp"

#include <cassert>
#include <cstddef>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

// #define WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE

#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
#include <chrono>
#include <ctime>
#endif

#include <boost/format.hpp>

#include <utility>

namespace nebula::drivers
{

using std::string_literals::operator""s;
using nlohmann::json;

namespace
{
// TcpSocket::receive() allocates a buffer of the requested size on each call, so an unchecked
// 32-bit length field could allocate up to 4 GiB. The largest response seen is the AT128
// calibration at about 47 kB; the rest is a few kB.
constexpr size_t g_ptc_max_payload_bytes = 1024 * 1024;

uint8_t effective_sensor_ptp_profile(const HesaiSensorConfiguration & config)
{
  auto desired_profile = static_cast<uint8_t>(config.ptp_profile);
  // OT128 and FTX140 use 0x03 for automotive profile on the wire.
  if (
    (config.sensor_model == SensorModel::HESAI_PANDAR128_E4X ||
     config.sensor_model == SensorModel::HESAI_FTX140) &&
    desired_profile == static_cast<uint8_t>(PtpProfile::IEEE_802_1AS_AUTO)) {
    return 3;
  }
  return desired_profile;
}

bool ptp_config_matches_desired(
  const HesaiPtpConfigBase & current, const HesaiSensorConfiguration & config)
{
  if (current.profile != effective_sensor_ptp_profile(config)) {
    return false;
  }
  if (current.domain != config.ptp_domain) {
    return false;
  }
  if (current.network != static_cast<int>(config.ptp_transport_type)) {
    return false;
  }

  if (static_cast<int>(config.ptp_profile) == 0) {
    // IEEE 1588v2
    const auto * current_1588 = dynamic_cast<const HesaiPtpConfig1588v2 *>(&current);
    if (!current_1588) {
      return false;
    }
    return current_1588->logAnnounceInterval == g_ptp_log_announce_interval &&
           current_1588->logSyncInterval == g_ptp_sync_interval &&
           current_1588->logMinDelayReqInterval == g_ptp_log_min_delay_interval;
  }

  if (static_cast<int>(config.ptp_profile) == 2 || static_cast<int>(config.ptp_profile) == 3) {
    // IEEE 802.1AS variants
    const auto * current_8021as = dynamic_cast<const HesaiPtpConfig8021AS *>(&current);
    if (!current_8021as) {
      return false;
    }
    return current_8021as->switch_type == static_cast<int>(config.ptp_switch_type);
  }

  // Unknown / unsupported profile: play it safe and assume mismatch.
  return false;
}
}  // namespace

HesaiHwInterface::HesaiHwInterface(
  const std::shared_ptr<loggers::Logger> & logger,
  connections::UdpSocket::thread_factory_t udp_thread_factory)
: logger_(logger),
  udp_thread_factory_(std::move(udp_thread_factory)),
  target_model_no_(nebula_model_to_hesai_model_no(SensorModel::UNKNOWN))
{
}

HesaiHwInterface::~HesaiHwInterface()
{
  finalize_tcp_socket();
}

HesaiHwInterface::ptc_cmd_result_t HesaiHwInterface::send_receive(
  const uint8_t command_id, const std::vector<uint8_t> & payload)
{
  std::lock_guard lock(mtx_inflight_tcp_request_);

  // Auto-connect if not connected?
  if (!tcp_socket_) {
    try {
      tcp_socket_ = std::make_unique<connections::TcpSocket>(
        connections::TcpSocket::Builder(sensor_configuration_->sensor_ip, tcp_port_).connect());
    } catch (const connections::SocketError &) {
      return ptc_error_t{g_ptc_error_code_server_conn_failed, 0};
    }
  }

  uint32_t len = payload.size();

  std::vector<uint8_t> send_buf;
  send_buf.emplace_back(g_ptc_command_header_high);
  send_buf.emplace_back(g_ptc_command_header_low);
  send_buf.emplace_back(command_id);
  send_buf.emplace_back(g_ptc_command_dummy_byte);
  send_buf.emplace_back((len >> 24) & 0xff);
  send_buf.emplace_back((len >> 16) & 0xff);
  send_buf.emplace_back((len >> 8) & 0xff);
  send_buf.emplace_back(len & 0xff);
  send_buf.insert(send_buf.end(), payload.begin(), payload.end());

  try {
    tcp_socket_->send(send_buf);

    // Receive Header (8 bytes)
    std::vector<uint8_t> header_bytes;
    size_t bytes_received = 0;
    int retry_count = 0;
    while (bytes_received < 8 && retry_count < 100) {
      std::vector<uint8_t> chunk;

      chunk = tcp_socket_->receive(8 - bytes_received, std::chrono::milliseconds(10));
      if (chunk.empty()) {
        retry_count++;
        continue;
      }
      header_bytes.insert(header_bytes.end(), chunk.begin(), chunk.end());
      bytes_received += chunk.size();
    }

    if (header_bytes.size() < 8) {
      tcp_socket_.reset();
      return ptc_error_t{g_tcp_error_timeout, 0};
    }

    if (
      header_bytes[0] != g_ptc_command_header_high || header_bytes[1] != g_ptc_command_header_low) {
      tcp_socket_.reset();
      return ptc_error_t{g_tcp_error_invalid_header, 0};
    }

    ptc_error_t error_code;
    error_code.ptc_error_code = header_bytes[3];

    size_t payload_len =
      (header_bytes[4] << 24) | (header_bytes[5] << 16) | (header_bytes[6] << 8) | header_bytes[7];

    if (payload_len > g_ptc_max_payload_bytes) {
      tcp_socket_.reset();
      return ptc_error_t{g_tcp_error_payload_too_large, 0};
    }

    if (header_bytes[2] != command_id) {
      error_code.error_flags |= g_tcp_error_unrelated_response;
    }

    if (payload_len == 0) {
      if (!error_code.ok()) {
        if (error_code.error_flags != 0) {
          tcp_socket_.reset();
        }
        return error_code;
      }
      return std::vector<uint8_t>();
    }

    // Receive Payload
    std::vector<uint8_t> recv_buf;
    bytes_received = 0;
    retry_count = 0;
    while (bytes_received < payload_len && retry_count < 100) {  // 1000ms timeout approx
      std::vector<uint8_t> chunk =
        tcp_socket_->receive(payload_len - bytes_received, std::chrono::milliseconds(10));
      if (chunk.empty()) {
        retry_count++;
        continue;
      }
      recv_buf.insert(recv_buf.end(), chunk.begin(), chunk.end());
      bytes_received += chunk.size();
    }

    // Check payload completeness?
    if (bytes_received < payload_len) {
      tcp_socket_.reset();
      return ptc_error_t{g_tcp_error_incomplete_response, 0};
    }

    if (!error_code.ok()) {
      if (error_code.error_flags != 0) {
        tcp_socket_.reset();
      }
      return error_code;
    }
    return recv_buf;
  } catch (const connections::SocketError &) {
    // If socket failed, reset it so next call tries to reconnect
    tcp_socket_.reset();
    return ptc_error_t{0, g_ptc_error_code_server_conn_failed};
  }
}

Status HesaiHwInterface::set_sensor_configuration(
  std::shared_ptr<const SensorConfigurationBase> sensor_configuration)
{
  sensor_configuration_ =
    std::static_pointer_cast<const HesaiSensorConfiguration>(sensor_configuration);
  return Status::OK;
}

Status HesaiHwInterface::sensor_interface_start()
{
  if (!sensor_configuration_) {
    return Status::SENSOR_CONFIG_ERROR;
  }

  auto builder = connections::UdpSocket::Builder(
    sensor_configuration_->host_ip, sensor_configuration_->data_port);
  if (!sensor_configuration_->multicast_ip.empty()) {
    builder.join_multicast_group(sensor_configuration_->multicast_ip);
  }

  builder.set_mtu(g_mtu_size);

  try {
    builder.set_socket_buffer_size(sensor_configuration_->udp_socket_receive_buffer_size_bytes);
  } catch (const connections::SocketError & e) {
    throw std::runtime_error(
      "Could not set socket receive buffer size to " +
      std::to_string(sensor_configuration_->udp_socket_receive_buffer_size_bytes) +
      ". Try increasing net.core.rmem_max.");
  }

  udp_socket_.emplace(std::move(builder).bind());

  // Copy rather than move the factory: each sensor_interface_start() call creates a fresh
  // socket, so the factory must remain available for subsequent restarts.
  udp_socket_->subscribe(
    [&](std::vector<uint8_t> & packet, const connections::UdpSocket::RxMetadata & metadata) {
      receive_sensor_packet_callback(packet, metadata);
    },
    udp_thread_factory_);

  return Status::OK;
}

Status HesaiHwInterface::register_scan_callback(connections::UdpSocket::callback_t scan_callback)
{
  cloud_packet_callback_ = std::move(scan_callback);
  return Status::OK;
}

void HesaiHwInterface::receive_sensor_packet_callback(
  std::vector<uint8_t> & buffer, const connections::UdpSocket::RxMetadata & metadata)
{
  cloud_packet_callback_(buffer, metadata);
}

Status HesaiHwInterface::sensor_interface_stop()
{
  if (udp_socket_) {
    udp_socket_->unsubscribe();
  }
  return Status::OK;
}

Status HesaiHwInterface::get_sensor_configuration(
  const SensorConfigurationBase & sensor_configuration)
{
  std::stringstream ss;
  ss << sensor_configuration;
  logger_->debug(ss.str());
  return Status::ERROR_1;
}

Status HesaiHwInterface::get_calibration_configuration(
  CalibrationConfigurationBase & calibration_configuration)
{
  logger_->debug(calibration_configuration.calibration_file);
  return Status::ERROR_1;
}

Status HesaiHwInterface::initialize_tcp_socket()
{
  try {
    tcp_socket_ = std::make_unique<connections::TcpSocket>(
      connections::TcpSocket::Builder(sensor_configuration_->sensor_ip, tcp_port_).connect());
  } catch (const connections::SocketError & e) {
    return Status::ERROR_1;
  }

  // Initialize HTTP client as well
  try {
    http_client_ =
      std::make_unique<connections::HttpClient>(sensor_configuration_->sensor_ip, http_port_);
  } catch (const std::exception & ex) {
    logger_->warn("Failed to initialize HTTP client: " + std::string(ex.what()));
  }

  return Status::OK;
}

Status HesaiHwInterface::finalize_tcp_socket()
{
  if (tcp_socket_) {
    tcp_socket_ = {};
  }
  return Status::OK;
}

boost::property_tree::ptree HesaiHwInterface::parse_json(const std::string & str)
{
  boost::property_tree::ptree tree;
  try {
    std::stringstream ss;
    ss << str;
    boost::property_tree::read_json(ss, tree);
  } catch (boost::property_tree::json_parser_error & e) {
    std::stringstream err_ss;
    err_ss << "Could not parse JSON (" << e.what() << "): " << str;
    logger_->error(err_ss.str());
  }
  return tree;
}

std::vector<uint8_t> HesaiHwInterface::get_lidar_calibration_bytes()
{
  auto response_or_err = send_receive(g_ptc_command_get_lidar_calibration);
  return response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
}

std::string HesaiHwInterface::get_lidar_calibration_string()
{
  auto response_or_err = send_receive(g_ptc_command_get_lidar_calibration);
  auto calib_data =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  std::string calib_string(calib_data.begin(), calib_data.end());
  return calib_string;
}

HesaiPtpDiagStatus HesaiHwInterface::get_ptp_diag_status()
{
  auto response_or_err = send_receive(g_ptc_command_ptp_diagnostics, {g_ptc_command_ptp_status});
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  auto diag_status = check_size_and_parse<HesaiPtpDiagStatus>(response);
  return diag_status;
}

PtpTlvPortDataSet HesaiHwInterface::get_ptp_diag_port()
{
  auto response_or_err =
    send_receive(g_ptc_command_ptp_diagnostics, {g_ptc_command_ptp_port_data_set});
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  auto diag_port = check_size_and_parse<PtpTlvPortDataSet>(response);
  return diag_port;
}

PtpTlvTimeStatusNp HesaiHwInterface::get_ptp_diag_time()
{
  auto response_or_err =
    send_receive(g_ptc_command_ptp_diagnostics, {g_ptc_command_ptp_time_status_np});
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  auto diag_time = check_size_and_parse<PtpTlvTimeStatusNp>(response);
  return diag_time;
}

HesaiPtpTlvGrandmasterSettingsNp HesaiHwInterface::get_ptp_diag_grandmaster()
{
  auto response_or_err =
    send_receive(g_ptc_command_ptp_diagnostics, {g_ptc_command_ptp_grandmaster_settings_np});
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  auto diag_grandmaster = check_size_and_parse<HesaiPtpTlvGrandmasterSettingsNp>(response);
  return diag_grandmaster;
}

std::shared_ptr<HesaiInventoryBase> HesaiHwInterface::get_inventory()
{
  auto response_or_err = send_receive(g_ptc_command_get_inventory_info);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  switch (sensor_configuration_->sensor_model) {
    default:
    case SensorModel::HESAI_PANDARXT16:
    case SensorModel::HESAI_PANDARXT32:
    case SensorModel::HESAI_PANDAR40P: {
      auto lidar_config = check_size_and_parse<HesaiInventory_XT16_32_40P::Internal>(response);
      return std::make_shared<HesaiInventory_XT16_32_40P>(lidar_config);
    }
    case SensorModel::HESAI_PANDARQT128: {
      auto lidar_config = check_size_and_parse<HesaiInventory_QT128::Internal>(response);
      return std::make_shared<HesaiInventory_QT128>(lidar_config);
    }
    case SensorModel::HESAI_PANDARAT128: {
      auto lidar_config = check_size_and_parse<HesaiInventory_AT128::Internal>(response);
      return std::make_shared<HesaiInventory_AT128>(lidar_config);
    }
    case SensorModel::HESAI_AT128P:
    case SensorModel::HESAI_FTX140: {
      auto lidar_config = check_size_and_parse<HesaiInventory_AT128P::Internal>(response);
      return std::make_shared<HesaiInventory_AT128P>(lidar_config);
    }
    case SensorModel::HESAI_PANDAR128_E4X: {
      auto lidar_config = check_size_and_parse<HesaiInventory_OT128::Internal>(response);
      return std::make_shared<HesaiInventory_OT128>(lidar_config);
    }
  }
}

std::shared_ptr<HesaiConfigBase> HesaiHwInterface::get_config()
{
  auto response_or_err = send_receive(g_ptc_command_get_config_info);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  switch (sensor_configuration_->sensor_model) {
    default:
    case SensorModel::HESAI_PANDAR40P:
    case SensorModel::HESAI_PANDAR64:
    case SensorModel::HESAI_PANDARQT128:
    case SensorModel::HESAI_PANDARXT16:
    case SensorModel::HESAI_PANDARXT32: {
      auto lidar_config = check_size_and_parse<HesaiConfig_XT_40P_64_QT128::Internal>(response);
      return std::make_shared<HesaiConfig_XT_40P_64_QT128>(lidar_config);
    }
    case SensorModel::HESAI_PANDAR128_E4X:
    case SensorModel::HESAI_PANDARAT128:
    case SensorModel::HESAI_AT128P:
    case SensorModel::HESAI_FTX140: {
      auto lidar_config = check_size_and_parse<HesaiConfig_OT128_AT128::Internal>(response);
      return std::make_shared<HesaiConfig_OT128_AT128>(lidar_config);
    }
  }
}

std::shared_ptr<HesaiConfig_FTX> HesaiHwInterface::get_config_ftx()
{
  auto response_or_err = send_receive(g_ptc_command_get_config_info);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  auto lidar_config = check_size_and_parse<HesaiConfig_FTX::Internal>(response);
  return std::make_shared<HesaiConfig_FTX>(lidar_config);
}

std::shared_ptr<HesaiLidarStatusBase> HesaiHwInterface::get_lidar_status()
{
  auto response_or_err = send_receive(g_ptc_command_get_lidar_status);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  switch (sensor_configuration_->sensor_model) {
    default:
    case SensorModel::HESAI_PANDAR40P:
    case SensorModel::HESAI_PANDAR64:
    case SensorModel::HESAI_PANDARXT16:
    case SensorModel::HESAI_PANDARXT32: {
      auto hesai_lidarstatus = check_size_and_parse<HesaiLidarStatus_XT_40p::Internal>(response);
      return std::make_shared<HesaiLidarStatus_XT_40p>(hesai_lidarstatus);
    }
    case SensorModel::HESAI_PANDAR128_E4X: {
      auto hesai_lidarstatus = check_size_and_parse<HesaiLidarStatusOT128::Internal>(response);
      return std::make_shared<HesaiLidarStatusOT128>(hesai_lidarstatus);
    }
    case SensorModel::HESAI_PANDARAT128:
    case SensorModel::HESAI_AT128P: {
      auto hesai_lidarstatus = check_size_and_parse<HesaiLidarStatusAT128::Internal>(response);
      return std::make_shared<HesaiLidarStatusAT128>(hesai_lidarstatus);
    }
    case SensorModel::HESAI_PANDARQT128: {
      auto hesai_lidarstatus = check_size_and_parse<HesaiLidarStatusQT128::Internal>(response);
      return std::make_shared<HesaiLidarStatusQT128>(hesai_lidarstatus);
    }
    case SensorModel::HESAI_FTX140: {
      auto hesai_lidarstatus = check_size_and_parse<HesaiLidarStatusFTX::Internal>(response);
      return std::make_shared<HesaiLidarStatusFTX>(hesai_lidarstatus);
    }
  }
}

Status HesaiHwInterface::set_spin_rate(uint16_t rpm)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back((rpm >> 8) & 0xff);
  request_payload.emplace_back(rpm & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_spin_rate, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_sync_angle(int sync_angle, int angle)
{
  if (sync_angle < 0 || sync_angle > 360) {
    return Status::SENSOR_CONFIG_ERROR;
  }

  std::vector<unsigned char> request_payload;
  // 360 is converted to 0
  request_payload.emplace_back((sync_angle % 360) & 0xff);
  request_payload.emplace_back((angle >> 8) & 0xff);
  request_payload.emplace_back(angle & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_sync_angle, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_trigger_method(int trigger_method)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(trigger_method & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_trigger_method, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_standby_mode(int standby_mode)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(standby_mode & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_standby_mode, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_return_mode(int return_mode)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(return_mode & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_return_mode, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_destination_ip(
  int dest_ip_1, int dest_ip_2, int dest_ip_3, int dest_ip_4, int port, int gps_port)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(dest_ip_1 & 0xff);
  request_payload.emplace_back(dest_ip_2 & 0xff);
  request_payload.emplace_back(dest_ip_3 & 0xff);
  request_payload.emplace_back(dest_ip_4 & 0xff);
  request_payload.emplace_back((port >> 8) & 0xff);
  request_payload.emplace_back(port & 0xff);
  request_payload.emplace_back((gps_port >> 8) & 0xff);
  request_payload.emplace_back(gps_port & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_destination_ip, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_control_port(
  int ip_1, int ip_2, int ip_3, int ip_4, int mask_1, int mask_2, int mask_3, int mask_4,
  int gateway_1, int gateway_2, int gateway_3, int gateway_4, int vlan_flg, int vlan_id)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(ip_1 & 0xff);
  request_payload.emplace_back(ip_2 & 0xff);
  request_payload.emplace_back(ip_3 & 0xff);
  request_payload.emplace_back(ip_4 & 0xff);
  request_payload.emplace_back(mask_1 & 0xff);
  request_payload.emplace_back(mask_2 & 0xff);
  request_payload.emplace_back(mask_3 & 0xff);
  request_payload.emplace_back(mask_4 & 0xff);
  request_payload.emplace_back(gateway_1 & 0xff);
  request_payload.emplace_back(gateway_2 & 0xff);
  request_payload.emplace_back(gateway_3 & 0xff);
  request_payload.emplace_back(gateway_4 & 0xff);
  request_payload.emplace_back(vlan_flg & 0xff);
  request_payload.emplace_back((vlan_id >> 8) & 0xff);
  request_payload.emplace_back(vlan_id & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_control_port, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_lidar_range(int method, std::vector<unsigned char> data)
{
  if (
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_AT128P ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_FTX140) {
    return Status::SENSOR_CONFIG_ERROR;
  }
  // 0 - for all channels : 5-1 bytes
  // 1 - for each channel : 323-1 bytes
  // 2 - multi-section FOV : 1347-1 bytes
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(method & 0xff);
  request_payload.insert(request_payload.end(), data.begin(), data.end());

  auto response_or_err = send_receive(g_ptc_command_set_lidar_range, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_lidar_range(int start_ddeg, int end_ddeg)
{
  if (
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_AT128P ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_FTX140 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDAR64) {
    return Status::SENSOR_CONFIG_ERROR;
  }

  // 0 - for all channels : 5-1 bytes
  // 1 - for each channel : 323-1 bytes
  // 2 - multi-section FOV : 1347-1 bytes
  std::vector<unsigned char> request_payload;
  int method = 0;
  request_payload.emplace_back(method & 0xff);
  request_payload.emplace_back((start_ddeg >> 8) & 0xff);
  request_payload.emplace_back(start_ddeg & 0xff);
  request_payload.emplace_back((end_ddeg >> 8) & 0xff);
  request_payload.emplace_back(end_ddeg & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_lidar_range, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

HesaiLidarRangeAll HesaiHwInterface::get_lidar_range()
{
  if (
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_AT128P ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_FTX140 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDAR64) {
    throw std::runtime_error("Not supported on this sensor");
  }

  auto response_or_err = send_receive(g_ptc_command_get_lidar_range);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  if (response.size() < 1) {
    throw std::runtime_error("Response payload too short");
  }

  HesaiLidarRangeAll hesai_range_all{};
  hesai_range_all.method = response[0];
  switch (hesai_range_all.method) {
    case 0:  // for all channels
      if (response.size() != 5) {
        throw std::runtime_error("Unexpected response payload");
      }

      memcpy(&hesai_range_all.start, &response[1], 2);
      memcpy(&hesai_range_all.end, &response[3], 2);
      break;
    case 1:  // for each channel
      // TODO(yukkysaito)
      break;
    case 2:  // multi-section FOV
      // TODO(yukkysaito)
      break;
  }

  return hesai_range_all;
}

Status HesaiHwInterface::set_high_resolution_mode(bool enable)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(enable ? 0x01 : 0x00);

  auto response_or_err = send_receive(g_ptc_command_set_high_resolution_mode, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

bool HesaiHwInterface::get_high_resolution_mode()
{
  auto response_or_err = send_receive(g_ptc_command_get_high_resolution_mode);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  if (response.size() != 1) {
    throw std::runtime_error("Unexpected payload size");
  }

  return response[0] > 0x00;
}

Status HesaiHwInterface::set_up_close_blockage_detection(bool enable)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(enable ? 0x01 : 0x00);

  auto response_or_err =
    send_receive(g_ptc_command_set_up_close_blockage_detection, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

bool HesaiHwInterface::get_up_close_blockage_detection()
{
  auto response_or_err = send_receive(g_ptc_command_get_up_close_blockage_detection);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  if (response.size() != 1) {
    throw std::runtime_error("Unexpected payload size");
  }

  return response[0] > 0x00;
}

Status HesaiHwInterface::check_and_set_lidar_range(
  const HesaiCalibrationConfigurationBase & calibration)
{
  if (
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_AT128P ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_FTX140) {
    return Status::SENSOR_CONFIG_ERROR;
  }

  int cloud_min_ddeg = sensor_configuration_->cloud_min_angle * 10;
  int cloud_max_ddeg = sensor_configuration_->cloud_max_angle * 10;

  // Only oversize the FoV if it is not already the full 360deg
  if (cloud_min_ddeg != 0 || cloud_max_ddeg != 3600) {
    auto padding_deg = calibration.get_fov_padding();
    cloud_min_ddeg += floor(std::get<0>(padding_deg) * 10);
    cloud_max_ddeg += ceil(std::get<1>(padding_deg) * 10);
  }

  auto clamp = [](int angle_ddeg) {
    while (angle_ddeg < 0) angle_ddeg += 3600;
    while (angle_ddeg > 3600) angle_ddeg -= 3600;
    return angle_ddeg;
  };

  return set_lidar_range(clamp(cloud_min_ddeg), clamp(cloud_max_ddeg));
}

Status HesaiHwInterface::set_clock_source(int clock_source)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(clock_source & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_clock_source, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_ptp_config(
  int profile, int domain, int network, int switch_type, int logAnnounceInterval,
  int logSyncInterval, int logMinDelayReqInterval)
{
  if (profile < 0 || profile > 3) {
    return Status::ERROR_1;
  }

  // Handle the OT128 and FTX140 differently - they have TSN settings and define the PTP profile
  // for automotive as 0x03 instead of 0x02 for other sensors.
  const bool is_ftx = sensor_configuration_->sensor_model == SensorModel::HESAI_FTX140;
  if (sensor_configuration_->sensor_model == SensorModel::HESAI_PANDAR128_E4X || is_ftx) {
    if (profile != static_cast<int>(PtpProfile::IEEE_802_1AS_AUTO)) {
      return Status::SENSOR_CONFIG_ERROR;
    }
    profile = 3;
  }

  std::vector<unsigned char> request_payload;
  // The FTX140 expects the PTP status (1: enabled) before the profile (FTX TCP API, section 3.2.6)
  if (is_ftx) {
    request_payload.emplace_back(1);
  }
  request_payload.emplace_back(profile & 0xff);
  request_payload.emplace_back(domain & 0xff);
  request_payload.emplace_back(network & 0xff);

  if (profile == 0) {
    request_payload.emplace_back(logAnnounceInterval & 0xff);
    request_payload.emplace_back(logSyncInterval & 0xff);
    request_payload.emplace_back(logMinDelayReqInterval & 0xff);

    // Check if we need to append the reserved byte (New Generation sensors)
    bool is_new_gen =
      (sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARQT128 ||
       sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128 ||
       sensor_configuration_->sensor_model == SensorModel::HESAI_AT128P ||
       sensor_configuration_->sensor_model == SensorModel::HESAI_PANDAR128_E4X);

    if (is_new_gen) {
      request_payload.emplace_back(0);  // Reserved byte
    }

  } else if (profile == 2 || profile == 3) {
    request_payload.emplace_back(switch_type & 0xff);
  }

  auto response_or_err = send_receive(g_ptc_command_set_ptp_config, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

std::shared_ptr<HesaiPtpConfigBase> HesaiHwInterface::get_ptp_config()
{
  auto response_or_err = send_receive(g_ptc_command_get_ptp_config);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));

  if (response.size() < 4) {
    throw std::runtime_error("HesaiPtpConfig response too short");
  }

  uint8_t status = response[0];
  uint8_t profile = response[1];
  uint8_t domain = response[2];
  uint8_t network = response[3];

  // Base fields are 4 bytes.

  if (profile == 0) {
    // 1588v2
    // Check payload size to determine if it's extended or legacy
    // Legacy: 4 + 3 = 7 bytes
    // Extended: 4 + 4 = 8 bytes
    if (response.size() >= 8) {
      auto config = std::make_shared<HesaiPtpConfig1588v2Extended>();
      config->status = status;
      config->profile = profile;
      config->domain = domain;
      config->network = network;
      config->logAnnounceInterval = response[4];
      config->logSyncInterval = response[5];
      config->logMinDelayReqInterval = response[6];
      config->reserved = response[7];
      return config;
    } else if (response.size() >= 7) {
      auto config = std::make_shared<HesaiPtpConfig1588v2>();
      config->status = status;
      config->profile = profile;
      config->domain = domain;
      config->network = network;
      config->logAnnounceInterval = response[4];
      config->logSyncInterval = response[5];
      config->logMinDelayReqInterval = response[6];
      return config;
    }
  } else if (profile == 2 || profile == 3) {
    // 802.1AS
    // Expect 4 + 1 = 5 bytes
    if (response.size() >= 5) {
      auto config = std::make_shared<HesaiPtpConfig8021AS>();
      config->status = status;
      config->profile = profile;
      config->domain = domain;
      config->network = network;
      config->switch_type = response[4];
      return config;
    }
  }

  throw std::runtime_error("Unknown PTP Config format or size mismatch");
}

Status HesaiHwInterface::set_ptp_lock_offset(uint8_t lock_offset_us)
{
  std::vector<uint8_t> request_payload;
  request_payload.emplace_back(lock_offset_us);

  auto response_or_err = send_receive(g_ptp_command_set_ptp_lock_offset, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

uint8_t HesaiHwInterface::get_ptp_lock_offset()
{
  auto response_or_err = send_receive(g_ptp_command_get_ptp_lock_offset);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return check_size_and_parse<uint8_t>(response);
}

Status HesaiHwInterface::send_reset()
{
  auto response_or_err = send_receive(g_ptc_command_reset);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

Status HesaiHwInterface::set_rot_dir(int mode)
{
  std::vector<unsigned char> request_payload;
  request_payload.emplace_back(mode & 0xff);

  auto response_or_err = send_receive(g_ptc_command_set_rotate_direction, request_payload);
  response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return Status::OK;
}

HesaiLidarMonitor HesaiHwInterface::get_lidar_monitor()
{
  if (sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128) {
    throw std::runtime_error("Not supported on this sensor");
  }

  auto response_or_err = send_receive(g_ptc_command_lidar_monitor);
  auto response =
    response_or_err.value_or_throw(pretty_print_ptc_error(response_or_err.error_or({})));
  return check_size_and_parse<HesaiLidarMonitor>(response);
}

HesaiStatus HesaiHwInterface::set_spin_speed_async_http(uint16_t rpm)
{
  if (!http_client_) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  int rpm_key = 2;
  switch (rpm) {
    case 300:
      rpm_key = 1;
      break;
    case 600:
      rpm_key = 2;
      break;
    case 1200:
      rpm_key = 3;
      break;
    default:
      return HesaiStatus::INVALID_RPM_ERROR;
      break;
  }
  std::string result;
  try {
    result = http_client_->get(
      (boost::format("/pandar.cgi?action=set&object=lidar&key=spin_speed&value=%d") % rpm_key)
        .str());
  } catch (const connections::SocketError & e) {
    logger_->error("HTTP set_spin_speed failed: " + std::string(e.what()));
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  if (result.empty()) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }
  return HesaiStatus::OK;
}

HesaiStatus HesaiHwInterface::set_ptp_config_sync_http(
  int profile, int domain, int network, int logAnnounceInterval, int logSyncInterval,
  int logMinDelayReqInterval)
{
  if (!http_client_) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  std::string response;
  try {
    response =
      http_client_->get((boost::format(
                           "/pandar.cgi?action=set&object=lidar&key=ptp_configuration&value={"
                           "\"Profile\": %d,"
                           "\"Domain\": %d,"
                           "\"Network\": %d,"
                           "\"LogAnnounceInterval\": %d,"
                           "\"LogSyncInterval\": %d,"
                           "\"LogMinDelayReqInterval\": %d,"
                           "\"tsn_switch\": %d"
                           "}") %
                         profile % domain % network % logAnnounceInterval % logSyncInterval %
                         logMinDelayReqInterval % 0)
                          .str());
  } catch (const connections::SocketError & e) {
    logger_->error("HTTP set_ptp_config failed: " + std::string(e.what()));
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  if (response.empty()) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }
  return unwrap_http_response(response).first;
}

HesaiStatus HesaiHwInterface::set_sync_angle_sync_http(int enable, int angle)
{
  if (!http_client_) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }
  auto tmp_str = (boost::format(
                    "/pandar.cgi?action=set&object=lidar_sync&key=sync_angle&value={"
                    "\"sync\": %d,"
                    "\"syncAngle\": %d"
                    "}") %
                  enable % angle)
                   .str();
  std::string response;
  try {
    response = http_client_->get(tmp_str);
  } catch (const connections::SocketError & e) {
    logger_->error("HTTP set_sync_angle failed: " + std::string(e.what()));
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  if (response.empty()) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }
  return unwrap_http_response(response).first;
}

HesaiStatus HesaiHwInterface::get_lidar_monitor_async_http(
  std::function<void(const std::string & str)> str_callback)
{
  if (!http_client_) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  std::string result;
  try {
    result = http_client_->get("/pandar.cgi?action=get&object=lidar_monitor");
  } catch (const connections::SocketError & e) {
    logger_->error("HTTP get_lidar_monitor failed: " + std::string(e.what()));
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }

  if (result.empty()) {
    return HesaiStatus::HTTP_CONNECTION_ERROR;
  }
  str_callback(result);
  return HesaiStatus::OK;
}

HesaiStatus HesaiHwInterface::check_and_set_config(
  std::shared_ptr<const HesaiSensorConfiguration> sensor_configuration,
  std::shared_ptr<HesaiConfigBase> hesai_config_ptr)
{
  using namespace std::chrono_literals;  // NOLINT(build/namespaces)
#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
  logger_->debug("Start CheckAndSetConfig(HesaiConfig)!");
#endif
  const auto hesai_config = hesai_config_ptr->get();
  auto current_return_mode = nebula::drivers::return_mode_from_int_hesai(
    hesai_config.return_mode, sensor_configuration->sensor_model);
  // Avoids spamming the sensor, which leads to failure when configuring it.
  auto wait_time = 100ms;
  if (sensor_configuration->return_mode != current_return_mode) {
    std::stringstream ss;
    ss << current_return_mode;
    logger_->info("Current LiDAR return_mode: " + ss.str());
    std::stringstream ss2;
    ss2 << sensor_configuration->return_mode;
    logger_->info("Current Configuration return_mode: " + ss2.str());
    auto return_mode_int = nebula::drivers::int_from_return_mode_hesai(
      sensor_configuration->return_mode, sensor_configuration->sensor_model);
    if (return_mode_int < 0) {
      logger_->error(
        "Invalid Return Mode for this sensor. Please check your settings. Falling back to Dual "
        "mode.");
      return_mode_int = 2;
    }
    set_return_mode(return_mode_int);
    std::this_thread::sleep_for(wait_time);
  }

  auto current_rotation_speed = hesai_config.spin_rate;
  if (sensor_configuration->rotation_speed != current_rotation_speed.value()) {
    logger_->info(
      "current lidar rotation_speed: " +
      std::to_string(static_cast<int>(current_rotation_speed.value())));
    logger_->info(
      "current configuration rotation_speed: " +
      std::to_string(sensor_configuration->rotation_speed));
    if (use_http_set_spin_rate()) {
      set_spin_speed_async_http(sensor_configuration->rotation_speed);
    } else {
      logger_->info(
        "Setting up spin rate via TCP." + std::to_string(sensor_configuration->rotation_speed));
      set_spin_rate(sensor_configuration->rotation_speed);
    }
    std::this_thread::sleep_for(wait_time);
  }

  bool set_flg = false;
  std::stringstream ss;
  ss << static_cast<int>(hesai_config.dest_ipaddr[0]) << "."
     << static_cast<int>(hesai_config.dest_ipaddr[1]) << "."
     << static_cast<int>(hesai_config.dest_ipaddr[2]) << "."
     << static_cast<int>(hesai_config.dest_ipaddr[3]);
  auto current_host_addr = ss.str();
  auto desired_host_addr = sensor_configuration->multicast_ip.empty()
                             ? sensor_configuration->host_ip
                             : sensor_configuration->multicast_ip;
  if (desired_host_addr != current_host_addr) {
    set_flg = true;
    logger_->info("current lidar dest_ipaddr: " + current_host_addr);
    logger_->info("current configuration host_ip: " + desired_host_addr);
  }

  auto current_host_dport = hesai_config.dest_LiDAR_udp_port;
  if (sensor_configuration->data_port != current_host_dport.value()) {
    set_flg = true;
    logger_->info(
      "current lidar dest_LiDAR_udp_port: " +
      std::to_string(static_cast<int>(current_host_dport.value())));
    logger_->info(
      "current configuration data_port: " + std::to_string(sensor_configuration->data_port));
  }

  auto current_host_tport = hesai_config.dest_gps_udp_port;
  if (sensor_configuration->gnss_port != current_host_tport.value()) {
    set_flg = true;
    logger_->info(
      "current lidar dest_gps_udp_port: " +
      std::to_string(static_cast<int>(current_host_tport.value())));
    logger_->info(
      "current configuration gnss_port: " + std::to_string(sensor_configuration->gnss_port));
  }

  if (set_flg) {
    std::vector<std::string> list_string;
    boost::split(list_string, desired_host_addr, boost::is_any_of("."));
    set_destination_ip(
      std::stoi(list_string[0]), std::stoi(list_string[1]), std::stoi(list_string[2]),
      std::stoi(list_string[3]), sensor_configuration->data_port, sensor_configuration->gnss_port);
    std::this_thread::sleep_for(wait_time);
  }

  if (sensor_configuration->sensor_model != SensorModel::HESAI_PANDARAT128) {
    set_flg = true;
    auto sensor_sync_angle = static_cast<int>(hesai_config.sync_angle.value() / 100);
    auto config_sync_angle = sensor_configuration->sync_angle;
    int sync_flg = 1;
    if (config_sync_angle != sensor_sync_angle) {
      set_flg = true;
    }
    if (sync_flg && set_flg) {
      logger_->info("current lidar sync: " + std::to_string(hesai_config.sync));
      logger_->info("current lidar sync_angle: " + std::to_string(sensor_sync_angle));
      logger_->info("current configuration sync_angle: " + std::to_string(config_sync_angle));
      set_sync_angle(sync_flg, config_sync_angle);
      std::this_thread::sleep_for(wait_time);
    }

    if (
      sensor_configuration->sensor_model == SensorModel::HESAI_PANDAR40P ||
      sensor_configuration->sensor_model == SensorModel::HESAI_PANDAR64 ||
      sensor_configuration->sensor_model == SensorModel::HESAI_PANDARQT64 ||
      sensor_configuration->sensor_model == SensorModel::HESAI_PANDARXT16 ||
      sensor_configuration->sensor_model == SensorModel::HESAI_PANDARXT32 ||
      sensor_configuration->sensor_model == SensorModel::HESAI_PANDARXT32M) {
      logger_->info("Trying to set Clock source to PTP");
      set_clock_source(g_hesai_lidar_ptp_clock_source);
    }

    auto current_ptp = get_ptp_config();
    bool needs_ptp_update = !ptp_config_matches_desired(*current_ptp, *sensor_configuration);

    if (needs_ptp_update) {
      std::ostringstream tmp_ostringstream;
      tmp_ostringstream << "Trying to set PTP Config: " << sensor_configuration->ptp_profile
                        << ", Domain: " << std::to_string(sensor_configuration->ptp_domain)
                        << ", Transport: " << sensor_configuration->ptp_transport_type
                        << ", Switch Type: " << sensor_configuration->ptp_switch_type << " via TCP";
      logger_->info(tmp_ostringstream.str());
      set_ptp_config(
        static_cast<int>(sensor_configuration->ptp_profile), sensor_configuration->ptp_domain,
        static_cast<int>(sensor_configuration->ptp_transport_type),
        static_cast<int>(sensor_configuration->ptp_switch_type), g_ptp_log_announce_interval,
        g_ptp_sync_interval, g_ptp_log_min_delay_interval);
    }
    logger_->debug("Setting properties done");

    switch (sensor_configuration_->sensor_model) {
      case SensorModel::HESAI_PANDAR128_E4X:
      case SensorModel::HESAI_PANDARQT128:
      case SensorModel::HESAI_PANDARXT16:
      case SensorModel::HESAI_PANDARXT32:
      case SensorModel::HESAI_PANDARXT32M: {
        uint8_t sensor_ptp_lock_threshold = get_ptp_lock_offset();
        if (sensor_ptp_lock_threshold != sensor_configuration_->ptp_lock_threshold) {
          NEBULA_LOG_STREAM(
            logger_->info, "changing sensor PTP lock offset from "
                             << static_cast<int>(sensor_ptp_lock_threshold) << " to "
                             << static_cast<int>(sensor_configuration_->ptp_lock_threshold));
          set_ptp_lock_offset(sensor_configuration_->ptp_lock_threshold);
        }
        break;
      }
      default:
        break;
    }

    std::this_thread::sleep_for(wait_time);
  } else {  // AT128 only supports PTP setup via HTTP
    logger_->info("Trying to set SyncAngle via HTTP");
    set_sync_angle_sync_http(1, sensor_configuration->sync_angle);
    std::ostringstream tmp_ostringstream;
    tmp_ostringstream << "Trying to set PTP Config: " << sensor_configuration->ptp_profile
                      << ", Domain: " << sensor_configuration->ptp_domain
                      << ", Transport: " << sensor_configuration->ptp_transport_type << " via HTTP";
    logger_->info(tmp_ostringstream.str());
    set_ptp_config_sync_http(
      static_cast<int>(sensor_configuration->ptp_profile), sensor_configuration->ptp_domain,
      static_cast<int>(sensor_configuration->ptp_transport_type), g_ptp_log_announce_interval,
      g_ptp_sync_interval, g_ptp_log_min_delay_interval);
  }

  if (sensor_configuration->sensor_model == SensorModel::HESAI_PANDAR128_E4X) {
    auto hires_currently_enabled = get_high_resolution_mode();

    if (hires_currently_enabled != sensor_configuration->hires_mode) {
      logger_->info("current lidar hires_mode: " + std::to_string(hires_currently_enabled));
      logger_->info(
        "current configuration hires_mode: " + std::to_string(sensor_configuration->hires_mode));

      logger_->info("Setting hires_mode via TCP.");
      set_high_resolution_mode(sensor_configuration->hires_mode);
    }

    if (sensor_configuration->sensor_model == SensorModel::HESAI_PANDAR128_E4X) {
      auto blockage_detection_currently_enabled = get_up_close_blockage_detection();
      bool blockage_detection_desired =
        sensor_configuration->blockage_mask_horizontal_bin_size_mdeg.has_value();
      if (blockage_detection_currently_enabled != blockage_detection_desired) {
        logger_->info(
          "current lidar up_close_blockage_detection: " +
          std::to_string(blockage_detection_currently_enabled));
        logger_->info(
          "current configuration up_close_blockage_detection: " +
          std::to_string(blockage_detection_desired));
        set_up_close_blockage_detection(blockage_detection_desired);
      }
    }
  }

#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
  logger_->debug("End CheckAndSetConfig(HesaiConfig)!");
#endif
  logger_->debug("GetAndCheckConfig(HesaiConfig) finished");

  return Status::OK;
}

HesaiStatus HesaiHwInterface::check_and_set_config(
  std::shared_ptr<const HesaiSensorConfiguration> sensor_configuration,
  HesaiLidarRangeAll hesai_lidar_range_all)
{
#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
  logger_->debug("Start CheckAndSetConfig(HesaiLidarRangeAll)!");
#endif
  //*
  // g_ptc_command_set_lidar_range
  bool set_flg = false;
  if (hesai_lidar_range_all.method != 0) {
#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
    logger_->debug(
      "current hesai_lidar_range_all.method: " + std::to_string(hesai_lidar_range_all.method));
#endif
    set_flg = true;
  } else {
    auto current_cloud_min_angle_ddeg = hesai_lidar_range_all.start;
    if (
      static_cast<int>(sensor_configuration->cloud_min_angle * 10) !=
      current_cloud_min_angle_ddeg.value()) {
      set_flg = true;
      logger_->info(
        "current lidar range.start: " +
        std::to_string(static_cast<int>(current_cloud_min_angle_ddeg.value())));
      logger_->info(
        "current configuration cloud_min_angle: " +
        std::to_string(sensor_configuration->cloud_min_angle));
    }

    auto current_cloud_max_angle_ddeg = hesai_lidar_range_all.end;
    if (
      static_cast<int>(sensor_configuration->cloud_max_angle * 10) !=
      current_cloud_max_angle_ddeg.value()) {
      set_flg = true;
      logger_->info(
        "current lidar range.end: " +
        std::to_string(static_cast<int>(current_cloud_max_angle_ddeg.value())));
      logger_->info(
        "current configuration cloud_max_angle: " +
        std::to_string(sensor_configuration->cloud_max_angle));
    }
  }

  if (set_flg) {
    set_lidar_range(
      static_cast<int>(sensor_configuration->cloud_min_angle * 10),
      static_cast<int>(sensor_configuration->cloud_max_angle * 10));
  }

#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
  logger_->debug("End CheckAndSetConfig(HesaiLidarRangeAll)!");
#endif
  return Status::WAITING_FOR_SENSOR_RESPONSE;
}

HesaiStatus HesaiHwInterface::check_and_set_config(
  std::shared_ptr<const HesaiSensorConfiguration> sensor_configuration,
  std::shared_ptr<HesaiConfig_FTX> hesai_config_ptr)
{
  using namespace std::chrono_literals;  // NOLINT(build/namespaces)
  const auto & hesai_config = hesai_config_ptr->get();
  // Avoids spamming the sensor, which leads to failure when configuring it.
  auto wait_time = 100ms;

  auto current_return_mode = nebula::drivers::return_mode_from_int_hesai(
    hesai_config.return_mode, sensor_configuration->sensor_model);
  if (sensor_configuration->return_mode != current_return_mode) {
    std::stringstream ss;
    ss << "Current LiDAR return_mode: " << current_return_mode
       << ", current configuration return_mode: " << sensor_configuration->return_mode;
    logger_->info(ss.str());
    auto return_mode_int = nebula::drivers::int_from_return_mode_hesai(
      sensor_configuration->return_mode, sensor_configuration->sensor_model);
    // Unlike the other sensors, do not fall back to a dual return mode, which is not supported for
    // the FTX140
    if (return_mode_int < 0) {
      logger_->error("Invalid Return Mode for this sensor, keeping the sensor's return mode");
    } else {
      set_return_mode(return_mode_int);
      std::this_thread::sleep_for(wait_time);
    }
  }

  std::stringstream ss;
  ss << static_cast<int>(hesai_config.dest_ipaddr[0]) << "."
     << static_cast<int>(hesai_config.dest_ipaddr[1]) << "."
     << static_cast<int>(hesai_config.dest_ipaddr[2]) << "."
     << static_cast<int>(hesai_config.dest_ipaddr[3]);
  auto current_host_addr = ss.str();
  auto desired_host_addr = sensor_configuration->multicast_ip.empty()
                             ? sensor_configuration->host_ip
                             : sensor_configuration->multicast_ip;
  auto current_host_dport = hesai_config.dest_LiDAR_udp_port.value();
  if (
    desired_host_addr != current_host_addr ||
    sensor_configuration->data_port != current_host_dport) {
    logger_->info(
      "current lidar destination: " + current_host_addr + ":" + std::to_string(current_host_dport));
    logger_->info(
      "current configuration destination: " + desired_host_addr + ":" +
      std::to_string(sensor_configuration->data_port));
    std::vector<std::string> list_string;
    boost::split(list_string, desired_host_addr, boost::is_any_of("."));
    // The FTX140 does not support a GPS port, it has to be 0 (FTX TCP API, section 3.2.4)
    set_destination_ip(
      std::stoi(list_string[0]), std::stoi(list_string[1]), std::stoi(list_string[2]),
      std::stoi(list_string[3]), sensor_configuration->data_port, 0);
    std::this_thread::sleep_for(wait_time);
  }

  auto current_ptp = get_ptp_config();
  if (!ptp_config_matches_desired(*current_ptp, *sensor_configuration)) {
    std::ostringstream tmp_ostringstream;
    tmp_ostringstream << "Trying to set PTP Config: " << sensor_configuration->ptp_profile
                      << ", Domain: " << std::to_string(sensor_configuration->ptp_domain)
                      << ", Transport: " << sensor_configuration->ptp_transport_type
                      << ", Switch Type: " << sensor_configuration->ptp_switch_type << " via TCP";
    logger_->info(tmp_ostringstream.str());
    auto status = set_ptp_config(
      static_cast<int>(sensor_configuration->ptp_profile), sensor_configuration->ptp_domain,
      static_cast<int>(sensor_configuration->ptp_transport_type),
      static_cast<int>(sensor_configuration->ptp_switch_type));
    if (status != Status::OK) {
      logger_->error("Only the automotive PTP profile is supported for the FTX140");
    }
  }

  return Status::OK;
}

HesaiStatus HesaiHwInterface::check_and_set_config()
{
#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
  logger_->debug("Start CheckAndSetConfig!");
#endif
  if (sensor_configuration_->sensor_model == SensorModel::HESAI_FTX140) {
    // The FTX140 has a different config layout and supports fewer setting commands (e.g. no lidar
    // range or spin rate)
    return check_and_set_config(
      std::static_pointer_cast<const HesaiSensorConfiguration>(sensor_configuration_),
      get_config_ftx());
  }

  {
    auto result = get_config();
    check_and_set_config(
      std::static_pointer_cast<const HesaiSensorConfiguration>(sensor_configuration_), result);
  }

  if (
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDARAT128 ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_AT128P ||
    sensor_configuration_->sensor_model == SensorModel::HESAI_PANDAR64) {
    return Status::OK;
  }

  {
    auto result = get_lidar_range();
    check_and_set_config(
      std::static_pointer_cast<const HesaiSensorConfiguration>(sensor_configuration_), result);
  }
#ifdef WITH_DEBUG_STDOUT_HESAI_HW_INTERFACE
  logger_->debug("End CheckAndSetConfig!");
#endif
  return Status::OK;
}

void HesaiHwInterface::str_cb(const std::string & str)
{
  logger_->debug(str);
}

std::string HesaiHwInterface::pretty_print_ptc_error(ptc_error_t error_code)
{
  if (error_code.ok()) {
    return "No error";
  }
  std::string s = "PTC Error: ";
  if (error_code.error_flags & g_tcp_error_unrelated_response) s += "Unrelated response; ";
  if (error_code.error_flags & g_tcp_error_unexpected_payload) s += "Unexpected payload; ";
  if (error_code.error_flags & g_tcp_error_timeout) s += "Timeout; ";
  if (error_code.error_flags & g_tcp_error_incomplete_response) s += "Incomplete response; ";
  if (error_code.error_flags & g_tcp_error_invalid_header) s += "Invalid header; ";
  if (error_code.error_flags & g_tcp_error_payload_too_large) s += "Payload too large; ";
  if (error_code.ptc_error_code)
    s += "PTC Error Code: " + std::to_string(error_code.ptc_error_code);
  return s;
}

template <typename T>
T HesaiHwInterface::check_size_and_parse(const std::vector<uint8_t> & data)
{
  if (data.size() < sizeof(T)) {
    throw std::runtime_error("Data size too small for struct");
  }
  T t;
  memcpy(&t, data.data(), sizeof(T));
  return t;
}

std::pair<HesaiStatus, std::string> HesaiHwInterface::unwrap_http_response(
  const std::string & response)
{
  return {HesaiStatus::OK, response};
}

/*
0: Pandar40P
2: Pandar64
3: Pandar 128
15: PandarQT
17: Pandar40M
20: PandarMind64 (Pandar64)
25: Pandar XT32
26: Pandar XT16
32: QT128C2X
38: ?
40: AT128?
42: OT128
48: ?
*/
int HesaiHwInterface::nebula_model_to_hesai_model_no(nebula::drivers::SensorModel model)
{
  switch (model) {
    case SensorModel::HESAI_PANDAR40P:
      return 0;
    case SensorModel::HESAI_PANDAR64:
      return 2;
    case SensorModel::HESAI_PANDARQT64:  // check required
      return 15;
    case SensorModel::HESAI_PANDAR40M:
      return 17;
    case SensorModel::HESAI_PANDARXT32:
      return 25;
    case SensorModel::HESAI_PANDARXT16:
      return 26;
    case SensorModel::HESAI_PANDARQT128:
      return 32;
    case SensorModel::HESAI_PANDARXT32M:
      return 38;
    case SensorModel::HESAI_PANDAR128_E4X:  // OT128
      return 42;
    case SensorModel::HESAI_PANDARAT128:
    case SensorModel::HESAI_AT128P:  // reports 0 in its inventory, see HesaiInventory_AT128P
      return 48;
    // All other vendors and unknown sensors
    default:
      return -1;
  }
}

void HesaiHwInterface::set_target_model(int model)
{
  target_model_no_ = model;
}

void HesaiHwInterface::set_target_model(nebula::drivers::SensorModel model)
{
  target_model_no_ = nebula_model_to_hesai_model_no(model);
}

bool HesaiHwInterface::use_http_set_spin_rate(int model)
{
  switch (model) {
    case 0:
    case 2:
    case 15:
    case 17:
    default:
      return true;
    case 3:
    case 25:
    case 26:
    case 32:
    case 38:
    case 42:
    case 48:
      return false;
  }
}

[[nodiscard]] bool HesaiHwInterface::use_http_set_spin_rate() const
{
  return use_http_set_spin_rate(target_model_no_);
}

bool HesaiHwInterface::use_http_get_lidar_monitor(int model)
{
  switch (model) {
    case 0:
    case 2:
    case 15:
    case 17:
    case 32:
    default:
      return true;
    case 3:
    case 25:
    case 26:
    case 38:
    case 42:
    case 48:
      return false;
  }
}

[[nodiscard]] bool HesaiHwInterface::use_http_get_lidar_monitor() const
{
  return use_http_get_lidar_monitor(target_model_no_);
}

void HesaiHwInterface::set_target_ports(uint16_t tcp_port, uint16_t http_port)
{
  tcp_port_ = tcp_port;
  http_port_ = http_port;
}

}  // namespace nebula::drivers

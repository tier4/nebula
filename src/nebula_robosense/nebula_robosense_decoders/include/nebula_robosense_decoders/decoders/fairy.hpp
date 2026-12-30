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

#pragma once

#include "nebula_robosense_decoders/decoders/robosense_packet.hpp"
#include "nebula_robosense_decoders/decoders/robosense_sensor.hpp"

#include <boost/endian/buffers.hpp>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>

using namespace boost::endian;  // NOLINT(build/namespaces)

namespace nebula::drivers
{
namespace robosense_packet::fairy
{
/// @brief Number of logical channels of the 96-beam Fairy. The 48-beam variant uses the first 48.
constexpr size_t n_logical_channels = 96;
/// @brief Number of channels carried by one MSOP block
constexpr size_t n_channels_per_block = 48;

/// @brief Time between two consecutive firing groups, in nanoseconds: the manual specifies 0.25°
/// resolution at 600 rpm, i.e. 1440 firing groups per 100 ms. `rs_driver` uses 69462 ns.
constexpr int firing_group_duration_ns = 69444;

constexpr uint32_t msop_header_id = 0x55AA055A;
constexpr uint16_t block_flag = 0xFFEE;

/// @brief `data_type[0]` of a point cloud MSOP packet. Other values are not point data.
constexpr uint8_t data_type_point_cloud = 0x00;
/// @brief `data_type[1]` of a dual return MSOP packet
constexpr uint8_t echo_mode_dual = 0x03;
/// @brief `lidar_mode` of the 48-beam variant (0x02 is the 96-beam variant)
constexpr uint8_t lidar_mode_48_beams = 0x01;

/// @brief Mask of the distance bits of a unit. The top bit is a per-point feature flag.
constexpr uint16_t distance_mask = 0x7FFF;
constexpr float distance_resolution_m = 0.005f;

/// @brief Offset of the optical center from the sensor origin, as used by RoboSense's rs_driver
constexpr float lens_center_x_m = 0.01952f;
constexpr float lens_center_y_m = -0.00950f;
constexpr float lens_center_z_m = 0.045f;

#pragma pack(push, 1)

struct Header
{
  big_uint32_buf_t header_id;
  uint8_t reserved_first[4];
  big_uint32_buf_t packet_count_top_to_bottom;
  big_uint32_buf_t packet_count_bottom_to_top;
  big_uint8_buf_t data_type[2];
  uint8_t reserved_second[2];
  Timestamp timestamp;
  uint8_t reserved_third;
  big_uint8_buf_t lidar_type;
  big_uint8_buf_t lidar_mode;
  uint8_t reserved_fourth[5];
  little_int16_buf_t temperature;
  little_int16_buf_t top_board_temperature;
};

struct Packet : public PacketBase<8, n_channels_per_block, 2, 100>
{
  typedef Body<Block<Unit, Packet::n_channels>, Packet::n_blocks> body_t;
  Header header;
  body_t body;
  uint8_t tail[6];
  uint8_t reserved[16];
};

struct EthernetV2
{
  IpAddress lidar_ip;
  IpAddress dest_pc_ip;
  MacAddress mac_addr;
  big_uint16_buf_t msop_port;
  uint8_t reserved_first[2];
  big_uint16_buf_t difop_port;
  uint8_t reserved_second[2];
};

struct ChannelAngles
{
  ChannelAngleCorrection angles[n_logical_channels];
};

struct OperatingStatus
{
  /// Device input voltage, value / 100 V
  big_uint16_buf_t voltage_main;
  /// Baseboard 12 V voltage, value / 100 V
  big_uint16_buf_t voltage_12v;
  /// From `rs_driver`, reserved in the manual
  big_uint16_buf_t voltage_mcu;
  /// From `rs_driver`, reserved in the manual
  big_uint16_buf_t voltage_1v;
  /// From `rs_driver`, reserved in the manual
  big_uint16_buf_t current_main;
  uint8_t reserved_first[4];
  /// Mainboard transmit temperature, value / 100 °C
  big_int16_buf_t mainboard_transmit_temperature;
  uint8_t reserved_second[10];
};

struct InfoPacket
{
  big_uint64_buf_t header;
  big_uint16_buf_t motor_speed;
  EthernetV2 ethernet;
  /// From `rs_driver`, reserved in the manual
  FovSetting fov_setting;
  uint8_t reserved_first[4];
  FirmwareVersion top_firmware_version;
  FirmwareVersion bottom_firmware_version;
  FirmwareVersion app_firmware_version;
  FirmwareVersion motor_firmware_version;
  uint8_t reserved_second[232];
  SerialNumber serial_number;
  /// From `rs_driver`, reserved in the manual
  big_uint16_buf_t zero_angle_offset;
  big_uint8_buf_t return_mode;
  big_uint8_buf_t time_sync_mode;
  big_uint8_buf_t time_sync_status;
  Timestamp time;
  uint8_t reserved_third[60];
  /// Real-time motor speed, in rpm
  big_uint16_buf_t realtime_motor_speed;
  uint8_t reserved_fourth[93];
  ChannelAngles vertical_angles;
  ChannelAngles horizontal_angles;
  /// Mainboard input voltage, value / 100 V
  big_uint16_buf_t mainboard_input_voltage;
  uint8_t reserved_fifth[20];
  OperatingStatus operating_status;
  /// IMU mounting pose, IEEE 754 floats in network byte order
  big_uint32_buf_t imu_qx;
  big_uint32_buf_t imu_qy;
  big_uint32_buf_t imu_qz;
  big_uint32_buf_t imu_qw;
  big_uint32_buf_t imu_x;
  big_uint32_buf_t imu_y;
  big_uint32_buf_t imu_z;
  uint8_t reserved_sixth[126];
  big_uint16_buf_t tail;
};

#pragma pack(pop)

static_assert(sizeof(Header) == 42);
static_assert(sizeof(Packet) == 1248);
static_assert(offsetof(Header, temperature) == 38);
static_assert(offsetof(Header, top_board_temperature) == 40);

// DIFOP offsets as in the user manual, section 4.4.3, Table 13
static_assert(sizeof(InfoPacket) == 1248);
static_assert(offsetof(InfoPacket, fov_setting) == 32);
static_assert(offsetof(InfoPacket, app_firmware_version) == 50);
static_assert(offsetof(InfoPacket, motor_firmware_version) == 55);
static_assert(offsetof(InfoPacket, serial_number) == 292);
static_assert(offsetof(InfoPacket, zero_angle_offset) == 298);
static_assert(offsetof(InfoPacket, return_mode) == 300);
static_assert(offsetof(InfoPacket, time_sync_mode) == 301);
static_assert(offsetof(InfoPacket, time_sync_status) == 302);
static_assert(offsetof(InfoPacket, time) == 303);
static_assert(offsetof(InfoPacket, realtime_motor_speed) == 373);
static_assert(offsetof(InfoPacket, vertical_angles) == 468);
static_assert(offsetof(InfoPacket, horizontal_angles) == 756);
static_assert(offsetof(InfoPacket, mainboard_input_voltage) == 1044);
static_assert(offsetof(InfoPacket, operating_status) == 1066);
static_assert(
  offsetof(InfoPacket, operating_status) +
    offsetof(OperatingStatus, mainboard_transmit_temperature) ==
  1080);

/// @brief Firing time of each logical channel of the 96-beam variant relative to its firing group
constexpr int channel_firing_offset_ns_96[n_logical_channels] = {
  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,
  0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,     0,
  0,     0,     0,     0,     8160,  8160,  8160,  8160,  8160,  8160,  8160,  8160,  8160,  8160,
  8160,  8160,  8160,  8160,  8160,  8160,  31008, 31008, 31008, 31008, 31008, 31008, 31008, 31008,
  31008, 31008, 31008, 31008, 31008, 31008, 31008, 31008, 53856, 53856, 53856, 53856, 53856, 53856,
  53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856,
  53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856, 53856};

/// @brief Firing time of each channel of the 48-beam variant relative to its firing group
constexpr int channel_firing_offset_ns_48[n_channels_per_block] = {
  0,     0,     0,     0,     0,     0,     0,     0,     5280,  5280,  5280,  5280,
  5280,  5280,  5280,  5280,  14080, 14080, 14080, 14080, 14080, 14080, 14080, 14080,
  28160, 28160, 28160, 28160, 28160, 28160, 28160, 28160, 42240, 42240, 42240, 42240,
  42240, 42240, 42240, 42240, 51040, 51040, 51040, 51040, 51040, 51040, 51040, 51040};

/// @brief How the blocks of one MSOP packet are laid out, read from the packet header
struct BlockLayout
{
  /// Blocks holding one return of one firing group: 2 for 96 beams, 1 for 48 beams
  size_t blocks_per_return;
  /// Returns per firing group: 2 in dual return mode, 1 otherwise
  size_t n_returns;

  [[nodiscard]] size_t blocks_per_group() const { return blocks_per_return * n_returns; }
  [[nodiscard]] size_t groups_per_packet() const { return Packet::n_blocks / blocks_per_group(); }
  [[nodiscard]] size_t n_channels() const { return blocks_per_return * n_channels_per_block; }

  /// @brief Index in the packet of the block holding `channel_id` for `return_idx` of `group_id`.
  /// The blocks of one return are adjacent: [ch 0-47, ch 48-95] for return 0, then return 1.
  [[nodiscard]] size_t block_index(size_t group_id, size_t return_idx, size_t channel_id) const
  {
    return group_id * blocks_per_group() + return_idx * blocks_per_return +
           channel_id / n_channels_per_block;
  }

  /// @brief Firing time of `channel_id` relative to the start of its firing group
  [[nodiscard]] int channel_firing_offset_ns(size_t channel_id) const
  {
    return blocks_per_return == 1 ? channel_firing_offset_ns_48[channel_id]
                                  : channel_firing_offset_ns_96[channel_id];
  }

  static BlockLayout from_header(const Header & header)
  {
    return {
      header.lidar_mode.value() == lidar_mode_48_beams ? size_t{1} : size_t{2},
      header.data_type[1].value() == echo_mode_dual ? size_t{2} : size_t{1}};
  }
};

/// @brief Decode an IEEE 754 float sent as a big-endian 32-bit word
inline float float_from_bits(uint32_t bits)
{
  float value{};
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

}  // namespace robosense_packet::fairy

/// @brief Sensor definition of the RoboSense Fairy (96-beam and 48-beam variants).
///
/// The point cloud is decoded by `FairyDecoder` because one firing of the 96-beam variant spans
/// two 48-channel blocks, which the generic `RobosenseDecoder` does not support. This class
/// provides the DIFOP (info packet) handling used by `RobosenseInfoDecoder`.
class Fairy
: public RobosenseSensor<robosense_packet::fairy::Packet, robosense_packet::fairy::InfoPacket>
{
private:
  // DIFOP return mode flags, user manual section 2.5.3.2, Table 2. These differ from Helios.
  static constexpr uint8_t strongest_return_flag = 0x00;
  static constexpr uint8_t first_return_flag = 0x01;
  static constexpr uint8_t last_return_flag = 0x02;
  static constexpr uint8_t dual_return_flag = 0x03;

  // User manual, Table 13 and appendix C.8
  static constexpr uint8_t sync_mode_gps_flag = 0x00;
  static constexpr uint8_t sync_mode_e2e_l4_flag = 0x01;
  static constexpr uint8_t sync_mode_p2p_flag = 0x02;
  static constexpr uint8_t sync_mode_gptp_flag = 0x03;
  static constexpr uint8_t sync_mode_e2e_l2_flag = 0x04;

  static constexpr uint8_t sync_status_not_synchronized_flag = 0x00;
  static constexpr uint8_t sync_status_synchronized_flag = 0x01;

  /// @brief Format a value sent in hundredths of a unit, e.g. 1267 -> "12.670000"
  static std::string hundredths(int32_t raw)
  {
    return std::to_string(static_cast<float>(raw) / 100.0f);
  }

  /// @brief The 48-beam variant only fills the first 48 calibration entries and leaves the rest 0
  static bool is_unused_channel(const robosense_packet::fairy::InfoPacket & info_packet, size_t i)
  {
    const auto & vertical = info_packet.vertical_angles.angles[i];
    const auto & horizontal = info_packet.horizontal_angles.angles[i];
    return vertical.sign.value() == 0 && vertical.angle.value() == 0 &&
           horizontal.sign.value() == 0 && horizontal.angle.value() == 0;
  }

public:
  static constexpr float min_range = 0.1f;
  static constexpr float max_range = 150.f;
  /// 96 channels x 1440 firing groups per turn at 10 Hz x 2 returns, with headroom
  static constexpr size_t max_scan_buffer_points = 300000;

  /// @brief Time offset assuming the 96-beam layout. `FairyDecoder` reads the actual layout from
  /// each packet instead of calling this.
  int get_packet_relative_point_time_offset(
    const uint32_t block_id, const uint32_t channel_id,
    const std::shared_ptr<const RobosenseSensorConfiguration> & sensor_configuration) override
  {
    using robosense_packet::fairy::BlockLayout;
    const BlockLayout layout{2, robosense_packet::get_n_returns(sensor_configuration->return_mode)};
    const auto group_id = block_id / layout.blocks_per_group();
    const auto logical_channel =
      (block_id % layout.blocks_per_return) * robosense_packet::fairy::n_channels_per_block +
      channel_id % robosense_packet::fairy::n_channels_per_block;
    return static_cast<int>(group_id) * robosense_packet::fairy::firing_group_duration_ns +
           layout.channel_firing_offset_ns(logical_channel);
  }

  /// @brief The return mode reported in the DIFOP packet (user manual section 2.5.3.2, Table 2)
  ReturnMode get_return_mode(const robosense_packet::fairy::InfoPacket & info_packet) override
  {
    switch (info_packet.return_mode.value()) {
      case strongest_return_flag:
        return ReturnMode::SINGLE_STRONGEST;
      case first_return_flag:
        return ReturnMode::SINGLE_FIRST;
      case last_return_flag:
        return ReturnMode::SINGLE_LAST;
      case dual_return_flag:
        return ReturnMode::DUAL;
      default:
        return ReturnMode::UNKNOWN;
    }
  }

  RobosenseCalibrationConfiguration get_sensor_calibration(
    const robosense_packet::fairy::InfoPacket & info_packet) override
  {
    // On the 48-beam variant, entries 48-95 are all zero. Leaving them out keeps the channel IDs
    // that `create_corrected_channels` assigns contiguous (0-47) instead of 0-23 and 72-95.
    size_t n_channels = robosense_packet::fairy::n_logical_channels;
    bool upper_half_unused = true;
    for (size_t i = robosense_packet::fairy::n_channels_per_block; i < n_channels; ++i) {
      upper_half_unused = upper_half_unused && is_unused_channel(info_packet, i);
    }
    if (upper_half_unused) {
      n_channels = robosense_packet::fairy::n_channels_per_block;
    }

    RobosenseCalibrationConfiguration calibration;
    for (size_t i = 0; i < n_channels; ++i) {
      ChannelCorrection channel_correction;
      channel_correction.azimuth = info_packet.horizontal_angles.angles[i].get_angle();
      channel_correction.elevation = info_packet.vertical_angles.angles[i].get_angle();
      calibration.calibration.push_back(channel_correction);
    }
    return calibration;
  }

  /// @brief The time sync status at DIFOP offset 302 (user manual Table 13 and appendix C.8)
  bool get_sync_status(const robosense_packet::fairy::InfoPacket & info_packet) override
  {
    return info_packet.time_sync_status.value() == sync_status_synchronized_flag;
  }

  std::map<std::string, std::string> get_sensor_info(
    const robosense_packet::fairy::InfoPacket & info_packet) override
  {
    using robosense_packet::fairy::float_from_bits;

    std::map<std::string, std::string> sensor_info;
    sensor_info["motor_speed"] = std::to_string(info_packet.motor_speed.value());
    sensor_info["lidar_ip"] = info_packet.ethernet.lidar_ip.to_string();
    sensor_info["dest_pc_ip"] = info_packet.ethernet.dest_pc_ip.to_string();
    sensor_info["mac_addr"] = info_packet.ethernet.mac_addr.to_string();
    sensor_info["msop_port"] = std::to_string(info_packet.ethernet.msop_port.value());
    sensor_info["difop_port"] = std::to_string(info_packet.ethernet.difop_port.value());
    sensor_info["fov_start"] =
      robosense_packet::get_float_value(info_packet.fov_setting.fov_start.value());
    sensor_info["fov_end"] =
      robosense_packet::get_float_value(info_packet.fov_setting.fov_end.value());
    sensor_info["top_firmware_version"] = info_packet.top_firmware_version.to_string();
    sensor_info["bottom_firmware_version"] = info_packet.bottom_firmware_version.to_string();
    sensor_info["app_firmware_version"] = info_packet.app_firmware_version.to_string();
    sensor_info["motor_firmware_version"] = info_packet.motor_firmware_version.to_string();
    sensor_info["serial_number"] = info_packet.serial_number.to_string();
    sensor_info["zero_angle_offset"] = std::to_string(info_packet.zero_angle_offset.value());
    sensor_info["realtime_motor_speed"] = std::to_string(info_packet.realtime_motor_speed.value());

    switch (info_packet.return_mode.value()) {
      case strongest_return_flag:
        sensor_info["return_mode"] = "strongest";
        break;
      case first_return_flag:
        sensor_info["return_mode"] = "first";
        break;
      case last_return_flag:
        sensor_info["return_mode"] = "last";
        break;
      case dual_return_flag:
        sensor_info["return_mode"] = "dual";
        break;
      default:
        sensor_info["return_mode"] = "n/a";
    }

    switch (info_packet.time_sync_mode.value()) {
      case sync_mode_gps_flag:
        sensor_info["time_sync_mode"] = "gps";
        break;
      case sync_mode_e2e_l4_flag:
        sensor_info["time_sync_mode"] = "e2e_l4";
        break;
      case sync_mode_p2p_flag:
        sensor_info["time_sync_mode"] = "p2p";
        break;
      case sync_mode_gptp_flag:
        sensor_info["time_sync_mode"] = "gptp";
        break;
      case sync_mode_e2e_l2_flag:
        sensor_info["time_sync_mode"] = "e2e_l2";
        break;
      default:
        sensor_info["time_sync_mode"] = "n/a";
    }

    switch (info_packet.time_sync_status.value()) {
      case sync_status_not_synchronized_flag:
        sensor_info["sync_status"] = "not_synchronized";
        break;
      case sync_status_synchronized_flag:
        sensor_info["sync_status"] = "synchronized";
        break;
      default:
        sensor_info["sync_status"] = "n/a";
    }

    sensor_info["time"] = std::to_string(info_packet.time.get_time_in_ns());

    // Conversions from the user manual, appendix C.14 to C.16
    sensor_info["mainboard_input_voltage"] =
      hundredths(info_packet.mainboard_input_voltage.value());
    sensor_info["voltage_main"] = hundredths(info_packet.operating_status.voltage_main.value());
    sensor_info["voltage_12v"] = hundredths(info_packet.operating_status.voltage_12v.value());
    sensor_info["mainboard_transmit_temperature"] =
      hundredths(info_packet.operating_status.mainboard_transmit_temperature.value());
    // Not in the manual, so the conversion is unknown
    sensor_info["current_main_raw"] =
      std::to_string(info_packet.operating_status.current_main.value());

    sensor_info["imu_qx"] = std::to_string(float_from_bits(info_packet.imu_qx.value()));
    sensor_info["imu_qy"] = std::to_string(float_from_bits(info_packet.imu_qy.value()));
    sensor_info["imu_qz"] = std::to_string(float_from_bits(info_packet.imu_qz.value()));
    sensor_info["imu_qw"] = std::to_string(float_from_bits(info_packet.imu_qw.value()));
    sensor_info["imu_x"] = std::to_string(float_from_bits(info_packet.imu_x.value()));
    sensor_info["imu_y"] = std::to_string(float_from_bits(info_packet.imu_y.value()));
    sensor_info["imu_z"] = std::to_string(float_from_bits(info_packet.imu_z.value()));

    return sensor_info;
  }
};

}  // namespace nebula::drivers

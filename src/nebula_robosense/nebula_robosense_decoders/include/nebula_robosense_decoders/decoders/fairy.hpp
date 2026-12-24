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

/// @brief Time between two consecutive firing groups, in nanoseconds
constexpr int firing_group_duration_ns = 69462;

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
  big_uint16_buf_t temperature;
  big_uint16_buf_t top_board_temperature;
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
  big_uint16_buf_t voltage_main;
  big_uint16_buf_t voltage_12v;
  big_uint16_buf_t voltage_mcu;
  big_uint16_buf_t voltage_1v;
  big_uint16_buf_t current_main;
  uint8_t reserved[16];
};

struct InfoPacket
{
  big_uint64_buf_t header;
  big_uint16_buf_t motor_speed;
  EthernetV2 ethernet;
  FovSetting fov_setting;
  uint8_t reserved_first[4];
  FirmwareVersion top_firmware_version;
  FirmwareVersion bottom_firmware_version;
  uint8_t reserved_second[242];
  SerialNumber serial_number;
  big_uint16_buf_t zero_angle_offset;
  big_uint8_buf_t return_mode;
  uint8_t reserved_third[167];
  ChannelAngles vertical_angles;
  ChannelAngles horizontal_angles;
  uint8_t reserved_fourth[22];
  OperatingStatus operating_status;
  /// IMU mounting pose, IEEE 754 floats in network byte order
  big_uint32_buf_t imu_qx;
  big_uint32_buf_t imu_qy;
  big_uint32_buf_t imu_qz;
  big_uint32_buf_t imu_qw;
  big_uint32_buf_t imu_x;
  big_uint32_buf_t imu_y;
  big_uint32_buf_t imu_z;
  uint8_t reserved_fifth[126];
  big_uint16_buf_t tail;
};

#pragma pack(pop)

static_assert(sizeof(Packet) == 1248);
static_assert(sizeof(InfoPacket) == 1248);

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
  // A Fairy sending single return MSOP packets reports 0x00. The MSOP header uses 0x03 for dual.
  static constexpr uint8_t single_return_flag = 0x00;
  static constexpr uint8_t dual_return_flag = 0x03;
  static constexpr uint8_t strongest_return_flag = 0x04;
  static constexpr uint8_t last_return_flag = 0x05;
  static constexpr uint8_t first_return_flag = 0x06;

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

  /// @brief The return mode reported in the DIFOP packet. The DIFOP encoding of the Fairy is not
  /// documented publicly: 0x00 was observed on a sensor in single return mode, and unknown values
  /// fall back to strongest. The decoder reads single or dual return from each MSOP packet, so
  /// this only labels the points.
  ReturnMode get_return_mode(const robosense_packet::fairy::InfoPacket & info_packet) override
  {
    switch (info_packet.return_mode.value()) {
      case dual_return_flag:
        return ReturnMode::DUAL;
      case last_return_flag:
        return ReturnMode::SINGLE_LAST;
      case first_return_flag:
        return ReturnMode::SINGLE_FIRST;
      case single_return_flag:
      case strongest_return_flag:
      default:
        return ReturnMode::SINGLE_STRONGEST;
    }
  }

  RobosenseCalibrationConfiguration get_sensor_calibration(
    const robosense_packet::fairy::InfoPacket & info_packet) override
  {
    RobosenseCalibrationConfiguration calibration;
    for (size_t i = 0; i < robosense_packet::fairy::n_logical_channels; ++i) {
      ChannelCorrection channel_correction;
      channel_correction.azimuth = info_packet.horizontal_angles.angles[i].get_angle();
      channel_correction.elevation = info_packet.vertical_angles.angles[i].get_angle();
      calibration.calibration.push_back(channel_correction);
    }
    return calibration;
  }

  /// @brief The Fairy DIFOP packet has no documented time sync status field, so the sensor is
  /// reported as synchronized. As for the other RoboSense sensors, point timestamps always come
  /// from the MSOP packets.
  bool get_sync_status(const robosense_packet::fairy::InfoPacket & /* info_packet */) override
  {
    return true;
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
    sensor_info["serial_number"] = info_packet.serial_number.to_string();
    sensor_info["zero_angle_offset"] = std::to_string(info_packet.zero_angle_offset.value());
    sensor_info["return_mode"] = std::to_string(info_packet.return_mode.value());

    // Raw ADC values: the Fairy conversion formulas are not documented publicly
    sensor_info["voltage_main_raw"] =
      std::to_string(info_packet.operating_status.voltage_main.value());
    sensor_info["voltage_12v_raw"] =
      std::to_string(info_packet.operating_status.voltage_12v.value());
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

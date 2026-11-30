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

#include "nebula_core_common/nebula_common.hpp"
#include "nebula_robosense_decoders/decoders/angle_corrector_em4.hpp"
#include "nebula_robosense_decoders/decoders/robosense_packet.hpp"
#include "nebula_robosense_decoders/decoders/robosense_sensor_directional.hpp"

#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>

using namespace boost::endian;  // NOLINT(build/namespaces)

namespace nebula::drivers
{
namespace robosense_packet::em4
{
#pragma pack(push, 1)

struct Header
{
  big_uint32_buf_t header_id;   // 0
  big_uint16_buf_t pkt_seq;     // 4
  uint8_t reserved1[2];         // 6
  big_uint8_buf_t return_mode;  // 8
  big_uint8_buf_t time_mode;    // 9
  Timestamp timestamp;          // 10
  big_uint8_buf_t frame_sync;   // 20
  big_uint8_buf_t frame_rate;   // 21
  big_uint16_buf_t column_num;  // 22
  big_int16_buf_t yaw_angle;    // 24
  big_uint8_buf_t pack_mode;    // 26
  big_uint8_buf_t surface_id;   // 27
  big_uint16_buf_t reserved2;   // 28
  big_uint8_buf_t lidar_type;   // 30
  big_uint8_buf_t temperature;  // 31
};

struct Unit
{
  big_uint16_buf_t distance;        // 0 (Radius)
  big_uint8_buf_t reflectivity;     // 2 (Intensity)
  big_uint8_buf_t point_attribute;  // 3
};

struct Block
{
  typedef Unit unit_t;
  Unit units[1];
};

struct Body
{
  typedef Block block_t;
  Block blocks[260];
};

struct Footer
{
  big_uint16_buf_t data_length;  // 1072
  big_uint16_buf_t counter;      // 1074
  big_uint32_buf_t data_id;      // 1076
  big_uint32_buf_t crc32;        // 1080
};

struct Packet : public robosense_packet::PacketBase<260, 1, 2, 520>
{
  typedef Body body_t;
  Header header;
  body_t body;
  Footer footer;
};

static_assert(sizeof(Header) == 32);
static_assert(sizeof(Packet) == 1084, "MSOP wire layout must match the vendor protocol");

struct InfoPacket
{
  big_uint32_buf_t status_hdr;
  uint8_t reserved1[20];
  uint8_t sw_version[3];
  uint8_t hw_version[2];
  uint8_t int_sn[6];
  uint8_t cus_sn[16];
  uint8_t reserved2;
  big_uint8_buf_t frame_rate;
  big_uint8_buf_t wave_mode;
  uint8_t reserved3[10];
  big_uint8_buf_t lidar_heater_status;
  uint8_t reserved4[24];
  big_uint8_buf_t time_sync_mode;
  big_uint8_buf_t time_sync_status;
  Timestamp time;
  big_uint8_buf_t phy_mode;
  IpAddress src_ip;
  IpAddress net_mask;
  MacAddress mac_address;
  IpAddress msop_dst_ip;
  big_uint16_buf_t msop_src_port;
  big_uint16_buf_t msop_dst_port;
  IpAddress difop1_dst_ip;
  big_uint16_buf_t difop1_src_port;
  big_uint16_buf_t difop1_dst_port;
  IpAddress difop2_dst_ip;
  big_uint16_buf_t difop2_src_port;
  big_uint16_buf_t difop2_dst_port;
  IpAddress doip_dst_ip;
  big_uint16_buf_t doip_src_port;
  uint8_t reserved5[10];
  big_uint16_buf_t mcu_voltage_monitor_rx_d1v1;
  big_uint16_buf_t mcu_voltage_monitor_f_1v0;
  big_uint16_buf_t mcu_voltage_monitor_f_1v8;
  big_uint16_buf_t mcu_voltage_monitor_f_2v5;
  big_uint16_buf_t mcu_voltage_monitor_m_3v3;
  big_uint16_buf_t mcu_voltage_monitor_a_3v3;
  big_uint16_buf_t mcu_voltage_monitor_wake_ext;
  big_uint16_buf_t mcu_current_monitor_window;
  big_uint16_buf_t mcu_voltage_monitor_window;
  big_uint16_buf_t mcu_voltage_monitor_sys_5v;
  big_uint16_buf_t mcu_voltage_monitor_vin;
  big_uint16_buf_t pl_voltage_monitor_m_1v2;
  big_uint16_buf_t pl_voltage_monitor_chg;
  big_uint16_buf_t pl_voltage_monitor_vop;
  big_uint16_buf_t rx_vt4_n;
  big_uint16_buf_t rx_3v3;
  uint8_t res3[4];
  big_uint8_buf_t temp_rx_sensor;
  big_uint8_buf_t temp_fpga1;
  big_uint8_buf_t temp_mcu;
  big_uint8_buf_t temp_motor;
  big_uint8_buf_t temp_fpga2;
  big_uint8_buf_t temp_txr1;
  big_uint8_buf_t temp_rx;
  big_uint8_buf_t temp_window;
  big_uint8_buf_t temp_txr2;
  uint8_t reserved6[5];
  big_uint8_buf_t humidity_sensor_value;
  big_uint8_buf_t temperature_sensor_value;
  big_uint8_buf_t dew_point;
  uint8_t reserved7[7];
  uint8_t internal_power_supply_fault[3];
  uint8_t lidar_temp_fault[3];
  uint8_t internal_software_fault[3];
  uint8_t internal_performance_fault[4];
  big_uint8_buf_t lidar_function_fault;
  big_uint8_buf_t ext_power_supply_fault;
  big_uint16_buf_t ext_comm_fault;
  uint8_t fault_status_reserved[11];
  big_uint16_buf_t e2e_data_length;
  big_uint16_buf_t e2e_counter;
  big_uint32_buf_t e2e_data_id;
  big_uint32_buf_t e2e_crc32;
};

struct InfoPacket2
{
  big_uint32_buf_t info_hdr;
  uint8_t reserved_0[63];
  big_uint8_buf_t surface_cnt;
  big_uint8_buf_t half_vcsel_pixel_cnt;
  big_uint8_buf_t half_vcsel_cnt;
  int8_t yaw_offset[26];
  big_int16_buf_t pitch_angle[520];
  big_int16_buf_t surface_pitch_offset[4];
  big_int16_buf_t roll_offset;
  uint8_t reserved_1[4];
  big_uint16_buf_t e2e_data_length;
  big_uint16_buf_t e2e_counter;
  big_uint32_buf_t e2e_data_id;
  big_uint32_buf_t e2e_crc32;
};

struct InfoPacketCalibration
{
  uint8_t id[8];
  uint8_t reserved_0[106];
  int8_t yaw_offset[26];
  big_int16_buf_t pitch_angle[520];
  big_int16_buf_t surface_pitch_offset[4];
  uint8_t reserved_1[110];
  big_uint16_buf_t e2e_data_length;
  big_uint16_buf_t e2e_counter;
  big_uint32_buf_t e2e_data_id;
  big_uint32_buf_t e2e_crc32;
};

struct InfoPacketCalibration0624
{
  uint8_t id[4];
  uint8_t reserved_0[306];
  int8_t yaw_offset[26];
  big_int16_buf_t pitch_angle[520];
  big_int16_buf_t surface_pitch_offset[4];
  uint8_t reserved_1[6];
  big_uint16_buf_t e2e_data_length;
  big_uint16_buf_t e2e_counter;
  big_uint32_buf_t e2e_data_id;
  big_uint32_buf_t e2e_crc32;
};

struct CombinedInfo
{
  InfoPacket packet1;
  bool packet1_received{false};
  bool calibration_received{false};
  int16_t yaw_offset[26]{};
  int16_t pixel_pitch[520]{};
  int16_t surface_pitch_offset[4]{};
};

#pragma pack(pop)

static_assert(sizeof(InfoPacket) == 256);
static_assert(sizeof(InfoPacket2) == 1162);
static_assert(sizeof(InfoPacketCalibration) == 1310);
static_assert(sizeof(InfoPacketCalibration0624) == 1402);
}  // namespace robosense_packet::em4

class EM4 : public RobosenseSensorDirectional<
              robosense_packet::em4::Packet, robosense_packet::em4::CombinedInfo>
{
private:
  static constexpr uint8_t sync_mode_internal_flag = 0x00;
  static constexpr uint8_t sync_mode_gptp_flag = 0x03;

public:
  static constexpr bool has_custom_projection = true;
  typedef AngleCorrectorEM4 angle_corrector_t;
  static constexpr float min_range = 0.5f;
  static constexpr float max_range = 350.f;
  static constexpr size_t max_scan_buffer_points = 1248000;

  static bool is_valid_packet(const packet_t & packet)
  {
    const auto mode = packet.header.return_mode.value();
    // The v3.1 manual reserves this byte; the SDK accepts low bits 0/1 as uncompressed.
    const auto packing = packet.header.pack_mode.value() & 0x03;
    return (packing == 0 || packing == 1) &&
           (mode == 0 || single_return_type(mode) != ReturnType::UNKNOWN);
  }

  static ReturnType get_msop_return_type(const packet_t & packet, size_t block)
  {
    if (packet.header.return_mode.value() == 0) {
      // The guide identifies first/second echoes, not strongest/second strongest.
      return block % 2 == 0 ? ReturnType::FIRST : ReturnType::SECOND;
    }
    return single_return_type(packet.header.return_mode.value());
  }

  ReturnMode get_return_mode(const robosense_packet::em4::CombinedInfo & info) override
  {
    if (!info.packet1_received) return ReturnMode::UNKNOWN;
    return return_mode_from_wave_mode(info.packet1.wave_mode.value());
  }

  RobosenseCalibrationConfiguration get_sensor_calibration(
    const robosense_packet::em4::CombinedInfo & info) override
  {
    RobosenseCalibrationConfiguration calib;
    calib.set_channel_size(520);
    if (info.calibration_received) {
      for (size_t i = 0; i < 26; ++i) {
        calib.half_vcsel_yaw_offset[i] = info.yaw_offset[i];
      }
      for (size_t i = 0; i < 520; ++i) {
        calib.pixel_pitch[i] = info.pixel_pitch[i];
      }
      for (size_t i = 0; i < 4; ++i) {
        calib.surface_pitch_offset[i] = info.surface_pitch_offset[i];
      }
    } else {
      // Do not mark the vendor fallback table as sensor-provided calibration.
      calib.surface_pitch_offset.clear();
    }
    return calib;
  }

  bool get_sync_status(const robosense_packet::em4::CombinedInfo & info) override
  {
    return info.packet1_received && info.packet1.time_sync_status.value() == 0x01;
  }

  std::map<std::string, std::string> get_sensor_info(
    const robosense_packet::em4::CombinedInfo & info) override
  {
    std::map<std::string, std::string> sensor_info;
    if (!info.packet1_received) return sensor_info;

    const auto & packet1 = info.packet1;
    switch (packet1.time_sync_mode.value()) {
      case sync_mode_internal_flag:
        sensor_info["time_sync_mode"] = "internal";
        break;
      case sync_mode_gptp_flag:
        sensor_info["time_sync_mode"] = "gptp";
        break;
      default:
        sensor_info["time_sync_mode"] = "n/a";
        break;
    }

    populate_sync_status_info(sensor_info, packet1.time_sync_status.value());
    sensor_info["time"] = std::to_string(packet1.time.get_time_in_ns());

    sensor_info["sensor_ip"] = packet1.src_ip.to_string();
    sensor_info["dest_ip"] = packet1.msop_dst_ip.to_string();
    sensor_info["msop_dst_port"] = std::to_string(packet1.msop_dst_port.value());
    sensor_info["difop_dst_port"] = std::to_string(packet1.difop1_dst_port.value());
    sensor_info["difop2_dst_port"] = std::to_string(packet1.difop2_dst_port.value());
    return sensor_info;
  }

  int get_packet_relative_point_time_offset(
    const robosense_packet::em4::Packet & packet, const uint32_t /*block_id*/,
    const uint32_t channel_id,
    const std::shared_ptr<const RobosenseSensorConfiguration> & /*sensor_configuration*/) override
  {
    (void)packet;
    (void)channel_id;
    return 0;
  }

  template <typename CorrectorT>
  void populate_point_xyz(
    ::nebula::drivers::NebulaPoint & point, const robosense_packet::em4::Packet & pkt,
    uint32_t block_id, uint32_t /*channel_id*/, CorrectorT & angle_corrector)
  {
    // The validated vendor output for the currently supported EM4 packet format is equivalent to
    // using surface index 0.
    // Do not use byte 27 surface_id here: it regresses the projection against the vendor PCDs.
    // Do not infer that byte 20 is the true surface selector either; the current evidence only
    // supports effective surface-0 behavior for this EM4 format/firmware.
    constexpr uint8_t surface_id = 0;

    int16_t raw_yaw = pkt.header.yaw_angle.value();

    uint16_t pkt_seq = pkt.header.pkt_seq.value() - 1;
    bool is_dual_mode = (pkt.header.return_mode.value() == 0);
    const uint16_t seq_mod = is_dual_mode ? (pkt_seq % 4) : (pkt_seq % 2);

    uint16_t real_chan;
    if (is_dual_mode) {
      real_chan = static_cast<uint16_t>(block_id / 2) + seq_mod * 130;
    } else {
      real_chan = static_cast<uint16_t>(block_id + seq_mod * 260);
    }

    auto corrected_data =
      angle_corrector.get_corrected_angle_data_em4(raw_yaw, real_chan, surface_id);
    populate_point_from_corrected_angle(point, corrected_data, static_cast<uint16_t>(real_chan));
  }
};

}  // namespace nebula::drivers

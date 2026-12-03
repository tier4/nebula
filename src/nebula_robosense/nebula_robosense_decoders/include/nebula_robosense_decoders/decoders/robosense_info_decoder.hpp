// Copyright 2024 TIER IV, Inc.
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

#include "nebula_robosense_common/robosense_common.hpp"
#include "nebula_robosense_decoders/decoders/em4.hpp"
#include "nebula_robosense_decoders/decoders/emx.hpp"
#include "nebula_robosense_decoders/decoders/robosense_info_decoder_base.hpp"

#include <nebula_core_common/loggers/logger.hpp>

#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace nebula::drivers
{

template <typename SensorT>
class RobosenseInfoDecoder : public RobosenseInfoDecoderBase
{
protected:
  /// @brief The sensor definition, used for return mode and time offset handling
  SensorT sensor_{};

  /// @brief The last decoded packet
  typename SensorT::info_t packet_{};

  std::shared_ptr<loggers::Logger> logger_;

public:
  /// @brief Validates and parses DIFOP packet. Currently only checks size, not checksums etc.
  /// @param raw_packet The incoming DIFOP packet
  /// @return Whether the packet was parsed successfully
  bool parse_packet(const std::vector<uint8_t> & raw_packet) override
  {
    const auto packet_size = raw_packet.size();
    if (packet_size < sizeof(typename SensorT::info_t)) {
      NEBULA_LOG_STREAM(
        logger_->error, "Packet size mismatch: " << packet_size << " | Expected at least: "
                                                 << sizeof(typename SensorT::info_t));
      return false;
    }
    try {
      if (std::memcpy(&packet_, raw_packet.data(), sizeof(typename SensorT::info_t)) == &packet_) {
        return true;
      }
    } catch (const std::exception & e) {
      NEBULA_LOG_STREAM(logger_->error, "Packet memcopy failed: " << e.what());
    }

    return false;
  }

  /// @brief Constructor
  /// @param logger Logger used by this decoder
  explicit RobosenseInfoDecoder(const std::shared_ptr<loggers::Logger> & logger) : logger_(logger)
  {
  }

  /// @brief Get the sensor telemetry
  /// @return The sensor telemetry
  std::map<std::string, std::string> get_sensor_info() override
  {
    return sensor_.get_sensor_info(packet_);
  }

  /// @brief Get the laser return mode
  /// @return The laser return mode
  ReturnMode get_return_mode() override { return sensor_.get_return_mode(packet_); }

  /// @brief Get sensor calibration
  /// @return The sensor calibration
  RobosenseCalibrationConfiguration get_sensor_calibration() override
  {
    return sensor_.get_sensor_calibration(packet_);
  }

  /// @brief Get the status of time synchronization
  /// @return True if the sensor's clock is synchronized
  bool get_sync_status() override { return sensor_.get_sync_status(packet_); }
};

// RobosenseInfoDecoder specialization for EM4 to handle DIFOP1 and DIFOP2
template <>
class RobosenseInfoDecoder<EM4> : public RobosenseInfoDecoderBase
{
protected:
  std::shared_ptr<loggers::Logger> logger_;
  EM4 sensor_{};
  robosense_packet::em4::CombinedInfo packet_{};

  template <typename PacketT>
  void apply_calibration_packet(const PacketT & packet)
  {
    for (size_t i = 0; i < 26; ++i) {
      packet_.yaw_offset[i] = packet.yaw_offset[i];
    }
    for (size_t i = 0; i < 520; ++i) {
      packet_.pixel_pitch[i] = packet.pitch_angle[i].value();
    }
    for (size_t i = 0; i < 4; ++i) {
      packet_.surface_pitch_offset[i] = packet.surface_pitch_offset[i].value();
    }
    packet_.calibration_received = true;
  }

public:
  explicit RobosenseInfoDecoder(const std::shared_ptr<loggers::Logger> & logger) : logger_(logger)
  {
  }

  bool parse_packet(const std::vector<uint8_t> & raw_packet) override
  {
    if (
      raw_packet.size() == sizeof(robosense_packet::em4::InfoPacket) || raw_packet.size() == 1248) {
      std::memcpy(&packet_.packet1, raw_packet.data(), sizeof(robosense_packet::em4::InfoPacket));
      packet_.packet1_received = true;
      return true;
    } else if (raw_packet.size() == sizeof(robosense_packet::em4::InfoPacket2)) {
      robosense_packet::em4::InfoPacket2 packet;
      std::memcpy(&packet, raw_packet.data(), sizeof(packet));
      apply_calibration_packet(packet);
      return true;
    } else if (raw_packet.size() == sizeof(robosense_packet::em4::InfoPacketCalibration)) {
      robosense_packet::em4::InfoPacketCalibration packet;
      std::memcpy(&packet, raw_packet.data(), sizeof(packet));
      apply_calibration_packet(packet);
      return true;
    } else if (raw_packet.size() == sizeof(robosense_packet::em4::InfoPacketCalibration0624)) {
      robosense_packet::em4::InfoPacketCalibration0624 packet;
      std::memcpy(&packet, raw_packet.data(), sizeof(packet));
      apply_calibration_packet(packet);
      return true;
    }
    NEBULA_LOG_STREAM(logger_->error, "Unsupported DIFOP packet size: " << raw_packet.size());
    return false;
  }

  std::map<std::string, std::string> get_sensor_info() override
  {
    return sensor_.get_sensor_info(packet_);
  }
  ReturnMode get_return_mode() override { return sensor_.get_return_mode(packet_); }
  RobosenseCalibrationConfiguration get_sensor_calibration() override
  {
    return sensor_.get_sensor_calibration(packet_);
  }
  bool get_sync_status() override { return sensor_.get_sync_status(packet_); }
};

// RobosenseInfoDecoder specialization for EMX to handle 256-byte DIFOP
template <>
class RobosenseInfoDecoder<EMX> : public RobosenseInfoDecoderBase
{
protected:
  std::shared_ptr<loggers::Logger> logger_;
  EMX sensor_{};
  robosense_packet::emx::CombinedInfo packet_{};

public:
  explicit RobosenseInfoDecoder(const std::shared_ptr<loggers::Logger> & logger) : logger_(logger)
  {
  }

  bool parse_packet(const std::vector<uint8_t> & raw_packet) override
  {
    if (raw_packet.size() == sizeof(robosense_packet::emx::InfoPacket)) {
      std::memcpy(&packet_.packet1, raw_packet.data(), sizeof(robosense_packet::emx::InfoPacket));
      packet_.packet1_received = true;
      return true;
    } else if (raw_packet.size() == sizeof(robosense_packet::emx::InfoPacket2)) {
      std::memcpy(&packet_.packet2, raw_packet.data(), sizeof(robosense_packet::emx::InfoPacket2));
      packet_.packet2_received = true;
      return true;
    } else if (raw_packet.size() == sizeof(robosense_packet::emx::InfoPacket256)) {
      std::memcpy(
        &packet_.packet256, raw_packet.data(), sizeof(robosense_packet::emx::InfoPacket256));
      packet_.packet256_received = true;
      return true;
    }
    NEBULA_LOG_STREAM(logger_->error, "Unsupported DIFOP packet size: " << raw_packet.size());
    return false;
  }

  std::map<std::string, std::string> get_sensor_info() override
  {
    return sensor_.get_sensor_info(packet_);
  }
  ReturnMode get_return_mode() override { return sensor_.get_return_mode(packet_); }
  RobosenseCalibrationConfiguration get_sensor_calibration() override
  {
    return sensor_.get_sensor_calibration(packet_);
  }
  bool get_sync_status() override { return sensor_.get_sync_status(packet_); }
};

}  // namespace nebula::drivers

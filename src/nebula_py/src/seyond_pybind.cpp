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

#include "binding_utils.hpp"

#include <nebula_core_common/loggers/logger.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <nebula_seyond_decoders/seyond_decoder.hpp>
#include <nebula_seyond_decoders/seyond_decoder_settings.hpp>

#include <nebula_msgs/msg/nebula_packet.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace
{
using nebula::drivers::NebulaPointCloudPtr;
using nebula::drivers::reflectance_mode_from_string_seyond;
using nebula::drivers::return_mode_from_string_seyond;
using nebula::drivers::ReturnMode;
using nebula::drivers::seyond_sensor_model_from_string;
using nebula::drivers::SeyondCalibrationData;
using nebula::drivers::SeyondDecoder;
using nebula::drivers::SeyondReflectanceMode;
using nebula::drivers::SeyondSensorConfiguration;
using nebula::drivers::SeyondSensorModel;
using nebula::drivers::validate_decoder_settings;
using nebula::python::deserialize;
using nebula::python::serialize;
using nebula_msgs::msg::NebulaPacket;

// The values of nebula_py.DecodeError, which the decoders of all vendors share.
enum DecodeError : int {
  PACKET_PARSE_FAILED = 0,
  DRIVER_NOT_OK = 1,
  INVALID_PACKET_SIZE = 2,
  PACKET_IGNORED = 3,
};

// The inverses of the *_from_string functions, as the parameter files spell the values. None for
// values that no string maps to.
std::optional<std::string> sensor_model_name(SeyondSensorModel model)
{
  if (model == SeyondSensorModel::UNKNOWN) return std::nullopt;
  std::ostringstream name;
  name << model;
  return name.str();
}

std::optional<std::string> return_mode_name(ReturnMode mode)
{
  switch (mode) {
    case ReturnMode::STRONGEST:
      return "Single";
    case ReturnMode::DUAL:
      return "Dual";
    case ReturnMode::DUAL_LAST_STRONGEST:
      return "StrongestFurthest";
    default:
      return std::nullopt;
  }
}

std::optional<std::string> reflectance_mode_name(SeyondReflectanceMode mode)
{
  switch (mode) {
    case SeyondReflectanceMode::NONE:
      return "None";
    case SeyondReflectanceMode::INTENSITY:
      return "Intensity";
    case SeyondReflectanceMode::REFLECTIVITY:
      return "Reflectivity";
    default:
      return std::nullopt;
  }
}

uint64_t timestamp(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    throw std::invalid_argument("Packet stamps must be valid nonnegative ROS timestamps");
  }
  return static_cast<uint64_t>(stamp.sec) * 1000000000ULL + stamp.nanosec;
}

// Only message conversion and batch admission live here. Packet decoding remains in the libraries.
class PacketDecoder
{
public:
  explicit PacketDecoder(std::string frame_id) : frame_id_(std::move(frame_id)) {}
  virtual ~PacketDecoder() = default;
  virtual void reset() = 0;

  py::tuple decode(const py::bytes & data, const std::string & type)
  {
    std::vector<NebulaPacket> packets;
    if (type == "nebula_msgs/msg/NebulaPacket") {
      packets.push_back(deserialize<NebulaPacket>(data));
    } else if (type == "nebula_msgs/msg/NebulaPackets") {
      packets = deserialize<nebula_msgs::msg::NebulaPackets>(data).packets;
    } else {
      throw py::type_error("Expected a NebulaPacket or NebulaPackets message type, got " + type);
    }
    auto previous = last_stamp_;
    for (const auto & packet : packets) {
      const auto stamp = timestamp(packet.stamp);
      if (previous && stamp < *previous) {
        throw std::invalid_argument(
          "Packet timestamps went backwards; call reset() before replaying");
      }
      previous = stamp;
    }
    results_ = py::list();
    std::map<int, uint64_t> errors;
    for (const auto & packet : packets) {
      last_stamp_ = timestamp(packet.stamp);
      if (const auto error = decode_packet(packet); error) {
        ++errors[*error];
      }
    }
    return py::make_tuple(std::move(results_), errors);
  }

protected:
  void reset_batch()
  {
    last_stamp_.reset();
    results_ = py::list();
  }
  void emit(const NebulaPointCloudPtr & cloud, uint64_t stamp)
  {
    if (stamp / 1000000000ULL > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {
      throw std::invalid_argument("Cloud timestamp exceeds the ROS time range");
    }
    auto message = nebula::ros::to_ros_msg(*cloud);
    message.header.frame_id = frame_id_;
    message.header.stamp.sec = static_cast<int32_t>(stamp / 1000000000ULL);
    message.header.stamp.nanosec = static_cast<uint32_t>(stamp % 1000000000ULL);
    results_.append(py::make_tuple(serialize(message), py::none()));
  }

private:
  virtual std::optional<int> decode_packet(const NebulaPacket & packet) = 0;
  std::string frame_id_;
  std::optional<uint64_t> last_stamp_;
  py::list results_;
};

class SeyondDecoderWrapper : public PacketDecoder
{
public:
  SeyondDecoderWrapper(const SeyondSensorConfiguration & config, const std::string & path)
  : PacketDecoder(config.frame_id), config_(config)
  {
    const auto validation = validate_decoder_settings(config_);
    if (!validation.has_value()) throw std::invalid_argument(validation.error());
    if (!path.empty()) {
      auto calibration = SeyondCalibrationData::load_from_file(path);
      if (!calibration.has_value()) throw std::invalid_argument(calibration.error().message);
      calibration_ = std::move(calibration.value());
    }
    // These models stream only compact packets, which cannot be projected without a table.
    const bool compact_only = config_.sensor_model == SeyondSensorModel::ROBIN_E1X ||
                              config_.sensor_model == SeyondSensorModel::HUMMINGBIRD_D1;
    if (compact_only && calibration_.angle_hv_table.empty()) {
      throw std::invalid_argument("Compact-only models require a calibration file");
    }
    reset();
    if (compact_only && !decoder_->has_compact_calibration()) {
      throw std::invalid_argument("Calibration has insufficient dimensions for this model");
    }
  }
  void reset() override
  {
    reset_batch();
    decoder_ = std::make_unique<SeyondDecoder>(
      config_, [this](auto cloud, uint64_t stamp) { emit(cloud, stamp); }, calibration_);
  }

private:
  // The decoder reports why a packet was rejected only through its telemetry counters, at most
  // one of which a packet increments. Each maps to the nebula_py.DecodeError that fits it best.
  std::optional<int> decode_packet(const NebulaPacket & packet) override
  {
    const auto & telemetry = decoder_->telemetry();
    const auto invalid = telemetry.invalid_packets.load();
    const auto unsupported = telemetry.unsupported_packets.load();
    const auto ignored = telemetry.ignored_packets.load();
    const auto uncalibrated = telemetry.missing_calibration_packets.load();
    decoder_->unpack(packet.data, timestamp(packet.stamp));
    // Truncated, corrupt (bad magic number or checksum) or inconsistent packets.
    if (telemetry.invalid_packets.load() != invalid) return PACKET_PARSE_FAILED;
    // Intact packets whose type or layout is not point cloud data of the configured model.
    if (
      telemetry.unsupported_packets.load() != unsupported ||
      telemetry.ignored_packets.load() != ignored)
      return PACKET_IGNORED;
    // Point cloud packets that the decoder cannot project without (more) calibration data.
    if (telemetry.missing_calibration_packets.load() != uncalibrated) return DRIVER_NOT_OK;
    return std::nullopt;
  }
  SeyondSensorConfiguration config_;
  SeyondCalibrationData calibration_;
  std::unique_ptr<SeyondDecoder> decoder_;
};
}  // namespace

PYBIND11_MODULE(_seyond_pybind, module)
{
  py::class_<PacketDecoder>(module, "PacketDecoder")
    .def("decode", &PacketDecoder::decode)
    .def("reset", &PacketDecoder::reset);
  py::class_<SeyondSensorConfiguration>(module, "SeyondSensorConfiguration")
    .def(py::init<>())
    .def_readwrite("frame_id", &SeyondSensorConfiguration::frame_id)
    .def_readwrite("use_sensor_time", &SeyondSensorConfiguration::use_sensor_time)
    .def_property(
      "sensor_model",
      [](const SeyondSensorConfiguration & config) {
        return sensor_model_name(config.sensor_model);
      },
      [](SeyondSensorConfiguration & config, const std::string & value) {
        config.sensor_model = seyond_sensor_model_from_string(value);
      })
    .def_property(
      "return_mode",
      [](const SeyondSensorConfiguration & config) { return return_mode_name(config.return_mode); },
      [](SeyondSensorConfiguration & config, const std::string & value) {
        config.return_mode = return_mode_from_string_seyond(value);
      })
    .def_property(
      "reflectance_mode",
      [](const SeyondSensorConfiguration & config) {
        return reflectance_mode_name(config.reflectance_mode);
      },
      [](SeyondSensorConfiguration & config, const std::string & value) {
        config.reflectance_mode = reflectance_mode_from_string_seyond(value);
      });
  py::class_<SeyondDecoderWrapper, PacketDecoder>(module, "SeyondDecoder")
    .def(py::init<const SeyondSensorConfiguration &, const std::string &>());
}

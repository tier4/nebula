// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include "binding_utils.hpp"

#include <nebula_core_common/loggers/logger.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <nebula_robosense_decoders/robosense_decoder_settings.hpp>
#include <nebula_robosense_decoders/robosense_driver.hpp>
#include <nebula_robosense_decoders/robosense_info_driver.hpp>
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
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace
{
using nebula::drivers::directional_calibration_ready;
using nebula::drivers::make_directional_calibration;
using nebula::drivers::NebulaPointCloudPtr;
using nebula::drivers::reflectance_mode_from_string_seyond;
using nebula::drivers::return_mode_from_string_robosense;
using nebula::drivers::return_mode_from_string_seyond;
using nebula::drivers::RobosenseCalibrationConfiguration;
using nebula::drivers::RobosenseDecodeError;
using nebula::drivers::RobosenseDriver;
using nebula::drivers::RobosenseInfoDriver;
using nebula::drivers::RobosenseSensorConfiguration;
using nebula::drivers::sensor_model_from_string;
using nebula::drivers::SensorModel;
using nebula::drivers::seyond_sensor_model_from_string;
using nebula::drivers::SeyondCalibrationData;
using nebula::drivers::SeyondDecoder;
using nebula::drivers::SeyondSensorConfiguration;
using nebula::drivers::SeyondSensorModel;
using nebula::drivers::validate_decoder_settings;
using nebula::python::deserialize;
using nebula::python::PythonLogger;
using nebula::python::serialize;
using nebula_msgs::msg::NebulaPacket;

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
      throw py::type_error("Unsupported directional packet message type");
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

class RobosenseDecoder : public PacketDecoder
{
public:
  RobosenseDecoder(
    const RobosenseSensorConfiguration & config, const py::iterable & calibration_packets,
    bool allow_nominal, bool infer_sensor_time)
  : PacketDecoder(config.frame_id),
    config_(std::make_shared<RobosenseSensorConfiguration>(config)),
    logger_(std::make_shared<PythonLogger>("nebula_py.robosense"))
  {
    const auto validation = validate_decoder_settings(*config_);
    if (!validation.has_value()) throw std::invalid_argument(validation.error());
    // Mechanical models need a different calibration path; this API is directional only.
    calibration_ = make_directional_calibration(config_->sensor_model);
    RobosenseInfoDriver info(config_, logger_);
    bool received = false;
    for (const auto & raw : calibration_packets) {
      if (!py::isinstance<py::bytes>(raw))
        throw py::type_error("Calibration packets must be bytes");
      const std::string bytes = py::cast<py::bytes>(raw);
      if (
        info.decode_info_packet(std::vector<uint8_t>(bytes.begin(), bytes.end())) !=
        nebula::Status::OK) {
        throw std::invalid_argument("Invalid Robosense calibration packet");
      }
      received = true;
    }
    if (received) {
      if (infer_sensor_time) {
        auto selected = *config_;
        selected.use_sensor_time = info.get_sync_status();
        config_ = std::make_shared<RobosenseSensorConfiguration>(selected);
      }
      auto calibration = info.get_sensor_calibration();
      if (directional_calibration_ready(config_->sensor_model, calibration)) {
        calibration_ = std::make_shared<RobosenseCalibrationConfiguration>(std::move(calibration));
      } else if (!allow_nominal) {
        throw std::invalid_argument(
          "Incomplete Robosense calibration; supply the required DIFOP packets");
      }
    } else if (config_->sensor_model != SensorModel::ROBOSENSE_E1 && !allow_nominal) {
      throw std::invalid_argument(
        "Directional calibration packets are required; nominal fallback is opt-in");
    }
    reset();
  }
  void reset() override
  {
    reset_batch();
    driver_ = std::make_unique<RobosenseDriver>(config_, calibration_, logger_);
  }

private:
  std::optional<int> decode_packet(const NebulaPacket & packet) override
  {
    const auto decoded = driver_->decode_packet(packet.data, timestamp(packet.stamp));
    if (!decoded.has_value()) {
      return decoded.error() == RobosenseDecodeError::PACKET_PARSE_FAILED ? 0 : 1;
    }
    const auto & [cloud, stamp] = decoded.value();
    if (cloud) {
      if (!std::isfinite(stamp) || stamp < 0 || stamp > std::numeric_limits<int32_t>::max()) {
        throw std::invalid_argument("Invalid Robosense cloud timestamp");
      }
      emit(cloud, static_cast<uint64_t>(stamp * 1000000000.0));
    }
    return std::nullopt;
  }
  std::shared_ptr<const RobosenseSensorConfiguration> config_;
  std::shared_ptr<RobosenseCalibrationConfiguration> calibration_;
  std::shared_ptr<PythonLogger> logger_;
  std::unique_ptr<RobosenseDriver> driver_;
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
    if (
      config_.sensor_model == SeyondSensorModel::HUMMINGBIRD_D1 &&
      calibration_.angle_hv_table.empty()) {
      throw std::invalid_argument("Hummingbird compact packets require a calibration file");
    }
    reset();
    if (
      config_.sensor_model == SeyondSensorModel::HUMMINGBIRD_D1 &&
      !decoder_->has_compact_calibration()) {
      throw std::invalid_argument("Hummingbird calibration has insufficient dimensions");
    }
  }
  void reset() override
  {
    reset_batch();
    decoder_ = std::make_unique<SeyondDecoder>(
      config_, [this](auto cloud, uint64_t stamp) { emit(cloud, stamp); }, calibration_);
  }

private:
  std::optional<int> decode_packet(const NebulaPacket & packet) override
  {
    const auto & telemetry = decoder_->telemetry();
    const auto invalid = telemetry.invalid_packets.load();
    const auto unsupported = telemetry.unsupported_packets.load();
    const auto uncalibrated = telemetry.missing_calibration_packets.load();
    decoder_->unpack(packet.data, timestamp(packet.stamp));
    if (
      telemetry.invalid_packets.load() != invalid ||
      telemetry.unsupported_packets.load() != unsupported ||
      telemetry.missing_calibration_packets.load() != uncalibrated)
      return 0;
    return std::nullopt;
  }
  SeyondSensorConfiguration config_;
  SeyondCalibrationData calibration_;
  std::unique_ptr<SeyondDecoder> decoder_;
};
}  // namespace

PYBIND11_MODULE(_directional_pybind, module)
{
  py::class_<PacketDecoder>(module, "PacketDecoder")
    .def("decode", &PacketDecoder::decode)
    .def("reset", &PacketDecoder::reset);
  py::class_<RobosenseSensorConfiguration>(module, "RobosenseSensorConfiguration")
    .def(py::init<>())
    .def_readwrite("frame_id", &RobosenseSensorConfiguration::frame_id)
    .def_readwrite("use_sensor_time", &RobosenseSensorConfiguration::use_sensor_time)
    .def_readwrite("scan_phase", &RobosenseSensorConfiguration::scan_phase)
    .def_readwrite(
      "dual_return_distance_threshold",
      &RobosenseSensorConfiguration::dual_return_distance_threshold)
    .def_property(
      "sensor_model", nullptr,
      [](RobosenseSensorConfiguration & config, const std::string & value) {
        config.sensor_model = sensor_model_from_string(value);
      })
    .def_property(
      "return_mode", nullptr, [](RobosenseSensorConfiguration & config, const std::string & value) {
        config.return_mode = return_mode_from_string_robosense(value);
      });
  py::class_<SeyondSensorConfiguration>(module, "SeyondSensorConfiguration")
    .def(py::init<>())
    .def_readwrite("frame_id", &SeyondSensorConfiguration::frame_id)
    .def_readwrite("use_sensor_time", &SeyondSensorConfiguration::use_sensor_time)
    .def_property(
      "sensor_model", nullptr,
      [](SeyondSensorConfiguration & config, const std::string & value) {
        config.sensor_model = seyond_sensor_model_from_string(value);
      })
    .def_property(
      "return_mode", nullptr,
      [](SeyondSensorConfiguration & config, const std::string & value) {
        config.return_mode = return_mode_from_string_seyond(value);
      })
    .def_property(
      "reflectance_mode", nullptr,
      [](SeyondSensorConfiguration & config, const std::string & value) {
        if (value != "Intensity" && value != "Reflectivity")
          throw std::invalid_argument("Invalid reflectance_mode");
        config.reflectance_mode = reflectance_mode_from_string_seyond(value);
      });
  py::class_<RobosenseDecoder, PacketDecoder>(module, "RobosenseDecoder")
    .def(py::init<const RobosenseSensorConfiguration &, const py::iterable &, bool, bool>());
  py::class_<SeyondDecoderWrapper, PacketDecoder>(module, "SeyondDecoder")
    .def(py::init<const SeyondSensorConfiguration &, const std::string &>());
}

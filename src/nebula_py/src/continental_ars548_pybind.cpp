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

// Python bindings for the Continental ARS548 decoder. Messages cross the boundary as CDR bytes, as
// stored in rosbags. All decoding logic stays in the decoder.

#include "binding_utils.hpp"

#include <nebula_continental_common/continental_ars548.hpp>
#include <nebula_continental_decoders/continental_ars548_point_clouds.hpp>
#include <nebula_continental_decoders/decoders/continental_ars548_decoder.hpp>
#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>

#include <continental_msgs/msg/continental_ars548_detection_list.hpp>
#include <nebula_msgs/msg/nebula_packet.hpp>
#include <nebula_msgs/msg/nebula_packets.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace
{
using continental_msgs::msg::ContinentalArs548DetectionList;
using nebula::drivers::continental_ars548::ContinentalARS548Decoder;
using nebula::drivers::continental_ars548::ContinentalARS548SensorConfiguration;
using nebula::drivers::continental_ars548::ContinentalARS548Status;
using nebula::python::deserialize;
using nebula::python::PythonLogger;
using nebula::python::serialize;
using nebula_msgs::msg::NebulaPacket;

// Owns the decoder, and converts serialized messages to and from its C++ types.
class ContinentalARS548DecoderWrapper
{
public:
  explicit ContinentalARS548DecoderWrapper(
    const ContinentalARS548SensorConfiguration & sensor_configuration)
  : sensor_configuration_(
      std::make_shared<const ContinentalARS548SensorConfiguration>(sensor_configuration)),
    logger_(std::make_shared<PythonLogger>("nebula_py.continental_ars548"))
  {
    if (sensor_configuration.sensor_model != nebula::drivers::SensorModel::CONTINENTAL_ARS548) {
      throw std::invalid_argument("sensor_model has to be ARS548");
    }
    reset();
  }

  /// Discard all state, as if the decoder had just been created.
  void reset()
  {
    pointclouds_ = py::list();
    errors_.clear();
    status_.reset();

    decoder_.emplace(sensor_configuration_, logger_);
    decoder_->register_detection_list_callback(
      [this](std::unique_ptr<ContinentalArs548DetectionList> msg) { on_detection_list(*msg); });
    decoder_->register_sensor_status_callback(
      [this](const ContinentalARS548Status & status) { status_ = status; });
  }

  py::tuple decode_nebula_packets(const py::bytes & packets)
  {
    return decode(deserialize<nebula_msgs::msg::NebulaPackets>(packets).packets);
  }

  py::tuple decode_nebula_packet(const py::bytes & packet)
  {
    return decode({deserialize<NebulaPacket>(packet)});
  }

  /// The firmware version and time sync state from the last status packet. None before the first.
  [[nodiscard]] py::object sensor_status() const
  {
    if (!status_) {
      return py::none();
    }
    return py::make_tuple(
      nebula::drivers::continental_ars548::extract_firmware_version(
        status_->sw_version_major, status_->sw_version_minor, status_->sw_version_patch),
      status_->timestamp_sync_status);
  }

private:
  py::tuple decode(std::vector<NebulaPacket> packets)
  {
    for (auto & packet : packets) {
      if (!decoder_->process_packet(std::make_unique<NebulaPacket>(std::move(packet)))) {
        ++errors_[packet_parse_failed];
      }
    }

    auto result = py::make_tuple(std::move(pointclouds_), errors_);
    pointclouds_ = py::list();
    errors_.clear();
    return result;
  }

  /// The point cloud is built and stamped as the ROS wrapper does.
  void on_detection_list(const ContinentalArs548DetectionList & msg)
  {
    auto pointcloud_msg =
      nebula::ros::to_ros_msg(nebula::drivers::continental_ars548::to_point_cloud(msg));
    pointcloud_msg.header = msg.header;

    pointclouds_.append(serialize(pointcloud_msg));
  }

  std::shared_ptr<const ContinentalARS548SensorConfiguration> sensor_configuration_;
  std::shared_ptr<PythonLogger> logger_;

  /// The value of nebula_py.ARS548DecodeError.PACKET_PARSE_FAILED. The decoder only reports
  /// whether it accepted a packet, so there is no other reason.
  static constexpr int packet_parse_failed = 0;

  py::list pointclouds_;
  std::map<int, uint64_t> errors_;
  std::optional<ContinentalARS548Status> status_;
  /// Declared last, since its callbacks use the members above
  std::optional<ContinentalARS548Decoder> decoder_;
};
}  // namespace

PYBIND11_MODULE(_continental_ars548_pybind, m)
{
  m.doc() = "Python bindings for the Nebula Continental ARS548 decoder.";

  // Only the settings that decoding uses are exposed. They are filled from the parameters on the
  // Python side.
  py::class_<ContinentalARS548SensorConfiguration>(m, "ContinentalARS548SensorConfiguration")
    .def(py::init<>())
    .def_readwrite("frame_id", &ContinentalARS548SensorConfiguration::frame_id)
    .def_property(
      "sensor_model",
      [](const ContinentalARS548SensorConfiguration & config) {
        return nebula::drivers::sensor_model_to_string(config.sensor_model);
      },
      [](ContinentalARS548SensorConfiguration & config, const std::string & sensor_model) {
        config.sensor_model = nebula::drivers::sensor_model_from_string(sensor_model);
      })
    .def_readwrite("use_sensor_time", &ContinentalARS548SensorConfiguration::use_sensor_time);

  py::class_<ContinentalARS548DecoderWrapper>(m, "ContinentalARS548Decoder")
    .def(py::init<const ContinentalARS548SensorConfiguration &>(), py::arg("sensor_configuration"))
    .def("reset", &ContinentalARS548DecoderWrapper::reset)
    .def("sensor_status", &ContinentalARS548DecoderWrapper::sensor_status)
    .def(
      "decode_nebula_packets", &ContinentalARS548DecoderWrapper::decode_nebula_packets,
      py::arg("packets"))
    .def(
      "decode_nebula_packet", &ContinentalARS548DecoderWrapper::decode_nebula_packet,
      py::arg("packet"));
}

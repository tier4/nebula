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

#include "../src/binding_utils.hpp"

#include <nebula_seyond_decoders/packet_validation.hpp>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <type_traits>

namespace py = pybind11;
namespace
{
using nebula::drivers::seyond_packet_checksum;
using nebula::drivers::SeyondBlock;
using nebula::drivers::SeyondCoBlock;
using nebula::drivers::SeyondDataPacket;
using nebula::drivers::SeyondEnBlock;
using nebula::drivers::SeyondFalconDataPacket;
using nebula::drivers::SeyondPacketCommon;

template <typename Packet, typename Block>
py::list seyond_packets(uint8_t type, double timestamp_us = 1000000)
{
  py::list result;
  for (uint64_t i = 0; i < 3; ++i) {
    Packet packet{};
    packet.common.magic_number = 0x176a;
    // The short header is protocol 1; later protocols use the full header.
    packet.common.major_version = std::is_same_v<Packet, SeyondFalconDataPacket> ? 1 : 4;
    packet.common.size = sizeof(Packet) + sizeof(Block);
    packet.common.ts_start_us = timestamp_us + i * 100000;
    packet.idx = i;
    packet.type = type;
    packet.item_number = 1;
    packet.item_size = sizeof(Block);
    packet.multi_return_mode = 1;
    packet.is_first_sub_frame = true;
    packet.is_last_sub_frame = true;
    Block block{};
    block.points[0].radius = 400;
    std::vector<uint8_t> bytes(packet.common.size);
    std::memcpy(bytes.data(), &packet, sizeof(packet));
    std::memcpy(bytes.data() + sizeof(packet), &block, sizeof(block));
    const auto crc = seyond_packet_checksum(bytes.data(), bytes.size());
    std::memcpy(bytes.data() + offsetof(SeyondPacketCommon, checksum), &crc, sizeof(crc));
    result.append(py::bytes(reinterpret_cast<const char *>(bytes.data()), bytes.size()));
  }
  return result;
}
}  // namespace

PYBIND11_MODULE(_seyond_fixtures, module)
{
  module.def("falcon_out_of_range", [] {
    return seyond_packets<SeyondFalconDataPacket, SeyondBlock>(1, 2147483648.0 * 1000000);
  });
  module.def("log_without_gil", [](bool native_worker) {
    py::gil_scoped_release release;
    const auto exercise_logger = [] {
      auto logger = std::make_shared<nebula::python::PythonLogger>("nebula.test");
      logger->debug("debug from native code");
      logger->info("info from native code");
      logger->warn("warning from native code");
      logger->error("error from native code");
      logger->child("child")->info("child from native code");
    };
    if (!native_worker) {
      exercise_logger();
      return;
    }
    std::exception_ptr error;
    std::thread worker([&] {
      try {
        exercise_logger();
      } catch (...) {
        error = std::current_exception();
      }
    });
    worker.join();
    if (error) std::rethrow_exception(error);
  });
  // type replaces the model's point cloud item type; the packet layout stays the model's.
  module.def(
    "packets",
    [](const std::string & model, std::optional<uint8_t> type) -> py::list {
      if (model == "FalconK") {
        return seyond_packets<SeyondFalconDataPacket, SeyondBlock>(type.value_or(1));
      }
      if (model == "RobinW") {
        return seyond_packets<SeyondDataPacket, SeyondEnBlock>(type.value_or(7));
      }
      if (model == "RobinE1X") {
        // The Robin E1X streams Robin Elite compact items.
        return seyond_packets<SeyondDataPacket, SeyondCoBlock>(type.value_or(16));
      }
      if (model == "HummingbirdD1") {
        return seyond_packets<SeyondDataPacket, SeyondCoBlock>(type.value_or(22));
      }
      throw std::invalid_argument("Unknown test model");
    },
    py::arg("model"), py::arg("type") = std::nullopt);
  module.def("compact_packets", [](uint8_t type) {
    return seyond_packets<SeyondDataPacket, SeyondCoBlock>(type);
  });
}

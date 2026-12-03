// Copyright 2026 TIER IV, Inc.
// SPDX-License-Identifier: Apache-2.0

#include "../src/binding_utils.hpp"

#include <nebula_robosense_decoders/decoders/e1.hpp>
#include <nebula_robosense_decoders/decoders/em4.hpp>
#include <nebula_robosense_decoders/decoders/emx.hpp>
#include <nebula_seyond_decoders/packet_validation.hpp>

#include <pybind11/pybind11.h>

#include <cstdint>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace py = pybind11;
namespace
{
using nebula::drivers::E1;
using nebula::drivers::EM4;
using nebula::drivers::EMX;
using nebula::drivers::seyond_packet_checksum;
using nebula::drivers::SeyondBlock;
using nebula::drivers::SeyondCoBlock;
using nebula::drivers::SeyondDataPacket;
using nebula::drivers::SeyondEnBlock;
using nebula::drivers::SeyondFalconDataPacket;
using nebula::drivers::SeyondPacketCommon;

template <typename Sensor>
py::list robosense_packets()
{
  py::list result;
  for (uint16_t i = 1; i <= 21; ++i) {
    typename Sensor::packet_t packet{};
    const uint8_t magic[] = {0x55, 0xaa, 0x5a, 0xa5};
    std::memcpy(&packet.header, magic, sizeof(magic));
    packet.header.pkt_seq = i == 21 ? 1 : i;
    packet.header.return_mode = 4;
    packet.header.timestamp.seconds = 100;
    for (auto & block : packet.body.blocks) {
      block.units[0].distance = 200;
      block.units[0].reflectivity = 42;
      if constexpr (std::is_same_v<Sensor, E1>) block.units[0].x = 32767;
    }
    result.append(py::bytes(reinterpret_cast<const char *>(&packet), sizeof(packet)));
  }
  return result;
}

template <typename Packet, typename Block>
py::list seyond_packets(uint8_t type, double timestamp_us = 1000000)
{
  py::list result;
  for (uint64_t i = 0; i < 3; ++i) {
    Packet packet{};
    packet.common.magic_number = 0x176a;
    packet.common.major_version = 4;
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

PYBIND11_MODULE(_directional_fixtures, module)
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
  module.def("e1_info", [](bool synchronized) {
    nebula::drivers::robosense_packet::e1::InfoPacket packet{};
    packet.time_mode = 3;
    packet.time_sync_status = synchronized ? 1 : 0;
    return py::bytes(reinterpret_cast<const char *>(&packet), sizeof(packet));
  });
  module.def("packets", [](const std::string & model) -> py::list {
    if (model == "E1") return robosense_packets<E1>();
    if (model == "EM4") return robosense_packets<EM4>();
    if (model == "EMX") return robosense_packets<EMX>();
    if (model == "FalconK") return seyond_packets<SeyondFalconDataPacket, SeyondBlock>(1);
    if (model == "RobinW") return seyond_packets<SeyondDataPacket, SeyondEnBlock>(7);
    if (model == "RobinE1X") return seyond_packets<SeyondDataPacket, SeyondEnBlock>(5);
    if (model == "HummingbirdD1") return seyond_packets<SeyondDataPacket, SeyondCoBlock>(22);
    throw std::invalid_argument("Unknown test model");
  });
}

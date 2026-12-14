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

// cspell:ignore innoblock innocoblock SEYREF

// Regenerates tests/data/sdk_reference.bin by running synthetic packets through
// the vendor SDK's own point conversion. Built only when SEYOND_SDK_DIR names a
// local SDK checkout whose sdk_common and utils libraries are already built;
// see tests/sdk_reference/README.md.

#include "synthetic_angle_tables.hpp"

#include <sdk_common/inno_lidar_packet.h>
#include <sdk_common/inno_lidar_packet_utils.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace
{
using nebula::drivers::sdk_reference::fingerprint;
using nebula::drivers::sdk_reference::make_table;
using nebula::drivers::sdk_reference::table_header_size;
using nebula::drivers::sdk_reference::TableKind;

constexpr char fixture_magic[8] = {'S', 'E', 'Y', 'R', 'E', 'F', '0', '1'};
constexpr int blocks_per_packet = 40;

/// Deterministic generator so the fixture is reproducible byte for byte.
class Lcg
{
public:
  explicit Lcg(uint32_t seed) : state_(seed) {}
  uint32_t next()
  {
    state_ = state_ * 1664525U + 1013904223U;
    return state_ >> 8;
  }
  int range(int low, int high)  // inclusive
  {
    return low + static_cast<int>(next() % static_cast<uint32_t>(high - low + 1));
  }

private:
  uint32_t state_;
};

int16_t degrees(double value)
{
  return static_cast<int16_t>(value * kInnoAngleUnitPerDegree);
}

struct Case
{
  std::string name;
  std::string model;
  InnoItemType type;
  InnoMultipleReturnMode mode;
  TableKind table;
  bool long_distance;
  int max_scan_id;  // exclusive
  bool protocol_v1 = false;
};

/// Unique, well separated radii make the point matching in the test unambiguous.
class Radii
{
public:
  Radii(uint32_t start, uint32_t step) : next_(start), step_(step) {}
  uint32_t take(Lcg & rng)
  {
    // Leave some returns empty so the zero-radius skip is compared as well.
    if (rng.range(0, 8) == 0) return 0;
    const auto value = next_;
    next_ += step_;
    return value;
  }

private:
  uint32_t next_;
  uint32_t step_;
};

std::vector<uint8_t> make_packet(const Case & spec, Lcg & rng)
{
  const uint32_t returns = InnoDataPacketUtils::get_return_times(spec.mode);
  size_t item_size = 0;
  if (spec.type == INNO_ITEM_TYPE_SPHERE_POINTCLOUD) {
    item_size = returns == 2 ? sizeof(InnoBlock2) : sizeof(InnoBlock1);
  } else if (spec.type == INNO_ROBINW_ITEM_TYPE_SPHERE_POINTCLOUD) {
    item_size = returns == 2 ? sizeof(InnoEnBlock2) : sizeof(InnoEnBlock1);
  } else {
    item_size = returns == 2 ? sizeof(InnoCoBlock2) : sizeof(InnoCoBlock1);
  }

  std::vector<uint8_t> bytes(sizeof(InnoDataPacket) + item_size * blocks_per_packet, 0);
  auto * packet = reinterpret_cast<InnoDataPacket *>(bytes.data());
  packet->common.version.magic_number = kInnoMagicNumberDataPacket;
  packet->common.version.major_version = kInnoMajorVersionDataPacket;
  packet->common.version.minor_version = kInnoMinorVersionDataPacket;
  packet->common.size = static_cast<uint32_t>(bytes.size());
  packet->common.ts_start_us = 1765000000123456.0;
  packet->idx = 7;
  packet->sub_seq = 1;
  packet->type = spec.type;
  packet->item_number = blocks_per_packet;
  packet->item_size = static_cast<uint16_t>(item_size);
  packet->multi_return_mode = spec.mode;
  packet->is_first_sub_frame = 1;
  packet->is_last_sub_frame = 1;
  packet->long_distance_mode = spec.long_distance ? 1 : 0;

  Radii falcon_radii(400, 60);  // 1/200 m units: 2 m start, 0.3 m apart
  Radii robin_radii(800, 120);  // 1/400 m units: 2 m start, 0.3 m apart
  auto * payload = reinterpret_cast<uint8_t *>(packet->payload);
  for (int i = 0; i < blocks_per_packet; ++i) {
    uint8_t * item = payload + i * item_size;
    if (spec.type == INNO_ITEM_TYPE_SPHERE_POINTCLOUD) {
      auto * block = reinterpret_cast<InnoBlock *>(item);
      block->header.h_angle = degrees(rng.range(-5500, 5500) / 100.0);
      block->header.v_angle = degrees(rng.range(-1100, 1100) / 100.0);
      block->header.ts_10us = static_cast<uint16_t>(10 * i);
      block->header.scan_idx = static_cast<uint16_t>(i);
      block->header.scan_id = rng.range(0, spec.max_scan_id - 1);
      block->header.h_angle_diff_1 = rng.range(-250, 250);
      block->header.h_angle_diff_2 = rng.range(-500, 500);
      block->header.h_angle_diff_3 = rng.range(-1000, 1000);
      block->header.v_angle_diff_1 = rng.range(-120, 120);
      block->header.v_angle_diff_2 = rng.range(-250, 250);
      block->header.v_angle_diff_3 = rng.range(-250, 250);
      block->header.facet = rng.range(0, 4);
      for (uint32_t m = 0; m < returns; ++m) {
        for (uint32_t ch = 0; ch < kInnoChannelNumber; ++ch) {
          auto & point = block->points[innoblock_get_idx(ch, m)];
          point.radius = falcon_radii.take(rng);
          point.refl = rng.range(1, 254);
          point.is_2nd_return = m;
        }
      }
    } else if (spec.type == INNO_ROBINW_ITEM_TYPE_SPHERE_POINTCLOUD) {
      auto * block = reinterpret_cast<InnoEnBlock *>(item);
      block->header.h_angle = degrees(rng.range(-5500, 5500) / 100.0);
      block->header.v_angle = degrees(rng.range(-1200, 1200) / 100.0);
      block->header.ts_10us = static_cast<uint16_t>(10 * i);
      block->header.h_angle_diff_1 = rng.range(-1000, 1000);
      block->header.h_angle_diff_2 = rng.range(-1000, 1000);
      block->header.h_angle_diff_3 = rng.range(-2000, 2000);
      block->header.v_angle_diff_1 = rng.range(-500, 500);
      block->header.v_angle_diff_2 = rng.range(-500, 500);
      block->header.v_angle_diff_3 = rng.range(-500, 500);
      block->header.scan_idx = static_cast<uint16_t>(i);
      block->header.scan_id = rng.range(0, spec.max_scan_id - 1);
      block->header.facet = rng.range(0, 3);
      for (uint32_t m = 0; m < returns; ++m) {
        for (uint32_t ch = 0; ch < kInnoChannelNumber; ++ch) {
          auto & point = block->points[innoblock_get_idx(ch, m)];
          point.radius = robin_radii.take(rng);
          point.reflectance = rng.range(1, 4095);
          point.intensity = rng.range(1, 4095);
          point.is_2nd_return = m;
        }
      }
    } else {
      auto * block = reinterpret_cast<InnoCoBlock *>(item);
      // Reach slightly past the polygon range so table index clamping is covered.
      block->header.p_angle = degrees(rng.range(-4600, 4600) / 100.0);
      block->header.g_angle = degrees(rng.range(-1500, 1500) / 100.0);
      block->header.ts_10us = static_cast<uint16_t>(10 * i);
      block->header.scan_id = rng.range(0, spec.max_scan_id - 1);
      block->header.scan_idx = spec.type == INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD
                                 ? static_cast<uint16_t>(rng.range(0, kHBHTableSize - 8))
                                 : static_cast<uint16_t>(i);
      block->header.facet = spec.type == INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD ? 0 : rng.range(0, 3);
      for (uint32_t m = 0; m < returns; ++m) {
        for (uint32_t ch = 0; ch < kInnoCompactChannelNumber; ++ch) {
          auto & point = block->points[innocoblock_get_idx(ch, m)];
          point.radius = robin_radii.take(rng);
          point.refl = rng.range(1, 4095);
          point.is_2nd_return = m;
        }
      }
    }
  }

  InnoPacketReader::set_packet_crc32(&packet->common);
  return bytes;
}

/// Rewrite a packet in the protocol 1 layout, whose header lacks the reserved
/// tail. The SDK widens such packets before conversion, so points are unchanged.
std::vector<uint8_t> to_protocol_v1(const std::vector<uint8_t> & packet)
{
  constexpr size_t tail = sizeof(InnoDataPacket::extend_reserved);
  constexpr size_t v1_header = sizeof(InnoDataPacket) - tail;
  std::vector<uint8_t> bytes(packet.begin(), packet.begin() + v1_header);
  bytes.insert(bytes.end(), packet.begin() + sizeof(InnoDataPacket), packet.end());
  auto * common = reinterpret_cast<InnoCommonHeader *>(bytes.data());
  common->version.major_version = 1;
  common->size = static_cast<uint32_t>(bytes.size());
  InnoPacketReader::set_packet_crc32(common);
  return bytes;
}

template <typename T>
void put(std::ofstream & out, const T & value)
{
  out.write(reinterpret_cast<const char *>(&value), sizeof(value));
}

void put_string(std::ofstream & out, const std::string & value)
{
  put(out, static_cast<uint8_t>(value.size()));
  out.write(value.data(), static_cast<std::streamsize>(value.size()));
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: " << argv[0] << " <output fixture path>\n";
    return 2;
  }
  InnoDataPacketUtils::init_f();

  const std::vector<Case> cases = {
    {"falcon_k_single", "FalconK", INNO_ITEM_TYPE_SPHERE_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_SINGLE, TableKind::NONE, false, 64},
    {"falcon_k_dual_long_distance", "FalconK", INNO_ITEM_TYPE_SPHERE_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_2_STRONGEST, TableKind::NONE, true, 64},
    {"falcon_k_protocol_v1", "FalconK", INNO_ITEM_TYPE_SPHERE_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_2_STRONGEST_FURTHEST, TableKind::NONE, false, 64, true},
    // The angle table is loaded on purpose: sphere packets must not use it.
    {"robin_w_sphere_single", "RobinW", INNO_ROBINW_ITEM_TYPE_SPHERE_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_SINGLE, TableKind::ROBIN_W, false, 12},
    {"robin_w_sphere_dual", "RobinW", INNO_ROBINW_ITEM_TYPE_SPHERE_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_2_STRONGEST_FURTHEST, TableKind::ROBIN_W, false, 12},
    {"robin_w_compact_single", "RobinW", INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_SINGLE, TableKind::ROBIN_W, false, 6},
    {"robin_w_compact_dual", "RobinW", INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_2_STRONGEST, TableKind::ROBIN_W, false, 6},
    // Scan ids 12-23 are the interleaved inset lines.
    {"robin_e1x_elite_compact_single", "RobinE1X", INNO_ROBINELITE_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_SINGLE, TableKind::ROBIN_ELITE, false, 24},
    {"robin_e1x_elite_compact_dual", "RobinE1X", INNO_ROBINELITE_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_2_STRONGEST_FURTHEST, TableKind::ROBIN_ELITE, false, 24},
    {"robin_e1x_e2x_compact_single", "RobinE1X", INNO_ROBINE2X_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_SINGLE, TableKind::ROBIN_E2X, false, 24},
    {"hummingbird_d1_single", "HummingbirdD1", INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_SINGLE, TableKind::HUMMINGBIRD, false, kHBVTableSize},
    {"hummingbird_d1_dual", "HummingbirdD1", INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD,
     INNO_MULTIPLE_RETURN_MODE_2_STRONGEST, TableKind::HUMMINGBIRD, false, kHBVTableSize},
  };

  std::ofstream out(argv[1], std::ios::binary | std::ios::trunc);
  if (!out) {
    std::cerr << "cannot write " << argv[1] << "\n";
    return 1;
  }
  out.write(fixture_magic, sizeof(fixture_magic));

  const TableKind kinds[] = {
    TableKind::ROBIN_W, TableKind::ROBIN_ELITE, TableKind::ROBIN_E2X, TableKind::HUMMINGBIRD};
  put(out, static_cast<uint32_t>(sizeof(kinds) / sizeof(kinds[0])));
  for (const auto kind : kinds) {
    put(out, static_cast<uint8_t>(kind));
    put(out, fingerprint(make_table(kind)));
  }

  put(out, static_cast<uint32_t>(cases.size()));
  uint32_t seed = 0x5e70d001U;
  for (const auto & spec : cases) {
    Lcg rng(seed++);
    const auto packet_bytes = make_packet(spec, rng);
    const auto table = make_table(spec.table);
    const char * table_data = spec.table == TableKind::NONE
                                ? nullptr
                                : reinterpret_cast<const char *>(table.data() + table_header_size);

    std::vector<uint8_t> converted(1 << 20, 0);
    auto * dest = reinterpret_cast<InnoDataPacket *>(converted.data());
    const auto & src = *reinterpret_cast<const InnoDataPacket *>(packet_bytes.data());
    if (!InnoDataPacketUtils::convert_to_xyz_pointcloud(
          src, dest, converted.size(), true, nullptr, table_data)) {
      std::cerr << spec.name << ": SDK conversion failed\n";
      return 1;
    }

    put_string(out, spec.name);
    put_string(out, spec.model);
    put(out, static_cast<uint8_t>(spec.table));
    const auto wire_bytes = spec.protocol_v1 ? to_protocol_v1(packet_bytes) : packet_bytes;
    put(out, static_cast<uint32_t>(wire_bytes.size()));
    out.write(
      reinterpret_cast<const char *>(wire_bytes.data()),
      static_cast<std::streamsize>(wire_bytes.size()));
    put(out, static_cast<uint32_t>(dest->item_number));
    for (uint32_t i = 0; i < dest->item_number; ++i) {
      float x, y, z, radius;
      uint16_t scan_id;
      uint8_t channel, multi_return;
      if (spec.type == INNO_ITEM_TYPE_SPHERE_POINTCLOUD) {
        const auto & point = dest->xyz_points[i];
        x = point.x, y = point.y, z = point.z, radius = point.radius;
        scan_id = point.scan_id, channel = point.channel, multi_return = point.multi_return;
      } else {
        const auto & point = dest->en_xyz_points[i];
        x = point.x, y = point.y, z = point.z, radius = point.radius;
        scan_id = point.scan_id, channel = point.channel, multi_return = point.multi_return;
      }
      put(out, x);
      put(out, y);
      put(out, z);
      put(out, radius);
      put(out, scan_id);
      put(out, channel);
      put(out, multi_return);
    }
    std::cout << spec.name << ": " << dest->item_number << " points\n";
  }
  return out.good() ? 0 : 1;
}

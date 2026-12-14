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

#ifndef NEBULA_SEYOND__NEBULA_SEYOND_DECODERS__TESTS__SDK_REFERENCE__SYNTHETIC_ANGLE_TABLES_HPP_
#define NEBULA_SEYOND__NEBULA_SEYOND_DECODERS__TESTS__SDK_REFERENCE__SYNTHETIC_ANGLE_TABLES_HPP_

// Deterministic, deliberately non-uniform angle tables shared by the reference
// generator and the reference test. Both sides build the same bytes from this
// header, so the committed fixture only needs to carry packets and points.
// Every entry differs from its neighbours in facet, set, receiver and encoder
// position, so an indexing mistake moves points instead of hiding in a
// constant table.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace nebula::drivers::sdk_reference
{

enum class TableKind : uint8_t {
  NONE = 0,
  ROBIN_W = 1,
  ROBIN_ELITE = 2,
  ROBIN_E2X = 3,
  HUMMINGBIRD = 4
};

constexpr size_t table_header_size = 10;  // version (2 bytes) + table id (8 bytes)
constexpr size_t table_reserved_size = 512;
constexpr int polygon_facets = 4;
constexpr int polygon_table_size = 65;
constexpr int receivers_per_set = 8;
constexpr int hummingbird_rows = 192;
constexpr int hummingbird_columns = 256;

inline int polygon_set_count(TableKind kind)
{
  switch (kind) {
    case TableKind::ROBIN_W:
      return 6;
    case TableKind::ROBIN_ELITE:
      return 12;
    case TableKind::ROBIN_E2X:
      return 24;
    default:
      return 0;
  }
}

/// Small integer hash used as reproducible jitter, independent of any RNG library.
inline uint32_t mix(uint32_t value)
{
  value ^= value >> 16;
  value *= 0x7feb352dU;
  value ^= value >> 15;
  value *= 0x846ca68bU;
  value ^= value >> 16;
  return value;
}

/// Jitter in [-span, span] angle units.
inline int jitter(uint32_t seed, int span)
{
  return static_cast<int>(mix(seed) % static_cast<uint32_t>(2 * span + 1)) - span;
}

/// Degrees to packet angle units, in integer arithmetic (32768 units per 180 degrees).
constexpr int degrees_to_units(int degrees)
{
  return degrees * 32768 / 180;
}

/// Integer triangle wave in [-amplitude, amplitude] with a period of 256 steps.
inline int wave(int step, int amplitude)
{
  const int phase = ((step % 256) + 256) % 256;
  const int ramp = phase < 128 ? phase : 255 - phase;
  return (ramp * 2 * amplitude) / 127 - amplitude;
}

inline void append_entry(std::vector<uint8_t> & bytes, int v, int h)
{
  // On-wire entry order is vertical, then horizontal.
  const auto v16 = static_cast<int16_t>(v);
  const auto h16 = static_cast<int16_t>(h);
  uint8_t raw[4];
  std::memcpy(raw, &v16, sizeof(v16));
  std::memcpy(raw + 2, &h16, sizeof(h16));
  bytes.insert(bytes.end(), raw, raw + sizeof(raw));
}

/// Build the payload of an angle table packet: header, table, reserved tail.
/// Integer-only so every platform produces identical bytes.
inline std::vector<uint8_t> make_table(TableKind kind)
{
  std::vector<uint8_t> bytes(table_header_size, 0);
  bytes[0] = 1;  // major version
  bytes[2] = static_cast<uint8_t>(kind);

  if (kind == TableKind::HUMMINGBIRD) {
    for (int row = 0; row < hummingbird_rows; ++row) {
      for (int column = 0; column < hummingbird_columns; ++column) {
        const auto seed = 0x48420000U + static_cast<uint32_t>(row * hummingbird_columns + column);
        // Stay inside the +/-70 x +/-50 degree field so only geometry is compared.
        const int h = degrees_to_units(-65) +
                      degrees_to_units(130) * column / (hummingbird_columns - 1) +
                      wave(row * 11, 70) + jitter(seed ^ 0x5555U, 9);
        const int v = degrees_to_units(-45) + degrees_to_units(90) * row / (hummingbird_rows - 1) +
                      wave(column * 7, 55) + jitter(seed, 9);
        append_entry(bytes, v, h);
      }
    }
  } else {
    const int sets = polygon_set_count(kind);
    for (int facet = 0; facet < polygon_facets; ++facet) {
      for (int index = 0; index < polygon_table_size; ++index) {
        for (int set_index = 0; set_index < sets; ++set_index) {
          for (int receiver = 0; receiver < receivers_per_set; ++receiver) {
            const auto seed =
              (static_cast<uint32_t>(kind) << 24) ^
              static_cast<uint32_t>(
                ((facet * polygon_table_size + index) * sets + set_index) * 8 + receiver);
            // Span slightly past +/-60 degrees so the Robin field-of-view cut is exercised.
            const int h = degrees_to_units(-66) +
                          degrees_to_units(132) * index / (polygon_table_size - 1) + 64 * facet +
                          13 * receiver - 5 * set_index + wave(index * 37 + set_index * 101, 110) +
                          jitter(seed ^ 0xa5a5U, 5);
            const int v = degrees_to_units(-12) +
                          degrees_to_units(24) * (set_index * receivers_per_set + receiver) /
                            (sets * receivers_per_set) +
                          20 * facet + wave(index * 19 + receiver * 53, 45) + jitter(seed, 5);
            append_entry(bytes, v, h);
          }
        }
      }
    }
  }

  bytes.resize(bytes.size() + table_reserved_size, 0);
  return bytes;
}

/// FNV-1a over the table bytes; the fixture records it so drift is detected.
inline uint64_t fingerprint(const std::vector<uint8_t> & bytes)
{
  uint64_t hash = 0xcbf29ce484222325ULL;
  for (const auto byte : bytes) {
    hash ^= byte;
    hash *= 0x100000001b3ULL;
  }
  return hash;
}

}  // namespace nebula::drivers::sdk_reference

#endif  // NEBULA_SEYOND__NEBULA_SEYOND_DECODERS__TESTS__SDK_REFERENCE__SYNTHETIC_ANGLE_TABLES_HPP_

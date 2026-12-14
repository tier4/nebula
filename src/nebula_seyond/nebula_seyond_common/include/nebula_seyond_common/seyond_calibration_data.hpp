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

#ifndef NEBULA_SEYOND_COMMON__SEYOND_CALIBRATION_DATA_HPP_
#define NEBULA_SEYOND_COMMON__SEYOND_CALIBRATION_DATA_HPP_

#include <nebula_core_common/util/expected.hpp>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

namespace nebula::drivers
{

namespace detail
{
#pragma pack(push, 1)
struct SeyondPacketCommonHeader
{
  uint16_t magic_number;
  uint8_t major_version;
  uint8_t minor_version;
  uint16_t fw_sequence;
  uint32_t checksum;
  uint32_t size;
  uint8_t source_id : 4;
  uint8_t timestamp_sync_type : 4;
  uint8_t lidar_type;
  double ts_start_us;  // microseconds since the epoch, as on the wire
  uint8_t lidar_mode;
  uint8_t lidar_status;
};

struct SeyondDataPacketHeader
{
  SeyondPacketCommonHeader common;
  uint64_t idx;
  uint16_t sub_idx;
  uint16_t sub_seq;
  uint32_t type : 8;
  uint32_t item_number : 24;
  uint16_t item_size;
  uint32_t topic;
  uint16_t scanner_direction : 1;
  uint16_t use_reflectance : 1;
  uint16_t multi_return_mode : 3;
  uint16_t confidence_level : 2;
  uint16_t is_last_sub_frame : 1;
  uint16_t is_last_sequence : 1;
  uint16_t has_tail : 1;
  uint16_t frame_sync_locked : 1;
  uint16_t is_first_sub_frame : 1;
  uint16_t last_four_channel : 1;
  uint16_t long_distance_mode : 1;
  uint16_t reserved_flag : 2;
  int16_t roi_h_angle;
  int16_t roi_v_angle;
  uint32_t extend_reserved[4];
};
#pragma pack(pop)

constexpr uint16_t seyond_data_packet_magic = 0x176A;
constexpr uint8_t robinw_angle_hv_table_type = 100;
constexpr uint8_t robine1x_angle_hv_table_type = 101;
constexpr uint8_t hummingbird_angle_hv_table_type = 103;
constexpr uint8_t robine2x_angle_hv_table_type = 104;
}  // namespace detail

/// @brief Calibration data for Seyond LiDARs
struct SeyondCalibrationData
{
  static constexpr size_t max_payload_size = 16 * 1024 * 1024;
  enum class ErrorCode { OPEN_FAILED, PARSE_FAILED, INVALID_CONTENT, OPEN_FOR_WRITE_FAILED };

  struct Error
  {
    ErrorCode code;
    std::string message;
  };

  /// @brief v_angle_offset for FalconK/RobinW coarse calibration fallback
  double v_angle_offset{0.0};
  /// @brief Raw binary anglehv_table fetched from sensor (or loaded from file)
  std::vector<uint8_t> angle_hv_table{};
  /// @brief Raw binary geo yaml blob fetched from sensor (or loaded from file)
  std::vector<uint8_t> geo_yaml{};
  /// @brief Raw binary serial-number yaml blob fetched from sensor (or loaded from file)
  std::vector<uint8_t> sn_yaml{};

  void normalize_angle_hv_table()
  {
    using detail::SeyondDataPacketHeader;
    if (angle_hv_table.size() < sizeof(SeyondDataPacketHeader)) {
      return;
    }

    const auto * packet = reinterpret_cast<const SeyondDataPacketHeader *>(angle_hv_table.data());
    const bool supported_anglehv_packet =
      packet->common.magic_number == detail::seyond_data_packet_magic &&
      (packet->type == detail::robinw_angle_hv_table_type ||
       packet->type == detail::robine1x_angle_hv_table_type ||
       packet->type == detail::hummingbird_angle_hv_table_type ||
       packet->type == detail::robine2x_angle_hv_table_type);
    if (!supported_anglehv_packet) {
      return;
    }

    const size_t packet_size = packet->common.size;
    if (packet_size < sizeof(SeyondDataPacketHeader) || packet_size > angle_hv_table.size()) {
      // The blob says it is an anglehv packet and then does not deliver the
      // bytes it declares, so it is a truncated packet rather than raw table
      // data. Keeping the wrapper would leave every entry one header out of
      // phase while still clearing the decoder's size gate: points would be
      // placed at wrong angles, and the only visible sign would be the ones
      // that fall outside the FOV and get dropped. Discard it and let the
      // empty-table path reject compact packets loudly instead.
      angle_hv_table.clear();
      return;
    }

    angle_hv_table.erase(
      angle_hv_table.begin(),
      angle_hv_table.begin() + static_cast<std::ptrdiff_t>(sizeof(SeyondDataPacketHeader)));
    angle_hv_table.resize(packet_size - sizeof(SeyondDataPacketHeader));
  }

  /// @brief Load calibration data from a binary file
  static util::expected<SeyondCalibrationData, Error> load_from_file(
    const std::string & calibration_file)
  {
    constexpr std::array<char, 12> CALIBRATION_FILE_MAGIC{'S', 'E', 'Y', 'O', 'N', 'D',
                                                          '_', 'C', 'A', 'L', 'I', 'B'};

    std::ifstream file(calibration_file, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
      return Error{ErrorCode::OPEN_FAILED, "Failed to open calibration file: " + calibration_file};
    }

    const auto file_size = file.tellg();
    if (file_size < 0 || file_size > static_cast<std::streamoff>(max_payload_size + 64)) {
      return Error{ErrorCode::INVALID_CONTENT, "Calibration file exceeds the size limit"};
    }
    file.seekg(0, std::ios::beg);
    SeyondCalibrationData calibration;

    std::array<char, CALIBRATION_FILE_MAGIC.size()> magic_check{};
    file.read(magic_check.data(), static_cast<std::streamsize>(magic_check.size()));
    if (
      file.good() &&
      std::memcmp(
        magic_check.data(), CALIBRATION_FILE_MAGIC.data(), CALIBRATION_FILE_MAGIC.size()) == 0) {
      uint32_t version = 0;
      uint32_t angle_size = 0;
      uint32_t geo_size = 0;
      uint32_t sn_size = 0;

      file.read(reinterpret_cast<char *>(&version), sizeof(version));
      file.read(
        reinterpret_cast<char *>(&calibration.v_angle_offset), sizeof(calibration.v_angle_offset));
      file.read(reinterpret_cast<char *>(&angle_size), sizeof(angle_size));
      file.read(reinterpret_cast<char *>(&geo_size), sizeof(geo_size));
      file.read(reinterpret_cast<char *>(&sn_size), sizeof(sn_size));

      const uint64_t total_size = static_cast<uint64_t>(angle_size) + geo_size + sn_size;
      if (
        !file.good() || version != 1U || !std::isfinite(calibration.v_angle_offset) ||
        total_size > max_payload_size) {
        return Error{
          ErrorCode::PARSE_FAILED, "Failed to parse calibration file header: " + calibration_file};
      }

      calibration.angle_hv_table.resize(angle_size);
      calibration.geo_yaml.resize(geo_size);
      calibration.sn_yaml.resize(sn_size);

      file.read(
        reinterpret_cast<char *>(calibration.angle_hv_table.data()),
        static_cast<std::streamsize>(calibration.angle_hv_table.size()));
      file.read(
        reinterpret_cast<char *>(calibration.geo_yaml.data()),
        static_cast<std::streamsize>(calibration.geo_yaml.size()));
      file.read(
        reinterpret_cast<char *>(calibration.sn_yaml.data()),
        static_cast<std::streamsize>(calibration.sn_yaml.size()));

      if (!file.good()) {
        return Error{
          ErrorCode::PARSE_FAILED, "Failed to parse calibration payload: " + calibration_file};
      }

      return calibration;
    }

    file.clear();
    file.seekg(0, std::ios::beg);
    if (file_size > static_cast<std::streamoff>(max_payload_size)) {
      return Error{ErrorCode::INVALID_CONTENT, "Raw calibration file exceeds the size limit"};
    }
    std::string raw(static_cast<size_t>(file_size), '\0');
    if (!file.read(raw.data(), static_cast<std::streamsize>(raw.size()))) {
      return Error{ErrorCode::PARSE_FAILED, "Failed to read raw calibration file"};
    }
    std::istringstream legacy(raw);

    // First line: optional v_angle_offset as a text value
    // Remaining bytes: raw binary anglehv_table
    std::string first_line;
    std::getline(legacy, first_line);
    if (!first_line.empty()) {
      try {
        calibration.v_angle_offset = std::stod(first_line);
        if (!std::isfinite(calibration.v_angle_offset)) {
          return Error{ErrorCode::INVALID_CONTENT, "Nonfinite legacy calibration offset"};
        }
      } catch (const std::exception &) {
        // Not a numeric first line — treat whole file as binary table
        legacy.clear();
        legacy.seekg(0, std::ios::beg);
      }
    }

    // Read remaining bytes as anglehv_table binary blob
    calibration.angle_hv_table.assign(
      std::istreambuf_iterator<char>(legacy), std::istreambuf_iterator<char>());

    calibration.normalize_angle_hv_table();

    return calibration;
  }

  /// @brief Atomically publish a private (0600) calibration file; grant shared access explicitly.
  util::expected<std::monostate, Error> save_to_file(
    const std::string & calibration_file, bool overwrite = true) const
  {
    constexpr std::array<char, 12> CALIBRATION_FILE_MAGIC{'S', 'E', 'Y', 'O', 'N', 'D',
                                                          '_', 'C', 'A', 'L', 'I', 'B'};

    if (
      !std::isfinite(v_angle_offset) || angle_hv_table.size() > max_payload_size ||
      geo_yaml.size() > max_payload_size - angle_hv_table.size() ||
      sn_yaml.size() > max_payload_size - angle_hv_table.size() - geo_yaml.size()) {
      return Error{ErrorCode::INVALID_CONTENT, "Invalid or oversized calibration payload"};
    }
    std::ostringstream file(std::ios::binary | std::ios::out);

    const uint32_t version = 1U;
    const auto angle_size = static_cast<uint32_t>(angle_hv_table.size());
    const auto geo_size = static_cast<uint32_t>(geo_yaml.size());
    const auto sn_size = static_cast<uint32_t>(sn_yaml.size());

    file.write(
      CALIBRATION_FILE_MAGIC.data(), static_cast<std::streamsize>(CALIBRATION_FILE_MAGIC.size()));
    file.write(reinterpret_cast<const char *>(&version), sizeof(version));
    file.write(reinterpret_cast<const char *>(&v_angle_offset), sizeof(v_angle_offset));
    file.write(reinterpret_cast<const char *>(&angle_size), sizeof(angle_size));
    file.write(reinterpret_cast<const char *>(&geo_size), sizeof(geo_size));
    file.write(reinterpret_cast<const char *>(&sn_size), sizeof(sn_size));

    if (!angle_hv_table.empty()) {
      file.write(
        reinterpret_cast<const char *>(angle_hv_table.data()),
        static_cast<std::streamsize>(angle_hv_table.size()));
    }
    if (!geo_yaml.empty()) {
      file.write(
        reinterpret_cast<const char *>(geo_yaml.data()),
        static_cast<std::streamsize>(geo_yaml.size()));
    }
    if (!sn_yaml.empty()) {
      file.write(
        reinterpret_cast<const char *>(sn_yaml.data()),
        static_cast<std::streamsize>(sn_yaml.size()));
    }

    if (!file.good()) {
      return Error{
        ErrorCode::OPEN_FOR_WRITE_FAILED, "Failed to write calibration file: " + calibration_file};
    }

    // Write through an owned descriptor, then publish atomically. Exclusive cache
    // creation cannot truncate a file or follow a symlink installed by another writer.
    struct TemporaryFile
    {
      std::string path;
      int descriptor;
      ~TemporaryFile()
      {
        if (descriptor >= 0) {
          close(descriptor);
          std::remove(path.c_str());
        }
      }
    };
    auto pattern =
      (std::filesystem::path(calibration_file).parent_path() / ".seyond-calibration-XXXXXX")
        .string();
    std::vector<char> name(pattern.begin(), pattern.end());
    name.push_back('\0');
    const int descriptor = mkostemp(name.data(), O_CLOEXEC);
    TemporaryFile temporary{std::string(name.data()), descriptor};
    if (descriptor < 0) {
      return Error{ErrorCode::OPEN_FOR_WRITE_FAILED, "Failed to create calibration temporary file"};
    }
    const auto bytes = file.str();
    size_t offset = 0;
    while (offset < bytes.size()) {
      const auto count = write(descriptor, bytes.data() + offset, bytes.size() - offset);
      if (count < 0 && errno == EINTR) continue;
      if (count <= 0) {
        return Error{
          ErrorCode::OPEN_FOR_WRITE_FAILED, "Failed to write calibration temporary file"};
      }
      offset += static_cast<size_t>(count);
    }
    if (fsync(descriptor) != 0) {
      return Error{ErrorCode::OPEN_FOR_WRITE_FAILED, "Failed to flush calibration temporary file"};
    }
    const int result = overwrite ? std::rename(temporary.path.c_str(), calibration_file.c_str())
                                 : link(temporary.path.c_str(), calibration_file.c_str());
    if (result != 0) {
      return Error{ErrorCode::OPEN_FOR_WRITE_FAILED, "Failed to publish calibration file"};
    }

    return std::monostate{};
  }
};

}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_COMMON__SEYOND_CALIBRATION_DATA_HPP_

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

#ifndef NEBULA_SEYOND_DECODERS__SEYOND_DECODER_HPP_
#define NEBULA_SEYOND_DECODERS__SEYOND_DECODER_HPP_

#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_common/point_types.hpp>
#include <nebula_core_decoders/angles.hpp>
#include <nebula_seyond_common/seyond_calibration_data.hpp>
#include <nebula_seyond_common/seyond_configuration.hpp>
#include <nebula_seyond_decoders/seyond_packet.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

namespace nebula::drivers
{

/// @brief Result of unpacking a single Seyond packet
struct SeyondPacketDecodeResult
{
  uint64_t sensor_timestamp_ns;
  size_t points_unpacked;
  bool scan_complete;
};

/// @brief Decoder for Seyond LiDAR data packets
class SeyondDecoder
{
public:
  // Stateful single-writer decoder. Serialize unpack() calls and do not reenter
  // from its output callback; atomic telemetry may be read by diagnostics.
  struct Telemetry
  {
    std::atomic<uint64_t> packets{0};
    std::atomic<uint64_t> invalid_packets{0};
    std::atomic<uint64_t> unsupported_packets{0};
    std::atomic<uint64_t> ignored_packets{0};  ///< Valid non-cloud message/log packets.
    std::atomic<uint64_t> sequence_gaps{0};
    std::atomic<uint64_t> missing_calibration_packets{0};
    std::atomic<uint64_t> discarded_scans{0};
    std::atomic<uint8_t> timestamp_sync_type{0};
    std::atomic<uint8_t> lidar_status{0};
    /// The sensor's own statement that its frame-start loop has locked. It is
    /// independent of PTP: a free-running sensor can lock, and a PTP-locked one
    /// need not. Only meaningful once frame synchronization has been configured.
    std::atomic<bool> frame_sync_locked{false};
  };
  const Telemetry & telemetry() const { return telemetry_; }
  using pointcloud_callback_t = std::function<void(NebulaPointCloudPtr, uint64_t)>;

  explicit SeyondDecoder(
    const SeyondSensorConfiguration & config, pointcloud_callback_t pointcloud_cb,
    const SeyondCalibrationData & calibration = SeyondCalibrationData{},
    size_t max_points_per_scan = 4'000'000);

  /// @brief Unpack a raw Seyond packet and return the timestamp and number of points.
  SeyondPacketDecodeResult unpack(
    const std::vector<uint8_t> & packet_data,
    std::optional<uint64_t> receive_timestamp_ns = std::nullopt);

  /// Whether the loaded angle table is large enough for this model's compact packets.
  bool has_compact_calibration() const;

private:
  bool admit_packet(uint64_t index, bool first, size_t maximum_points);

  /// Hand the assembled scan to the consumer and start an empty one.
  void publish_current_scan();

  /// Close the scan this packet leaves behind and open the one it belongs to.
  /// Returns true when a completed scan was published.
  bool begin_scan_for_packet(
    uint64_t packet_index, bool is_first_sub_frame, uint64_t packet_start_timestamp_ns,
    std::optional<uint64_t> receive_timestamp_ns);

  /// Re-express buffered point times relative to a new scan start.
  void rebase_point_timestamps(uint64_t old_start_ns, uint64_t new_start_ns);

  void parse_falcon_k(const SeyondFalconDataPacket * packet, const uint8_t * payload);
  void parse_robin_w_sphere(const SeyondDataPacket * packet);
  void parse_robin_compact(const SeyondDataPacket * packet);
  void parse_hummingbird_d1(const SeyondDataPacket * packet);

  void add_point(
    float x, float y, float z, uint8_t intensity, uint16_t channel, uint32_t timestamp_ns,
    ReturnType return_type);

  SeyondSensorConfiguration config_;
  SeyondCalibrationData calibration_;
  pointcloud_callback_t pointcloud_callback_;
  NebulaPointCloudPtr current_scan_cloud_;
  uint64_t current_scan_frame_idx_{0};
  uint64_t current_scan_start_timestamp_ns_{0};
  uint64_t current_scan_receive_timestamp_ns_{0};
  bool has_current_scan_frame_{false};
  Telemetry telemetry_;
  std::optional<uint16_t> last_sequence_;
  size_t max_points_per_scan_;
  std::optional<uint64_t> discarded_frame_idx_;
};

}  // namespace nebula::drivers

#endif  // NEBULA_SEYOND_DECODERS__SEYOND_DECODER_HPP_

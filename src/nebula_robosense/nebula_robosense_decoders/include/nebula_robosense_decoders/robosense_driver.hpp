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

#include "nebula_core_common/loggers/logger.hpp"
#include "nebula_core_common/nebula_common.hpp"
#include "nebula_core_common/nebula_status.hpp"
#include "nebula_core_common/point_types.hpp"
#include "nebula_core_common/util/expected.hpp"
#include "nebula_core_decoders/nebula_driver_base.hpp"
#include "nebula_robosense_common/robosense_common.hpp"
#include "nebula_robosense_decoders/decoders/robosense_scan_decoder.hpp"

#include <memory>
#include <optional>
#include <tuple>
#include <vector>

namespace nebula::drivers
{
enum class RobosenseDecodeError { PACKET_PARSE_FAILED, DRIVER_NOT_OK };
/// @brief Robosense driver
class RobosenseDriver : NebulaDriverBase
{
private:
  /// @brief Current driver status
  Status driver_status_{Status::NOT_INITIALIZED};

  /// @brief Decoder according to the model
  std::shared_ptr<RobosenseScanDecoder> scan_decoder_;

  std::shared_ptr<loggers::Logger> logger_;

public:
  RobosenseDriver() = delete;

  /// @brief Constructor
  /// @param sensor_configuration SensorConfiguration for this driver
  /// @param calibration_configuration CalibrationConfiguration for this driver
  /// @param logger Logger used by this driver and its decoder
  RobosenseDriver(
    const std::shared_ptr<const drivers::RobosenseSensorConfiguration> & sensor_configuration,
    const std::shared_ptr<const drivers::RobosenseCalibrationConfiguration> &
      calibration_configuration,
    const std::shared_ptr<loggers::Logger> & logger);

  /// @brief Get current status of this driver
  /// @return Current status
  Status get_status();

  /// @brief Setting CalibrationConfiguration (not used)
  /// @param calibration_configuration
  /// @return Resulting status
  Status set_calibration_configuration(
    const CalibrationConfigurationBase & calibration_configuration) override;

  /// @brief Convert RobosenseScan message to point cloud
  /// @param robosense_scan Message
  /// @return tuple of Point cloud and timestamp
  std::tuple<drivers::NebulaPointCloudPtr, double> parse_cloud_packet(
    const std::vector<uint8_t> & packet,
    std::optional<uint64_t> receive_timestamp_ns = std::nullopt);

  /// Distinguish a rejected packet from a valid packet that has not completed a scan.
  util::expected<std::tuple<NebulaPointCloudPtr, double>, RobosenseDecodeError> decode_packet(
    const std::vector<uint8_t> & packet,
    std::optional<uint64_t> receive_timestamp_ns = std::nullopt);
};

}  // namespace nebula::drivers

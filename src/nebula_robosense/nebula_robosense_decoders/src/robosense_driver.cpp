// Copyright 2024 TIER IV, Inc.

#include "nebula_robosense_decoders/robosense_driver.hpp"

#include "nebula_robosense_decoders/decoders/bpearl_v3.hpp"
#include "nebula_robosense_decoders/decoders/bpearl_v4.hpp"
#include "nebula_robosense_decoders/decoders/e1.hpp"
#include "nebula_robosense_decoders/decoders/em4.hpp"
#include "nebula_robosense_decoders/decoders/emx.hpp"
#include "nebula_robosense_decoders/decoders/helios.hpp"
#include "nebula_robosense_decoders/decoders/robosense_decoder.hpp"
#include "nebula_robosense_decoders/decoders/robosense_decoder_directional.hpp"
#include "nebula_robosense_decoders/robosense_decoder_settings.hpp"

#include <memory>
#include <stdexcept>
#include <tuple>
#include <vector>

namespace nebula::drivers
{
namespace
{
std::shared_ptr<const RobosenseCalibrationConfiguration> normalize_calibration_configuration(
  const std::shared_ptr<const RobosenseSensorConfiguration> & sensor_configuration,
  const std::shared_ptr<const RobosenseCalibrationConfiguration> & calibration_configuration)
{
  const auto model = sensor_configuration->sensor_model;
  if (model != SensorModel::ROBOSENSE_EMX && model != SensorModel::ROBOSENSE_EM4) {
    return calibration_configuration;
  }

  if (calibration_configuration) {
    if (!directional_calibration_ready(
          sensor_configuration->sensor_model, *calibration_configuration)) {
      throw std::invalid_argument("Invalid directional Robosense calibration dimensions");
    }
    return calibration_configuration;
  }

  return make_directional_calibration(sensor_configuration->sensor_model);
}
}  // namespace

RobosenseDriver::RobosenseDriver(
  const std::shared_ptr<const RobosenseSensorConfiguration> & sensor_configuration,
  const std::shared_ptr<const RobosenseCalibrationConfiguration> & calibration_configuration,
  const std::shared_ptr<loggers::Logger> & logger)
: logger_(logger)
{
  if (!sensor_configuration || !logger) {
    throw std::invalid_argument("Robosense decoder requires configuration and a logger");
  }
  const auto validation = validate_decoder_settings(*sensor_configuration);
  if (!validation.has_value()) throw std::invalid_argument(validation.error());
  const auto normalized_calibration =
    normalize_calibration_configuration(sensor_configuration, calibration_configuration);

  // Initialize proper parser from cloud config's model and echo mode
  driver_status_ = ::nebula::Status::OK;
  switch (sensor_configuration->sensor_model) {
    case SensorModel::UNKNOWN:
      driver_status_ = ::nebula::Status::INVALID_SENSOR_MODEL;
      break;
    case SensorModel::ROBOSENSE_BPEARL_V3:
      scan_decoder_.reset(
        new RobosenseDecoder<BpearlV3>(sensor_configuration, normalized_calibration, logger_));
      break;
    case SensorModel::ROBOSENSE_BPEARL_V4:
      scan_decoder_.reset(
        new RobosenseDecoder<BpearlV4>(sensor_configuration, normalized_calibration, logger_));
      break;
    case SensorModel::ROBOSENSE_HELIOS:
      scan_decoder_.reset(
        new RobosenseDecoder<Helios>(sensor_configuration, normalized_calibration, logger_));
      break;
    case SensorModel::ROBOSENSE_E1:
      scan_decoder_.reset(
        new RobosenseDecoderDirectional<E1>(sensor_configuration, normalized_calibration, logger_));
      break;
    case SensorModel::ROBOSENSE_EM4:
      scan_decoder_.reset(new RobosenseDecoderDirectional<EM4>(
        sensor_configuration, normalized_calibration, logger_));
      break;
    case SensorModel::ROBOSENSE_EMX:
      scan_decoder_.reset(new RobosenseDecoderDirectional<EMX>(
        sensor_configuration, normalized_calibration, logger_));
      break;
    default:
      driver_status_ = ::nebula::Status::NOT_INITIALIZED;
      throw std::runtime_error("Driver not Implemented for selected sensor.");
  }
}

Status RobosenseDriver::get_status()
{
  return driver_status_;
}

Status RobosenseDriver::set_calibration_configuration(
  const CalibrationConfigurationBase & calibration_configuration)
{
  throw std::runtime_error(
    "set_calibration_configuration. Not yet implemented (" +
    calibration_configuration.calibration_file + ")");
}

std::tuple<drivers::NebulaPointCloudPtr, double> RobosenseDriver::parse_cloud_packet(
  const std::vector<uint8_t> & packet, std::optional<uint64_t> receive_timestamp_ns)
{
  const auto result = decode_packet(packet, receive_timestamp_ns);
  return result.has_value() ? result.value() : std::tuple<NebulaPointCloudPtr, double>{};
}

util::expected<std::tuple<NebulaPointCloudPtr, double>, RobosenseDecodeError>
RobosenseDriver::decode_packet(
  const std::vector<uint8_t> & packet, std::optional<uint64_t> receive_timestamp_ns)
{
  std::tuple<drivers::NebulaPointCloudPtr, double> pointcloud;

  if (driver_status_ != nebula::Status::OK) {
    logger_->error("Driver not OK.");
    return RobosenseDecodeError::DRIVER_NOT_OK;
  }

  const auto result = receive_timestamp_ns
                        ? scan_decoder_->unpack_with_timestamp(packet, *receive_timestamp_ns)
                        : scan_decoder_->unpack(packet);
  if (result < 0) {
    return RobosenseDecodeError::PACKET_PARSE_FAILED;
  }
  if (scan_decoder_->has_scanned()) {
    pointcloud = scan_decoder_->get_pointcloud();
  }

  return pointcloud;
}

}  // namespace nebula::drivers

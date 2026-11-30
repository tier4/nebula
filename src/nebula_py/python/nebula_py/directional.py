# Copyright 2026 TIER IV, Inc.
# SPDX-License-Identifier: Apache-2.0

"""Node-free offline adapters for the directional Robosense and Seyond decoders."""

from types import MappingProxyType

from nebula_msgs.msg import NebulaPacket
from nebula_msgs.msg import NebulaPackets
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2

from .hesai import DecodeError
from . import _directional_pybind as _ext
from .outputs import DecodeResult
from .outputs import Decoded

__all__ = ["RobosenseDecoder", "SeyondDecoder"]

_MESSAGE_TYPES = {
    "nebula_msgs/msg/NebulaPacket": NebulaPacket,
    "nebula_msgs/msg/NebulaPackets": NebulaPackets,
}
_TYPE_NAMES = {message: name for name, message in _MESSAGE_TYPES.items()}


def _configuration(parameters, native_type, settings):
    if parameters.get("point_filters"):
        raise ValueError("Directional Python decoders do not yet support point_filters")
    for key in ("min_range", "max_range", "cloud_min_angle", "cloud_max_angle", "fov"):
        if key in parameters:
            raise ValueError(f"Directional Python decoders do not yet support {key}")
    config = native_type()
    for key, default in settings.items():
        if key not in parameters and default is None:
            raise ValueError(f"Missing parameter: {key}")
        value = parameters.get(key, default)
        if key == "use_sensor_time" and type(value) is not bool:
            raise ValueError("use_sensor_time must be a bool")
        try:
            setattr(config, key, value)
        except (TypeError, OverflowError) as error:
            raise ValueError(f"Invalid value for parameter {key}: {value!r}") from error
    return config


class _DirectionalDecoder:
    def decode(self, packets, message_type=None):
        """Decode packet objects or CDR bytes without creating a ROS context.

        Validate the whole batch's receive timestamps before decoding any of it. Call
        reset() before replaying older data. Incomplete scans are retained across calls;
        decode/cloud-conversion failures can partially advance state: reset before retrying.
        they are not flushed at end of input. Packet-loss counts are unavailable (None).
        The message type must match the CDR bytes; an incorrect type is not always detectable.
        """
        if isinstance(packets, bytes):
            try:
                cls = _MESSAGE_TYPES.get(message_type, message_type)
                type_name = _TYPE_NAMES[cls]
            except (KeyError, TypeError):
                raise TypeError(
                    "message_type must identify NebulaPacket or NebulaPackets"
                ) from None
        elif type(packets) in _TYPE_NAMES:
            if message_type is not None:
                raise TypeError("message_type is only for serialized messages")
            type_name = _TYPE_NAMES[type(packets)]
            packets = serialize_message(packets)
        else:
            raise TypeError("Expected CDR bytes, NebulaPacket or NebulaPackets")
        results, errors = self._impl.decode(packets, type_name)
        return Decoded(
            results=tuple(
                DecodeResult(deserialize_message(cloud, PointCloud2), lost_packets)
                for cloud, lost_packets in results
            ),
            errors=MappingProxyType({DecodeError(code): count for code, count in errors.items()}),
        )

    def reset(self):
        """Discard scan state and timestamp history, keeping configuration and calibration."""
        self._impl.reset()


class RobosenseDecoder(_DirectionalDecoder):
    """Decode E1, EM4 or EMX MSOP packets using the native driver.

    Parameters use the ROS YAML layout with its root removed by load_parameters().
    calibration_packets contains raw DIFOP UDP payloads, not serialized ROS messages.
    E1 uses packet direction vectors; EM4/EMX need their calibration DIFOP packets
    unless allow_nominal_calibration is explicitly enabled. Nominal output does not
    establish calibrated geometry. Networking parameters are ignored.

    Without an explicit use_sensor_time setting, supplied DIFOP synchronization status
    selects the clock as in the live driver. Without DIFOP, recorded receive time is used.
    An explicit use_sensor_time setting overrides this bootstrap selection.
    """

    def __init__(self, parameters, *, calibration_packets=(), allow_nominal_calibration=False):
        if type(allow_nominal_calibration) is not bool:
            raise TypeError("allow_nominal_calibration must be a bool")
        config = _configuration(
            parameters,
            _ext.RobosenseSensorConfiguration,
            {
                "sensor_model": None,
                "frame_id": None,
                "return_mode": None,
                "use_sensor_time": False,
                "scan_phase": 0.0,
                "dual_return_distance_threshold": 0.1,
            },
        )
        self._impl = _ext.RobosenseDecoder(
            config,
            calibration_packets,
            allow_nominal_calibration,
            "use_sensor_time" not in parameters,
        )


class SeyondDecoder(_DirectionalDecoder):
    """Decode FalconK, RobinW, RobinE1X or HummingbirdD1 using the native decoder.

    calibration_file is a local angle table or supported calibration container.
    Enhanced packets carry angles; compact packets require model-specific calibration.
    Hardware setup, network parameters and PTP configuration are never applied here.
    """

    def __init__(self, parameters):
        config = _configuration(
            parameters,
            _ext.SeyondSensorConfiguration,
            {
                "sensor_model": None,
                "frame_id": None,
                "return_mode": None,
                "use_sensor_time": False,
                "reflectance_mode": "Reflectivity",
            },
        )
        path = parameters.get("calibration_file", "")
        if not isinstance(path, str):
            raise ValueError("calibration_file must be a string")
        self._impl = _ext.SeyondDecoder(config, path)

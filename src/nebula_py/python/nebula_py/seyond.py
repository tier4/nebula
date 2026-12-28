# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Python interface to the Seyond decoder, for offline use.

Messages are passed serialized, as stored in rosbags, or as rclpy message objects, which this
module serializes internally. The C++ decoder deserializes them. No ROS node, executor or clock is
involved, so results depend only on the inputs.
"""

from types import MappingProxyType
from typing import Any
from typing import Dict
from typing import Optional
from typing import Type
from typing import Union

from nebula_msgs.msg import NebulaPacket
from nebula_msgs.msg import NebulaPackets
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2

from . import _seyond_pybind as _ext
from .outputs import DecodeError
from .outputs import DecodeResult
from .outputs import Decoded

__all__ = ["SeyondDecoder"]

_MESSAGE_TYPES = {
    "nebula_msgs/msg/NebulaPacket": NebulaPacket,
    "nebula_msgs/msg/NebulaPackets": NebulaPackets,
}
"""The supported message types, by the type names that rosbags store."""

_TYPE_NAMES = {message: name for name, message in _MESSAGE_TYPES.items()}

_MessageType = Union[str, Type[NebulaPackets], Type[NebulaPacket]]

_SEYOND_SETTINGS: Dict[str, Any] = {
    "sensor_model": None,
    "frame_id": None,
    "return_mode": None,
    "use_sensor_time": False,
    "reflectance_mode": "Reflectivity",
}
"""The settings that decoding uses, and their defaults. ``None`` marks a required setting."""


def _configuration(
    parameters: Dict[str, Any], native_type: Type[Any], settings: Dict[str, Any]
) -> Any:
    if parameters.get("point_filters"):
        raise ValueError("SeyondDecoder does not support point_filters")
    for key in ("min_range", "max_range", "cloud_min_angle", "cloud_max_angle", "fov"):
        if key in parameters:
            raise ValueError(f"SeyondDecoder does not support {key}")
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


class _NebulaPacketDecoder:
    """Feeds ``nebula_msgs`` packet messages to a native decoder that ``self._impl`` holds."""

    _impl: Any

    def decode(
        self,
        packets: Union[bytes, NebulaPackets, NebulaPacket],
        message_type: Optional[_MessageType] = None,
    ) -> "Decoded[DecodeError]":
        """Decode a batch of packets.

        Every scan that the batch completes results in a :class:`~nebula_py.DecodeResult`. That
        can be any number, including none. Incomplete scans are kept across calls; the scan that
        is incomplete when the data ends is never output.

        Rejected packets are counted in the result's ``errors``:
        :attr:`~nebula_py.DecodeError.PACKET_PARSE_FAILED` for truncated, corrupt or inconsistent
        packets, :attr:`~nebula_py.DecodeError.PACKET_IGNORED` for intact packets without point
        cloud data of the configured model, and :attr:`~nebula_py.DecodeError.DRIVER_NOT_OK` for
        compact point cloud packets that the calibration cannot project.

        Args:
            packets: The packets, in the order they were received: a serialized message in the
                format that rosbags store (CDR), or a message object. This method serializes a
                message object internally before decoding it, so passing the serialized message is
                faster.
            message_type: The type of a serialized message, as the name that rosbags store
                (``"nebula_msgs/msg/NebulaPackets"`` or ``"nebula_msgs/msg/NebulaPacket"``) or as
                the message class. It has to match ``packets``: bytes of another type are not
                always detected. Not used for message objects.

        Returns:
            The completed scans, and the packets that could not be decoded. ``lost_packets`` is
            always ``None``: packet loss is not counted.

        Raises:
            TypeError: If the message is not one of the types above, or ``message_type`` is
                missing for a serialized message (or given for a message object).
            ValueError: If ``packets`` cannot be deserialized as ``message_type``, or a packet's
                receive timestamp is invalid or older than that of the packet before it. No packet
                of the batch is decoded in that case. Also if a completed scan cannot be
                converted, which can leave the batch partially decoded. Call :meth:`reset` before
                retrying, or before feeding data from an earlier time.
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

    def reset(self) -> None:
        """Discard all state, as if the decoder had just been created.

        This drops the scan that is being accumulated and the receive timestamp history. The
        configuration and calibration are kept. It is required before feeding packets that are
        older than the ones decoded so far.
        """
        self._impl.reset()


class SeyondDecoder(_NebulaPacketDecoder):
    """Decodes the packets of one Seyond FalconK, RobinW, RobinE1X or HummingbirdD1 LiDAR.

    Packets are the unit of work. The messages they arrive in are only containers: scans do not
    have to be aligned with messages, and packets are accumulated across calls. Hardware setup,
    network and time synchronization parameters are never applied.
    """

    def __init__(self, parameters: Dict[str, Any]) -> None:
        """Create a decoder.

        Args:
            parameters: The parameters of the sensor, in the layout of Nebula's Seyond parameter
                files without the ``/**: ros__parameters:`` root (see
                :func:`nebula_py.load_parameters`). ``sensor_model``, ``frame_id`` and
                ``return_mode`` are required; ``use_sensor_time`` (default ``False``) and
                ``reflectance_mode`` (default ``"Reflectivity"``) are optional. Parameters that
                the decoder does not use are ignored, except point filters and software
                range/FoV settings, which are not supported. ``calibration_file`` is the path of
                a local angle table, or empty. Sphere packets carry their angles; compact
                packets need a calibration for their model, so RobinE1X and HummingbirdD1,
                which stream only compact packets, require one.

        Raises:
            ValueError: If a parameter is missing or unsupported, has the wrong type or an
                invalid value, or if the calibration file cannot be loaded or is required but
                missing.
        """
        config = _configuration(parameters, _ext.SeyondSensorConfiguration, _SEYOND_SETTINGS)
        path = parameters.get("calibration_file", "")
        if not isinstance(path, str):
            raise ValueError("calibration_file must be a string")
        self._impl = _ext.SeyondDecoder(config, path)

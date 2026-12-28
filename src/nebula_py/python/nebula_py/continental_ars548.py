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

"""Python interface to the Continental ARS548 decoder, for offline use.

Messages are passed serialized, as stored in rosbags, or as rclpy message objects, which this
module serializes internally. The C++ decoder deserializes them. No ROS node, executor or clock is
involved, so results depend only on the inputs.
"""

from dataclasses import dataclass
import enum
from types import MappingProxyType
from typing import Any
from typing import Dict
from typing import Optional
from typing import Type
from typing import Union

from nebula_msgs.msg import NebulaPacket
from nebula_msgs.msg import NebulaPackets
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from ._binding import MessageTypes
from ._binding import apply_parameters
from . import _continental_ars548_pybind as _ext
from .outputs import DecodeResult
from .outputs import Decoded

__all__ = ["ARS548DecodeError", "ARS548SensorStatus", "ContinentalARS548Decoder"]


class ARS548DecodeError(enum.Enum):
    """Why a packet was rejected."""

    PACKET_PARSE_FAILED = 0
    """The packet is too short for a message header, from another service, or a detection list,
    object list or sensor status of an unexpected size."""


@dataclass(frozen=True)
class ARS548SensorStatus:
    """What the last sensor status packet reported.

    Attributes:
        firmware_version: The firmware version of the sensor.
        timestamp_sync_status: Whether the sensor's clock is synchronized, e.g. ``"1:SYNC_OK"``.
            Without synchronization, the sensor's time is not usable as the stamp of the point
            clouds.
    """

    firmware_version: str
    timestamp_sync_status: str


_MESSAGE_TYPES = MessageTypes(
    {
        "nebula_msgs/msg/NebulaPackets": (
            NebulaPackets,
            _ext.ContinentalARS548Decoder.decode_nebula_packets,
        ),
        "nebula_msgs/msg/NebulaPacket": (
            NebulaPacket,
            _ext.ContinentalARS548Decoder.decode_nebula_packet,
        ),
    }
)

_MessageType = Union[str, Type[NebulaPackets], Type[NebulaPacket]]

_DECODER_SETTINGS = ("frame_id", "sensor_model", "use_sensor_time")


def _sensor_configuration(
    parameters: Dict[str, Any],
) -> "_ext.ContinentalARS548SensorConfiguration":
    config = _ext.ContinentalARS548SensorConfiguration()
    apply_parameters(config, parameters, _DECODER_SETTINGS)
    return config


class ContinentalARS548Decoder:
    """Decodes the packets of one Continental ARS548 radar into point clouds of its detections.

    A detection list is one packet, so every list in a batch is output, and packets do not have
    to be fed in order. Object lists are not output.
    """

    def __init__(self, parameters: Dict[str, Any]) -> None:
        """Create a decoder.

        Args:
            parameters: The parameters of the sensor, in the layout of Nebula's
                ``ARS548.param.yaml`` without the ``/**: ros__parameters:`` root (see
                :func:`nebula_py.load_parameters`). The decoder uses ``sensor_model``,
                ``frame_id`` and ``use_sensor_time``, and ignores the rest.

        Raises:
            ValueError: If a parameter is missing, or has the wrong type or an invalid value.
        """
        self._impl = _ext.ContinentalARS548Decoder(_sensor_configuration(parameters))

    def decode(
        self,
        packets: Union[bytes, NebulaPackets, NebulaPacket],
        message_type: Optional[_MessageType] = None,
    ) -> "Decoded[ARS548DecodeError]":
        """Decode a batch of packets.

        Every detection list in the batch results in a :class:`~nebula_py.DecodeResult` with the
        point cloud that the ROS 2 node publishes on ``detection_points``: one point per
        detection, stamped with the sensor's time of the list if ``use_sensor_time`` is set, else
        with the receive time of its packet. ``lost_packets`` is always ``None``.

        Args:
            packets: The packets: a serialized message in the format that rosbags store (CDR), or
                a message object. This method serializes a message object internally before
                decoding it, so passing the serialized message is faster.
            message_type: The type of a serialized message, as the name that rosbags store
                (``"nebula_msgs/msg/NebulaPackets"`` or ``"nebula_msgs/msg/NebulaPacket"``) or as
                the message class. It has to match ``packets``: bytes of another type may be
                decoded as garbage instead of raising. Not used for message objects.

        Returns:
            The detection lists in the batch, in the order of their packets, and the number of
            packets that were rejected. Object lists and sensor status packets are valid: they
            result in no point cloud and are not counted. Messages of an unknown kind are not
            counted either, since the decoder does not report them yet.

        Raises:
            TypeError: If the message is not one of the types above, or ``message_type`` is
                missing for a serialized message (or given for a message object).
            ValueError: If ``packets`` cannot be deserialized as ``message_type``.
        """
        decode_function, packets = _MESSAGE_TYPES.resolve(packets, message_type)
        pointclouds, errors = decode_function(self._impl, packets)
        return Decoded(
            results=tuple(
                DecodeResult(deserialize_message(pointcloud, PointCloud2), lost_packets=None)
                for pointcloud in pointclouds
            ),
            errors=MappingProxyType({ARS548DecodeError(code): n for code, n in errors.items()}),
        )

    @property
    def sensor_status(self) -> Optional[ARS548SensorStatus]:
        """What the last sensor status packet reported. ``None`` before the first one."""
        status = self._impl.sensor_status()
        return None if status is None else ARS548SensorStatus(*status)

    def reset(self) -> None:
        """Discard all state, as if the decoder had just been created.

        This forgets the sensor status.
        """
        self._impl.reset()

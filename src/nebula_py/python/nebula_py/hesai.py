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

"""Python interface to the Hesai decoder, for offline use.

Messages are passed serialized, as stored in rosbags, or as rclpy message objects, which this
module serializes internally. The C++ decoder deserializes them. No ROS node, executor or clock is
involved, so results depend only on the inputs.
"""

import enum
from types import MappingProxyType
from typing import Any
from typing import Dict
from typing import Optional
from typing import Type
from typing import Union

from nebula_msgs.msg import NebulaPacket
from nebula_msgs.msg import NebulaPackets
from pandar_msgs.msg import PandarScan
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from ._binding import MessageTypes
from ._binding import apply_parameters
from ._binding import parameter
from . import _hesai_pybind as _ext
from .outputs import DecodeResult
from .outputs import Decoded

__all__ = ["DecodeError", "HesaiDecoder"]


class DecodeError(enum.Enum):
    """Why a packet did not contribute to a scan."""

    PACKET_PARSE_FAILED = 0
    DRIVER_NOT_OK = 1
    INVALID_PACKET_SIZE = 2
    PACKET_IGNORED = 3
    """A valid packet without point cloud data, e.g. an IMU or fault message."""


_MESSAGE_TYPES = MessageTypes(
    {
        "pandar_msgs/msg/PandarScan": (PandarScan, _ext.HesaiDecoder.decode_pandar_scan),
        "nebula_msgs/msg/NebulaPackets": (NebulaPackets, _ext.HesaiDecoder.decode_nebula_packets),
        "nebula_msgs/msg/NebulaPacket": (NebulaPacket, _ext.HesaiDecoder.decode_nebula_packet),
    }
)

_MessageType = Union[str, Type[PandarScan], Type[NebulaPackets], Type[NebulaPacket]]

_DECODER_SETTINGS = (
    "frame_id",
    "sensor_model",
    "min_range",
    "max_range",
    "dual_return_distance_threshold",
    "rotation_speed",
    "cloud_min_angle",
    "cloud_max_angle",
    "cut_angle",
)


def _sensor_configuration(parameters: Dict[str, Any]) -> "_ext.HesaiSensorConfiguration":
    config = _ext.HesaiSensorConfiguration()
    apply_parameters(config, parameters, _DECODER_SETTINGS)

    mask = parameters.get("point_filters", {}).get("downsample_mask", {})
    config.downsample_mask_path = mask.get("path") or None
    return config


class HesaiDecoder:
    """Decodes the packets of one Hesai LiDAR into point clouds.

    Packets are the unit of work. The messages they arrive in are only containers: scans do not
    have to be aligned with messages, and packets are accumulated across calls.
    """

    def __init__(self, parameters: Dict[str, Any], filters_as_mask: bool = False) -> None:
        """Create a decoder.

        Args:
            parameters: The parameters of the sensor, in the layout of Nebula's Hesai parameter
                files without the ``/**: ros__parameters:`` root (see
                :func:`nebula_py.load_parameters`). Parameters that the decoder does not use are
                ignored. ``calibration_file`` (``correction_file`` for AT128 models) has to be the
                path of an existing file.
            filters_as_mask: Instead of dropping the points that the downsample mask in
                ``parameters`` filters out, output all decoded points, and a mask of what would
                have been filtered in the result's ``keep_mask``. The FoV applies as usual.

        Raises:
            ValueError: If a parameter is missing, or has the wrong type or an invalid value.
        """
        config = _sensor_configuration(parameters)
        calibration_file = parameter(parameters, _ext.calibration_parameter_name(config))
        self._impl = _ext.HesaiDecoder(config, calibration_file, filters_as_mask)

    def decode(
        self,
        packets: Union[bytes, PandarScan, NebulaPackets, NebulaPacket],
        message_type: Optional[_MessageType] = None,
    ) -> "Decoded[DecodeError]":
        """Decode a batch of packets.

        Every scan that the batch completes results in a :class:`~nebula_py.DecodeResult`. That
        can be any number, including none. The scan that is incomplete when the data ends is never
        output.

        Args:
            packets: The packets, in the order they were received: a serialized message in the
                format that rosbags store (CDR), or a message object. This method serializes a
                message object internally before decoding it, so passing the serialized message is
                faster.
            message_type: The type of a serialized message, as the name that rosbags store
                (``"pandar_msgs/msg/PandarScan"``, ``"nebula_msgs/msg/NebulaPackets"`` or
                ``"nebula_msgs/msg/NebulaPacket"``) or as the message class. It has to match
                ``packets``: bytes of another type may be decoded as garbage instead of raising.
                Not used for message objects.

        Returns:
            The completed scans, and the packets that could not be decoded.

        Raises:
            TypeError: If the message is not one of the types above, or ``message_type`` is
                missing for a serialized message (or given for a message object).
            ValueError: If ``packets`` cannot be deserialized as ``message_type``, or a packet's
                receive timestamp is older than that of the packet before it. No packet of the
                batch is decoded in that case. Call :meth:`reset` before feeding data from an
                earlier time.
        """
        decode_function, packets = _MESSAGE_TYPES.resolve(packets, message_type)
        results, errors = decode_function(self._impl, packets)
        return Decoded(
            results=tuple(
                DecodeResult(deserialize_message(pointcloud, PointCloud2), lost_packets, keep_mask)
                for pointcloud, lost_packets, keep_mask in results
            ),
            errors=MappingProxyType({DecodeError(code): n for code, n in errors.items()}),
        )

    def reset(self) -> None:
        """Discard all state, as if the decoder had just been created.

        This drops the scan that is being accumulated, and the packet loss counted for it. It is
        required before feeding packets that are older than the ones decoded so far.
        """
        self._impl.reset()

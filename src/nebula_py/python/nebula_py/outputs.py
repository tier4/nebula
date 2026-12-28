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

"""Outputs that the decoders of all vendors have in common."""

from dataclasses import dataclass
import enum
from typing import Generic
from typing import Iterator
from typing import Mapping
from typing import Optional
from typing import Tuple
from typing import TypeVar

import numpy as np
from sensor_msgs.msg import PointCloud2

__all__ = ["DecodeError", "DecodeResult", "Decoded"]

ErrorT = TypeVar("ErrorT")


class DecodeError(enum.Enum):
    """Why a packet did not contribute to a scan."""

    PACKET_PARSE_FAILED = 0
    DRIVER_NOT_OK = 1
    INVALID_PACKET_SIZE = 2
    PACKET_IGNORED = 3
    """A valid packet without point cloud data, e.g. an IMU or fault message."""


@dataclass(frozen=True, eq=False)
class DecodeResult:
    """A point cloud that a decoder completed: a scan of a LiDAR, or a detection list of a radar.

    Attributes:
        pointcloud: The point cloud, as the ROS 2 node publishes it, with the header stamp that
            the node gives it. For LiDARs that is the time of the scan according to the sensor. For
            the ARS548 it is the receive time of the detection list, or the sensor's time if
            ``use_sensor_time`` is set.
        lost_packets: The number of packets lost since the previous scan (for the first scan:
            since the decoder was created or reset). A loss is noticed when the packet after it
            arrives, so a loss across the end of a scan counts towards the scan that ends. ``None``
            if the sensor does not support packet loss detection.
        keep_mask: For each point of ``pointcloud``, whether the downsample mask in the decoder's
            parameters keeps it. ``None`` unless the decoder was created with
            ``filters_as_mask=True`` and has a downsample mask.
    """

    pointcloud: PointCloud2
    lost_packets: Optional[int]
    keep_mask: Optional[np.ndarray] = None

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, DecodeResult):
            return NotImplemented
        # == on arrays compares their elements, and has no truth value
        return (self.pointcloud, self.lost_packets) == (
            other.pointcloud,
            other.lost_packets,
        ) and np.array_equal(self.keep_mask, other.keep_mask)


@dataclass(frozen=True)
class Decoded(Generic[ErrorT]):
    """What decoding a batch of packets resulted in.

    Iterating yields the ``results``.

    Attributes:
        results: The point clouds that the batch completed, in order.
        errors: The number of packets that could not be decoded, by reason. The reasons are an
            enum of the vendor, e.g. :class:`nebula_py.DecodeError` for Hesai.
    """

    results: Tuple[DecodeResult, ...]
    errors: Mapping[ErrorT, int]

    def __iter__(self) -> Iterator[DecodeResult]:
        return iter(self.results)

    def __len__(self) -> int:
        return len(self.results)

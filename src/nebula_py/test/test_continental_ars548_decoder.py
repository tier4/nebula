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

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from nebula_msgs.msg import NebulaPacket
from nebula_msgs.msg import NebulaPackets
import numpy as np
import pytest
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import PointField
import yaml

from nebula_py import ARS548DecodeError
from nebula_py import ARS548SensorStatus
from nebula_py import ContinentalARS548Decoder
from nebula_py import load_parameters

CONTINENTAL_SHARE = Path(get_package_share_directory("nebula_continental"))
GROUND_TRUTH = CONTINENTAL_SHARE / "test_resources" / "decoder_ground_truth" / "ars548"

# Each recording holds one detection list. Its ground truth is the detection list message that
# the node publishes with the frame below, stamped with the receive time of the packet.
RECORDINGS = {
    "1708578204": ("/sensing/radar/front_center/nebula_packets", "1708578204_202447652"),
    "1764575091": ("/sensing/radar/front_left/nebula_packets", "1764575091_318586000"),
}
FRAME_ID = "some_sensor_frame"

POINT_FIELDS = (
    ("x", np.float32),
    ("y", np.float32),
    ("z", np.float32),
    ("azimuth", np.float32),
    ("azimuth_std", np.float32),
    ("elevation", np.float32),
    ("elevation_std", np.float32),
    ("range", np.float32),
    ("range_std", np.float32),
    ("range_rate", np.float32),
    ("range_rate_std", np.float32),
    ("rcs", np.int8),
    ("measurement_id", np.uint16),
    ("positive_predictive_value", np.uint8),
    ("classification", np.uint8),
    ("multi_target_probability", np.uint8),
    ("object_id", np.uint16),
    ("ambiguity_flag", np.uint8),
)
"""The fields of the detection point cloud, in order, with their types."""

DATATYPES = {
    PointField.INT8: np.int8,
    PointField.UINT8: np.uint8,
    PointField.UINT16: np.uint16,
    PointField.FLOAT32: np.float32,
}


def read_messages(recording):
    """Return the serialized NebulaPackets messages of a recording."""
    topic_name, _ = RECORDINGS[recording]
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(GROUND_TRUTH / recording), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    messages = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == topic_name:
            messages.append(data)
    return messages


def read_packets(recording):
    """Return the packets of a recording: its detection list, and the other kinds around it."""
    return [
        packet
        for message in read_messages(recording)
        for packet in deserialize_message(message, NebulaPackets).packets
    ]


def read_ground_truth(recording):
    _, stem = RECORDINGS[recording]
    with open(GROUND_TRUTH / f"{stem}_detection.yaml", encoding="utf-8") as f:
        return yaml.safe_load(f)


def decode_all(decoder, messages):
    return [
        result
        for message in messages
        for result in decoder.decode(message, "nebula_msgs/msg/NebulaPackets")
    ]


def points_of(pointcloud):
    """Return the points of a cloud as a structured array, one element per point."""
    dtype = np.dtype(
        {
            "names": [field.name for field in pointcloud.fields],
            "formats": [DATATYPES[field.datatype] for field in pointcloud.fields],
            "offsets": [field.offset for field in pointcloud.fields],
            "itemsize": pointcloud.point_step,
        }
    )
    return np.frombuffer(bytes(pointcloud.data), dtype=dtype)


@pytest.fixture
def parameters():
    return load_parameters(
        CONTINENTAL_SHARE / "config" / "ARS548.param.yaml", {"frame_id": FRAME_ID}
    )


@pytest.mark.parametrize("recording", RECORDINGS)
def test_pointcloud_matches_ground_truth(parameters, recording):
    results = decode_all(ContinentalARS548Decoder(parameters), read_messages(recording))
    ground_truth = read_ground_truth(recording)
    detections = ground_truth["detections"]

    assert len(results) == 1
    cloud = results[0].pointcloud
    assert results[0].lost_packets is None
    assert results[0].keep_mask is None

    assert cloud.header.frame_id == FRAME_ID
    assert (cloud.header.stamp.sec, cloud.header.stamp.nanosec) == (
        ground_truth["header"]["stamp"]["sec"],
        ground_truth["header"]["stamp"]["nanosec"],
    )
    assert [(field.name, DATATYPES[field.datatype]) for field in cloud.fields] == list(POINT_FIELDS)
    assert (cloud.height, cloud.width) == (1, len(detections))
    assert len(cloud.data) == cloud.point_step * len(detections) > 0
    assert not cloud.is_bigendian

    points = points_of(cloud)
    for name, source in (
        ("rcs", "rcs"),
        ("measurement_id", "measurement_id"),
        ("classification", "classification"),
        ("object_id", "object_id"),
        # The probabilities keep the sensor's 0 to 100 values
        ("positive_predictive_value", "raw_positive_predictive_value"),
        ("multi_target_probability", "raw_multi_target_probability"),
        ("ambiguity_flag", "raw_ambiguity_flag"),
    ):
        assert points[name].tolist() == [detection[source] for detection in detections], name

    # The ground truth holds six significant digits
    for name, source in (
        ("azimuth", "azimuth_angle"),
        ("azimuth_std", "azimuth_angle_std"),
        ("elevation", "elevation_angle"),
        ("elevation_std", "elevation_angle_std"),
        ("range", "range"),
        ("range_std", "range_std"),
        ("range_rate", "range_rate"),
        ("range_rate_std", "range_rate_std"),
    ):
        expected = [detection[source] for detection in detections]
        assert points[name] == pytest.approx(expected, rel=1e-5, abs=1e-9), name

    elevation, azimuth, distance = points["elevation"], points["azimuth"], points["range"]
    assert points["x"] == pytest.approx(np.cos(elevation) * np.cos(azimuth) * distance, abs=1e-4)
    assert points["y"] == pytest.approx(np.cos(elevation) * np.sin(azimuth) * distance, abs=1e-4)
    assert points["z"] == pytest.approx(np.sin(elevation) * distance, abs=1e-4)


def test_probabilities_are_not_reduced_to_0_or_1(parameters):
    (result,) = decode_all(ContinentalARS548Decoder(parameters), read_messages("1764575091"))
    points = points_of(result.pointcloud)

    for name in ("positive_predictive_value", "multi_target_probability", "ambiguity_flag"):
        assert points[name].max() <= 100
        assert np.any((points[name] > 1) & (points[name] < 100)), name


def test_stamp_is_the_receive_time_or_the_sensor_time(parameters):
    messages = read_messages("1764575091")

    (received,) = decode_all(ContinentalARS548Decoder(parameters), messages)
    stamp = received.pointcloud.header.stamp
    assert (stamp.sec, stamp.nanosec) == (1764575091, 318586000)

    parameters["use_sensor_time"] = True
    (sensed,) = decode_all(ContinentalARS548Decoder(parameters), messages)
    stamp = sensed.pointcloud.header.stamp
    assert (stamp.sec, stamp.nanosec) == (1764575091, 279250000)
    # Only the stamp differs
    assert sensed.pointcloud.data == received.pointcloud.data


def test_message_objects_and_single_packets_decode_the_same(parameters):
    messages = read_messages("1764575091")
    (expected,) = decode_all(ContinentalARS548Decoder(parameters), messages)

    decoder = ContinentalARS548Decoder(parameters)
    packets_messages = [deserialize_message(message, NebulaPackets) for message in messages]
    (from_objects,) = [result for message in packets_messages for result in decoder.decode(message)]
    assert from_objects == expected

    decoder = ContinentalARS548Decoder(parameters)
    packets = [packet for message in packets_messages for packet in message.packets]
    from_packets = [result for packet in packets for result in decoder.decode(packet)]
    from_packets += [
        result
        for packet in packets
        for result in decoder.decode(serialize_message(packet), NebulaPacket)
    ]
    assert from_packets == [expected] * 2


def test_decoded_is_iterable_and_sized(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    decoded = [
        decoder.decode(message, "nebula_msgs/msg/NebulaPackets")
        for message in read_messages("1764575091")
    ]

    assert sorted(len(batch) for batch in decoded) == [0, 0, 1]
    assert all(tuple(batch) == batch.results for batch in decoded)
    assert all(not batch.errors for batch in decoded)


def test_every_detection_list_in_a_batch_is_output_in_order(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    first, second = read_packets("1708578204"), read_packets("1764575091")
    (first_list,) = [result for packet in first for result in decoder.decode(packet)]
    (second_list,) = [result for packet in second for result in decoder.decode(packet)]
    assert first_list != second_list

    # The object lists and the status packet between the detection lists add no result
    decoded = decoder.decode(NebulaPackets(packets=second + first + second))

    assert list(decoded) == [second_list, first_list, second_list]
    assert not decoded.errors


def test_sensor_status_comes_from_the_status_packet(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    assert decoder.sensor_status is None

    decode_all(decoder, read_messages("1764575091"))
    assert decoder.sensor_status == ARS548SensorStatus(
        firmware_version="5.40.4", timestamp_sync_status="1:SYNC_OK"
    )

    decoder.reset()
    assert decoder.sensor_status is None


def test_recording_without_status_packet_has_no_sensor_status(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    decode_all(decoder, read_messages("1708578204"))
    assert decoder.sensor_status is None


@pytest.mark.parametrize("data", [b"", b"\x00" * 7, b"\xff" * 64])
def test_packets_that_are_not_ars548_messages_are_counted(parameters, data):
    decoder = ContinentalARS548Decoder(parameters)
    packets = NebulaPackets(packets=[NebulaPacket(data=data), NebulaPacket(data=data)])

    decoded = decoder.decode(packets)

    assert len(decoded) == 0
    assert dict(decoded.errors) == {ARS548DecodeError.PACKET_PARSE_FAILED: 2}


def test_truncated_detection_list_is_counted(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    packets = read_packets("1764575091")
    (detection_packet,) = [packet for packet in packets if len(decoder.decode(packet)) == 1]
    detection_packet.data = detection_packet.data[:-1]

    decoded = decoder.decode(detection_packet)

    assert len(decoded) == 0
    assert dict(decoded.errors) == {ARS548DecodeError.PACKET_PARSE_FAILED: 1}


@pytest.mark.parametrize("number_of_detections", [801, 5000, 0xFFFFFFFF])
def test_detection_list_with_more_detections_than_it_holds_is_counted(
    parameters, number_of_detections
):
    decoder = ContinentalARS548Decoder(parameters)
    packets = read_packets("1764575091")
    (detection_packet,) = [packet for packet in packets if len(decoder.decode(packet)) == 1]
    # The count is followed by the two alignment corrections, the alignment status and 14 reserved
    # bytes. A detection list holds up to 800 detections.
    data = bytearray(detection_packet.data)
    data[-27:-23] = number_of_detections.to_bytes(4, "big")
    detection_packet.data = bytes(data)

    decoded = decoder.decode(detection_packet)

    assert len(decoded) == 0
    assert dict(decoded.errors) == {ARS548DecodeError.PACKET_PARSE_FAILED: 1}


def test_errors_do_not_carry_over_to_the_next_batch(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    decoder.decode(NebulaPacket(data=b"\x00" * 7))

    decoded = [
        decoder.decode(message, "nebula_msgs/msg/NebulaPackets")
        for message in read_messages("1764575091")
    ]
    assert all(not batch.errors for batch in decoded)


@pytest.mark.parametrize("missing", ["frame_id", "sensor_model", "use_sensor_time"])
def test_missing_parameter_is_rejected(parameters, missing):
    del parameters[missing]
    with pytest.raises(ValueError, match=f"Missing parameter: {missing}"):
        ContinentalARS548Decoder(parameters)


@pytest.mark.parametrize(
    "key, value", [("frame_id", 1), ("use_sensor_time", "yes"), ("sensor_model", None)]
)
def test_parameter_of_the_wrong_type_is_rejected(parameters, key, value):
    parameters[key] = value
    with pytest.raises(ValueError, match=f"Invalid value for parameter {key}"):
        ContinentalARS548Decoder(parameters)


@pytest.mark.parametrize("sensor_model", ["SRR520", "Pandar128E4X", "not a sensor"])
def test_other_sensor_model_is_rejected(parameters, sensor_model):
    parameters["sensor_model"] = sensor_model
    with pytest.raises(ValueError, match="sensor_model has to be ARS548"):
        ContinentalARS548Decoder(parameters)


def test_message_type_has_to_fit_the_message(parameters):
    decoder = ContinentalARS548Decoder(parameters)
    message, *_ = read_messages("1764575091")

    with pytest.raises(TypeError, match="message_type is required"):
        decoder.decode(message)
    with pytest.raises(TypeError, match="message_type has to be one of"):
        decoder.decode(message, "pandar_msgs/msg/PandarScan")
    with pytest.raises(TypeError, match="message_type is only for serialized messages"):
        decoder.decode(deserialize_message(message, NebulaPackets), NebulaPackets)
    with pytest.raises(TypeError, match="expected a serialized message"):
        decoder.decode("not a message")
    with pytest.raises(ValueError, match="Could not deserialize"):
        decoder.decode(b"", NebulaPackets)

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

from copy import deepcopy
import hashlib
import importlib.util
import logging
import os
from pathlib import Path
import struct
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from nebula_msgs.msg import NebulaPacket
from nebula_msgs.msg import NebulaPackets
import numpy as np
import pytest
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField

from nebula_py import DecodeError
from nebula_py import DecodeResult
from nebula_py import SeyondDecoder
from nebula_py import load_parameters

_fixtures_path = next(Path(os.environ["NEBULA_PY_TEST_BINDIR"]).glob("_seyond_fixtures*.so"))
_spec = importlib.util.spec_from_file_location("_seyond_fixtures", _fixtures_path)
_fixtures = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_fixtures)

MODELS = ["FalconK", "RobinW", "RobinE1X", "HummingbirdD1"]
SEYOND_SHARE = Path(get_package_share_directory("nebula_seyond"))


def synthetic_hummingbird_table(directory):
    table = directory / "synthetic_angle_table.bin"
    table.write_bytes(bytes(10 + 192 * 256 * 4))
    return str(table)


# Models that stream only compact packets need an angle table. A zeroed table of the
# Hummingbird size also covers the smaller Robin Elite table of the Robin E1X.
COMPACT_ONLY = ("RobinE1X", "HummingbirdD1")


def calibration_for(model, directory):
    return (
        {"calibration_file": synthetic_hummingbird_table(directory)}
        if model in COMPACT_ONLY
        else {}
    )


def test_decode_error_is_vendor_neutral_and_reexported_by_hesai():
    from nebula_py import hesai
    from nebula_py import outputs
    from nebula_py import seyond

    assert hesai.DecodeError is outputs.DecodeError is seyond.DecodeError is DecodeError
    assert DecodeError.__module__ == "nebula_py.outputs"
    assert "DecodeError" in hesai.__all__
    assert [(error.name, error.value) for error in DecodeError] == [
        ("PACKET_PARSE_FAILED", 0),
        ("DRIVER_NOT_OK", 1),
        ("INVALID_PACKET_SIZE", 2),
        ("PACKET_IGNORED", 3),
    ]


@pytest.mark.parametrize("native_worker", [False, True])
def test_native_logger_acquires_gil(native_worker):
    records = []

    class RecordingHandler(logging.Handler):
        def emit(self, record):
            records.append((record.name, record.levelno, record.getMessage()))

    handler = RecordingHandler()
    loggers = [logging.getLogger(name) for name in ("nebula.test", "nebula.test.child")]
    previous = [(logger.level, logger.propagate, logger.disabled) for logger in loggers]
    for logger in loggers:
        logger.addHandler(handler)
        logger.setLevel(logging.DEBUG)
        logger.propagate = False
        logger.disabled = False
    try:
        _fixtures.log_without_gil(native_worker)
    finally:
        for logger, (level, propagate, disabled) in zip(loggers, previous):
            logger.removeHandler(handler)
            logger.setLevel(level)
            logger.propagate = propagate
            logger.disabled = disabled
        handler.close()
    assert records == [
        ("nebula.test", logging.DEBUG, "debug from native code"),
        ("nebula.test", logging.INFO, "info from native code"),
        ("nebula.test", logging.WARNING, "warning from native code"),
        ("nebula.test", logging.ERROR, "error from native code"),
        ("nebula.test.child", logging.INFO, "child from native code"),
    ]


def test_cloud_conversion_failure_requires_reset_before_retry():
    decoder = SeyondDecoder(
        {
            "sensor_model": "FalconK",
            "frame_id": "lidar",
            "return_mode": "Single",
            "use_sensor_time": True,
        }
    )
    valid = NebulaPacket(data=_fixtures.packets("FalconK")[0])
    valid.stamp.sec = 200
    invalid = NebulaPacket(data=_fixtures.falcon_out_of_range()[0])
    invalid.stamp.sec = 201
    with pytest.raises(ValueError, match="Cloud timestamp exceeds"):
        decoder.decode(NebulaPackets(packets=[valid, invalid]))
    with pytest.raises(ValueError, match="backwards"):
        decoder.decode(valid)
    decoder.reset()
    assert len(decoder.decode(valid)) == 1


@pytest.fixture(params=MODELS)
def case(request, tmp_path):
    model = request.param
    parameters = {
        "sensor_model": model,
        "frame_id": "offline_lidar",
        "return_mode": "Single",
        "use_sensor_time": True,
    }
    parameters.update(calibration_for(model, tmp_path))

    def create():
        return SeyondDecoder(parameters)

    packets = []
    for index, payload in enumerate(_fixtures.packets(model)):
        packet = NebulaPacket(data=payload)
        packet.stamp.sec = 200 + index
        packets.append(packet)
    return model, parameters, create, packets


def cloud_metadata(cloud):
    return (
        cloud.header,
        cloud.height,
        cloud.width,
        tuple((field.name, field.offset, field.datatype, field.count) for field in cloud.fields),
        cloud.is_bigendian,
        cloud.point_step,
        cloud.row_step,
        cloud.is_dense,
    )


def assert_clouds_equal(actual, expected):
    """Compare every message field and payload byte, not unspecified CDR alignment bytes."""
    actual, expected = list(actual), list(expected)
    assert len(actual) == len(expected), "cloud count"
    for index, (left, right) in enumerate(zip(actual, expected)):
        assert cloud_metadata(left.pointcloud) == cloud_metadata(
            right.pointcloud
        ), f"cloud {index} metadata"
        left_data, right_data = bytes(left.pointcloud.data), bytes(right.pointcloud.data)
        assert len(left_data) == len(right_data), f"cloud {index} data length"
        if left_data != right_data:
            offset = next(i for i, (a, b) in enumerate(zip(left_data, right_data)) if a != b)
            raise AssertionError(
                f"cloud {index} data byte {offset}: {left_data[offset]} != {right_data[offset]}"
            )


def test_cloud_comparison_ignores_only_cdr_alignment_padding():
    cloud = PointCloud2()
    cloud.header.frame_id = "x"
    cloud.height = 1
    cloud.width = 1
    cloud.point_step = 4
    cloud.row_step = 4
    cloud.data = b"\x01\x02\x03\x04"
    encoded = bytearray(serialize_message(cloud))
    # CDR encapsulation (4), Time (8), string length (4), and "x\0" (2).
    # Height starts at offset 20; offsets 18/19 are alignment, not message fields.
    encoded[18] ^= 0xFF
    encoded[19] ^= 0xFF
    restored = deserialize_message(bytes(encoded), PointCloud2)
    assert_clouds_equal([DecodeResult(cloud, None)], [DecodeResult(restored, None)])


@pytest.mark.parametrize("difference", ["header", "fields", "data"])
def test_cloud_comparison_detects_differences_with_bounded_diagnostics(difference):
    original = PointCloud2()
    original.data = bytes(100000)
    changed = deepcopy(original)
    if difference == "header":
        changed.header.frame_id = "different"
    elif difference == "fields":
        changed.fields = [PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1)]
    else:
        changed.data[50000] = 1
    with pytest.raises(AssertionError) as error:
        assert_clouds_equal([DecodeResult(original, None)], [DecodeResult(changed, None)])
    assert len(str(error.value)) < 1024
    if difference == "data":
        assert "data byte 50000" in str(error.value)


@pytest.mark.parametrize("mode", ["None", "Intensity", "Reflectivity"])
def test_all_reflectance_modes_decode(case, mode):
    _, parameters, _, packets = case
    decoder = SeyondDecoder(parameters | {"reflectance_mode": mode})
    result = decoder.decode(NebulaPackets(packets=packets))
    assert len(result) == 3
    assert not result.errors
    assert all(item.pointcloud.width > 0 for item in result)


def test_batching_serialization_and_reset_are_equivalent(case):
    model, _, create, packets = case
    assert not rclpy.ok()
    reference = create().decode(NebulaPackets(packets=packets))
    assert len(reference) == 3
    assert not reference.errors
    for result in reference:
        assert result.pointcloud.width * result.pointcloud.height > 0
        assert result.pointcloud.header.frame_id == "offline_lidar"
        assert result.lost_packets is None
        assert result.keep_mask is None

    decoder = create()
    individual = [result for packet in packets for result in decoder.decode(packet)]
    assert_clouds_equal(individual, reference)
    with pytest.raises(ValueError, match="backwards"):
        decoder.decode(NebulaPackets(packets=packets))
    decoder.reset()
    serialized = decoder.decode(serialize_message(NebulaPackets(packets=packets)), NebulaPackets)
    assert_clouds_equal(serialized, reference)
    assert not rclpy.ok()


def test_rejected_batch_does_not_change_state(case):
    _, _, create, packets = case
    decoder = create()
    with pytest.raises(ValueError, match="backwards"):
        decoder.decode(NebulaPackets(packets=[packets[1], packets[0]]))
    for sec, nanosec in [(-1, 0), (200, 1000000000)]:
        invalid = NebulaPacket(data=packets[0].data)
        invalid.stamp.sec = sec
        invalid.stamp.nanosec = nanosec
        with pytest.raises(ValueError):
            decoder.decode(NebulaPackets(packets=[packets[0], invalid]))
    assert_clouds_equal(
        decoder.decode(NebulaPackets(packets=packets)),
        create().decode(NebulaPackets(packets=packets)),
    )


def test_errors_are_counted_and_bad_calls_do_not_decode(case):
    _, _, create, packets = case
    decoder = create()
    with pytest.raises(TypeError):
        decoder.decode(b"")
    with pytest.raises(ValueError):
        decoder.decode(b"", "nebula_msgs/msg/NebulaPacket")
    with pytest.raises(TypeError):
        decoder.decode(packets[0], NebulaPacket)
    bad = NebulaPacket(data=b"bad packet")
    bad.stamp.sec = 1
    result = decoder.decode(bad)
    assert result.errors == {DecodeError.PACKET_PARSE_FAILED: 1}
    assert not result.results
    assert_clouds_equal(
        decoder.decode(NebulaPackets(packets=packets)),
        create().decode(NebulaPackets(packets=packets)),
    )


def stamped(payloads):
    """Packets received before those of the case fixture."""
    packets = []
    for index, payload in enumerate(payloads):
        packet = NebulaPacket(data=payload)
        packet.stamp.sec = 100 + index
        packets.append(packet)
    return NebulaPackets(packets=packets)


@pytest.mark.parametrize("item_type", [2, 3, 255])
def test_intact_packets_without_point_cloud_data_are_ignored(case, item_type):
    model, _, create, packets = case
    decoder = create()
    # Vendor messages/logs and unknown intact types preserve the same Python contract.
    result = decoder.decode(stamped(_fixtures.packets(model, item_type)))
    assert result.errors == {DecodeError.PACKET_IGNORED: 3}
    assert not result.results
    assert_clouds_equal(
        decoder.decode(NebulaPackets(packets=packets)),
        create().decode(NebulaPackets(packets=packets)),
    )


@pytest.mark.parametrize(
    "model,other", [("RobinW", "RobinE1X"), ("RobinE1X", "RobinW"), ("RobinW", "HummingbirdD1")]
)
def test_point_clouds_of_another_model_are_ignored(model, other, tmp_path):
    decoder = SeyondDecoder(
        {
            "sensor_model": model,
            "frame_id": "lidar",
            "return_mode": "Single",
            **calibration_for(model, tmp_path),
        }
    )
    result = decoder.decode(stamped(_fixtures.packets(other)))
    assert result.errors == {DecodeError.PACKET_IGNORED: 3}
    assert not result.results


@pytest.mark.parametrize("model,compact_type", [("RobinW", 13), ("RobinE1X", 19)])
def test_compact_packets_without_calibration_are_counted_separately(model, compact_type, tmp_path):
    # RobinE1X gets an Elite-sized table, too small for E2X compact items.
    decoder = SeyondDecoder(
        {
            "sensor_model": model,
            "frame_id": "lidar",
            "return_mode": "Single",
            **calibration_for(model, tmp_path),
        }
    )
    result = decoder.decode(stamped(_fixtures.compact_packets(compact_type)))
    assert result.errors == {DecodeError.DRIVER_NOT_OK: 3}
    assert not result.results


def test_error_kinds_are_counted_per_batch(case):
    model, _, create, _ = case
    decoder = create()
    corrupt = bytearray(_fixtures.packets(model)[0])
    corrupt[-1] ^= 0xFF
    batch = stamped([bytes(corrupt), b"short", *_fixtures.packets(model, 255)[:2]])
    result = decoder.decode(batch)
    assert result.errors == {DecodeError.PACKET_PARSE_FAILED: 2, DecodeError.PACKET_IGNORED: 2}


@pytest.mark.parametrize("model", MODELS)
def test_shipped_parameter_files(model, tmp_path):
    path = SEYOND_SHARE / "config" / f"{model}.param.yaml"
    overrides = {}
    if model in COMPACT_ONLY:
        # The shipped file names no calibration, which compact-only models require.
        with pytest.raises(ValueError, match="calibration file"):
            SeyondDecoder(load_parameters(path))
        overrides["calibration_file"] = synthetic_hummingbird_table(tmp_path)
    parameters = load_parameters(path, overrides)
    assert parameters["sensor_model"] == model
    result = SeyondDecoder(parameters).decode(stamped(_fixtures.packets(model)))
    assert len(result) == 3
    assert not result.errors
    for scan in result:
        assert scan.pointcloud.header.frame_id == parameters["frame_id"]
        assert scan.pointcloud.width * scan.pointcloud.height > 0


def test_configuration_errors_and_calibration_policy(case):
    model, parameters, create, _ = case
    invalid = dict(parameters, frame_id="")
    with pytest.raises(ValueError):
        SeyondDecoder(invalid)
    assert create() is not None


def test_hummingbird_rejects_truncated_calibration(tmp_path):
    table = tmp_path / "truncated.bin"
    table.write_bytes(bytes(20))
    with pytest.raises(ValueError, match="dimensions"):
        SeyondDecoder(
            {
                "sensor_model": "HummingbirdD1",
                "frame_id": "lidar",
                "return_mode": "Single",
                "calibration_file": str(table),
            }
        )


@pytest.mark.parametrize(
    "model,fixture_var,calibration_var",
    [
        ("RobinW", "NEBULA_PY_ROBIN_W_FIXTURE", "NEBULA_PY_ROBIN_W_CALIBRATION"),
        ("RobinE1X", "NEBULA_PY_ROBIN_E1X_FIXTURE", "NEBULA_PY_ROBIN_E1X_CALIBRATION"),
        ("FalconK", "NEBULA_PY_FALCON_K_FIXTURE", None),
        (
            "HummingbirdD1",
            "NEBULA_PY_HUMMINGBIRD_D1_FIXTURE",
            "NEBULA_PY_HUMMINGBIRD_D1_CALIBRATION",
        ),
    ],
)
def test_recordings_are_finite_and_batch_invariant(model, fixture_var, calibration_var):
    path = os.environ.get(fixture_var)
    calibration = os.environ.get(calibration_var) if calibration_var else None
    if not path or (calibration_var and not calibration):
        pytest.skip("Optional local capture/calibration not supplied")
    data = []
    with open(path, "rb") as stream:
        while header := stream.read(4):
            assert len(header) == 4
            port, length = struct.unpack("<HH", header)
            payload = stream.read(length)
            assert len(payload) == length
            packet = NebulaPacket(data=payload)
            packet.stamp.sec = 200 + len(data)
            data.append(packet)
    parameters = {
        "sensor_model": model,
        "frame_id": "lidar",
        "use_sensor_time": True,
        "return_mode": "Single",
    }
    if calibration:
        parameters["calibration_file"] = calibration
    decoder = SeyondDecoder(parameters)

    def replay(batch_size):
        digests = []
        points = 0
        for start in range(0, len(data), batch_size):
            result = decoder.decode(
                serialize_message(NebulaPackets(packets=data[start : start + batch_size])),
                "nebula_msgs/msg/NebulaPackets",
            )
            for scan in result:
                cloud = scan.pointcloud
                count = cloud.width * cloud.height
                assert count > 0
                fields = {field.name: field.offset for field in cloud.fields}
                dtype = np.dtype(
                    {
                        "names": ["x", "y", "z"],
                        "formats": ["<f4"] * 3,
                        "offsets": [fields[name] for name in ("x", "y", "z")],
                        "itemsize": cloud.point_step,
                    }
                )
                xyz = np.ndarray((count,), dtype=dtype, buffer=cloud.data)
                assert all(np.isfinite(xyz[name]).all() for name in ("x", "y", "z"))
                assert scan.lost_packets is None
                digests.append((cloud_metadata(cloud), hashlib.sha256(bytes(cloud.data)).digest()))
                points += count
        return digests, points

    reference = replay(1)
    assert reference[0] and reference[1] > 1000
    decoder.reset()
    assert replay(127) == reference
    assert not rclpy.ok()


def test_import_and_decoding_do_not_initialize_ros():
    subprocess.run(
        [
            sys.executable,
            "-c",
            "import rclpy; from nebula_py import SeyondDecoder; "
            "d = SeyondDecoder(dict(sensor_model='FalconK', frame_id='lidar', return_mode='Single')); "
            "assert not rclpy.ok(); d.reset(); assert not rclpy.ok()",
        ],
        check=True,
    )


@pytest.mark.parametrize("key", ["sensor_model", "frame_id", "return_mode"])
def test_each_required_parameter(case, key):
    model, parameters, _, _ = case
    invalid = parameters.copy()
    del invalid[key]
    with pytest.raises(ValueError, match=f"Missing parameter: {key}"):
        SeyondDecoder(invalid)


@pytest.mark.parametrize(
    "option,value",
    [
        ("point_filters", [{"type": "range"}]),
        ("min_range", 0),
        ("max_range", 100),
        ("cloud_min_angle", 0),
        ("cloud_max_angle", 360),
        ("fov", {}),
        ("use_sensor_time", "true"),
        ("use_sensor_time", 1),
        ("sensor_model", "unsupported"),
        ("frame_id", 42),
        ("return_mode", "unsupported"),
    ],
)
def test_unsupported_options_and_invalid_types(case, option, value):
    model, parameters, _, _ = case
    invalid = parameters | {option: value}
    with pytest.raises(ValueError):
        SeyondDecoder(invalid)


@pytest.mark.parametrize("option", ["point_filters", "min_range", "fov"])
def test_unsupported_options_are_named(case, option):
    _, parameters, _, _ = case
    with pytest.raises(ValueError, match=f"^SeyondDecoder does not support {option}$"):
        SeyondDecoder(parameters | {option: 1})


def test_configuration_settings_read_back_as_parameter_values():
    from nebula_py._seyond_pybind import SeyondSensorConfiguration

    config = SeyondSensorConfiguration()
    assert (config.sensor_model, config.return_mode, config.reflectance_mode) == (
        None,
        "Single",
        "Reflectivity",
    )
    for setting, values in [
        ("sensor_model", MODELS),
        ("return_mode", ["Single", "Dual", "StrongestFurthest"]),
        ("reflectance_mode", ["None", "Intensity", "Reflectivity"]),
    ]:
        for value in values:
            setattr(config, setting, value)
            assert getattr(config, setting) == value
    config.sensor_model = "robin_e1x"
    config.return_mode = "3"
    assert (config.sensor_model, config.return_mode) == ("RobinE1X", "StrongestFurthest")
    config.sensor_model = "unsupported"
    config.return_mode = "unsupported"
    assert (config.sensor_model, config.return_mode) == (None, None)


@pytest.mark.parametrize("value", [None, 42, []])
def test_calibration_path_requires_string(value):
    with pytest.raises(ValueError, match="string"):
        SeyondDecoder(
            {
                "sensor_model": "RobinW",
                "frame_id": "lidar",
                "return_mode": "Single",
                "calibration_file": value,
            }
        )


def test_missing_calibration_file():
    with pytest.raises(ValueError, match="calibration"):
        SeyondDecoder(
            {
                "sensor_model": "RobinW",
                "frame_id": "lidar",
                "return_mode": "Single",
                "calibration_file": "/no/such/calibration/file",
            }
        )


@pytest.mark.parametrize("value", [None, 1, [], object()])
def test_decode_rejects_non_messages_without_state_changes(case, value):
    _, _, create, packets = case
    decoder = create()
    with pytest.raises(TypeError):
        decoder.decode(value)
    assert_clouds_equal(
        decoder.decode(NebulaPackets(packets=packets)),
        create().decode(NebulaPackets(packets=packets)),
    )


def test_cdr_single_packets_empty_batches_and_error_aggregation(case):
    _, _, create, packets = case
    decoder = create()
    empty = decoder.decode(NebulaPackets())
    assert not empty.results and not empty.errors
    reference = create().decode(NebulaPackets(packets=packets))
    actual = [
        scan
        for packet in packets
        for scan in decoder.decode(serialize_message(packet), "nebula_msgs/msg/NebulaPacket")
    ]
    assert_clouds_equal(actual, reference)
    decoder.reset()
    bad = NebulaPacket(data=b"invalid packet")
    bad.stamp.sec = 1
    errors = decoder.decode(NebulaPackets(packets=[bad, bad])).errors
    assert errors == {DecodeError.PACKET_PARSE_FAILED: 2}
    with pytest.raises(TypeError):
        errors[DecodeError.PACKET_PARSE_FAILED] = 0
    decoder.reset()
    assert_clouds_equal(decoder.decode(NebulaPackets(packets=packets)), reference)


@pytest.mark.parametrize("message_type", [None, "sensor_msgs/msg/PointCloud2", [], PointCloud2])
def test_cdr_requires_known_type(case, message_type):
    _, _, create, packets = case
    with pytest.raises(TypeError):
        create().decode(serialize_message(packets[0]), message_type)

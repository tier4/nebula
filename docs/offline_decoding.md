# Offline Decoding

The optional `nebula_py` package exposes `RobosenseDecoder` for E1/EM4/EMX and
`SeyondDecoder` for FalconK/RobinW/RobinE1X/HummingbirdD1. Both accept the existing YAML
decoder parameters through `load_parameters()`, and decode `NebulaPacket` or
`NebulaPackets` objects or serialized CDR bytes. The `nebula_py` package README contains
the complete Python API and calibration options.

```python
from nebula_py import RobosenseDecoder, load_parameters

decoder = RobosenseDecoder(load_parameters("E1.param.yaml"))
for cdr_bytes in recorded_messages:
    for result in decoder.decode(cdr_bytes, "nebula_msgs/msg/NebulaPackets"):
        pointcloud = result.pointcloud
```

The Robosense E1, EM4 and EMX and Seyond FalconK, RobinW, RobinE1X and HummingbirdD1
decoders can run as synchronous C++ libraries without a ROS node, executor, timer,
network socket, or live device. The ROS wrappers and offline callers use the same
packet decoding implementations, configuration validation, and calibration helpers.

This is node-free decoding, not a promise of a ROS-free build or Python installation.
The packages are built through the normal workspace toolchain. Language bindings and
ROS message conversion belong outside the decoder libraries.

## Shared Contracts

`validate_decoder_settings()` is overloaded for `RobosenseSensorConfiguration` and
`SeyondSensorConfiguration`. It validates only the settings used for decoding. An
offline caller does not need sensor IP addresses, UDP ports, PTP setup, or a running
ROS context. Invalid settings fail before decoding starts.

For Robosense, `make_directional_calibration()` selects nominal calibration dimensions
and `directional_calibration_ready()` checks a decoded calibration's dimensions. The
same helpers are used by the ROS wrapper. Nominal calibration must not be represented
as sensor-calibrated geometry. Retrieve actual calibration from recorded DIFOP packets
using `RobosenseInfoDriver`; this requires no hardware interface.

For Seyond, `SeyondCalibrationData::load_from_file()` loads local calibration. Enhanced
packets carry beam angles; compact packets require the matching model's angle table.
The offline path must not attempt to fetch missing calibration from a live sensor.

The configuration types are not a separate JSON configuration contract. A binding can
map the existing ROS YAML parameters into those types, using only decoding settings
and ignoring hardware configuration. Do not duplicate packet parsing, calibration
projection, or decoder validation in Python.

## Packet Interfaces

- `RobosenseDriver::decode_packet(payload, receive_timestamp_ns)` reports rejected
  packets separately from valid packets that have not yet completed a scan. Successful
  results contain a cloud and its timestamp, or an empty cloud when a frame is incomplete.
  The existing `parse_cloud_packet()` tuple interface remains available.
- `SeyondDecoder::unpack(payload, receive_timestamp_ns)` reports unpacked point counts
  and frame completion; its callback delivers completed native clouds and nanosecond
  timestamps. Telemetry distinguishes invalid, unsupported and uncalibrated packets.

Always supply recorded receive timestamps when selecting host time. Never substitute
the current wall clock during offline replay. Robosense requires an injected logger;
bindings may forward that logger to Python's logging system. Decoder calls and output
callbacks run synchronously on the caller's thread.

## Binding Responsibilities

A thin Python adapter should accept packet messages or their serialized CDR bytes,
convert them at the language boundary, and return the same standard PointCloud2 layout
as the ROS wrapper. Message conversion may depend on ROS libraries; decoding must not
create a ROS context or require `rclpy.init()`.

Keep one decoder instance per sensor stream. Preserve state across input messages:
message boundaries need not match scan boundaries. Validate a whole batch's receive
timestamps before decoding any packet, rejecting backwards timestamps without changing
decoder state. Reset by reconstructing the native decoder with the same configuration
and calibration before replaying earlier data. An incomplete final scan is not a
completed output and must not be silently flushed.

These directional drivers do not yet provide reliable exact per-scan packet-loss
counts. Bindings must report that information as unavailable, not zero. The shared
point-filter/mask API is also incomplete; unsupported filtering must not silently
produce an apparently valid keep-mask result.

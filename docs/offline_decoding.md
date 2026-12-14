# Seyond Offline Decoding

This page covers decoding Seyond packets without a ROS 2 node. The Python interface for
Hesai sensors, `nebula_py.HesaiDecoder`, is documented in `src/nebula_py/README.md`.

## Native Contracts

The Seyond common and decoder libraries do not depend on ROS. Construct
`SeyondSensorConfiguration`, validate it with `validate_decoder_settings`, supply
`SeyondCalibrationData` when needed, and pass packet payloads and receive timestamps
to `SeyondDecoder`. These are the same native contracts used by the live wrapper.
This is a compiled C++ interface, not a runtime-loadable plugin ABI.

## Python Adapter

`nebula_py.SeyondDecoder` wraps these libraries without creating a ROS node or
context. ROS message packages and serialization remain build/runtime dependencies;
node-free does not mean ROS-free. It uses the existing ROS YAML parameter files,
not a separate JSON configuration contract:

```python
from nebula_py import SeyondDecoder, load_parameters

parameters = load_parameters("RobinW.param.yaml")
parameters["calibration_file"] = "/data/robinw-calibration.bin"
decoder = SeyondDecoder(parameters)
# packet is a nebula_msgs.msg.NebulaPacket or NebulaPackets instance.
decoded = decoder.decode(packet)
for result in decoded:
    cloud = result.pointcloud
```

`decode()` also accepts CDR bytes with an explicit `message_type` identifying
`nebula_msgs/msg/NebulaPacket` or `nebula_msgs/msg/NebulaPackets`. The supplied type
must match the bytes; incorrect serialization types are not always detectable.
Network settings do not open sockets. Compact packets require a model-matching
local calibration file. Sensor timestamps are opt-in through `use_sensor_time`;
otherwise recorded receive time is used.

Receive timestamps must be nonnegative, valid ROS times and nondecreasing across
calls. Batch timestamps are validated before decoding, but decoding/cloud-conversion
exceptions can partially advance state. Call `reset()` before retrying or replaying
older data. Reset retains configuration/calibration and discards buffered scans.
Incomplete final frames are not automatically flushed. Results are invariant to
batch partitioning for a valid ordered packet stream.

`DecodeResult.lost_packets` is `None`: no exact packet-loss count is promised.
The packets that the decoder rejects are counted by the shared `DecodeError` reasons:

| `DecodeError`         | Seyond decoder telemetry      | Packets                                                                     |
| --------------------- | ----------------------------- | --------------------------------------------------------------------------- |
| `PACKET_PARSE_FAILED` | `invalid_packets`             | Truncated or corrupt (magic number, checksum) packets, inconsistent headers |
| `PACKET_IGNORED`      | `unsupported_packets`         | Intact packets without point cloud data of the configured model and layout  |
| `DRIVER_NOT_OK`       | `missing_calibration_packets` | Compact point cloud packets that the loaded calibration cannot project      |

`INVALID_PACKET_SIZE` is not reported: the decoder counts size errors as invalid packets.

The adapter does not implement shared point filters, range/FoV filters, or keep masks;
unsupported filter settings are rejected, not silently applied. Sensor ROI is not software
filtering. See [Seyond LiDARs](seyond_lidars.md) for geometry and device limitations.

Python bindings are installed by building `nebula_py`. Tests cover serialized and
message inputs, batch partitions, timestamp admission, reset, malformed packets,
calibration, logging without a caller-held GIL, and unchanged Hesai behavior.
Optional recording tests require local captures; synthetic fixtures remain mandatory.

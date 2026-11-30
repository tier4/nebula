# nebula_py

Python bindings for decoding recorded sensor data with Nebula, without a ROS 2 node.

The decoders take the same parameters as the ROS 2 nodes and the same packet messages that the
nodes publish. They return decoded point clouds and packet-loss counts where available.
No ROS 2 node, executor or clock is involved, so the results
only depend on the inputs.

Supported decoders:

- `HesaiDecoder`: existing Hesai models; `PandarScan`, `NebulaPackets` and `NebulaPacket`.
- `RobosenseDecoder`: E1, EM4 and EMX; `NebulaPackets` and `NebulaPacket`.
- `SeyondDecoder`: FalconK, RobinW, RobinE1X and HummingbirdD1; `NebulaPackets` and `NebulaPacket`.

A sourced ROS environment is still required for serialization and message types, but
`rclpy.init()` is not required. These bindings do not claim a ROS-free installation.

```python
from nebula_py import HesaiDecoder, load_parameters

decoder = HesaiDecoder(load_parameters("Pandar128E4X.param.yaml"))

for data in messages:  # serialized messages, e.g. read with rosbag2_py
    # One result per completed scan, possibly none
    for result in decoder.decode(data, "pandar_msgs/msg/PandarScan"):
        cloud = result.pointcloud  # sensor_msgs.msg.PointCloud2
        if result.lost_packets:
            ...
```

[`examples/decode_hesai_bag.py`](examples/decode_hesai_bag.py) is a runnable version that reads a
rosbag and logs the points per scan, packet loss and decode errors. Without arguments, it decodes a
recording from the test resources of `nebula_hesai`:

```bash
python3 src/nebula_py/examples/decode_hesai_bag.py [--bag BAG] [--params PARAMS] [--topic TOPIC]
```

- Messages can be passed serialized, as rosbags store them, together with their type: the type
  name that the bag stores, or the message class. Message objects (`decoder.decode(message)`) work
  as well, but are slower, since the decoder serializes them internally before decoding them.
- Packets are the unit of work, the messages are only containers. Scans do not have to be aligned
  with messages.
- `lost_packets` is the number of packets lost since the previous scan. It is `None` for sensor
  models that do not support packet loss detection.
- Packets have to be fed in the order they were received. Call `decoder.reset()` before feeding
  data from an earlier time.
- `decoder.decode(...).errors` counts the packets that could not be decoded.
- With `HesaiDecoder(parameters, filters_as_mask=True)`, the downsample mask in `parameters` does
  not drop points. Instead, `result.keep_mask`, a NumPy bool array, flags the points that it keeps.
  These are exactly the points that decoding without `filters_as_mask` outputs. The FoV applies as
  usual. Without a downsample mask, `keep_mask` is `None`.
- Log messages go to Python's `logging`, under `nebula_py`.

`load_parameters` removes the `/**: ros__parameters:` root of a parameter file and resolves the
`$(find-pkg-share ...)` and `$(var ...)` substitutions that Nebula's parameter files use. A plain
dict with the same layout works as well.

## Directional LiDARs

```python
from nebula_py import RobosenseDecoder, SeyondDecoder, load_parameters

decoder = RobosenseDecoder(load_parameters("E1.param.yaml"))
for data in messages:
    for result in decoder.decode(data, "nebula_msgs/msg/NebulaPackets"):
        cloud = result.pointcloud
        assert result.lost_packets is None

parameters = load_parameters("RobinW.param.yaml", overrides={
    "calibration_file": "/data/robin_w/anglehv_table.bin",
    "use_sensor_time": True,
})
decoder = SeyondDecoder(parameters)
```

Both classes invoke the same native packet decoders and validation used by the ROS
wrappers. They do not open sockets or configure a device, PTP, ROI, or frame rate.
Hardware-only parameters in YAML are ignored; no separate JSON configuration is needed.

### Calibration

E1 uses direction vectors in its data packets. EM4 and EMX require recorded calibration:
pass raw DIFOP UDP payloads using `calibration_packets=[payload, ...]` at construction.
Directional ROS info is recorded as `NebulaPacket` on `robosense_info_packets_extended`;
extract `bytes(message.data)`, not its CDR envelope, for calibration. The native info decoder and
calibration helpers select and validate the calibration. Each reset retains it.

Without complete DIFOP calibration, construction fails by default. The explicit
`allow_nominal_calibration=True` option permits SDK nominal angles for exploratory
replay, but this is not sensor-calibrated geometry and should not be used to certify
accuracy. Calibration packets are supplied before MSOP replay; the adapter does not
apply live calibration changes while a scan is being assembled.

Seyond loads `calibration_file` locally. Enhanced Robin packets can decode without an
angle table; compact packets without a sufficient table are rejected and counted as
parse errors. Hummingbird requires a sufficient table at construction. No missing
calibration is fetched from a sensor during offline decoding.

### Timing and Results

Set `use_sensor_time=True` to use device timestamps or `False` for recorded receive
time. Without an explicit setting, Robosense uses the synchronization status of the
supplied DIFOP bootstrap packets, as the live driver does; without DIFOP it uses receive
time. That selection is fixed for the offline session, not updated by later live clock
transitions. Explicit settings override it. Seyond defaults to receive time. Packet batching
does not change outputs; input receive timestamps must never decrease, even when using
device time. A malformed envelope or backwards batch is rejected before any of its
packets changes decoder state. This is admission validation, not a transactional decode:
an exception during packet decoding or cloud conversion can leave earlier packets applied.
Call `reset()` before retrying a failed decode or replaying earlier data.
The message type must match the serialized input. CDR bytes do not carry sufficient
type identity to reliably reject every incorrectly labelled envelope.

`lost_packets` is always `None` for these seven models: their current counters do not
provide reliable exact per-scan loss counts. Invalid or unsupported directional packets
are counted as `DecodeError.PACKET_PARSE_FAILED`; a valid incomplete scan is not an
error. Malformed CDR raises `ValueError`, unsupported message types raise `TypeError`,
and invalid settings or calibration raise `ValueError`.

The final incomplete scan is not flushed. Shared point-filter/mask support is not
implemented for these adapters: nonempty `point_filters`, software range and FoV
settings are rejected rather than silently ignored. Native model range limits still apply.
No `filters_as_mask` option is exposed for these models.
Their `DecodeResult.keep_mask` is always `None`; Hesai's mask-output support is unchanged.
Existing hardware/firmware and packet-format limitations still apply.

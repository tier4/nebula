# nebula_py

Python bindings for decoding recorded sensor data with Nebula, without a ROS 2 node.

The decoders take the same parameters as the ROS 2 nodes and the same packet messages that the
nodes publish. They return the point clouds the nodes would publish, each with the number of packets
that were lost while it was received. No ROS 2 node, executor or clock is involved, so the results
only depend on the inputs.

Supported so far: Hesai LiDARs (`PandarScan`, `NebulaPackets` and `NebulaPacket`).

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

## Seyond

`SeyondDecoder` supports FalconK, RobinW, RobinE1X, and HummingbirdD1 using the same
native decoder as the ROS wrapper. Pass the shipped YAML through `load_parameters`
or supply a plain parameter dictionary. Network settings do not open connections;
compact packet formats require a local model-matching `calibration_file`, so RobinE1X and
HummingbirdD1, which stream only compact packets, always need one.

```python
from nebula_py import SeyondDecoder, load_parameters

decoder = SeyondDecoder(load_parameters("RobinW.param.yaml"))
decoded = decoder.decode(message)  # NebulaPacket or NebulaPackets
for result in decoded:
    cloud = result.pointcloud
```

CDR input requires `message_type="nebula_msgs/msg/NebulaPackets"` (or the single
packet type). Valid, nondecreasing receive timestamps are checked before processing
a batch. Decode/conversion failures can still partially advance state: call `reset()`
before retrying or replaying older data. Incomplete final frames are not flushed.
`lost_packets` is `None`; point filters, software range/FoV filters, and keep masks
are not supported by this adapter. Unsupported filter parameters are rejected.
`errors` counts corrupt packets as `PACKET_PARSE_FAILED`, intact packets without point
cloud data of the configured model as `PACKET_IGNORED`, and compact packets that the
calibration cannot project as `DRIVER_NOT_OK`.

No ROS node/context is created, but ROS serialization and message packages remain
dependencies. See [Seyond offline decoding](../../docs/offline_decoding.md) for contracts
and [Seyond LiDARs](../../docs/seyond_lidars.md) for device validation limits.

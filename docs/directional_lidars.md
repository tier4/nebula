# Directional LiDARs

Directional LiDARs assemble frames from device frame identifiers or packet sequences,
not a rotating azimuth crossing. Mechanical settings such as motor speed, scan phase,
and azimuth synchronization must not be interpreted as equivalent device controls.

The drivers below provide decoding and ROS integration, but do not yet have the same
validation or control coverage as OT128. Unsupported settings must not be treated as
successfully applied. Device firmware and packet format matter as well as model name.

## Models and Returns

| Vendor    | Models                                   | Decoded return modes                             | Important limits                                                                                                                      |
| --------- | ---------------------------------------- | ------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------- |
| Robosense | E1                                       | Strongest, single return                         | Other configured return modes are rejected.                                                                                           |
| Robosense | EM4                                      | Single first/last/strongest and interleaved dual | Only uncompressed, unsplit packets are supported. Echo order is not a strongest/second-strongest guarantee.                           |
| Robosense | EMX                                      | Single first/last/strongest and dual             | SDK and manual firmware mode encodings differ; recognized encodings are handled explicitly.                                           |
| Seyond    | FalconK, RobinW, RobinE1X, HummingbirdD1 | Single, Dual, StrongestFurthest                  | Dual selects two strongest returns; StrongestFurthest selects strongest and furthest. Actual availability depends on device firmware. |

Return labels in point clouds describe individual echoes, not the overall configured
return mode. Equal-distance dual echoes are marked identical where the packet format
allows that distinction. Do not infer sensor capabilities from the shared ReturnMode
enum alone. The decoder validates the packet format independently of the configuration.

## Startup and Calibration

Use the existing `nebula_launch.py` entry point with the model name in the table.
Model defaults and schemas are in each vendor's ROS package under `config/` and
`schema/`. `launch_hw:=false` starts decoding without connecting to a sensor.
Recordings are not included in the installation.

### Robosense E1, EM4, EMX

These sensors are configured externally, for example with RSView. Nebula consumes
MSOP data and DIFOP information and reports configuration mismatches. Configure the
device's destination addresses, ports, return mode, and clock before starting.

EM4/EMX use model-specific calibration, not the mechanical vertical/horizontal angle
CSV layout. EMX can fall back to SDK nominal angles when a recording lacks calibration
information. Nominal-angle output is not a substitute for sensor-calibrated geometry.
EM4 requires its calibration information before calibrated decoding can proceed.
Compressed and split EM4 packet layouts are rejected rather than decoded incorrectly.
The uncompressed EM4 formats accept packing-byte low bits 0 or 1, following the SDK;
reserved high bits do not cause otherwise valid packets to be rejected. This still
requires acceptance testing with an EM4 recording and the deployed firmware.

E1 reports channel/ring zero, matching the vendor SDK's single-channel packet layout.
Its blocks supply direction vectors and timing, not a verified physical beam identifier.
Block numbers must not be interpreted as separate calibrated rings.

### Seyond

The driver can retrieve the sensor's angle table and calibration metadata. A configured
local calibration file is a fallback when the angle table is unavailable. With
hardware disabled, calibration is loaded from that file directly.

Enhanced packets carry beam angles. Compact Robin and Hummingbird packets instead
require the matching model's angle table; packets without sufficient calibration are
rejected and counted. A successful connection alone does not establish calibration
readiness. A warning at startup does not mean compact data can be decoded.

`setup_sensor` controls whether the driver applies network, return, reflectance,
frame-rate, ROI, and time-source settings through the sensor control interface.
With `setup_sensor:=false`, the receiver is passive: no HTTP queries, TCP start commands,
calibration downloads or control-plane monitoring are performed. Supply a local
`calibration_file` when compact packets require one. This mode can receive an already
configured sensor or UDP replay without access to the sensor control ports.

`host_ip` selects the local bind address. Set `multicast_ip` explicitly for passive
multicast reception; an empty value uses the configured local endpoint. In active
mode, the sensor's destination may be queried when no multicast group is specified.
An unavailable or malformed query falls back to the configured endpoint and is
reported in packet diagnostics. A receiver startup failure aborts node construction.
The Hummingbird startup path does not issue the direct start command used by other
models. Multicast group membership follows the configured destination address.
Multicast packets must come from `sensor_ip`. The optional `udp_source_port` filter
defaults to `0` (any sender port), preserving existing reception behavior. Set a
nonzero value to require the sensor's known source port as well as its IP address.
Control attribute names and values are URL-encoded before transmission. Calibration
downloads have a ten-second overall deadline as well as individual receive timeouts.

## Time and PTP

Timestamp selection does not configure or prove PTP synchronization. Robosense selects sensor time
from DIFOP synchronization status and otherwise uses reception time. For Seyond,
`use_sensor_time` selects sensor time or reception time (the recorded packet timestamp
during replay), not the time the cloud is published. Per-point times remain offsets
within the assembled frame.
Directional Robosense decoders track synchronization changes during reception.
Existing Helios/Bpearl drivers retain their startup clock choice; status changes do
not recreate their decoder or discard an in-flight mechanical scan.

| Vendor                | Clock configuration                                          | Lock observation                                                                                                      | Validation remaining                                                                   |
| --------------------- | ------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------- |
| Robosense directional | External device configuration; no verified remote PTP setter | DIFOP synchronization information, including unavailable or stale information                                         | Verify E1 PTP/gPTP and EM4/EMX hardware-dependent gPTP behavior on real devices        |
| Seyond                | `time_sync` selects Host, PTP, GPS, File, or NTP             | Packet timestamp state distinguishes PTP initializing, locked, unlocked, and lost; raw control status is also exposed | Verify configuration readback, clock convergence, and lock loss/recovery on each model |

Host clock synchronization and device clock synchronization are separate deployment
requirements. A PTP profile in a parameter file is not evidence that it was applied.

## Outputs and Diagnostics

Seyond scan assembly is bounded to four million points by default. An oversized
incomplete frame is discarded, counted as `discarded_scans`, and ignored until a new
frame index or explicit first-sub-frame marker permits recovery. It is not published
as a complete cloud. Native callers can set a different positive limit when constructing
the decoder. This bound is independent of the raw packet-recording batch limit.
It is a conservative safety ceiling, not an expected frame size or a low-memory
target. Memory-constrained native applications should choose a smaller limit validated
against their device's largest frame across return modes and frame rates. The ROS
wrapper currently uses the shared default; tighter per-model defaults require verified
worst-case frame sizes for the supported firmware.

ROS wrappers publish the standard `aw_points` and `aw_points_ex` cloud topics with the
configured frame ID, as well as vendor packet topics for recording and replay. Seyond
also publishes `seyond_points`. See [Point cloud types](point_types.md) for fields.
Native/vendor cloud azimuth/elevation fields are radians; FoV configuration values
remain degrees. `aw_points_ex` retains its documented degree-valued azimuth conversion.
Seyond maps SDK axes (up, right, forward) to ROS (forward, left, up) consistently for
all models. RobinW does not add a model-specific mounting roll; express device mounting
orientation through the frame transform and validate it against a known scene.

All packet topics are relative, so they follow the node namespace:

| Models         | Scan Topic and Type                                       | Info Topic and Type                                            |
| -------------- | --------------------------------------------------------- | -------------------------------------------------------------- |
| Helios, Bpearl | `robosense_packets`: `robosense_msgs/RobosenseScan`       | `robosense_info_packets`: `robosense_msgs/RobosenseInfoPacket` |
| E1, EM4, EMX   | `robosense_packets_extended`: `nebula_msgs/NebulaPackets` | `robosense_info_packets_extended`: `nebula_msgs/NebulaPacket`  |

The legacy Robosense packet remains a fixed 1248-byte message, preserving existing
mechanical-sensor bag schemas. Variable-length directional packets use separate topics
instead of changing the existing types. Decoding continues without cloud subscribers,
preserving frame state and updating the Robosense cloud watchdog on completed frames.

Diagnostics cover packet reception, malformed or unsupported data, calibration
readiness, and available device state. Seyond sequence gaps are an estimate: legacy
firmware, reordering, and device resets prevent exact loss accounting. Neither this
estimate nor Robosense status monitoring is a complete functional-safety monitor.
Full directional packet-loss accounting still needs
implementation and acceptance testing before claiming OT128-level monitoring coverage.
Seyond does not yet expose the complete shared point-filter and range-filter parameter
surface through its ROS wrapper; its sensor ROI controls are not a substitute for that
software filtering API.

## Validation Boundaries

See [Offline decoding](offline_decoding.md) for the node-free library contracts and
the responsibilities of Python adapters.

Synthetic tests exercise packet layouts, return labels, timestamp selection, malformed
input, and calibration requirements. Optional local recordings exercise
EMX, RobinW, RobinE1X, FalconK, and HummingbirdD1 decoding. E1 and EM4 still lack
recording validation. Recorded decoding establishes neither physical
calibration accuracy nor live feature completeness.

Before production deployment, validate each device/firmware combination for every
available return mode, calibration accuracy, timestamp offsets, PTP lock and recovery,
multicast routing, packet loss/reordering, restart/shutdown, and sustained-load behavior.
Unsupported compressed formats, unverified controls, and missing safety diagnostics
remain limitations, not implicit successful operation.

# Seyond LiDARs

See [Architecture and security](design/seyond.md) for ownership, threading,
startup/data flow, bounds and deployment requirements. Sensor/decoder parameters
follow the other vendor wrappers: measurement/decoder settings support ROS runtime
updates, while connection and calibration settings require a restart.

## Runtime Parameters

`return_mode`, `reflectance_mode`, `time_sync`, `frame_rate`, `horizontal_roi`,
`vertical_roi`, `frame_id` and `use_sensor_time` are writable. The complete batch
is validated before device commands or decoder changes. For example:

```bash
ros2 param set /seyond_ros_wrapper_node frame_id lidar_front
ros2 param set /seyond_ros_wrapper_node frame_rate 10.0
```

Active mode applies changed measurement settings without restarting UDP, rewriting
network settings, fetching calibration again or saving to persistent device storage.
Replay and `setup_sensor:=false` update decoder-side settings without device commands;
they cannot change the physical sensor's return selection or timing. Update the YAML
configuration separately when settings should survive a node restart.

Updates discard the in-flight decoded scan and packet batch, and reset decoder
counters. Packet processing pauses during active control writes without holding its
processing mutex across network I/O; intervening packets are counted as
`reconfiguration_dropped_packets`. New output uses the replacement decoder and frame
metadata together. The first post-update frame can be partial when reception resumes
mid-frame, as when initially starting reception.

Device writes are not transactional. If a control operation fails after the validated
batch begins, ROS parameters remain unchanged, decoding stays paused, diagnostics
report an error and further updates require successful recovery or a node restart.
There is no promised hardware rollback. Invalid batches
rejected before device writes leave normal decoding running.

Sensor model, endpoints/ports, `launch_hw`, `setup_sensor`, `calibration_file` and
`diag_span` and `recovery_timeout` remain read-only. Changing these requires a node restart.

## Same-Process Recovery

The private `~/recover` service (`std_srvs/srv/Trigger`) recovers live reception
without replacing the ROS node or process:

```bash
ros2 service call /seyond_ros_wrapper_node/recover std_srvs/srv/Trigger '{}'
```

Recovery serializes with parameter changes, stops and joins the old receiver,
replaces the decoder and recording buffer, and restarts UDP. Active mode reapplies
the last committed configuration and refreshes calibration; unusable fetched tables
fall back to a valid configured local file. Passive mode performs no device commands
and reloads a configured local calibration file. Topic replay does not support this
service. Recovery does not issue a physical reboot or save device settings.

Publication is gated until a nonempty decoded cloud validates the restarted path;
warm-up output is discarded. `recovery_timeout` (default 10 seconds, maximum 120)
bounds that first-cloud wait **after** control setup. The entire service may also
include multiple bounded control/calibration requests, so it has no single
ten-second overall deadline. A failure stops reception, keeps decoding and parameter
updates blocked, and returns `success: false`; the service can be retried explicitly.
There is no automatic retry loop. Call from a control client, never from the UDP
callback, and restrict access to ROS control services.

A decoded cloud proves data-path operation, not calibration accuracy, PTP lock,
sensor identity, or functional-safety certification. Hardware acceptance remains
required for each model and firmware.

## Models and Returns

FalconK, RobinW, RobinE1X, and HummingbirdD1 use device frame identifiers rather
than rotating azimuth crossings. Mechanical motor-speed and scan-phase controls
do not apply. Model defaults and schemas live in `nebula_seyond/config/` and
`nebula_seyond/schema/`.

The [Seyond parameter reference](parameters/vendors/seyond/common.md) and per-model
pages under Parameters > Seyond are generated directly from those schemas.

All four decoders support `Single`, `Dual`, and `StrongestFurthest` packet modes.
`Dual` selects two strongest echoes; `StrongestFurthest` selects strongest and
furthest. Availability of these settings depends on device firmware. Point return
labels describe individual echoes, not the overall configured return mode.

## Startup and Calibration

```bash
ros2 launch nebula nebula_launch.py sensor_model:=RobinW
```

`launch_hw:=false` accepts recorded packets through the relative `seyond_packets`
topic instead of opening sensor connections. `launch_hw:=true setup_sensor:=false`
opens a passive UDP receiver: no HTTP queries, TCP start commands, calibration
downloads, or control-plane monitoring occur. This supports already configured
sensors and UDP replay without control-port access.

Packet layouts follow the vendor SDK's point conversion, and the decoder is checked
against it point by point (see Validation):

| Model         | Packet layouts                                              |
| ------------- | ----------------------------------------------------------- |
| FalconK       | Sphere blocks, with the protocol 1 or later data header     |
| RobinW        | Sphere blocks, or compact blocks with the 6-set angle table |
| RobinE1X      | Robin Elite compact blocks with the 12-set angle table      |
| HummingbirdD1 | Compact blocks with the 192 x 256 angle table               |

Sphere blocks carry each beam's angles and never use the angle table. Robin E1X
firmware that streams E2X compact blocks needs the matching 24-set table; the
vendor conversion defines no Robin E1X sphere layout, so such packets are counted
as unsupported. Compact packets require the matching model's angle table. In active mode, the driver retrieves the table
and calibration metadata, with a configured local `calibration_file` as fallback.
In passive or topic-replay mode, supply that file explicitly. Insufficient
calibration rejects packets and increments diagnostics; a successful connection
does not establish calibration readiness.

With `setup_sensor:=true`, the driver reads the sensor's network, return,
reflectance, frame-rate, ROI, and time-source settings and writes only those that
differ. The network block is never written blind: if `get_network` cannot be read,
it is left alone, and an empty `gateway` (the default) keeps the sensor's own.
`retry_hw` (default `true`) retries configuration up to five times, eight seconds
apart, before node construction fails, as the Hesai driver does.
`host_ip` selects the local bind address. Set `multicast_ip` explicitly for passive
multicast reception. In active mode, an unavailable or malformed destination query
falls back to the configured endpoint and is reported in diagnostics. Receiver
startup failure aborts node construction. Hummingbird startup does not issue the
direct start command used by the other models.

When the driver controls the sensor, and for multicast, packets must come from
`sensor_ip`; passive unicast reception accepts any sender so captures can be
replayed. If the sensor reports a unicast destination other than `host_ip`,
diagnostics say so, because setup does not move the sensor's destination. `udp_source_port` defaults to `0`
(any sender port); a nonzero value filters by sender port in every receive mode,
including passive unicast replay. Control attributes
encode query metacharacters while preserving the sensor protocol's comma-separated
values. Calibration downloads have a ten-second overall deadline.

Control settings are checked against what each model's own documentation
publishes, and an unsupported value is refused before any command is sent. A
sensor acknowledges settings it then ignores, so a readback alone does not show
that a setting took effect.

| Model         | Frame rate (Hz) | Returns                         | Time sync      | ROI centre             | Frame sync    |
| ------------- | --------------- | ------------------------------- | -------------- | ---------------------- | ------------- |
| FalconK       | 10              | Single, Dual, StrongestFurthest | Host, PTP, NTP | H [-20, 20], V [-6, 6] | not described |
| RobinW        | 10-20           | Single, Dual, StrongestFurthest | Host, PTP      | no published limit     | yes           |
| RobinE1X      | 10              | Single, Dual, StrongestFurthest | Host, PTP      | no published limit     | yes           |
| HummingbirdD1 | 10              | Single                          | Host, PTP      | no published limit     | yes           |

Every rate comes from that model's own published document: the Falcon Kinetic and
Robin-W datasheets and the Robin E1X Plus and Hummingbird D1 manuals. Robin-W is the
only one documented above 10 FPS. The vendor SDK's `lidar_util` accepts 5-20 Hz for
its `set_framerate`, but that is one tool's clamp on the shared
`motor/galvo_framerate` key, published for no particular model, so it does not widen
what a sensor's own datasheet gives; Falcon Kinetic's table marks a figure
"configurable" where it is adjustable and does not mark the frame rate.
HummingbirdD1 reports "Echo Mode: Single Echo" and so is never asked for a second
return, though its decoder still follows whatever a packet's `multi_return_mode`
declares. No model documents GPS or file-backed time synchronization, so neither is
sent. Every model's wire format carries an ROI centre, but only FalconK publishes
how far it travels; no bound is invented for the others, which accept any finite
angle and leave the decision to the device.

Frame rate `0` leaves the device unchanged, as does ROI centre `10000` and
`frame_sync_target_time` `-1`; the
[configuration tool](seyond_configuration.md) omits `--frame-rate` for the same purpose. These limits are the published ones, not
your unit's: confirm each against its firmware by readback and acceptance testing.

Every model's frame rate lives in one internal-config key, following the SDK:
`motor galvo_framerate`. `lidar_util` writes it for whatever is on the other end,
and `LidarCommunication::get_frame_rate` reads `galvo_framerate` out of the running
mode's section, which is `motor` in WORK_NORMAL. No SDK source and no manual names
a per-model key, so none is used.

## UDP PCAP Replay

The installed `replay_seyond_pcap` command reads classic microsecond-resolution
PCAP files containing IPv4/UDP, including Ethernet/VLAN or Linux cooked captures.
It reassembles IP fragments and sends complete Seyond payloads to a passive
receiver. It does not publish ROS packet messages or configure a sensor.

The launch file takes every setting except `launch_hw` from its parameter file, so
copy the model's file and edit it for replay (`host_ip: 127.0.0.1`, `udp_port: 8010`,
`setup_sensor: false`, and `calibration_file` for compact packets):

```bash
cp "$(ros2 pkg prefix nebula_seyond)/share/nebula_seyond/config/RobinW.param.yaml" replay.param.yaml
# Edit replay.param.yaml as above, then:
ros2 launch nebula_seyond seyond_launch_all_hw.xml sensor_model:=RobinW \
  config_file:=$PWD/replay.param.yaml
# In another terminal with the same installation sourced:
ros2 run nebula_seyond replay_seyond_pcap /data/robinw.pcap --ip 127.0.0.1 --port 8010
```

The passive launch keeps `launch_hw:=true` to open the UDP socket. `--rate` scales
playback speed; `--loop` repeats it; `--max-gap-ms` caps pacing gaps. `--pcap-time`
uses capture timestamps for pacing instead of packet sensor timestamps; it does
not rewrite device timestamps or preserve captured receive timestamps at the UDP
socket. For exact recorded receive-time decoding, use ROS packet-topic replay or
the Python adapter. Run `ros2 run nebula_seyond replay_seyond_pcap --help` for options.

## Time and PTP

`time_sync` selects Host or PTP, with NTP additionally supported for FalconK.
GPS and File remain protocol enum values, not supported ROS control settings.
`use_sensor_time` independently
selects device time or reception time (the recorded packet timestamp during topic
replay). Per-point times are offsets within the assembled frame, not publication
times. Packet timestamp state distinguishes PTP initializing, locked, unlocked, and
lost; raw control status is also exposed.

Selecting PTP is not proof of synchronization. Device configuration readback,
clock convergence, timestamp accuracy, and lock loss/recovery require acceptance
testing on each device and firmware. Host synchronization is a separate concern.

## Frame synchronization

Frame synchronization is a separate mechanism from clock synchronization, and the
two are easy to confuse. PTP decides what time the sensor thinks it is;
`frame_sync` decides _when in that time_ each frame starts. A free-running sensor
can report a locked frame-sync loop, and a PTP-locked sensor need not have one.

`frame_sync_target_time` sets the millisecond of every 100 ms window that the
start of a frame locks to: `0` gives 100 ms, 200 ms, ..., and `50` gives 50 ms,
150 ms, .... Once the sensor's clock is PTP-locked those are instants of PTP time,
so several sensors given the same target time start their frames together, which
is what makes their clouds combinable; give them different target times to stagger
them instead. `-1`, the default, sends nothing, because frame synchronization is
persistent device state that the driver has no business overwriting on a sensor
somebody has already configured.

`frame_sync_h_angle` and `frame_sync_v_angle` say _where in the scan_ the lock is
applied, and they usually matter. A frame's timestamp is the moment its first
column is scanned, at the leading edge of the field of view, but the lock is
applied where the scan crosses these angles, which default to the centre. Seyond
measured a RobinE1X whose frames were a steady 65.8 ms late for exactly this
reason, and that went away once the angle was set to the leading edge, -60
degrees. The right value is a property of the model's field of view, so it has no
useful default here and no published travel; the driver refuses only a value that
names no direction at all.

`frame_sync_precision` is a tolerance the sensor aims for rather than an error it
reports. Seyond recommends 0.5 ms and gives 3 ms as the maximum.

The driver writes all four through the vendor's single HTTP `set_target_sync`
command, which names its fields the same way for every model and persists the
setting across a power cycle. It reads the current setting back first and writes
only when something differs, and it reads it from the section that model actually
uses: `frame_sync` on HummingbirdD1, `frame_sync_w` with different key names on
RobinW and RobinE1X. Nothing describes the feature for FalconK, so asking for it
there is refused rather than sent and believed.

Whether the loop has locked is published as the `frame_sync_locked` diagnostic
key, read from the flag the sensor sets in every data packet. It is reported
whatever the configuration, and raises a warning only where frame synchronization
was actually asked for.

Seyond has confirmed this HTTP path on both model families: on RobinE1X, where
writing the same angle over TCP was shown to have no effect, and on
HummingbirdD1, which they tested directly, where the command takes effect
immediately with no reboot. They recommend HTTP for writing settings to the
Robin E series generally, because some values written over TCP silently fail to
apply and frame synchronization is one of them. Either transport can read the
setting back, which is what the driver does over TCP.

One thing is still worth confirming on your own hardware: the vendor's own
command sends unescaped JSON in the query string, and the driver matches it
rather than percent-encoding, on the evidence that this firmware does not rely
on URL decoding.

## Outputs and Limits

The wrapper publishes `seyond_points`, `aw_points`, and `aw_points_ex` with the
configured frame ID, and relative packet topics for recording/replay. See
[Point cloud types](point_types.md). Native cloud azimuth/elevation are radians;
FoV configuration remains degrees. `aw_points_ex` retains its documented
degree-valued azimuth conversion. SDK axes (up, right, forward) map to ROS
(forward, left, up). Express mounting orientation with frame transforms, not a
model-specific roll correction.

Scan assembly is bounded to four million points by default. Oversized incomplete
frames are discarded, counted as `discarded_scans`, and ignored until a new frame
index or explicit first-sub-frame marker. Native callers can select a smaller
positive limit validated against their worst-case frame size. The ROS wrapper uses
the shared conservative ceiling; it is not a low-memory target. Raw packet batches
have an independent bound.

Diagnostics cover reception, malformed or unsupported data, calibration readiness,
and available device state. Sequence gaps are estimates, not exact loss accounting
or functional-safety monitoring. The wrapper does not yet expose the complete shared
point/range-filter parameter API; sensor ROI controls do not replace that API.

Malformed-only diagnostic intervals report an error; mixed valid/rejected or
unsupported traffic reports a warning. These interval-based rejection warnings
clear when valid traffic resumes, while cumulative counters retain the history.
Valid vendor message/log packets are counted separately as `ignored_packets`.
They do not trigger rejection warnings, advance point-frame state, or keep point
reception healthy when no point packets arrive. The point decoder does not
interpret message payloads or log severity; this counter is not a device-fault
or functional-safety monitor. Python continues to report these packets as
`PACKET_IGNORED`.

## Validation

For node-free C++ and Python use of the same decoder, see
[Offline decoding](offline_decoding.md).

`test_seyond_sdk_reference` replays synthetic packets for every model, layout and
return mode whose points were computed by the vendor SDK's own conversion, over
angle tables that vary in every index, and requires each decoded point to match
within a millimeter on the same line. The SDK is not needed to run it; see
`nebula_seyond_decoders/tests/sdk_reference/README.md` to regenerate the reference.

Mandatory synthetic tests also cover protocol layouts/checksums, SDK geometry, returns,
multi-packet frame assembly, bounded-memory recovery, malformed data, calibration,
timestamps, passive UDP, sensor control, namespace behavior, and packet-to-cloud
integration. Schemas are checked against all four shipped parameter files and
launch routing. Optional local captures cover all four models; recordings are not
distributed with the installation.

Recorded decoding is not physical calibration or live feature acceptance. These
drivers do not yet have OT128-level validation/control coverage. Before deployment,
test every available return mode, calibration accuracy, PTP lock/recovery, multicast,
packet loss/reordering, restart/shutdown, and sustained load on the actual firmware.

The `Seyond Regression` workflow runs three loopback repetitions for relevant PRs
and pushes to main. Manual dispatch can select a revision, ROS distribution and
repetition count; an empty revision uses the selected workflow revision rather
than a temporary feature branch. It builds that revision in
a ROS container and repeats loopback packet-to-cloud tests. It does not connect to
physical sensors and must not be treated as hardware-in-the-loop acceptance.

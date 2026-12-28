# Seyond Architecture and Security

## Layers and Ownership

| Component                  | Responsibility                                                             | Owns mutable state                                      |
| -------------------------- | -------------------------------------------------------------------------- | ------------------------------------------------------- |
| `nebula_seyond_common`     | Model/configuration types and bounded calibration file I/O                 | No running threads                                      |
| `SeyondDecoder`            | Packet validation, model-specific projection, frame assembly and telemetry | One scan assembly per instance                          |
| `SeyondHwInterface`        | UDP lifetime and HTTP/TCP device operations                                | Receiver/control sockets and a control-client snapshot  |
| `SeyondHwInterfaceWrapper` | Startup configuration and calibration retrieval                            | A shared hardware interface and calibration             |
| `SeyondHwMonitorWrapper`   | Poll control state and expose diagnostic snapshots                         | Poll thread, publish timer and mutex-protected snapshot |
| `SeyondRosWrapper`         | Compose the above and adapt packets/clouds to ROS                          | Decoder, publishers, packet batch and diagnostics       |
| `nebula_py.SeyondDecoder`  | Node-free Python/CDR adaptation                                            | A private native decoder per Python instance            |

The common/decoder libraries do not depend on ROS. Packet decoding remains in the
native library; ROS and Python do not maintain separate projection algorithms.
Model differences use private packet/projection paths in one decoder, not a public
class hierarchy per sensor. Vendor adjustment tables remain data with explicit
provenance. Configuration tools operate the sensor control plane independently;
they are not part of the data path and do not replace the ROS driver.

The ROS node owns its decoder and wrapper objects. Both hardware wrappers share
the hardware interface, so monitoring cannot accidentally release a live receiver.
The hardware interface destructor stops and joins the receiver before destroying
callback-visible state. No runtime plugin loader or separate JSON configuration
protocol is involved: ROS YAML and Python dictionaries map into the same native
configuration/settings contracts.

## Startup and Data Flow

1. Declare and validate parameters. Connection/model/calibration settings are
   startup-only; measurement and decoder settings use the ROS parameter-change
   callback, like the other vendor wrappers. Validate the entire candidate batch
   before applying commands or replacing the decoder.
2. In active hardware mode, read the device settings, write only those that
   differ (never the network block without a successful read), and retrieve
   calibration, falling back to the configured local file where appropriate.
   Passive UDP and topic replay perform no control-plane queries or writes.
3. Construct the decoder before starting the UDP receiver. Compact packet paths
   require matching calibration; connection success is not calibration readiness.
4. Receive a datagram, or a recorded ROS packet when hardware is disabled. Validate
   packet size/checksum/layout and bounds before interpreting payload data. Select
   device or recorded/reception time according to the startup configuration.
5. Project points and assemble the device frame, bounded by the scan point limit.
   An oversized incomplete frame is discarded and counted, not published as complete.
6. On frame completion, convert/publish each subscribed cloud format independently.
   Both intra-process and inter-process subscribers count. Decoding does not depend
   on subscribers; packet recording has its own bounded batch.
7. Remove the ROS node from its executor and stop executing its callbacks before
   destruction. Node teardown joins UDP reception before releasing decoder/publishers.
   Do not unload a node concurrently with callbacks executing on that node.

```text
Live UDP -> receiver callback -----+
                                  +-> SeyondDecoder -> frame callback -> ROS outputs
Recorded ROS packets -> callback -+

Python message/CDR -> adapter -> separate SeyondDecoder instance -> DecodeResult

Control thread -> HTTP/TCP -> device
Monitor thread -> control requests -> diagnostic snapshot
Publish timer -> diagnostic snapshot -> ROS diagnostics
```

Live ingress and replay subscriptions are mutually exclusive. A native decoder is
single-writer: serialize `unpack()` and never reenter it from an output callback.
The default ROS replay callback group serializes ingress; live reception has one
receiver thread. Atomic decoder telemetry is the cross-thread diagnostic interface.
Python keeps the GIL during decoding; the shared Python logger acquires it explicitly.
Decoder/conversion exceptions can advance state; offline callers must reset before
retrying. The decoder is not an internally synchronized general-purpose shared object.

## Synchronization

The hardware lifecycle mutex serializes start, stop, setup and calibration retrieval.
Setup while receiving is rejected. A separate short control mutex protects the
configuration/client replacement and the snapshots used by command calls. Requests
retain shared ownership of the selected immutable-endpoint HTTP client; no control
mutex is held while waiting for network I/O. Receive-state diagnostics have their
own mutex so stopping/joining reception cannot deadlock a callback reading them.

The monitor polls the sensor on its own thread, so a slow or absent sensor never
stalls executor callbacks; it fetches before taking its snapshot mutex, then
publishes a coherent snapshot that the executor's timer reports. A ROS processing mutex serializes ingress, diagnostics and
decoder/configuration replacement; the native decoder remains single-writer. A
separate configuration mutex serializes parameter batches and recovery, acquired before the
processing mutex. Prepare the replacement decoder/buffer before any device writes,
pause ingress, release the processing mutex for control I/O, then commit the decoder,
configuration and recording buffer together. Do not acquire the configuration mutex
from a packet callback. No network I/O occurs under the processing mutex.

An update drops the in-flight scan/recording batch and resets decoder telemetry;
packets arriving during control writes are counted and discarded, not buffered
without bound. A failed active update keeps the old ROS parameters but blocks
decoding and further updates until successful recovery or restart because device commands may be partly
applied. Passive UDP and replay perform no control commands. Runtime control only
updates changed measurement attributes, not network settings or calibration, and
does not save persistent device configuration. See the vendor guide for the writable
parameter list and first-post-update-frame behavior.

The live-only `~/recover` Trigger service holds the configuration mutex across the
operation, but releases the processing mutex before control I/O and receiver join.
It stops the old receiver, reapplies the committed active configuration (or makes
no control requests in passive mode), selects valid calibration and installs a fresh
decoder/buffer before starting reception. A condition variable releases the
processing mutex while waiting for a nonempty decoded cloud. The receive thread
signals readiness without publishing warm-up clouds or recording warm-up packets.
Failure latches decoding off and stops reception; a later service call may retry.
The first-cloud deadline does not include setup/calibration I/O. Recovery is manual,
not an automatic sensor reboot or a functional-safety mechanism.

Blocking control/lifecycle calls belong to a control
thread, never the UDP callback. Stop monitoring and other callers before destroying
the native hardware object.

Lifecycle calls from that object's UDP callback are rejected before locking, so
they cannot self-join or wait behind a control-thread stop. Destroying the object
from its callback remains unrecoverable misuse and terminates with an explicit
diagnostic. Unexpected join failures propagate from stop; retaining the socket
allows a control-thread retry rather than destroying a still-joinable thread.
Receive endpoint diagnostics are committed only after subscription succeeds and
cleared after shutdown. Calibration retrieval holds the lifecycle mutex through
multiple bounded HTTP/TCP attempts; stop can therefore wait tens of seconds,
depending on model and fallback paths. There is no asynchronous cancellation API.

Control requests, file operations, ROS publication and allocation are not a hard
real-time or functional-safety guarantee. Failures during multi-command device
setup can leave settings partially applied; re-read the device and recover explicitly.
An HTTP success status is transport-level evidence, not proof of firmware support,
persisted configuration, physical calibration or PTP synchronization.

## Untrusted Input and Deployment

- Seyond HTTP calls opt into response-size limits and successful-status checks.
  Existing vendors retain unlimited/non-strict defaults, but the shared
  Content-Length overflow repair applies to every caller: malformed lengths that
  previously wrapped now throw. TCP calibration
  downloads have a size ceiling and receive deadline; control replies are bounded.
- Calibration containers and legacy raw files are bounded before allocation, and
  nonfinite offsets are rejected or ignored as appropriate. The decoder also checks
  arithmetic representability for native calibration objects supplied directly.
- Calibration files are written via an owned temporary descriptor and atomically
  published. Automatic caching uses exclusive creation: another file/symlink cannot
  be truncated by an existence-check race. Use trusted local directories; this does
  not defend against an attacker controlling the process account or parent directory.
  Published calibration files are deliberately owner-only (`0600`), including when
  replacing an existing file. Unlike the former umask-derived writes, downloads
  made by another account need an explicit ownership/group/ACL permission grant
  before a driver account can read them. This is access control, not encryption.
- PCAP replay caps record allocations and pending fragment state. Its input is not
  executed. Keep replay and physical-device networks separate when testing captures.
- UDP, HTTP and TCP sensor protocols are not authenticated/encrypted by this driver.
  CRC and optional MD5 detect corruption, not an authorized sender. An IP/port filter
  is not authentication; unicast reception is not a source-authentication mechanism.

Run without elevated privileges on an isolated, access-controlled sensor network.
Restrict access to device control ports and ROS packet publishers. A ROS domain ID
is discovery separation, not access control. Deployments that need authenticated
ROS participants/topic permissions must configure and test
[ROS 2 DDS security](https://design.ros2.org/articles/ros2_dds_security.html).
These measures do not establish trust in compromised sensor firmware or calibration.
Physical geometry, actual return selection, sustained load, clock/PTP accuracy and
fault recovery still require acceptance testing on the deployed device/firmware.

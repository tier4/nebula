# Seyond Configuration Utility

The optional `scripts/seyond_config.py` utility inspects and configures a sensor's
HTTP/TCP control interface. It is separate from packet decoding and the ROS driver.
Control support and reply formats vary with model and firmware; confirm changes on
the deployed device rather than treating a successful request as physical acceptance.

## Readback

```bash
python3 scripts/seyond_config.py --sensor-ip 192.168.1.10
```

Without mutation options, the command only queries the device. Unsupported attributes
and transport or parsing failures are reported per field as `unavailable`, with details
in `read_errors`. Other supported fields remain visible. Missing settings are not
replaced with guessed ports, network masks, zero-valued ROI, or a default frame rate.
Unknown return/reflectance mode values remain visible as their raw response strings.

HTTP bodies are read correctly whether the device closes its connection or keeps
an HTTP/1.1 connection alive (Content-Length and chunked responses). Failed stop,
reboot, streaming-control and requested-download operations exit nonzero; mutating
commands also fail if final verification cannot be read. Final verification shows
each return mode, reflectance mode, time synchronization, frame rate and ROI value
written in the run as read back next to the requested value, and warns when they
differ; such a difference is reported for the operator to check, not treated as a
failure, since some settings may only apply after a reboot. A download succeeds only
when at least one requested calibration artifact was written. Unsupported optional
artifacts may be absent, so inspect the reported filenames for the model's needs.
A successful HTTP status does not override an explicit command error in its body;
empty successful HTTP write responses remain supported for older firmware.
Starting requires acknowledged enable and WorkNormal settings. HTTP writes and
raw control commands are not resent after a timeout, lost reply, or other
ambiguous failure: the sensor may already have applied the change. Another port
or transport is tried only if no connection was made or the HTTP command was
explicitly rejected (including HTTP 400, 404, 405, or 501). Read-only queries may
be retried after a lost reply. Rejected destination and network changes fail the
command rather than printing a successful change summary.
If no device information can be obtained over either control transport, the command
fails with a nonzero exit status instead of presenting a successful readback.

## Changes

```bash
python3 scripts/seyond_config.py --sensor-ip 192.168.1.10 --return-mode Dual
python3 scripts/seyond_config.py --sensor-ip 192.168.1.10 --horizontal-roi 1 --vertical-roi 2
```

Only explicitly requested measurement settings are written. Before stopping or
mutating the device, the utility checks that dependent values are known from readback
or supplied explicitly. In particular:

- A partial ROI change requires the other axis; supply both axes if ROI readback fails.
- Both resolved ROI axes, including an axis carried over from readback, must meet
  the selected model's limits before any setting is written.
- Destination updates require the complete resolved destination and three UDP ports.
- Network updates require the IP, mask, and gateway. They are sent as the twelve
  octets the vendor SDK's `lidar_util` writes, for every model.
- Network-address consistency is checked before stopping streaming, not only
  before sending the network command.
- Starting, or automatically restarting after a configuration change, requires the
  data port. The restart re-sends a UDP destination only when this run changed it,
  and then exactly as written; an unchanged destination, such as a six-field Robin
  E1X one, is left as the sensor holds it.
- A configuration change stops the point cloud output first. If any later step fails
  (or is interrupted), the utility still attempts the same restart before exiting
  nonzero, and states plainly when that restart failed and the output is still
  disabled.

A requested setting is checked against what the model's documentation publishes
and refused before any command is sent, because the control plane acknowledges
settings the hardware then ignores. The limits are the table in
[Seyond LiDARs](seyond_lidars.md), the same one the driver enforces; the tests check
the utility's copy against the driver's capability table and per-model parameter
schemas.

The model is taken from `get_model`, which answers with a single letter; the
vendor SDK names `k`, `K` and `f` as Falcons and `w` as Robin-W. It does not
document model letters for HummingbirdD1 or Robin E1X Plus. The SDK's `l` is
"robine-lite", which is a different part, so these are left unidentified rather
than guessed at. Pass
`--sensor-model` to state the model yourself and have its limits enforced; when
the model cannot be identified and none is stated, the utility says so and
passes the request through for the sensor to accept or refuse.

The frame rate is read the way the SDK reads it: Robin-W and Robin-E-lite answer
`get_frame_rate` directly, and every other model answers
`get_i_config motor galvo_framerate`. It is always written with
`set_i_config motor galvo_framerate`, which is what `lidar_util` sends whatever
is on the other end.

A network change sends `set_network` and nothing else, after making the same
address checks `lidar_util` makes: the IP may not begin with 0 or 255 or be its
own subnet's network or broadcast address, the netmask may not be all zero, and
a gateway must sit inside the subnet without being the sensor itself.

The sensor may stop answering at `--sensor-ip` as soon as its network changes, and
nothing tells the utility when that happens. A network change (`--new-sensor-ip`,
`--mask`, `--gateway`) is therefore made on its own: combining it with any other
change, `--start`, `--stop`, `--reboot` or `--download` is refused before the sensor
is contacted. The point cloud output is not stopped and restarted around it, and
the old address is not read back as final verification. Instead the utility prints
the command to rerun with `--sensor-ip <new address>`, to confirm the change and
make any further ones.

Unrelated missing fields do not block independent operations. Network changes require
confirmation; EOF cancels them. Attribute list values retain literal commas for older
firmware, while query/request delimiters and control characters are percent-encoded.

## Calibration Downloads

`--download` writes local calibration files. When the device supplies a 32-character
MD5 trailer, it is verified before replacing the destination file; corrupt or truncated
trailers fail without overwriting an existing file. Older firmware without a trailer
remains supported. Calibration accuracy, command persistence, and real-device PTP
lock/loss/recovery still require per-model/per-firmware acceptance testing.

HTTP requests connect directly to the selected sensor, without environment proxies
or redirects. Each request has an overall five-second deadline, a 16 KiB header
read budget, and a 20 MiB body limit. Binary control downloads have a ten-second
overall deadline and a bounded payload. Validated downloads are written to a private
temporary file and atomically replace the destination, without following destination
symlinks. Published files deliberately use owner-only mode `0600`, independent of
the umask, including when replacing a file with broader permissions. The native
calibration writer uses the same policy. This changes the former umask-derived
permissions: if another account runs the driver, explicitly grant it access after
download (for example, assign the file to a shared sensor group, then run
`chmod 0640 calibration.bin`, with the driver account in that group). Choose an
output directory controlled by the operator. CRC and MD5 detect
corruption; they do not authenticate a device. Use an isolated sensor network.

## Testing the Utility

```bash
python3 -m pip install -r scripts/tests/requirements.txt
python3 -m pytest scripts/tests/test_seyond_config.py
```

The Seyond CLI Tests workflow runs this hardware-free suite on Python 3.10 and 3.12
for relevant changes and uploads JUnit and coverage reports. Its transport fixtures
reject unmocked network access. These tests do not establish hardware acceptance.

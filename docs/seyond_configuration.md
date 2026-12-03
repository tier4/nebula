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
- Destination updates require the complete resolved destination and three UDP ports.
- Network updates require the sensor model, IP, mask, and gateway to select and form
  the appropriate vendor command.
- Starting, or automatically restarting after a configuration change, requires the
  data port. Unavailable UDP settings are never substituted into a restart command.

Unrelated missing fields do not block independent operations. Network changes require
confirmation; EOF cancels them. Attribute list values retain literal commas for older
firmware, while query/request delimiters and control characters are percent-encoded.

## Calibration Downloads

`--download` writes local calibration files. When the device supplies a 32-character
MD5 trailer, it is verified before replacing the destination file; corrupt or truncated
trailers fail without overwriting an existing file. Older firmware without a trailer
remains supported. Calibration accuracy, command persistence, and real-device PTP
lock/loss/recovery still require per-model/per-firmware acceptance testing.

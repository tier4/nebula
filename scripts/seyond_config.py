#!/usr/bin/env python3
from __future__ import annotations

# /// script
# requires-python = ">=3.10"
# dependencies = [
#     "rich",
# ]
# ///
from argparse import ArgumentParser
from dataclasses import dataclass
from dataclasses import field
import hashlib
import http.client
import io
from ipaddress import IPv4Address
from ipaddress import IPv4Network
from ipaddress import ip_interface
import json
import math
import os
from pathlib import Path
import re
import socket
import struct
import sys
import tempfile
import time
from typing import Any
from typing import Callable
from urllib.parse import quote
from urllib.parse import urlsplit

try:
    from rich import print  # noqa: A004
    from rich.syntax import Syntax
    from rich.table import Table
except ModuleNotFoundError:
    from builtins import print  # noqa: A004

    class Syntax(str):
        def __new__(cls, code: str, lexer: str):
            return str.__new__(cls, code)

    class Table:
        def __init__(self, *headers: str, title: str | None = None, **_: Any):
            self.headers = headers
            self.title = title
            self.rows: list[tuple[str, ...]] = []

        def add_row(self, *values: str) -> None:
            self.rows.append(tuple(values))

        def __str__(self) -> str:
            lines: list[str] = []
            if self.title:
                lines.append(self.title)
            if self.headers:
                lines.append(" | ".join(self.headers))
            for row in self.rows:
                lines.append(" | ".join(row))
            return "\n".join(lines)


CONTROL_PORT = 8002
HTTP_PORT = 8010
HTTP_TIMEOUT_SEC = 5
CONTROL_TIMEOUT_SEC = 5
MAX_HTTP_BYTES = 20 * 1024 * 1024


class SensorUnreachableError(OSError):
    """No connection to the sensor was established, so no command reached it."""


class SensorCommandRejectedError(OSError):
    """The sensor explicitly rejected the command; a fallback may be attempted."""


def remaining_time(deadline: float) -> float:
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise TimeoutError("Sensor response deadline exceeded")
    return remaining


class _DeadlineReader(io.RawIOBase):
    """Keep the standard HTTP parser, but bound every underlying socket read."""

    def __init__(self, sock, deadline):
        super().__init__()
        self.raw = None
        self.sock, self.deadline = sock, deadline
        self.total, self.limit = 0, 16384
        self.raw = sock.makefile("rb", buffering=0)

    def readable(self):
        return True

    def readinto(self, buffer):
        self.sock.settimeout(remaining_time(self.deadline))
        count = self.raw.readinto(buffer)
        if count is not None:
            self.total += count
            if self.total > self.limit:
                raise OSError("Sensor HTTP response exceeds its byte budget")
        return count

    def close(self):
        if self.raw is not None:
            self.raw.close()
            self.sock.close()
        super().close()


class _HttpSocket:
    def __init__(self, sock, deadline):
        self.sock, self.deadline, self.reader = sock, deadline, None

    def sendall(self, data):
        self.sock.settimeout(remaining_time(self.deadline))
        self.sock.sendall(data)

    def makefile(self, *args, **kwargs):
        self.reader = _DeadlineReader(self.sock, self.deadline)
        return io.BufferedReader(self.reader)

    def close(self):
        # HTTPConnection may close immediately after parsing Connection: close.
        # Keep the socket object usable for deadline updates until the body closes.
        if self.reader is None or self.reader.closed:
            self.sock.close()


def urlopen(url: str, timeout: float):
    """Direct sensor GET: no environment proxies, redirects, or unlimited headers/body."""
    parts = urlsplit(url)
    if parts.scheme != "http" or not parts.hostname or parts.username or parts.password:
        raise OSError("Expected a direct sensor HTTP URL")
    deadline = time.monotonic() + timeout
    try:
        connected = socket.create_connection(
            (parts.hostname, parts.port or 80), timeout=remaining_time(deadline)
        )
    except OSError as error:
        raise SensorUnreachableError(f"could not connect: {error}") from error
    sock = _HttpSocket(connected, deadline)
    connection = http.client.HTTPConnection(parts.hostname, parts.port or 80)
    connection.sock = sock
    try:
        target = (parts.path or "/") + ("?" + parts.query if parts.query else "")
        connection.request("GET", target, headers={"Connection": "close"})
        response = connection.getresponse()
        if not 200 <= response.status < 300:
            response.close()
            failure = (
                SensorCommandRejectedError if response.status in (400, 404, 405, 501) else OSError
            )
            raise failure(f"Sensor HTTP status {response.status}")
        sock.reader.limit = MAX_HTTP_BYTES + 16384
        # HTTPConnection.close() also closes a retained keep-alive response.
        # Transfer the socket to its reader instead; response.close() releases it.
        connection.sock = None
        return response
    except BaseException:
        if sock.reader is not None:
            sock.reader.close()
        connection.close()
        raise


def write_download(filename: str, data: bytes) -> None:
    """Replace only after a complete validated download; never truncate a symlink target."""
    destination = Path(filename)
    with tempfile.NamedTemporaryFile(
        dir=destination.parent, prefix=".seyond-download-", delete=False
    ) as stream:
        temporary = stream.name
        try:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
            os.replace(temporary, destination)
        finally:
            Path(temporary).unlink(missing_ok=True)


#: Model letters the sensor's get_model reply uses. These are every letter the
#: vendor SDK names: lidar_client.cpp reads k, K and f as FalconK, FalconK24 and
#: FalconK2, and lidar_communication.cpp reads w as Robin-W. The SDK's l is
#: "robine-lite", a different part from Robin E1X Plus, and it names no letter at
#: all for Robin E1X Plus or Hummingbird D1 -- those answer get_model with
#: something, but no SDK source and no manual says what. An unrecognized letter
#: is therefore reported as unidentified; pass --sensor-model for those two.
MODEL_LETTERS = {
    "k": "FalconK",
    "K": "FalconK",
    "f": "FalconK",
    "w": "RobinW",
}

#: What each model's documentation publishes: the explicit frame rates it takes,
#: whether it has a second return, the time sources it names, and how far its ROI
#: centre may travel. These mirror seyond_model_capabilities() in
#: nebula_seyond_common and each model's driver parameter schema, and the tests
#: check that all three agree; see docs/seyond_lidars.md for the source of each bound.
MODEL_LIMITS = {
    "FalconK": {
        "rate": (10.0, 10.0),
        "dual_return": True,
        "sync": ("Host", "PTP", "NTP"),
        "roi": (20.0, 6.0),
    },
    "RobinW": {"rate": (10.0, 20.0), "dual_return": True, "sync": ("Host", "PTP"), "roi": None},
    "RobinE1X": {"rate": (10.0, 10.0), "dual_return": True, "sync": ("Host", "PTP"), "roi": None},
    "HummingbirdD1": {
        "rate": (10.0, 10.0),
        "dual_return": False,
        "sync": ("Host", "PTP"),
        "roi": None,
    },
}

#: Where every model keeps its frame rate. lidar_util writes
#: "set_i_config motor galvo_framerate", and LidarCommunication::get_frame_rate
#: reads galvo_framerate out of the running mode's section, which is "motor" in
#: WORK_NORMAL. No SDK source and no manual names any other key for any model.
FRAME_RATE_CONFIG_KEY = ("motor", "galvo_framerate")

#: The widest band any model takes, so an impossible rate fails before the sensor
#: is contacted at all.
WIDEST_FRAME_RATES = (
    min(limits["rate"][0] for limits in MODEL_LIMITS.values()),
    max(limits["rate"][1] for limits in MODEL_LIMITS.values()),
)

RETURN_MODE_NAME_TO_VALUE = {
    "Single": 1,
    "1": 1,
    "Dual": 2,
    "2": 2,
    "StrongestFurthest": 3,
    "3": 3,
}
RETURN_MODE_VALUE_TO_NAME = {
    1: "Single",
    2: "Dual",
    3: "StrongestFurthest",
}

REFLECTANCE_MODE_NAME_TO_VALUE = {
    "None": 0,
    "0": 0,
    "Intensity": 1,
    "1": 1,
    "Reflectivity": 2,
    "2": 2,
}
REFLECTANCE_MODE_VALUE_TO_NAME = {
    0: "None",
    1: "Intensity",
    2: "Reflectivity",
}

SYNC_MODE_NAME_TO_VALUE = {
    "Host": 0,
    "0": 0,
    "PTP": 1,
    "1": 1,
    "GPS": 2,
    "2": 2,
    "File": 3,
    "3": 3,
    "NTP": 4,
    "4": 4,
}
SYNC_MODE_VALUE_TO_NAME = {
    0: "Host",
    1: "PTP",
    2: "GPS",
    3: "File",
    4: "NTP",
}

STATUS_FIELDS = (
    ("time_config", "time_sync"),
    ("up_time", "uptime"),
    ("err", "error_code"),
    ("stream_status", "stream_status"),
    ("stream_count", "stream_count"),
    ("data_sent", "data_sent"),
    ("count1", "idle_loop"),
    ("count2", "lose_counter_1"),
    ("count3", "lose_counter_2"),
)


class CommandBase:
    def parse(self) -> dict[str, Any]:
        raise NotImplementedError()

    def print(self, title: str) -> None:  # noqa: A003
        table = Table("Parameter", "Value", title=title, highlight=True, min_width=45)
        for key, value in self.parse().items():
            table.add_row(key, str(value))

        print(table)


@dataclass
class DeviceInfo(CommandBase):
    model: str | None
    serial_number: str | None
    fw_version: str | None
    errors: dict[str, str] = field(default_factory=dict)

    def parse(self) -> dict[str, Any]:
        values = {
            "model": self.model,
            "serial_number": self.serial_number,
            "fw_version": self.fw_version,
        }
        result = {key: "unavailable" if value is None else value for key, value in values.items()}
        if self.errors:
            result["read_errors"] = "; ".join(
                f"{key}: {error}" for key, error in self.errors.items()
            )
        return result


@dataclass
class ConfigInfo(CommandBase):
    sensor_ip: str
    mask: str | None
    gateway: str | None
    destination_ip: str | None
    data_port: int | None
    message_port: int | None
    status_port: int | None
    return_mode: str | None
    reflectance_mode: str | None
    time_sync: str | None
    frame_rate: float | None
    horizontal_roi: float | None
    vertical_roi: float | None
    udp_field_count: int = 4
    errors: dict[str, str] = field(default_factory=dict)

    def parse(self) -> dict[str, Any]:
        frame_rate = self.frame_rate
        if isinstance(frame_rate, float):
            frame_rate = f"{frame_rate:.5f} Hz"

        horizontal_roi = self.horizontal_roi
        if isinstance(horizontal_roi, float):
            horizontal_roi = f"{horizontal_roi:.6f} deg"

        vertical_roi = self.vertical_roi
        if isinstance(vertical_roi, float):
            vertical_roi = f"{vertical_roi:.6f} deg"

        values = {
            "sensor_ip": self.sensor_ip,
            "mask": self.mask,
            "gateway": self.gateway,
            "destination_ip": self.destination_ip,
            "data_port": self.data_port,
            "message_port": self.message_port,
            "status_port": self.status_port,
            "return_mode": self.return_mode,
            "reflectance_mode": self.reflectance_mode,
            "time_sync": self.time_sync,
            "frame_rate": frame_rate,
            "horizontal_roi": horizontal_roi,
            "vertical_roi": vertical_roi,
        }
        result = {key: "unavailable" if value is None else value for key, value in values.items()}
        if self.errors:
            result["read_errors"] = "; ".join(
                f"{key}: {error}" for key, error in self.errors.items()
            )
        return result


@dataclass
class StatusInfo(CommandBase):
    status: dict[str, str]

    def parse(self) -> dict[str, Any]:
        return self.status


def download_binary_file(sensor_ip: str, cmd: str, filename: str) -> bool:
    ports = [CONTROL_PORT, HTTP_PORT]
    ports = list(dict.fromkeys(ports))

    for port in ports:
        try:
            deadline = time.monotonic() + 10
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(remaining_time(deadline))
                s.connect((sensor_ip, port))
                s.settimeout(remaining_time(deadline))
                s.sendall(cmd.encode("utf-8") + b"\n")

                # Protocol: 4 bytes big-endian length
                header = bytearray()
                while len(header) < 4:
                    s.settimeout(remaining_time(deadline))
                    chunk = s.recv(4 - len(header))
                    if not chunk:
                        break
                    header.extend(chunk)
                if len(header) != 4:
                    continue

                length = struct.unpack(">I", header)[0]
                if length == 0 or length > 20 * 1024 * 1024:  # 20MB limit
                    continue

                print(
                    f"Downloading {filename} ({length} bytes) via Port {port}...",
                    end=" ",
                    flush=True,
                )
                data = bytearray()
                while len(data) < length:
                    s.settimeout(remaining_time(deadline))
                    chunk = s.recv(min(length - len(data), 65536))
                    if not chunk:
                        break
                    data.extend(chunk)

                if len(data) < length:
                    print("Incomplete.")
                    continue

                # Older firmware omits the trailer. Once present, require and
                # verify all 32 ASCII hex digits before replacing the file.
                digest = bytearray()
                while len(digest) < 32:
                    try:
                        s.settimeout(min(1, remaining_time(deadline)))
                        chunk = s.recv(32 - len(digest))
                    except TimeoutError:
                        break
                    if not chunk:
                        break
                    digest.extend(chunk)
                if digest:
                    expected = hashlib.md5(data, usedforsecurity=False).hexdigest().encode("ascii")
                    if len(digest) != 32 or bytes(digest).lower() != expected:
                        raise ValueError("Calibration MD5 checksum mismatch")

                write_download(filename, data)

                print("Done.")
                return True
        except (OSError, ValueError) as error:
            print(f"Download failed on port {port}: {error}")
            continue
    return False


def is_query(cmd: str) -> bool:
    """Whether a control command only reads, so sending it twice changes nothing."""
    return cmd.lstrip().startswith("get_")


def raw_command(sensor_ip: str, cmd: str) -> str:
    ports_to_try = [CONTROL_PORT, HTTP_PORT]
    errors = []
    ports_to_try = list(dict.fromkeys(ports_to_try))
    # A command that changes the sensor is sent at most once. After an attempt that
    # may have reached the sensor, a timeout or a lost reply does not show whether
    # it was applied, and sending it again could apply it twice ("reboot 1", for
    # one). Only an attempt that never connected is retried on another transport.
    retry_safe = is_query(cmd)

    for port in ports_to_try:
        try:
            # For 8010/80, try HTTP first as it's cleaner for modern sensors
            if port in [80, 8010] and not cmd.startswith("set_network"):
                try:
                    response = http_get(
                        sensor_ip,
                        f"/command/?{quote(cmd, safe='')}",
                        port=port,
                        as_bytes=False,
                        retry_safe=retry_safe,
                    )
                    if response or not retry_safe:
                        return response
                except SensorUnreachableError as error:
                    errors.append(f"port {port} HTTP: {error}")
                except OSError as error:
                    if not retry_safe:
                        raise
                    errors.append(f"port {port} HTTP: {error}")

            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(CONTROL_TIMEOUT_SEC)
                try:
                    s.connect((sensor_ip, port))
                except OSError as error:
                    raise SensorUnreachableError(f"could not connect: {error}") from error
                s.sendall(cmd.encode("utf-8") + b"\n")

                reply = bytearray()
                deadline = time.monotonic() + CONTROL_TIMEOUT_SEC
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("Control response deadline exceeded")
                    s.settimeout(remaining)
                    chunk = s.recv(4096)
                    if not chunk:
                        break
                    reply.extend(chunk)
                    if len(reply) > 1024 * 1024:
                        raise OSError("Control response exceeds 1 MiB")
                    if b"\n\n" in reply:
                        break

                if reply:
                    resp = reply.decode("utf-8").strip()
                    return resp
                raise OSError("empty response")
        except SensorUnreachableError as error:
            errors.append(f"port {port}: {error}")
        except (OSError, UnicodeError) as error:
            errors.append(f"port {port}: {error}")
            if not retry_safe:
                raise OSError(
                    f"Sensor control failed: {'; '.join(errors)} (not resent, because "
                    f"the sensor may already have received {cmd!r})"
                ) from error

    raise OSError(f"Sensor control failed: {'; '.join(errors)}")


def http_get(
    sensor_ip: str,
    path_and_query: str,
    port: int | None = None,
    as_bytes: bool = False,
    *,
    retry_safe: bool = True,
) -> str | bytes:
    if port:
        ports_to_try = [port]
    else:
        ports_to_try = [80, HTTP_PORT]
        # Remove duplicates but keep order
        ports_to_try = list(dict.fromkeys(ports_to_try))

    errors = []
    reached = False
    rejected = False
    for port in ports_to_try:
        url = f"http://{sensor_ip}:{port}{path_and_query}"
        try:
            with urlopen(url, timeout=HTTP_TIMEOUT_SEC) as response:
                if response.length is not None and response.length > MAX_HTTP_BYTES:
                    raise OSError("Sensor HTTP Content-Length exceeds the byte budget")
                data = response.read(MAX_HTTP_BYTES + 1)
                if len(data) > MAX_HTTP_BYTES or response.length not in (None, 0):
                    raise OSError("Oversized or incomplete sensor HTTP body")

                # Filter out generic HTML (e.g., from port 80 index)
                if not as_bytes:
                    try:
                        text = data.decode("utf-8")
                    except UnicodeDecodeError:
                        text = data.decode("latin1")

                    if "<html" in text.lower() or "<!doctype html" in text.lower():
                        raise OSError("Expected a sensor command response, received HTML")
                    return text
                else:
                    return data
        except (OSError, http.client.HTTPException) as error:
            reached = reached or not isinstance(error, SensorUnreachableError)
            errors.append(f"port {port}: {error}")
            rejected = rejected or isinstance(error, SensorCommandRejectedError)
            if not retry_safe and not isinstance(
                error, (SensorUnreachableError, SensorCommandRejectedError)
            ):
                raise OSError(
                    f"Sensor HTTP request failed: {'; '.join(errors)} "
                    "(not resent, because the sensor may already have received the command)"
                ) from error

    # Report whether any request may have reached the sensor, so a caller knows
    # whether it may safely send a command again some other way.
    failure = OSError if reached else SensorUnreachableError
    if not retry_safe and rejected:
        failure = SensorCommandRejectedError
    raise failure(f"Sensor HTTP request failed: {'; '.join(errors)}")


def get_http_attribute(sensor_ip: str, name: str) -> str:
    return http_get(sensor_ip, f"/command/?{quote(name, safe='')}")


def trigger_streaming(sensor_ip: str, data_port: int = 2371) -> bool:
    print(f"Triggering active stream (port {data_port})...", end=" ", flush=True)
    try:
        for command in ("start", f"start direct {data_port}"):
            reply = raw_command(sensor_ip, command)
            if not reply or re.search(r"\b(error|failed|invalid)\b", reply, re.IGNORECASE):
                raise OSError(f"Streaming command was not acknowledged: {command}: {reply!r}")
        print("Done")
        return True
    except OSError as e:
        print(f"Failed ({e})")
        return False


def require_command_reply(reply: str, command: str, *, allow_empty: bool = False) -> None:
    if (not reply.strip() and not allow_empty) or re.match(
        r"\s*(error|fail(?:ed|ure)?|invalid|unsupported)\b", reply, re.IGNORECASE
    ):
        raise SensorCommandRejectedError(f"Sensor rejected {command}: {reply!r}")


def set_http_attribute(sensor_ip: str, name: str, value: str) -> None:
    reply = http_get(
        sensor_ip,
        f"/command/?set_{quote(name, safe='')}={quote(value, safe=',')}",
        retry_safe=False,
    )
    # Some firmware acknowledges writes with a successful status and an empty body.
    require_command_reply(reply, f"set_{name}", allow_empty=True)


def set_attribute_with_fallback(sensor_ip: str, name: str, value: str) -> None:
    try:
        set_http_attribute(sensor_ip, name, value)
    except (SensorUnreachableError, SensorCommandRejectedError) as http_error:
        command = f"set_attribute {name}={value}"
        try:
            require_command_reply(raw_command(sensor_ip, command), command)
        except OSError as raw_error:
            raise OSError(
                f"Could not set {name}: HTTP: {http_error}; control: {raw_error}"
            ) from raw_error


def yesno(question: str) -> bool:
    while True:
        try:
            answer = input(f"{question} [y/n]: ").strip().lower()
        except EOFError:
            return False
        if answer in ("y", "n"):
            return answer == "y"
        print(f"{answer} is invalid, please try again...")


def is_valid_ip(ip: str | None) -> bool:
    if ip is None:
        return True

    try:
        IPv4Address(ip)
    except ValueError:
        return False
    else:
        return True


def is_valid_netmask(mask: str) -> bool:
    mask = mask.replace("/", "")

    try:
        IPv4Network("0.0.0.0/" + mask)
    except ValueError:
        return False
    else:
        return True


def normalize_netmask(mask: str) -> str:
    mask = mask.replace("/", "")
    return str(IPv4Network("0.0.0.0/" + mask).netmask)


def check_sdk_network_rules(sensor_ip: str, mask: str, gateway: str) -> None:
    """Refuse an address the vendor tool would refuse, before sending set_network.

    lidar_util's handle_set_network makes these checks itself and never puts the
    command on the wire when one fails. A sensor that accepts a bad address is a
    sensor nobody can reach afterwards, so the same checks are made here.
    """
    network = IPv4Network(f"{sensor_ip}/{mask}", strict=False)
    address = IPv4Address(sensor_ip)
    first = int(address.packed[0])
    if first == 0:
        raise ValueError(f"IP cannot start with 0: {sensor_ip}")
    if first == 255:
        raise ValueError(f"IP cannot start with 255: {sensor_ip}")
    if network.prefixlen < 31 and address in (network.network_address, network.broadcast_address):
        raise ValueError(f"invalid IP/netmask: {sensor_ip} {mask}")
    if IPv4Address(mask) == IPv4Address("0.0.0.0"):
        raise ValueError(f"netmask cannot be all 0: {mask}")
    if not gateway or IPv4Address(gateway) == IPv4Address("0.0.0.0"):
        return
    router = IPv4Address(gateway)
    if network.prefixlen < 31 and router in (network.network_address, network.broadcast_address):
        raise ValueError(f"invalid netmask/gateway: {mask} {gateway}")
    if router not in network:
        raise ValueError(f"IP/netmask/gateway mismatch: {sensor_ip} {mask} {gateway}")
    if router == address:
        raise ValueError(f"IP and gateway cannot be the same: {sensor_ip} {gateway}")


def is_same_subnet(destination_ip: str, sensor_ip: str, mask: str) -> bool:
    if destination_ip == "255.255.255.255":
        return True

    return (
        ip_interface(f"{destination_ip}/{mask}").network
        == ip_interface(f"{sensor_ip}/{mask}").network
    )


def parse_network(raw_network: str, sensor_ip: str) -> tuple[str, str | None, str | None]:
    if not raw_network:
        return sensor_ip, None, None

    # Handle JSON format (modern sensors like E1X)
    try:
        data = json.loads(raw_network)
        if "response" in data and "IPv4" in data["response"]:
            ipv4 = data["response"]["IPv4"]
            return (
                ipv4.get("IP", sensor_ip),
                ipv4.get("NETWORK"),
                ipv4.get("GATEWAY"),
            )
    except Exception:
        pass

    # Handle Key=Value space-separated (HTTP 8010 format)
    if "IP=" in raw_network:
        parts = {p.split("=")[0]: p.split("=")[1] for p in raw_network.split() if "=" in p}
        return (
            parts.get("IP", sensor_ip),
            parts.get("netmask"),
            parts.get("gateway"),
        )

    # Handle INI format
    ip = sensor_ip
    mask = None
    gateway = None
    for line in raw_network.splitlines():
        if "IP =" in line:
            ip = clean_value(line, "IP =")
        if "mask =" in line:
            mask = clean_value(line, "mask =")
        if "gateway =" in line:
            gateway = clean_value(line, "gateway =")
    return ip, mask, gateway


def parse_udp_ports_ip(
    reply: str,
) -> tuple[int | None, int | None, int | None, str | None, str, str, int]:
    # Formats:
    # 1. JSON (Robin E1X 8002)
    # 2. Key=Value
    # 3. Space/Comma separated (Legacy/PCS)

    if "{" in reply:
        try:
            data = json.loads(reply)
            if "response" in data:
                r = data["response"]
                return None, None, None, r.get("IP"), "", "", 1
        except Exception:
            pass

    fields = reply.replace(",", " ").split()
    try:
        if len(fields) >= 6:
            return (
                int(fields[0]),
                int(fields[1]),
                int(fields[2]),
                fields[3],
                fields[4],
                fields[5],
                len(fields),
            )
        if len(fields) >= 4:
            return (
                int(fields[0]),
                int(fields[1]),
                int(fields[2]),
                fields[3],
                "0.0.0.0",
                "0.0.0.0",
                len(fields),
            )
    except (ValueError, IndexError):
        pass

    return None, None, None, None, "", "", 0


def parse_roi(reply: str) -> tuple[float, float]:
    horizontal_roi, vertical_roi = reply.split(",", maxsplit=1)
    return float(horizontal_roi), float(vertical_roi)


def parse_i_config_value(reply: str, section: str, key: str) -> str:
    # Try JSON first (modern sensors like Robin E1X)
    try:
        data = json.loads(reply)
        if "response" in data and key in data["response"]:
            return str(data["response"][key])
    except (json.JSONDecodeError, KeyError, TypeError):
        pass

    # Fallback to INI pattern (older sensors)
    section_match = re.search(
        rf"^\[{re.escape(section)}\][ \t]*\r?$([\s\S]*?)(?=^\[|\Z)",
        reply,
        flags=re.MULTILINE,
    )
    match = re.search(
        rf"^{re.escape(key)}[ \t]*=[ \t]*([^\r\n]+)",
        section_match.group(1) if section_match else "",
        flags=re.MULTILINE,
    )
    if not match:
        raise ValueError(f"Unexpected {section}/{key} reply: {reply}")
    return match.group(1).strip()


def reads_frame_rate_directly(device_model: str | None) -> bool:
    """Whether the SDK asks this model for the rate instead of for its config.

    lidar_communication.cpp takes that path for Robin-W and Robin-E-lite alone.
    """
    return device_model in ("w", "l") or identify_model(None, device_model) == "RobinW"


def identify_model(declared: str | None, reported: str | None) -> str | None:
    """Name the model whose published limits apply, or None when it cannot be told.

    get_model answers with a single letter and the vendor SDK names only some of
    them, so --sensor-model is authoritative when the operator supplies it.
    """
    if declared:
        return declared
    if reported in MODEL_LIMITS:
        return reported
    return MODEL_LETTERS.get(reported or "")


def describe_rates(low: float, high: float) -> str:
    return f"{low:g} Hz" if low == high else f"{low:g} to {high:g} Hz"


def check_roi_values(horizontal, vertical, model: str | None = None) -> None:
    bounds = MODEL_LIMITS[model]["roi"] if model else None
    for index, (name, value) in enumerate((("horizontal", horizontal), ("vertical", vertical))):
        if value is None:
            continue
        if not math.isfinite(float(value)):
            raise ValueError("ROI must be finite")
        if bounds is not None and abs(float(value)) > bounds[index]:
            raise ValueError(
                f"{model} moves its ROI centre {bounds[index]:g} degrees either way; "
                f"{name} {value:g} is outside that."
            )


def check_published_limits(args: Any, model: str) -> None:
    """Refuse a setting this model's documentation does not publish.

    The control plane acknowledges settings the hardware never honours, so an
    unsupported value is stopped here instead of sent and believed.
    """
    limits = MODEL_LIMITS[model]
    low, high = limits["rate"]
    if args.frame_rate is not None and not low <= args.frame_rate <= high:
        raise ValueError(
            f"{model} publishes {describe_rates(low, high)}; "
            f"{args.frame_rate:g} Hz is outside that."
        )
    if (
        args.return_mode is not None
        and not limits["dual_return"]
        and RETURN_MODE_NAME_TO_VALUE[args.return_mode] != 1
    ):
        raise ValueError(f"{model} reports a single echo only; it has no second return.")
    if args.time_sync is not None:
        allowed = {SYNC_MODE_NAME_TO_VALUE[name] for name in limits["sync"]}
        if SYNC_MODE_NAME_TO_VALUE[args.time_sync] not in allowed:
            raise ValueError(
                f"{model} documents only {', '.join(limits['sync'])} time synchronization."
            )
    check_roi_values(args.horizontal_roi, args.vertical_roi, model)


def apply_measurement_configuration(
    sensor_ip: str, args: Any, horizontal_roi, vertical_roi
) -> None:
    """Only send explicitly requested settings; never silently substitute sensor defaults."""
    if args.horizontal_roi is not None or args.vertical_roi is not None:
        check_roi_values(horizontal_roi, vertical_roi)
    if args.return_mode is not None:
        set_http_attribute(
            sensor_ip, "return_mode", str(RETURN_MODE_NAME_TO_VALUE[args.return_mode])
        )
    if args.reflectance_mode is not None:
        set_http_attribute(
            sensor_ip,
            "reflectance_mode",
            str(REFLECTANCE_MODE_NAME_TO_VALUE[args.reflectance_mode]),
        )
    if args.time_sync is not None:
        command = f"set_i_config time time_stamping {SYNC_MODE_NAME_TO_VALUE[args.time_sync]}"
        require_command_reply(raw_command(sensor_ip, command), command)
    if args.frame_rate is not None:
        section, key = FRAME_RATE_CONFIG_KEY
        command = f"set_i_config {section} {key} {args.frame_rate:.6f}"
        require_command_reply(raw_command(sensor_ip, command), command)
    if args.horizontal_roi is not None or args.vertical_roi is not None:
        horizontal, vertical = float(horizontal_roi), float(vertical_roi)
        set_http_attribute(sensor_ip, "roi", f"{horizontal:.6f},{vertical:.6f}")


def parse_status(reply: str) -> dict[str, str]:
    values: dict[str, str] = {}
    for source_key, output_key in STATUS_FIELDS:
        match = re.search(rf"{re.escape(source_key)}=([^\s]+)", reply)
        if not match:
            continue
        value = match.group(1)
        if source_key == "time_config":
            value = parse_mode_name(value, SYNC_MODE_VALUE_TO_NAME)
        elif source_key == "up_time":
            try:
                value = f"{int(parse_finite_float(value))} s"
            except ValueError:
                pass
        values[output_key] = value

    if not values:
        values["raw"] = reply
    return values


def parse_mode_status(reply: str) -> dict[str, str]:
    # Format: 3,2,2,379 (Mode, PreMode, Status, TransitionMs)
    fields = reply.split(",")
    if len(fields) >= 3:
        try:
            mode = int(fields[0])
            status = int(fields[2])

            # Mapping from SDK
            mode_name = {
                1: "Sleep",
                2: "Standby",
                3: "WorkNormal",
                4: "ShortRange",
                5: "Calibration",
                6: "Protection",
            }.get(mode, f"Mode({mode})")

            status_name = {0: "None", 1: "Transition", 2: "Normal", 3: "Failed"}.get(
                status, f"Status({status})"
            )

            # Map to standard numeric status for compatibility with main script logic
            # 1 = Streaming/Normal, 0 = Idle/Standby
            std_status = "1" if status == 2 else "0"

            return {
                "mode": mode_name,
                "stream_status": std_status,
                "status_text": status_name,
                "transition_ms": fields[3] if len(fields) > 3 else "0",
            }
        except (ValueError, IndexError):
            pass
    return {}


def clean_value(value: str, prefix: str) -> str:
    if value.lower().startswith(prefix.lower()):
        return value[len(prefix) :].strip()
    return value


def parse_version(raw_version: str) -> str:
    for line in raw_version.splitlines():
        if "App Version:" in line:
            return clean_value(line, "App Version:")
        if "Firmware Version:" in line:
            return clean_value(line, "Firmware Version:")
    return raw_version


def read_device_info(sensor_ip: str) -> DeviceInfo:
    errors: dict[str, str] = {}

    def query(http_name: str, command: str) -> str:
        try:
            reply = get_http_attribute(sensor_ip, http_name)
            if reply.strip():
                return reply
        except OSError:
            pass
        return raw_command(sensor_ip, command)

    values = {}
    for name, http_name, command, parser in (
        ("model", "model", "get_model", lambda reply: clean_value(reply, "model:")),
        ("serial_number", "sn", "get_sn", lambda reply: clean_value(reply, "serial number:")),
        ("fw_version", "fw_version", "get_version", parse_version),
    ):
        values[name] = read_optional_field(
            name,
            lambda http_name=http_name, command=command: query(http_name, command),
            errors,
            parser,
        )
    if all(value is None for value in values.values()):
        raise OSError(f"No device information available: {errors}")
    return DeviceInfo(**values, errors=errors)


def read_optional_field(
    name: str,
    query: Callable[[], str],
    errors: dict[str, str],
    parser: Callable[[str], Any] = str,
) -> Any:
    """Keep unsupported or malformed fields distinct from valid empty/default settings."""
    try:
        reply = query()
        if not reply.strip():
            raise ValueError("Empty sensor response")
        value = parser(reply)
        if value is None or (isinstance(value, str) and not value.strip()):
            raise ValueError("Empty sensor value")
        return value
    except (OSError, ValueError, OverflowError) as error:
        errors[name] = str(error)
        return None


def parse_mode_name(raw: str, names: dict[int, str]) -> str:
    try:
        value = float(raw)
    except ValueError:
        return raw
    if not math.isfinite(value) or not value.is_integer():
        return raw
    return names.get(int(value), raw)


def parse_finite_float(raw: str) -> float:
    value = float(raw)
    if not math.isfinite(value):
        raise ValueError("Nonfinite sensor setting")
    return value


def read_config_info(sensor_ip: str) -> ConfigInfo:
    errors: dict[str, str] = {}
    network = read_optional_field(
        "network",
        lambda: raw_command(sensor_ip, "get_network"),
        errors,
        lambda reply: parse_network(reply, sensor_ip),
    )
    current_sensor_ip, mask, gateway = network if network else (sensor_ip, None, None)
    if not isinstance(current_sensor_ip, str) or not is_valid_ip(current_sensor_ip):
        errors["sensor_ip"] = f"Invalid address reported: {current_sensor_ip!r}"
        current_sensor_ip = sensor_ip
    if not isinstance(mask, str) or not is_valid_netmask(mask):
        errors["mask"] = "Netmask not reported or invalid"
        mask = None
    else:
        mask = normalize_netmask(mask)
    if not isinstance(gateway, str) or not is_valid_ip(gateway):
        errors["gateway"] = "Gateway not reported or invalid"
        gateway = None

    udp = read_optional_field(
        "udp_ports_ip",
        lambda: get_http_attribute(sensor_ip, "udp_ports_ip"),
        errors,
        parse_udp_ports_ip,
    )
    data_port, message_port, status_port, destination_ip, _, _, field_count = (
        udp if udp else (None, None, None, None, "", "", 0)
    )
    ports = {"data_port": data_port, "message_port": message_port, "status_port": status_port}
    for name, value in ports.items():
        if value is None or not 0 <= value <= 65535:
            errors.setdefault(name, "Port not reported or invalid")
            ports[name] = None
    if not isinstance(destination_ip, str) or not is_valid_ip(destination_ip):
        errors.setdefault("destination_ip", "Address not reported or invalid")
        destination_ip = None

    def finite_roi(reply: str) -> tuple[float, float]:
        horizontal, vertical = parse_roi(reply)
        if not math.isfinite(horizontal) or not math.isfinite(vertical):
            raise ValueError("Nonfinite ROI reported")
        return horizontal, vertical

    roi = read_optional_field(
        "roi",
        lambda: get_http_attribute(sensor_ip, "roi"),
        errors,
        finite_roi,
    )
    horizontal_roi, vertical_roi = roi if roi else (None, None)
    modes = {}
    for name, names in (
        ("reflectance_mode", REFLECTANCE_MODE_VALUE_TO_NAME),
        ("return_mode", RETURN_MODE_VALUE_TO_NAME),
    ):
        modes[name] = read_optional_field(
            name,
            lambda name=name: get_http_attribute(sensor_ip, name),
            errors,
            lambda reply, names=names: parse_mode_name(reply, names),
        )
    time_sync = read_optional_field(
        "time_sync",
        lambda: raw_command(sensor_ip, "get_i_config time time_stamping"),
        errors,
        lambda reply: parse_mode_name(
            parse_i_config_value(reply, "time", "time_stamping"), SYNC_MODE_VALUE_TO_NAME
        ),
    )
    device_model = read_optional_field(
        "model",
        lambda: raw_command(sensor_ip, "get_model"),
        errors,
        lambda reply: clean_value(reply, "model:"),
    )
    # lidar_communication.cpp asks Robin-W and Robin-E-lite for the rate directly
    # and reads every other model's out of the config section it keeps it in.
    section, key = FRAME_RATE_CONFIG_KEY
    direct = reads_frame_rate_directly(device_model)
    frame_rate = read_optional_field(
        "frame_rate",
        lambda: raw_command(
            sensor_ip, "get_frame_rate" if direct else f"get_i_config {section} {key}"
        ),
        errors,
        lambda reply: parse_finite_float(
            reply if direct else parse_i_config_value(reply, section, key)
        ),
    )
    return ConfigInfo(
        sensor_ip=current_sensor_ip,
        mask=mask,
        gateway=gateway,
        destination_ip=destination_ip,
        data_port=ports["data_port"],
        message_port=ports["message_port"],
        status_port=ports["status_port"],
        return_mode=modes["return_mode"],
        reflectance_mode=modes["reflectance_mode"],
        time_sync=time_sync,
        frame_rate=frame_rate,
        horizontal_roi=horizontal_roi,
        vertical_roi=vertical_roi,
        udp_field_count=field_count,
        errors=errors,
    )


def read_status_info(sensor_ip: str) -> StatusInfo:
    errors = []
    try:
        reply = raw_command(sensor_ip, "get_status")
    except OSError as error:
        errors.append(str(error))
        reply = ""
    if reply and "stream_status" in reply:
        return StatusInfo(parse_status(reply))

    try:
        reply_mode = http_get(sensor_ip, "/command/?get_mode_status")
    except OSError as error:
        errors.append(str(error))
        reply_mode = ""
    if reply_mode:
        result = parse_mode_status(reply_mode)
        if result:
            return StatusInfo(result)
    return StatusInfo(
        {"raw": reply or ("unavailable: " + "; ".join(errors) if errors else "No response")}
    )


def require_available(**values: Any) -> None:
    missing = [name for name, value in values.items() if value is None]
    if missing:
        raise ValueError(
            "Cannot safely apply settings without "
            + ", ".join(missing)
            + "; obtain valid readback or specify the complete affected settings explicitly"
        )


def format_number(value: float | None, digits: int = 5) -> str:
    return "unavailable" if value is None else f"{value:.{digits}f}"


def validate_port(name: str, port: int | None) -> None:
    if port is not None and (port < 0 or 65535 < port):
        raise ValueError(f"Invalid {name} {port}. It must be in the range of 0 to 65535.")


def start_point_cloud_output(
    sensor_ip: str, data_port: int, udp_ports_ip: str | None = None
) -> None:
    """Enable the point cloud server, select WorkNormal and start streaming."""
    print("Starting PCS sequence...", end=" ", flush=True)
    # Ensure a destination changed in this run is set BEFORE enabled=1 for Falcon
    # sensors. An unchanged destination is left exactly as the sensor holds it.
    if udp_ports_ip is not None:
        try:
            raw_command(sensor_ip, f"set_attribute udp_ports_ip={udp_ports_ip}")
        except OSError as error:
            print(f"Could not reapply UDP destination: {error}")

    set_attribute_with_fallback(sensor_ip, "enabled", "1")
    print("Done")
    time.sleep(1)  # Give PCS time to initialize

    print("Setting WorkNormal mode...", end=" ", flush=True)
    # SDK mode 1 is sleep, not a valid work-mode fallback.
    set_attribute_with_fallback(sensor_ip, "mode", "3")
    print("Done (mode=3)")

    if not trigger_streaming(sensor_ip, data_port=data_port):
        raise OSError("Sensor did not accept the streaming start command")


def restore_point_cloud_output(
    sensor_ip: str, data_port: int | None, udp_ports_ip: str | None = None
) -> bool:
    """Restart the output a failed configuration stopped; report, never raise, on failure.

    The caller re-raises the configuration error, so that error stays the one the
    operator sees, and this says whether the sensor was left streaming or not.
    """
    print("\nConfiguration failed after the point cloud output was stopped; restarting it...")
    try:
        if data_port is None:
            raise ValueError("the data port to stream to is unknown")
        start_point_cloud_output(sensor_ip, data_port, udp_ports_ip)
    except (OSError, ValueError) as error:
        print(
            f"Could not restart the point cloud output: {error}\n"
            "The sensor's point cloud server is still DISABLED. Fix the reported problem, "
            f"then run with --sensor-ip {sensor_ip} --start.",
            file=sys.stderr,
        )
        return False
    print("The point cloud output was restarted, but the configuration did not complete.")
    return True


def canonical_mode(raw: str | None, values: dict[str, int], names: dict[int, str]) -> str | None:
    """Name a mode given by name or number the way readback reports it."""
    return None if raw is None else names[values[raw]]


def readback_matches(requested: Any, actual: Any) -> bool:
    if isinstance(requested, float):
        return isinstance(actual, (int, float)) and math.isclose(actual, requested, abs_tol=1e-3)
    return actual == requested


def verify_final_state(
    sensor_ip: str, required: bool, requested: dict[str, Any] | None = None
) -> None:
    """Read the sensor back, compare the settings written in this run, report streaming.

    ``requested`` maps ConfigInfo field names to the values written in this run.
    When ``required``, a readback failure fails the command instead of being noted.
    """
    print("\nFinal State Verification:")
    try:
        final_config = read_config_info(sensor_ip)
        final_status = read_status_info(sensor_ip)
        print(f"  Sensor IP:     {final_config.sensor_ip}")
        print(f"  Subnet Mask:   {final_config.mask}")
        print(f"  Destination:   {final_config.destination_ip}:{final_config.data_port}")
        unconfirmed = []
        for name, value in (requested or {}).items():
            actual = getattr(final_config, name)
            matches = readback_matches(value, actual)
            if not matches:
                unconfirmed.append(name)
            shown = "unavailable" if actual is None else actual
            print(f"  {name}: {shown} (requested {value})" + ("" if matches else " <- differs"))
        print(f"  Stream Status: {final_status.status.get('stream_status', 'Unknown')}")
        if unconfirmed:
            print(
                f"\nWarning: the sensor does not read back {', '.join(unconfirmed)} as "
                "requested. It acknowledged the change, but may need a reboot to apply "
                "it or may not support it; confirm on the device."
            )
        print(f"  Data Sent:     {final_status.status.get('data_sent', '0')}")

        raw_status = final_status.status.get("stream_status")
        status_text = final_status.status.get("status_text", "")

        is_streaming = raw_status in ["1", "3"] or status_text == "Normal"
        is_ready = raw_status == "2" and status_text != "Normal"
        is_idle = raw_status == "0" or status_text in ["Standby", "Sleep"]

        if is_streaming:
            print("\nSuccess: the sensor reports that it is streaming.")
        elif is_ready:
            print(
                "\nNote: stream status is READY. The sensor is initialized but "
                "is not transmitting yet."
            )
            if final_config.destination_ip == "0.0.0.0":
                print(
                    "Action required: the destination IP is still 0.0.0.0. The sensor "
                    "needs a valid destination before it will stream."
                )
            else:
                print(
                    "Check that the lidar mode is 'WorkNormal' (mode=3) and that no "
                    "hardware errors are reported."
                )
        elif is_idle:
            print("\nNote: stream status is IDLE.")
            print(
                "Check whether the lidar is in 'Standby' in the web UI, or toggle PCS "
                "with --stop followed by --start."
            )
        else:
            print(f"\nStream status is {raw_status} (Unknown).")
            if status_text:
                print(f"Status Text: {status_text}")
    except Exception as e:
        if required:
            raise OSError(f"Could not verify final sensor status: {e}") from e
        print(f"  Could not verify final status: {e}")


def main() -> None:

    class NameSpace:
        sensor_ip: str
        destination_ip: str | None
        data_port: int | None
        message_port: int | None
        status_port: int | None
        new_sensor_ip: str | None
        mask: str | None
        gateway: str | None
        return_mode: str | None
        reflectance_mode: str | None
        time_sync: str | None
        frame_rate: float | None
        horizontal_roi: float | None
        vertical_roi: float | None
        model: str | None
        download: bool
        stop: bool
        start: bool

    parser = ArgumentParser()
    parser.add_argument(
        "--sensor-ip", type=str, required=True, help="The current sensor IP address"
    )
    parser.add_argument(
        "--destination-ip",
        type=str,
        default=None,
        help="Change the current destination IP address to the given one",
    )
    parser.add_argument(
        "--data-port",
        type=int,
        default=None,
        help="Change the current destination data port to the given one",
    )
    parser.add_argument(
        "--message-port",
        type=int,
        default=None,
        help="Change the current destination message port to the given one",
    )
    parser.add_argument(
        "--status-port",
        type=int,
        default=None,
        help="Change the current destination status port to the given one",
    )
    parser.add_argument(
        "--new-sensor-ip",
        "--new-ip",
        type=str,
        dest="new_sensor_ip",
        default=None,
        help="Change the current sensor IP address to the given one",
    )
    parser.add_argument(
        "--mask",
        type=str,
        default=None,
        help=(
            "Change the current net mask to the given one. "
            "You can pass it in either a CIDR notation or dotted-decimal notation."
        ),
    )
    parser.add_argument(
        "--gateway",
        type=str,
        default=None,
        help="Change the current gateway to the given one",
    )
    parser.add_argument(
        "--return-mode",
        type=str,
        default=None,
        help="Change the current return mode to one of: Single, Dual, StrongestFurthest",
    )
    parser.add_argument(
        "--reflectance-mode",
        type=str,
        default=None,
        help="Change the reflectance mode to one of: None, Intensity, Reflectivity",
    )
    parser.add_argument(
        "--time-sync",
        type=str,
        default=None,
        help="Change the time sync mode to one of: Host, PTP, GPS, File, NTP",
    )
    parser.add_argument(
        "--sensor-model",
        type=str,
        default=None,
        choices=sorted(MODEL_LIMITS),
        help=(
            "The sensor model, so its published limits are enforced. Without it "
            "the model is taken from get_model, which answers with a letter."
        ),
    )
    parser.add_argument(
        "--frame-rate",
        type=float,
        default=None,
        help="Change the frame rate to the given value in Hz",
    )
    parser.add_argument(
        "--horizontal-roi",
        type=float,
        default=None,
        help="Change the horizontal ROI to the given value in degrees",
    )
    parser.add_argument(
        "--vertical-roi",
        type=float,
        default=None,
        help="Change the vertical ROI to the given value in degrees",
    )
    parser.add_argument(
        "--reboot",
        action="store_true",
        help="Reboot the sensor after applying changes",
    )
    parser.add_argument(
        "--download",
        action="store_true",
        help="Download calibration and angle table files from the sensor",
    )
    parser.add_argument(
        "--keep-alive",
        action="store_true",
        help="Keep TCP connection open after starting stream",
    )
    parser.add_argument(
        "--start",
        action="store_true",
        help="Enable PCS and set mode to WorkNormal (start streaming)",
    )
    parser.add_argument(
        "--stop",
        action="store_true",
        help="Disable PCS (stop streaming)",
    )

    args = parser.parse_args(namespace=NameSpace)

    if args.start and args.stop:
        parser.error("--start and --stop are mutually exclusive")

    # set_network can move the sensor to another address, and nothing tells this
    # utility when that takes effect. Every later command would still go to
    # --sensor-ip, so a network change is made on its own.
    if any(value is not None for value in (args.new_sensor_ip, args.mask, args.gateway)):
        combined = [
            option
            for option, value in (
                ("--destination-ip", args.destination_ip),
                ("--data-port", args.data_port),
                ("--message-port", args.message_port),
                ("--status-port", args.status_port),
                ("--return-mode", args.return_mode),
                ("--reflectance-mode", args.reflectance_mode),
                ("--time-sync", args.time_sync),
                ("--frame-rate", args.frame_rate),
                ("--horizontal-roi", args.horizontal_roi),
                ("--vertical-roi", args.vertical_roi),
                ("--start", args.start or None),
                ("--stop", args.stop or None),
                ("--reboot", args.reboot or None),
                ("--download", args.download or None),
            )
            if value is not None
        ]
        if combined:
            parser.error(
                "--new-sensor-ip, --mask and --gateway cannot be combined with "
                f"{', '.join(combined)}: the sensor may stop answering at --sensor-ip "
                "once its network changes. Apply the network change on its own, then "
                "rerun with --sensor-ip <new address> for the rest."
            )

    if not is_valid_ip(args.sensor_ip):
        raise ValueError(f"Invalid sensor IP {args.sensor_ip}")
    if not is_valid_ip(args.destination_ip):
        raise ValueError(f"Invalid destination IP {args.destination_ip}")
    if not is_valid_ip(args.new_sensor_ip):
        raise ValueError(f"Invalid new sensor IP {args.new_sensor_ip}")
    if not is_valid_ip(args.gateway):
        raise ValueError(f"Invalid gateway {args.gateway}")

    if args.mask is not None:
        if is_valid_netmask(args.mask):
            args.mask = normalize_netmask(args.mask)
        else:
            raise ValueError(
                f"Invalid net mask {args.mask}. "
                "It must be in the range of 0.0.0.0 (/0) to 255.255.255.255 (/32)."
            )

    validate_port("data_port", args.data_port)
    validate_port("message_port", args.message_port)
    validate_port("status_port", args.status_port)

    if args.return_mode is not None and args.return_mode not in RETURN_MODE_NAME_TO_VALUE:
        raise ValueError("Invalid return mode. Use Single, Dual, StrongestFurthest, 1, 2, or 3.")
    if (
        args.reflectance_mode is not None
        and args.reflectance_mode not in REFLECTANCE_MODE_NAME_TO_VALUE
    ):
        raise ValueError("Invalid reflectance mode. Use None, Intensity, Reflectivity, 0, 1, or 2.")
    if args.time_sync is not None and args.time_sync not in SYNC_MODE_NAME_TO_VALUE:
        raise ValueError("Invalid time sync mode. Use Host, PTP, GPS, File, NTP, or 0-4.")
    widest_low, widest_high = WIDEST_FRAME_RATES
    if args.frame_rate is not None and not widest_low <= args.frame_rate <= widest_high:
        raise ValueError(
            "Invalid frame rate. No Seyond model publishes a rate outside "
            f"{describe_rates(widest_low, widest_high)}."
        )

    device_info = read_device_info(args.sensor_ip)
    device_info.print(title="Device Info")
    print()
    args.model = device_info.model
    args.identified_model = identify_model(args.sensor_model, device_info.model)
    if args.identified_model is not None:
        check_published_limits(args, args.identified_model)
    else:
        print(
            f"Note: model {device_info.model!r} has no published limits in this tool, "
            "so settings are passed through and the sensor decides.\n"
        )

    config_info = read_config_info(args.sensor_ip)
    config_info.print(title="Config Info")
    print()

    status_info = read_status_info(args.sensor_ip)
    status_info.print(title="Lidar Status")
    print()

    current_sensor_ip = config_info.sensor_ip
    current_mask = config_info.mask
    current_gateway = config_info.gateway
    current_destination_ip = config_info.destination_ip
    current_data_port = config_info.data_port
    current_message_port = config_info.message_port
    current_status_port = config_info.status_port
    current_return_mode = config_info.return_mode
    current_reflectance_mode = config_info.reflectance_mode
    current_time_sync = config_info.time_sync
    current_frame_rate = config_info.frame_rate
    current_horizontal_roi = config_info.horizontal_roi
    current_vertical_roi = config_info.vertical_roi

    destination_ip = current_destination_ip if args.destination_ip is None else args.destination_ip
    data_port = current_data_port if args.data_port is None else args.data_port
    message_port = current_message_port if args.message_port is None else args.message_port
    status_port = current_status_port if args.status_port is None else args.status_port
    new_sensor_ip = current_sensor_ip if args.new_sensor_ip is None else args.new_sensor_ip
    mask = current_mask if args.mask is None else args.mask
    gateway = current_gateway if args.gateway is None else args.gateway
    return_mode = current_return_mode if args.return_mode is None else args.return_mode
    reflectance_mode = (
        current_reflectance_mode if args.reflectance_mode is None else args.reflectance_mode
    )
    time_sync = current_time_sync if args.time_sync is None else args.time_sync
    frame_rate = current_frame_rate if args.frame_rate is None else args.frame_rate
    horizontal_roi = current_horizontal_roi if args.horizontal_roi is None else args.horizontal_roi
    vertical_roi = current_vertical_roi if args.vertical_roi is None else args.vertical_roi

    # Start configuring sequence
    pcs_stopped = False
    config_needed = any(
        value is not None
        for value in (
            args.destination_ip,
            args.data_port,
            args.message_port,
            args.status_port,
            args.new_sensor_ip,
            args.mask,
            args.gateway,
            args.return_mode,
            args.reflectance_mode,
            args.time_sync,
            args.frame_rate,
            args.horizontal_roi,
            args.vertical_roi,
        )
    )

    network_change_requested = any(
        value is not None for value in (args.new_sensor_ip, args.mask, args.gateway)
    )
    destination_change_requested = any(
        value is not None
        for value in (args.destination_ip, args.data_port, args.message_port, args.status_port)
    )
    # Validate readback dependencies before stopping or mutating the sensor.
    if network_change_requested:
        require_available(model=args.model, sensor_ip=new_sensor_ip, mask=mask, gateway=gateway)
        check_sdk_network_rules(new_sensor_ip, mask, gateway)
    if destination_change_requested:
        require_available(
            destination_ip=destination_ip,
            data_port=data_port,
            message_port=message_port,
            status_port=status_port,
        )
    if args.start or (config_needed and not args.stop):
        require_available(data_port=data_port)
    if args.horizontal_roi is not None or args.vertical_roi is not None:
        require_available(horizontal_roi=horizontal_roi, vertical_roi=vertical_roi)
        check_roi_values(horizontal_roi, vertical_roi, args.identified_model)
    if network_change_requested and not yesno(
        "Are you sure you want to change the sensor network settings from "
        f"{current_sensor_ip}/{current_mask} gw={current_gateway} to "
        f"{new_sensor_ip}/{mask} gw={gateway}?"
    ):
        print("Aborted")
        return

    # A network change runs alone and is not wrapped in a stop and restart: the
    # restart would go to an address the sensor may no longer answer at.
    if config_needed and not args.stop and not args.start and not network_change_requested:
        print("Stopping PCS for configuration...", end=" ", flush=True)
        try:
            set_http_attribute(args.sensor_ip, "enabled", "0")
            pcs_stopped = True
            print("Done")
        except Exception:
            print("Failed (continuing anyway)")

    # From the stop above until the restart below, the point cloud output is off.
    # A failure in between must not leave it off silently.
    applied_data_port = current_data_port
    # The exact destination written in this run, if any. The restart re-sends only
    # this: rebuilding it from readback would drop fields, such as the six-field
    # destination Robin E1X firmware reports, that a four-field write cannot carry.
    applied_udp_ports_ip = None
    try:
        # 1. Network settings (always made on their own; see the argument checks)
        if network_change_requested:
            # The SDK sends twelve octets for every model: lidar_util's set_network
            # splits its dotted arguments before writing "set_network %u" twelve times.
            net_cmd = "set_network " + " ".join(
                " ".join(part.split("."))
                for part in (new_sensor_ip, mask, gateway if gateway else "0.0.0.0")
            )

            print(f"Applying: {net_cmd}...", end=" ")
            require_command_reply(raw_command(args.sensor_ip, net_cmd), net_cmd)
            # set_network is the whole operation. lidar_util sends it and stops; no
            # SDK source and no manual has a command that commits it afterwards.
            print("Done")
            print(
                f"The sensor may now answer only at {new_sensor_ip}/{mask} gw={gateway}. "
                "Confirm the change, and make any further changes, with:"
            )
            print(Syntax(f"python3 {sys.argv[0]} --sensor-ip {new_sensor_ip}", "console"))

        # 2. Download calibration files
        if args.download:
            print("\nDownloading calibration files...")
            downloaded = False

            # a. Try anglehv_table via HTTP (prefer 8010)
            try:
                print("Checking anglehv_table...", end=" ", flush=True)
                table_data = http_get(
                    args.sensor_ip,
                    "/command/?get_anglehv_table",
                    port=HTTP_PORT,
                    as_bytes=True,
                )
                if table_data:
                    if table_data.lstrip().lower().startswith((b"error", b"fail")):
                        raise OSError("Sensor returned an error instead of calibration data")
                    is_hex = len(table_data) < 1000 and all(
                        c in b"0123456789abcdefABCDEF \n\r" for c in table_data[:100]
                    )
                    if is_hex and b" " in table_data:
                        table_data = bytes.fromhex(table_data.decode("ascii"))
                    write_download("anglehv_table.bin", table_data)
                    downloaded = True
                    print(f"Done (saved {len(table_data)} bytes to anglehv_table.bin)")
                else:
                    print("Not found.")
            except Exception as e:
                print(f"Skipped ({e})")

            # b. Try geo_yaml (cal file 0) via TCP
            success = download_binary_file(
                args.sensor_ip, "download_cal_file 0", "geo_calibration.yaml"
            )
            if not success:
                # Try variant
                success = download_binary_file(
                    args.sensor_ip, "get_geo_yaml", "geo_calibration.yaml"
                )
            downloaded = downloaded or success

            # c. Try sn.yaml (cal file 1)
            downloaded = (
                download_binary_file(args.sensor_ip, "download_cal_file 1", "sn_calibration.yaml")
                or downloaded
            )
            if not downloaded:
                raise OSError("No calibration files could be downloaded")

        # 3. Destination settings (can depend on subnet)
        if destination_change_requested:
            print(
                "Changing destination IP/data_port/message_port/status_port from "
                f"{current_destination_ip}:{current_data_port}:"
                f"{current_message_port}:{current_status_port} to "
                f"{destination_ip}:{data_port}:{message_port}:{status_port}...",
                end=" ",
                flush=True,
            )

            # A network change never shares a run with this, so the sensor's
            # network is the one read back.
            active_sensor_ip = current_sensor_ip
            active_mask = current_mask
            if active_mask is None:
                print("Subnet readback unavailable; destination subnet could not be checked.")
            elif not is_same_subnet(destination_ip, active_sensor_ip, active_mask):
                print(
                    f"\nWarning: destination IP {destination_ip} is not in the same subnet "
                    f"as sensor {active_sensor_ip}/{active_mask}."
                )
                print(
                    "The sensor may reject this setting with HTTP 400 if it cannot route to it.\n"
                )

            # Try preferred format based on current field count
            formats = []
            # Modern sensors (E1X) often prefer 6 fields,
            # but Falcon-based (Hummingbird/Robin) prefer 4 or even 3.
            # Only E1X firmware accepts the six-field form; the driver assumes four.
            if config_info.udp_field_count >= 6:
                formats = [
                    f"{data_port},{message_port},{status_port},"
                    f"{destination_ip},{destination_ip},{config_info.sensor_ip}",
                    f"{data_port},{message_port},{status_port},{destination_ip}",
                ]
            else:
                formats = [f"{data_port},{message_port},{status_port},{destination_ip}"]

            success = False
            last_err = ""
            for params in formats:
                try:
                    set_http_attribute(args.sensor_ip, "udp_ports_ip", params)
                    applied_udp_ports_ip = params
                    success = True
                    break
                except (SensorUnreachableError, SensorCommandRejectedError) as e:
                    last_err = str(e)
                    continue

            if success:
                print("Done")
                applied_data_port = data_port
            else:
                raise OSError(f"Could not set UDP destination: {last_err}")

        # 4. Measurement settings
        apply_measurement_configuration(args.sensor_ip, args, horizontal_roi, vertical_roi)
    except BaseException:
        if pcs_stopped:
            restore_point_cloud_output(args.sensor_ip, applied_data_port, applied_udp_ports_ip)
        raise

    # 5. Restart the point cloud output
    if pcs_stopped or args.start:
        start_point_cloud_output(args.sensor_ip, data_port, applied_udp_ports_ip)

        if args.keep_alive:
            print(f"\n[KEEP-ALIVE] Maintaining control connection to {args.sensor_ip}...")
            print("[KEEP-ALIVE] Press Ctrl+C to stop streaming.")
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.settimeout(10)
                    s.connect((args.sensor_ip, CONTROL_PORT))
                    # Poll status on a separate connection while streaming.
                    while True:
                        s.sendall(b"get_status\n")
                        if not s.recv(1024):
                            raise OSError("Sensor closed the control connection")
                        time.sleep(2)
            except KeyboardInterrupt:
                print("\nStopping stream...")
                raw_command(args.sensor_ip, "stop")
            except Exception as e:
                raise OSError(f"Keep-alive control connection lost: {e}") from e

    if args.stop:
        print("Stopping PCS...", end=" ", flush=True)
        try:
            set_http_attribute(args.sensor_ip, "enabled", "0")
            print("Done")
        except Exception as e:
            raise OSError(f"Failed to stop sensor: {e}") from e

    if network_change_requested:
        # The sensor may already be answering at its new address only, and nothing
        # else was allowed in this run, so the old address is not read back.
        print(
            "\nFinal state verification skipped: verify the network change at the "
            "new address with the command above."
        )
    else:
        # Each measurement setting written in this run, as the readback names it.
        requested = {
            "return_mode": canonical_mode(
                args.return_mode, RETURN_MODE_NAME_TO_VALUE, RETURN_MODE_VALUE_TO_NAME
            ),
            "reflectance_mode": canonical_mode(
                args.reflectance_mode,
                REFLECTANCE_MODE_NAME_TO_VALUE,
                REFLECTANCE_MODE_VALUE_TO_NAME,
            ),
            "time_sync": canonical_mode(
                args.time_sync, SYNC_MODE_NAME_TO_VALUE, SYNC_MODE_VALUE_TO_NAME
            ),
            "frame_rate": args.frame_rate,
        }
        if args.horizontal_roi is not None or args.vertical_roi is not None:
            requested["horizontal_roi"] = float(horizontal_roi)
            requested["vertical_roi"] = float(vertical_roi)
        verify_final_state(
            args.sensor_ip,
            bool(config_needed or args.start or args.stop or args.reboot),
            {name: value for name, value in requested.items() if value is not None},
        )

    if args.reboot:
        print(f"Rebooting sensor {args.sensor_ip}...", end=" ", flush=True)
        try:
            set_http_attribute(args.sensor_ip, "reboot", "1")
            print("Done")
        except (SensorUnreachableError, SensorCommandRejectedError) as e:
            print(f"Failed: {e}")
            # Fall back to the raw control port.
            try:
                require_command_reply(raw_command(args.sensor_ip, "reboot 1"), "reboot 1")
                print("Done (via raw command)")
            except Exception as error:
                raise OSError("Sensor reboot failed over both control transports") from error

    if any(
        value is not None
        for value in (
            args.destination_ip,
            args.data_port,
            args.message_port,
            args.status_port,
            args.new_sensor_ip,
            args.mask,
            args.gateway,
            args.return_mode,
            args.reflectance_mode,
            args.time_sync,
            args.frame_rate,
            args.horizontal_roi,
            args.vertical_roi,
        )
    ):
        table = Table(
            "Parameter", "Old", "New", title="What's Changed", highlight=True, min_width=50
        )

        def roi(value: Any) -> str:
            return format_number(value, 6)

        # Each parameter with its old and new value, and how that value is shown.
        changes = (
            ("sensor_ip", current_sensor_ip, new_sensor_ip, str),
            ("destination_ip", current_destination_ip, destination_ip, str),
            ("data_port", current_data_port, data_port, str),
            ("message_port", current_message_port, message_port, str),
            ("status_port", current_status_port, status_port, str),
            ("mask", current_mask, mask, str),
            ("gateway", current_gateway, gateway, str),
            ("return_mode", current_return_mode, return_mode, str),
            ("reflectance_mode", current_reflectance_mode, reflectance_mode, str),
            ("time_sync", current_time_sync, time_sync, str),
            ("frame_rate", current_frame_rate, frame_rate, format_number),
            ("horizontal_roi", current_horizontal_roi, horizontal_roi, roi),
            ("vertical_roi", current_vertical_roi, vertical_roi, roi),
        )
        for name, old_value, new_value, show in changes:
            if new_value != old_value:
                table.add_row(name, show(old_value), show(new_value))

        print()
        print(table)


def run() -> int:
    """Run the utility and turn an expected failure into a message and exit status."""
    try:
        main()
    except (OSError, ValueError) as error:
        print(f"Sensor configuration failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(run())

# Copyright 2026 TIER IV, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# cspell:ignore capsys

from http.server import BaseHTTPRequestHandler
from http.server import ThreadingHTTPServer
import importlib.util
import io
import json
import math
from pathlib import Path
import re
import socket
import struct
import sys
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock
from unittest.mock import call

import pytest

_spec = importlib.util.spec_from_file_location(
    "seyond_config", Path(__file__).resolve().parents[1] / "seyond_config.py"
)
cli = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = cli
_spec.loader.exec_module(cli)
direct_urlopen = cli.urlopen
real_socket = socket.socket
REPO_ROOT = Path(__file__).resolve().parents[2]
SEYOND_PACKAGES = REPO_ROOT / "src" / "nebula_seyond"


@pytest.fixture(autouse=True)
def isolated_transport(monkeypatch):
    monkeypatch.setattr(cli.socket, "socket", MagicMock(side_effect=AssertionError("real socket")))
    monkeypatch.setattr(cli, "urlopen", MagicMock(side_effect=AssertionError("real HTTP")))


@pytest.mark.parametrize(
    "ip,valid",
    [(None, True), ("127.0.0.1", True), ("::1", False), ("256.0.0.1", False), ("", False)],
)
def test_ip(ip, valid):
    assert cli.is_valid_ip(ip) == valid


@pytest.mark.parametrize("mask", ["24", "/24", "255.255.255.0"])
def test_netmask(mask):
    assert cli.is_valid_netmask(mask)
    assert cli.normalize_netmask(mask) == "255.255.255.0"


@pytest.mark.parametrize("mask", ["33", "255.0.255.0", "invalid"])
def test_invalid_netmask(mask):
    assert not cli.is_valid_netmask(mask)
    with pytest.raises(ValueError):
        cli.normalize_netmask(mask)


def test_subnet_and_port_boundaries():
    assert cli.is_same_subnet("255.255.255.255", "192.168.1.2", "24")
    assert cli.is_same_subnet("192.168.1.3", "192.168.1.2", "24")
    assert not cli.is_same_subnet("192.168.2.3", "192.168.1.2", "24")
    for port in [None, 0, 1, 65535]:
        cli.validate_port("data", port)
    for port in [-1, 65536]:
        with pytest.raises(ValueError, match="data"):
            cli.validate_port("data", port)


@pytest.mark.parametrize(
    "reply,expected",
    [
        ("", ("192.168.1.2", None, None)),
        (
            '{"response":{"IPv4":{"IP":"1.2.3.4","NETWORK":"255.0.0.0","GATEWAY":"1.0.0.1"}}}',
            ("1.2.3.4", "255.0.0.0", "1.0.0.1"),
        ),
        ("IP=1.2.3.4 netmask=255.0.0.0 gateway=1.0.0.1", ("1.2.3.4", "255.0.0.0", "1.0.0.1")),
        ("IP = 1.2.3.4\nmask = 255.0.0.0\ngateway = 1.0.0.1", ("1.2.3.4", "255.0.0.0", "1.0.0.1")),
        ("malformed", ("192.168.1.2", None, None)),
    ],
)
def test_network_reply_formats(reply, expected):
    assert cli.parse_network(reply, "192.168.1.2") == expected


@pytest.mark.parametrize(
    "reply,expected",
    [
        ('{"response":{"IP":"1.2.3.4"}}', (None, None, None, "1.2.3.4", "", "", 1)),
        ("1,2,3,1.2.3.4", (1, 2, 3, "1.2.3.4", "0.0.0.0", "0.0.0.0", 4)),
        ("1 2 3 a b c", (1, 2, 3, "a", "b", "c", 6)),
        ("bad 2 3 a", (None, None, None, None, "", "", 0)),
        ("{", (None, None, None, None, "", "", 0)),
        ("", (None, None, None, None, "", "", 0)),
    ],
)
def test_udp_reply_formats(reply, expected):
    assert cli.parse_udp_ports_ip(reply) == expected


def test_config_and_status_parsers():
    assert cli.parse_roi("1.5,-2.5") == (1.5, -2.5)
    with pytest.raises(ValueError):
        cli.parse_roi("bad")
    assert (
        cli.parse_i_config_value('{"response":{"time_stamping":1}}', "time", "time_stamping") == "1"
    )
    assert (
        cli.parse_i_config_value(
            "[time]\ntime_stamping = 2\n[other]\ntime_stamping=3", "time", "time_stamping"
        )
        == "2"
    )
    with pytest.raises(ValueError):
        cli.parse_i_config_value("[other]\ntime_stamping=3", "time", "time_stamping")
    assert cli.parse_status("time_config=1 up_time=2.5 err=7")["time_sync"] == "PTP"
    assert cli.parse_status("time_config=x up_time=x")["uptime"] == "x"
    assert cli.parse_status("bad") == {"raw": "bad"}
    assert cli.parse_mode_status("3,2,2,379") == {
        "mode": "WorkNormal",
        "stream_status": "1",
        "status_text": "Normal",
        "transition_ms": "379",
    }
    assert cli.parse_mode_status("2,1,1")["stream_status"] == "0"
    assert cli.parse_mode_status("99,1,99")["status_text"] == "Status(99)"
    assert cli.parse_mode_status("bad,1,2") == {}
    assert cli.parse_mode_status("") == {}
    assert cli.clean_value("MODEL: x", "model:") == "x"
    assert cli.clean_value("other", "model:") == "other"
    assert cli.parse_version("App Version: 1\nFirmware Version: 2") == "1"
    assert cli.parse_version("Firmware Version: 2") == "2"
    assert cli.parse_version("unknown") == "unknown"


def test_confirmation_retries(monkeypatch):
    monkeypatch.setattr("builtins.input", MagicMock(side_effect=["invalid", " Y ", "n"]))
    assert cli.yesno("apply?")
    assert not cli.yesno("apply?")


def measurement_args(**kwargs):
    values = {
        name: None
        for name in [
            "return_mode",
            "reflectance_mode",
            "time_sync",
            "frame_rate",
            "horizontal_roi",
            "vertical_roi",
        ]
    }
    # main() fills args.model in from get_model before applying anything.
    return SimpleNamespace(**({"model": "w", "identified_model": None} | values | kwargs))


def test_measurement_commands_and_no_implicit_defaults(monkeypatch):
    http = MagicMock()
    raw = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "set_http_attribute", http)
    monkeypatch.setattr(cli, "raw_command", raw)
    cli.apply_measurement_configuration("sensor", measurement_args(), 1, 2)
    http.assert_not_called()
    raw.assert_not_called()
    cli.apply_measurement_configuration(
        "sensor",
        measurement_args(
            return_mode="Dual",
            reflectance_mode="Intensity",
            time_sync="PTP",
            frame_rate=10,
            horizontal_roi=1,
        ),
        1,
        2,
    )
    assert http.call_args_list == [
        call("sensor", "return_mode", "2"),
        call("sensor", "reflectance_mode", "1"),
        call("sensor", "roi", "1.000000,2.000000"),
    ]
    assert raw.call_args_list == [
        call("sensor", "set_i_config time time_stamping 1"),
        call("sensor", "set_i_config motor galvo_framerate 10.000000"),
    ]


@pytest.mark.parametrize(
    "model", ["w", "k", "K", "f", "h", "e", "l", None, "", "HummingbirdD1", "RobinE1X"]
)
def test_frame_rate_is_written_where_the_sdk_keeps_it(monkeypatch, model):
    """One key holds every model's rate, so the write never depends on the model.

    lidar_util writes "set_i_config motor galvo_framerate" whatever is on the
    other end, and the SDK reads galvo_framerate out of the running mode's
    section. No SDK source and no manual names a per-model key.
    """
    expected = "set_i_config motor galvo_framerate 10.000000"
    raw = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "raw_command", raw)
    cli.apply_measurement_configuration(
        "sensor", measurement_args(model=model, frame_rate=10), 0, 0
    )
    assert raw.call_args_list == [call("sensor", expected)]
    if not cli.reads_frame_rate_directly(model):
        # The readback asks for exactly the section and key just written.
        section, key = cli.FRAME_RATE_CONFIG_KEY
        assert expected.startswith(f"set_i_config {section} {key} ")


@pytest.mark.parametrize("reply", ["", "error: rejected", "FAIL"])
@pytest.mark.parametrize("option", [{"time_sync": "PTP"}, {"frame_rate": 10}])
def test_measurement_rejections(monkeypatch, reply, option):
    monkeypatch.setattr(cli, "raw_command", MagicMock(return_value=reply))
    with pytest.raises(OSError, match="Sensor rejected set_i_config"):
        cli.apply_measurement_configuration("sensor", measurement_args(**option), 0, 0)


@pytest.mark.parametrize(
    "sensor_ip,mask,gateway,refused",
    [
        ("192.168.1.10", "255.255.255.0", "192.168.1.1", False),
        ("192.168.1.10", "255.255.255.0", "", False),
        ("192.168.1.10", "255.255.255.0", "0.0.0.0", False),
        # lidar_util: "IP cannot start with 0" / "with 255".
        ("0.168.1.10", "255.255.255.0", "", True),
        ("255.168.1.10", "255.255.255.0", "", True),
        # The network and broadcast addresses of its own subnet.
        ("192.168.1.0", "255.255.255.0", "", True),
        ("192.168.1.255", "255.255.255.0", "", True),
        # An all-zero netmask leaves the sensor on no network at all.
        ("192.168.1.10", "0.0.0.0", "", True),
        # A gateway outside the subnet, or equal to the sensor itself.
        ("192.168.1.10", "255.255.255.0", "10.0.0.1", True),
        ("192.168.1.10", "255.255.255.0", "192.168.1.10", True),
        ("192.168.1.10", "255.255.255.0", "192.168.1.255", True),
    ],
)
def test_addresses_the_vendor_tool_refuses_are_refused_here(sensor_ip, mask, gateway, refused):
    """An address lidar_util will not send is not sent from here either.

    A sensor that accepts an unreachable address is a sensor nobody can reach
    afterwards, so these are caught before set_network goes out.
    """
    if refused:
        with pytest.raises(ValueError):
            cli.check_sdk_network_rules(sensor_ip, mask, gateway)
    else:
        cli.check_sdk_network_rules(sensor_ip, mask, gateway)


def test_no_command_claims_to_persist_a_network_change():
    """save_config and set_save_network are in no SDK source and in no manual.

    lidar_util sends set_network and stops. A command the firmware does not have
    earns an error reply, and a tool that reports "(Saved)" on it tells the
    operator something nobody verified.
    """
    source = (Path(__file__).resolve().parents[1] / "seyond_config.py").read_text()
    assert "save_config" not in source
    assert "save_network" not in source


@pytest.mark.parametrize(
    "reported,expected",
    [
        ("k", "FalconK"),
        ("K", "FalconK"),
        ("f", "FalconK"),
        ("w", "RobinW"),
        ("RobinE1X", "RobinE1X"),
        # The SDK's l is "robine-lite", a different part from Robin E1X Plus.
        ("l", None),
        # No SDK source and no manual gives Robin E1X Plus or Hummingbird D1 a
        # letter, so none is invented for them: --sensor-model names those two.
        ("h", None),
        ("e", None),
        ("", None),
        (None, None),
    ],
)
def test_model_letters_follow_the_sdk(reported, expected):
    assert cli.identify_model(None, reported) == expected
    # A stated model always wins over whatever get_model answered.
    assert cli.identify_model("RobinE1X", reported) == "RobinE1X"


@pytest.mark.parametrize(
    "model,option,refused",
    [
        # Frame rates: each model's own published band, not a shared one.
        ("FalconK", {"frame_rate": 10.0}, False),
        # 5 and 20 Hz are lidar_util's clamp, not Falcon Kinetic's datasheet.
        ("FalconK", {"frame_rate": 5.0}, True),
        ("FalconK", {"frame_rate": 15.0}, True),
        ("FalconK", {"frame_rate": 20.0}, True),
        ("RobinW", {"frame_rate": 15.0}, False),
        ("RobinW", {"frame_rate": 5.0}, True),
        ("RobinE1X", {"frame_rate": 10.0}, False),
        ("RobinE1X", {"frame_rate": 15.0}, True),
        ("HummingbirdD1", {"frame_rate": 10.0}, False),
        ("HummingbirdD1", {"frame_rate": 15.0}, True),
        # HummingbirdD1 reports a single echo only.
        ("HummingbirdD1", {"return_mode": "Single"}, False),
        ("HummingbirdD1", {"return_mode": "Dual"}, True),
        ("HummingbirdD1", {"return_mode": "3"}, True),
        ("RobinW", {"return_mode": "Dual"}, False),
        # Only FalconK documents NTP; nobody documents GPS or a time file.
        ("FalconK", {"time_sync": "NTP"}, False),
        ("RobinW", {"time_sync": "NTP"}, True),
        ("FalconK", {"time_sync": "GPS"}, True),
        ("RobinW", {"time_sync": "PTP"}, False),
        ("RobinW", {"time_sync": "File"}, True),
        # Falcon Kinetic manual 3.3.5 bounds the ROI centre; the rest publish none.
        ("FalconK", {"horizontal_roi": 20.0, "vertical_roi": -6.0}, False),
        ("FalconK", {"horizontal_roi": 20.5}, True),
        ("FalconK", {"vertical_roi": -6.5}, True),
        ("RobinW", {"horizontal_roi": 45.0}, False),
    ],
)
def test_published_limits_are_enforced_before_any_command(model, option, refused):
    """A value one model takes is refused on a model that does not publish it."""
    args = measurement_args(**option)
    if refused:
        with pytest.raises(ValueError):
            cli.check_published_limits(args, model)
    else:
        cli.check_published_limits(args, model)


def published_band(parameter, unchanged):
    """Return the (lowest, highest) value a schema parameter accepts, besides its no-op."""
    lows, highs = [], []
    for option in parameter["anyOf"]:
        if "const" in option:
            if option["const"] == unchanged:
                continue
            lows.append(option["const"])
            highs.append(option["const"])
        else:
            lows.append(option["minimum"])
            highs.append(option["maximum"])
    return float(min(lows)), float(max(highs))


@pytest.mark.parametrize("model", sorted(cli.MODEL_LIMITS))
def test_model_limits_match_the_driver_parameter_schema(model):
    """MODEL_LIMITS repeats what each model's driver schema accepts; they must agree.

    Only the per-model files are read. Where a parameter is not narrowed for the
    model it refers to the shared definition, which every model accepts in full.
    """
    path = SEYOND_PACKAGES / "nebula_seyond" / "schema" / f"{model}.schema.json"
    parameters = json.loads(path.read_text())["definitions"][model]["properties"]
    limits = cli.MODEL_LIMITS[model]
    assert parameters["sensor_model"]["enum"] == [model]

    assert published_band(parameters["frame_rate"], unchanged=0) == limits["rate"]

    assert set(parameters["time_sync"]["enum"]) == set(limits["sync"])

    return_mode = parameters["return_mode"]
    if "enum" in return_mode:
        assert limits["dual_return"] == any(mode != "Single" for mode in return_mode["enum"])
    else:
        assert "$ref" in return_mode
        assert limits["dual_return"]

    bounds = []
    for axis in ("horizontal_roi", "vertical_roi"):
        if "$ref" in parameters[axis]:
            bounds.append(None)
            continue
        low, high = published_band(parameters[axis], unchanged=10000)
        assert low == -high
        bounds.append(high)
    if limits["roi"] is None:
        assert bounds == [None, None]
    else:
        assert tuple(bounds) == limits["roi"]


def test_model_limits_match_the_driver_capabilities():
    """MODEL_LIMITS also repeats seyond_model_capabilities() in nebula_seyond_common."""
    header = (
        SEYOND_PACKAGES
        / "nebula_seyond_common"
        / "include"
        / "nebula_seyond_common"
        / "seyond_common.hpp"
    ).read_text()
    enumerators = dict(
        re.findall(r'model_str == "(\w+)"[^;]*?return SeyondSensorModel::(\w+);', header)
    )
    function = header[header.index("seyond_model_capabilities(SeyondSensorModel model)") :]
    returned = dict(re.findall(r"case SeyondSensorModel::(\w+):\s*return \{([^}]*)\};", function))
    assert set(cli.MODEL_LIMITS) <= set(enumerators)

    def number(text):
        text = text.strip()
        return math.inf if text == "unpublished" else float(text)

    for model, limits in cli.MODEL_LIMITS.items():
        # frame_sync has no counterpart in MODEL_LIMITS, because the CLI has no
        # frame-sync option to constrain. It is unpacked rather than skipped so that
        # reordering seyond_model_capabilities() still fails here.
        low, high, dual_return, ntp, _frame_sync, horizontal, vertical = returned[
            enumerators[model]
        ].split(",")
        assert (number(low), number(high)) == limits["rate"], model
        assert (dual_return.strip() == "true") == limits["dual_return"], model
        assert (ntp.strip() == "true") == ("NTP" in limits["sync"]), model
        roi = (number(horizontal), number(vertical))
        assert roi == (limits["roi"] or (math.inf, math.inf)), model


@pytest.mark.parametrize("angle", [float("nan"), float("inf"), -float("inf")])
def test_roi_rejects_nonfinite(monkeypatch, angle):
    setter = MagicMock()
    monkeypatch.setattr(cli, "set_http_attribute", setter)
    with pytest.raises(ValueError, match="finite"):
        cli.apply_measurement_configuration(
            "sensor", measurement_args(vertical_roi=angle), 0, angle
        )
    setter.assert_not_called()


def test_http_discovery_binary_encoding_and_failure(monkeypatch):
    response = MagicMock()
    response.__enter__.return_value.length = None
    response.__enter__.return_value.read.side_effect = [
        b"<html>index</html>",
        b"model: RobinW",
        b"\xff",
        b"\x00\xff",
    ]
    opener = MagicMock(return_value=response)
    monkeypatch.setattr(cli, "urlopen", opener)
    assert cli.http_get("sensor", "/command/?get_model") == "model: RobinW"
    assert cli.http_get("sensor", "/test", port=8010) == "\xff"
    assert cli.http_get("sensor", "/test", port=8010, as_bytes=True) == b"\x00\xff"
    assert opener.call_args == call("http://sensor:8010/test", timeout=5)
    opener.side_effect = OSError("offline")
    with pytest.raises(OSError, match="Sensor HTTP request failed"):
        cli.http_get("sensor", "/test")
    with pytest.raises(OSError, match="Sensor HTTP request failed"):
        cli.http_get("sensor", "/test", as_bytes=True)


@pytest.mark.parametrize("chunked", [False, True])
def test_real_http11_keep_alive_finishes_without_waiting_for_eof(monkeypatch, chunked):
    done = threading.Event()
    monkeypatch.setattr(cli.socket, "socket", real_socket)
    monkeypatch.setattr(cli, "urlopen", direct_urlopen)

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def do_GET(self):  # noqa: N802
            self.send_response(200)
            if chunked:
                self.send_header("Transfer-Encoding", "chunked")
            else:
                self.send_header("Content-Length", "2")
            self.end_headers()
            self.wfile.write(b"2\r\nOK\r\n0\r\n\r\n" if chunked else b"OK")
            self.wfile.flush()
            self.close_connection = False  # Deliberately ignore the client's close request.

        def log_message(self, *args):
            pass

        def finish(self):
            super().finish()
            done.set()

    with ThreadingHTTPServer(("127.0.0.1", 0), Handler) as server:
        server.daemon_threads = True
        worker = threading.Thread(target=server.serve_forever)
        worker.start()
        try:
            assert cli.http_get("127.0.0.1", "/test", port=server.server_port) == "OK"
            assert done.wait(2), "The client must close its descriptor after the body"
        finally:
            server.shutdown()
            worker.join(timeout=2)


class HttpWireSocket:
    def __init__(self, wire):
        self.wire = io.BytesIO(wire)
        self.closed = False
        self.timeouts = []

    def settimeout(self, timeout):
        assert not self.closed
        self.timeouts.append(timeout)

    def sendall(self, data):
        assert data.startswith(b"GET /test HTTP/1.1")

    def makefile(self, *args, **kwargs):
        return self.wire

    def close(self):
        self.closed = True


@pytest.mark.parametrize(
    # A sensor that honours the client's Connection: close and one that ignores
    # it. Both must parse and both must leave the descriptor closed: the second
    # is the shape that once made urlopen raise on a closed file, so no fixture
    # here may assume the sensor closes for us.
    "connection",
    [b"Connection: close\r\n", b"Connection: keep-alive\r\n", b""],
)
@pytest.mark.parametrize(
    "body",
    [
        b"Content-Length: 2\r\n\r\nOK",
        b"Transfer-Encoding: chunked\r\n\r\n2\r\nOK\r\n0\r\n\r\n",
    ],
)
def test_direct_http_parser_and_socket_ownership(monkeypatch, body, connection):
    sock = HttpWireSocket(b"HTTP/1.1 200 OK\r\n" + connection + body)
    connect = MagicMock(return_value=sock)
    monkeypatch.setattr(cli.socket, "create_connection", connect)
    monkeypatch.setenv("http_proxy", "http://untrusted:9999")
    with direct_urlopen("http://192.0.2.1:8010/test", 5) as response:
        assert not sock.closed
        assert response.read() == b"OK"
    assert sock.closed
    assert sock.timeouts and all(0 < timeout <= 5 for timeout in sock.timeouts)
    assert connect.call_args.args == (("192.0.2.1", 8010),)


@pytest.mark.parametrize("status", [302, 400, 404, 405, 500, 501, 503])
def test_http_errors_and_redirects_never_follow_another_endpoint(monkeypatch, status):
    sock = HttpWireSocket(
        f"HTTP/1.1 {status} Error\r\nLocation: http://other/test\r\nContent-Length: 0\r\n\r\n".encode()
    )
    connect = MagicMock(return_value=sock)
    monkeypatch.setattr(cli.socket, "create_connection", connect)
    with pytest.raises(OSError, match=f"status {status}") as raised:
        direct_urlopen("http://192.0.2.1/test", 5)
    assert isinstance(raised.value, cli.SensorCommandRejectedError) == (
        status in (400, 404, 405, 501)
    )
    connect.assert_called_once()
    assert sock.closed


def test_http_header_budget_and_absolute_deadline(monkeypatch):
    sock = HttpWireSocket(b"HTTP/1.1 200 OK\r\nLong: " + b"x" * 20000 + b"\r\n\r\n")
    monkeypatch.setattr(cli.socket, "create_connection", MagicMock(return_value=sock))
    with pytest.raises(OSError, match="byte budget"):
        direct_urlopen("http://192.0.2.1/test", 5)
    assert sock.closed
    reader = cli._DeadlineReader(HttpWireSocket(b"data"), 0)
    with pytest.raises(TimeoutError, match="deadline"):
        reader.readinto(bytearray(4))
    reader.close()


@pytest.mark.parametrize("length,data", [(cli.MAX_HTTP_BYTES + 1, b""), (10, b"short")])
def test_http_body_budget_and_truncation(monkeypatch, length, data):
    response = MagicMock()
    response.__enter__.return_value.length = length
    response.__enter__.return_value.read.return_value = data
    monkeypatch.setattr(cli, "urlopen", MagicMock(return_value=response))
    with pytest.raises(OSError, match="byte budget|incomplete"):
        cli.http_get("sensor", "/test", port=8010)


def test_atomic_download_replaces_symlink_not_target(tmp_path):
    target = tmp_path / "target"
    target.write_bytes(b"original")
    destination = tmp_path / "calibration"
    destination.symlink_to(target)
    cli.write_download(str(destination), b"validated")
    assert not destination.is_symlink()
    assert destination.read_bytes() == b"validated"
    assert target.read_bytes() == b"original"
    # Downloads stay private regardless of umask; cross-account access is an explicit grant.
    assert destination.stat().st_mode & 0o777 == 0o600


def test_atomic_download_failure_preserves_original(monkeypatch, tmp_path):
    destination = tmp_path / "calibration"
    destination.write_bytes(b"original")
    monkeypatch.setattr(cli.os, "replace", MagicMock(side_effect=OSError("no replacement")))
    with pytest.raises(OSError, match="no replacement"):
        cli.write_download(str(destination), b"validated")
    assert destination.read_bytes() == b"original"
    assert list(tmp_path.iterdir()) == [destination]


def test_attribute_urls_escape_parameters(monkeypatch):
    getter = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", getter)
    assert cli.get_http_attribute("sensor", "a b") == "OK"
    cli.set_http_attribute("sensor", "a b", "x&y")
    assert getter.call_args_list == [
        call("sensor", "/command/?a%20b"),
        call("sensor", "/command/?set_a%20b=x%26y", retry_safe=False),
    ]


def test_attribute_lists_preserve_commas_without_query_injection(monkeypatch):
    getter = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", getter)
    cli.set_http_attribute("sensor", "roi", "1,2&x=y#%+ \r\n")
    getter.assert_called_once_with(
        "sensor", "/command/?set_roi=1,2%26x%3Dy%23%25%2B%20%0D%0A", retry_safe=False
    )


def mock_socket(monkeypatch, chunks):
    connection = MagicMock()
    connection.__enter__.return_value = connection
    connection.recv.side_effect = chunks
    monkeypatch.setattr(cli.socket, "socket", MagicMock(return_value=connection))
    return connection


def test_raw_command_stream_and_no_response(monkeypatch):
    connection = mock_socket(monkeypatch, [b"reply", b"\n\n"])
    assert cli.raw_command("sensor", "get_status") == "reply"
    connection.sendall.assert_called_once_with(b"get_status\n")
    connection.connect.assert_called_once_with(("sensor", 8002))
    connection.recv.side_effect = OSError("offline")
    monkeypatch.setattr(cli, "urlopen", MagicMock(side_effect=OSError("offline")))
    with pytest.raises(OSError, match="Sensor control failed"):
        cli.raw_command("sensor", "get_status")


@pytest.mark.parametrize("command", ["reboot 1", "set_i_config time time_stamping 1", "start"])
@pytest.mark.parametrize("failure", [TimeoutError("timed out"), [b""]])
def test_raw_command_never_resends_a_command_that_may_have_arrived(monkeypatch, command, failure):
    """A lost reply does not show whether "reboot 1" was applied; it is not sent again."""
    connection = mock_socket(monkeypatch, failure if isinstance(failure, list) else [failure])
    http = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", http)
    with pytest.raises(OSError, match="not resent"):
        cli.raw_command("sensor", command)
    connection.connect.assert_called_once_with(("sensor", 8002))
    connection.sendall.assert_called_once_with(command.encode() + b"\n")
    http.assert_not_called()


def test_raw_command_retries_a_command_that_never_connected(monkeypatch):
    connection = mock_socket(monkeypatch, [])
    connection.connect.side_effect = ConnectionRefusedError("refused")
    http = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", http)
    assert cli.raw_command("sensor", "reboot 1") == "OK"
    connection.sendall.assert_not_called()
    http.assert_called_once_with(
        "sensor", "/command/?reboot%201", port=8010, as_bytes=False, retry_safe=False
    )


def test_raw_command_retries_queries_after_a_lost_reply(monkeypatch):
    connection = mock_socket(monkeypatch, [TimeoutError("timed out")])
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value="status"))
    assert cli.raw_command("sensor", "get_status") == "status"
    connection.connect.assert_called_once_with(("sensor", 8002))


@pytest.mark.parametrize(
    "failure,resent",
    [
        (cli.SensorUnreachableError("could not connect"), True),
        (OSError("Sensor HTTP status 400"), False),
        ("", False),
    ],
)
def test_raw_command_http_attempt_is_not_repeated_over_tcp(monkeypatch, failure, resent):
    monkeypatch.setattr(cli, "CONTROL_PORT", 8010)
    if isinstance(failure, str):
        http = MagicMock(return_value=failure)
    else:
        http = MagicMock(side_effect=failure)
    monkeypatch.setattr(cli, "http_get", http)
    connection = mock_socket(monkeypatch, [b"OK\n\n"])
    if resent:
        assert cli.raw_command("sensor", "reboot 1") == "OK"
        connection.sendall.assert_called_once_with(b"reboot 1\n")
    else:
        if failure:
            with pytest.raises(OSError, match="not resent"):
                cli.raw_command("sensor", "reboot 1")
        else:
            # An empty HTTP body may be an acknowledgement; the caller judges it.
            assert cli.raw_command("sensor", "reboot 1") == ""
        connection.sendall.assert_not_called()
    http.assert_called_once()


def test_http_reports_whether_any_request_connected(monkeypatch):
    monkeypatch.setattr(
        cli.socket, "create_connection", MagicMock(side_effect=ConnectionRefusedError("no"))
    )
    monkeypatch.setattr(cli, "urlopen", direct_urlopen)
    with pytest.raises(cli.SensorUnreachableError):
        cli.http_get("192.0.2.1", "/command/?reboot%201", port=8010)
    monkeypatch.setattr(cli, "urlopen", MagicMock(side_effect=OSError("timed out")))
    with pytest.raises(OSError) as raised:
        cli.http_get("192.0.2.1", "/command/?reboot%201", port=8010)
    assert not isinstance(raised.value, cli.SensorUnreachableError)


@pytest.mark.parametrize("failure", [TimeoutError("lost reply"), OSError("connection reset")])
def test_http_write_never_retries_after_an_ambiguous_failure(monkeypatch, failure):
    transport = MagicMock(side_effect=failure)
    monkeypatch.setattr(cli, "urlopen", transport)
    with pytest.raises(OSError, match="not resent"):
        cli.set_http_attribute("sensor", "reboot", "1")
    transport.assert_called_once()


@pytest.mark.parametrize(
    "failure",
    [
        cli.SensorUnreachableError("not connected"),
        cli.SensorCommandRejectedError("unsupported endpoint"),
    ],
)
def test_http_write_can_try_another_port_after_a_safe_failure(monkeypatch, failure):
    response = MagicMock()
    response.__enter__.return_value = response
    response.length = 0
    response.read.return_value = b"OK"
    transport = MagicMock(side_effect=[failure, response])
    monkeypatch.setattr(cli, "urlopen", transport)
    cli.set_http_attribute("sensor", "reboot", "1")
    assert transport.call_count == 2


def test_http_queries_can_retry_after_a_lost_response(monkeypatch):
    transport = MagicMock(side_effect=TimeoutError("lost reply"))
    monkeypatch.setattr(cli, "urlopen", transport)
    with pytest.raises(OSError):
        cli.get_http_attribute("sensor", "model")
    assert transport.call_count == 2


def test_raw_command_http_fallback(monkeypatch):
    monkeypatch.setattr(cli, "CONTROL_PORT", 8010)
    http = MagicMock(return_value="reply")
    monkeypatch.setattr(cli, "http_get", http)
    assert cli.raw_command("sensor", "get_status") == "reply"
    http.assert_called_once_with(
        "sensor", "/command/?get_status", port=8010, as_bytes=False, retry_safe=True
    )


def test_binary_download_and_truncation(monkeypatch, tmp_path):
    connection = mock_socket(
        monkeypatch, [struct.pack(">I", 5), b"ab", b"cde", b"ab56b4d92b40713acc5af89985d4b786"]
    )
    destination = tmp_path / "calibration.bin"
    assert cli.download_binary_file("sensor", "download_cal_file 0", str(destination))
    assert destination.read_bytes() == b"abcde"
    connection.sendall.assert_called_once_with(b"download_cal_file 0\n")
    destination.unlink()
    connection.recv.side_effect = [struct.pack(">I", 5), b"ab", b""] * 3
    assert not cli.download_binary_file("sensor", "download_cal_file 0", str(destination))
    assert not destination.exists()


def test_binary_download_accepts_fragmented_tcp_length(monkeypatch, tmp_path):
    mock_socket(monkeypatch, [b"\0", b"\0\0", b"\3", b"abc", b""])
    destination = tmp_path / "fragmented.bin"
    assert cli.download_binary_file("sensor", "download_cal_file 0", str(destination))
    assert destination.read_bytes() == b"abc"


def test_empty_http_reply_falls_back_to_tcp(monkeypatch):
    monkeypatch.setattr(cli, "CONTROL_PORT", 8010)
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value=""))
    connection = mock_socket(monkeypatch, [b"TCP reply\n\n"])
    assert cli.raw_command("sensor", "get_status") == "TCP reply"
    connection.connect.assert_called_once_with(("sensor", 8010))


def test_display_helpers():
    assert cli.Syntax("code", "console") is not None
    with pytest.raises(NotImplementedError):
        cli.CommandBase().parse()


def test_yesno_repeated_invalid_input_and_eof(monkeypatch):
    answers = iter(["invalid"] * 1500 + ["Y"])
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    assert cli.yesno("apply?")
    monkeypatch.setattr("builtins.input", MagicMock(side_effect=EOFError))
    assert not cli.yesno("apply?")


@pytest.mark.parametrize("trailer", [b"0" * 32, b"partial", b"G" * 32])
def test_bad_md5_preserves_existing_file(monkeypatch, tmp_path, trailer):
    mock_socket(monkeypatch, [struct.pack(">I", 3), b"abc", trailer, b""] * 2)
    destination = tmp_path / "calibration.bin"
    destination.write_bytes(b"existing")
    assert not cli.download_binary_file("sensor", "get_geo_yaml", str(destination))
    assert destination.read_bytes() == b"existing"


def test_fragmented_md5(monkeypatch, tmp_path):
    mock_socket(
        monkeypatch,
        [struct.pack(">I", 3), b"abc", b"900150983cd24fb0", b"d6963f7d28e17f72"],
    )
    destination = tmp_path / "calibration.bin"
    assert cli.download_binary_file("sensor", "get_geo_yaml", str(destination))
    assert destination.read_bytes() == b"abc"


@pytest.mark.parametrize("reply", ["", "ERROR: unavailable", "invalid command"])
def test_streaming_does_not_report_unacknowledged_success(monkeypatch, reply):
    command = MagicMock(return_value=reply)
    printer = MagicMock()
    monkeypatch.setattr(cli, "raw_command", command)
    monkeypatch.setattr(cli, "print", printer)
    assert not cli.trigger_streaming("sensor")
    assert call("Done") not in printer.call_args_list
    command.assert_called_once_with("sensor", "start")


@pytest.mark.parametrize(
    "header", [b"", b"\x00", struct.pack(">I", 0), struct.pack(">I", 21 * 1024 * 1024)]
)
def test_binary_download_rejects_invalid_length(monkeypatch, tmp_path, header):
    mock_socket(monkeypatch, [header, b""] * 2)
    assert not cli.download_binary_file("sensor", "get_geo_yaml", str(tmp_path / "missing"))


def test_device_readback_and_fallback(monkeypatch):
    getter = MagicMock(side_effect=["model: RobinW", "serial number: 123", "App Version: 1"])
    monkeypatch.setattr(cli, "get_http_attribute", getter)
    assert cli.read_device_info("sensor").parse() == {
        "model": "RobinW",
        "serial_number": "123",
        "fw_version": "1",
    }
    getter.side_effect = OSError("offline")
    monkeypatch.setattr(
        cli,
        "raw_command",
        MagicMock(side_effect=["model: FalconK", "serial number: 2", "Firmware Version: 3"]),
    )
    assert cli.read_device_info("sensor").model == "FalconK"


def test_status_readback_fallbacks(monkeypatch):
    raw = MagicMock(return_value="stream_status=1 time_config=1")
    http = MagicMock(return_value="3,2,2,0")
    monkeypatch.setattr(cli, "raw_command", raw)
    monkeypatch.setattr(cli, "http_get", http)
    assert cli.read_status_info("sensor").parse()["time_sync"] == "PTP"
    http.assert_not_called()
    raw.return_value = "legacy reply"
    assert cli.read_status_info("sensor").parse()["status_text"] == "Normal"
    http.return_value = "bad"
    assert cli.read_status_info("sensor").parse() == {"raw": "legacy reply"}
    raw.return_value = ""
    assert cli.read_status_info("sensor").parse() == {"raw": "No response"}


@pytest.mark.parametrize(
    "model,rate,expected",
    [
        # The two ways the vendor SDK reads a frame rate: Robin-W and
        # Robin-E-lite are asked directly, and every other model, identified or
        # not, is read out of the galvo section.
        ("w", "20", 20),
        ("w", "bad", None),
        ("w", "", None),
        ("l", "20", 20),
        ("k", "15", 15),
        ("h", "15", 15),
        ("e", "15", 15),
        ("", "15", 15),
    ],
)
def test_config_readback(monkeypatch, model, rate, expected):
    def raw(_ip, command):
        return {
            "get_network": "",
            "get_i_config time time_stamping": "[time]\ntime_stamping=1",
            "get_model": f"model: {model}",
            "get_frame_rate": rate,
            "get_i_config motor galvo_framerate": f"[motor]\ngalvo_framerate={rate}",
        }[command]

    attributes = {
        "udp_ports_ip": "1,2,3,127.0.0.1",
        "roi": "1,2",
        "reflectance_mode": "2",
        "return_mode": "3",
    }
    monkeypatch.setattr(cli, "raw_command", raw)
    monkeypatch.setattr(cli, "get_http_attribute", lambda _ip, key: attributes[key])
    config = cli.read_config_info("127.0.0.1")
    assert config.frame_rate == expected
    assert config.time_sync == "PTP"
    assert config.return_mode == "StrongestFurthest"
    assert config.parse()["horizontal_roi"] == "1.000000 deg"
    config.print("Configuration")


@pytest.fixture
def readback_sensor(monkeypatch):
    commands = {
        "get_network": "IP=127.0.0.1 netmask=255.0.0.0 gateway=0.0.0.0",
        "get_i_config time time_stamping": "[time]\ntime_stamping=1",
        "get_model": "model: w",
        # Both paths answer, so a test that changes the reported model still
        # finds a rate wherever that model keeps it.
        "get_frame_rate": "20",
        "get_i_config motor galvo_framerate": "[motor]\ngalvo_framerate=20",
    }
    attributes = {
        "udp_ports_ip": "2371,2372,2373,127.0.0.1",
        "roi": "1,2",
        "reflectance_mode": "2",
        "return_mode": "3",
    }

    def read(values, name):
        value = values[name]
        if isinstance(value, Exception):
            raise value
        return value

    monkeypatch.setattr(cli, "raw_command", lambda _ip, name: read(commands, name))
    monkeypatch.setattr(cli, "get_http_attribute", lambda _ip, name: read(attributes, name))
    return commands, attributes


@pytest.mark.parametrize(
    "attribute,field",
    [
        ("roi", "horizontal_roi"),
        ("return_mode", "return_mode"),
        ("reflectance_mode", "reflectance_mode"),
        ("udp_ports_ip", "data_port"),
    ],
)
def test_unsupported_attribute_does_not_hide_other_fields(readback_sensor, attribute, field):
    _, attributes = readback_sensor
    attributes[attribute] = OSError("attribute unsupported by this firmware")
    config = cli.read_config_info("127.0.0.1")
    assert getattr(config, field) is None
    assert config.parse()[field] == "unavailable"
    assert attribute in config.errors
    assert config.frame_rate == 20
    assert config.time_sync == "PTP"


@pytest.mark.parametrize(
    "command,field",
    [
        ("get_network", "mask"),
        ("get_i_config time time_stamping", "time_sync"),
        ("get_model", "model"),
        ("get_frame_rate", "frame_rate"),
    ],
)
def test_unsupported_control_query_is_local_to_its_fields(readback_sensor, command, field):
    commands, _ = readback_sensor
    commands[command] = OSError("unsupported query")
    config = cli.read_config_info("127.0.0.1")
    assert config.return_mode == "StrongestFurthest"
    assert config.destination_ip == "127.0.0.1"
    assert config.errors
    if field == "model":
        assert "model" in config.errors
        assert config.frame_rate == 20
    else:
        assert getattr(config, field) is None


@pytest.mark.parametrize("raw", ["future_mode", "99", "1.5", "nan", "inf"])
def test_unknown_mode_strings_are_preserved(readback_sensor, raw):
    _, attributes = readback_sensor
    attributes["return_mode"] = raw
    attributes["reflectance_mode"] = raw
    config = cli.read_config_info("127.0.0.1")
    assert config.return_mode == config.reflectance_mode == raw


@pytest.mark.parametrize("raw", ["unsupported", "", "nan", "inf"])
def test_bad_frame_rate_is_unavailable_not_a_default(readback_sensor, raw):
    commands, _ = readback_sensor
    commands["get_frame_rate"] = raw
    config = cli.read_config_info("127.0.0.1")
    assert config.frame_rate is None
    assert config.parse()["frame_rate"] == "unavailable"
    assert "frame_rate" in config.errors


@pytest.mark.parametrize("raw", ["unsupported", "1", "1,nan"])
def test_bad_roi_does_not_abort_config_readback(readback_sensor, raw):
    _, attributes = readback_sensor
    attributes["roi"] = raw
    config = cli.read_config_info("127.0.0.1")
    assert config.horizontal_roi is config.vertical_roi is None
    assert config.return_mode == "StrongestFurthest"
    assert "roi" in config.errors


def test_partial_network_and_udp_values_are_not_invented(readback_sensor):
    commands, attributes = readback_sensor
    commands["get_network"] = '{"response":{"IPv4":{"IP":"127.0.0.1"}}}'
    attributes["udp_ports_ip"] = '{"response":{"IP":"127.0.0.1"}}'
    config = cli.read_config_info("127.0.0.1")
    assert config.mask is config.gateway is None
    assert config.data_port is config.message_port is config.status_port is None
    assert config.destination_ip == "127.0.0.1"
    attributes["udp_ports_ip"] = "65536,2372,2373,127.0.0.1"
    config = cli.read_config_info("127.0.0.1")
    assert config.data_port is None
    assert config.message_port == 2372
    assert "data_port" in config.errors


def test_cidr_readback_and_empty_model_are_handled_per_field(readback_sensor):
    commands, _ = readback_sensor
    commands["get_network"] = "IP=127.0.0.1 netmask=8 gateway=0.0.0.0"
    commands["get_model"] = "model:"
    config = cli.read_config_info("127.0.0.1")
    assert config.mask == "255.0.0.0"
    assert "model" in config.errors
    assert config.frame_rate == 20


def test_partial_device_information_and_offline_failure(monkeypatch):
    def getter(_ip, name):
        if name == "sn":
            raise OSError("serial query unsupported")
        return "model: RobinW" if name == "model" else "App Version: 1"

    monkeypatch.setattr(cli, "get_http_attribute", getter)
    monkeypatch.setattr(cli, "raw_command", MagicMock(side_effect=OSError("unsupported")))
    device = cli.read_device_info("sensor")
    assert device.model == "RobinW" and device.fw_version == "1"
    assert device.serial_number is None
    assert device.parse()["serial_number"] == "unavailable"
    monkeypatch.setattr(cli, "get_http_attribute", MagicMock(side_effect=OSError("offline")))
    with pytest.raises(OSError, match="No device information"):
        cli.read_device_info("sensor")


def test_status_query_transport_failure_uses_modern_fallback(monkeypatch):
    monkeypatch.setattr(cli, "raw_command", MagicMock(side_effect=OSError("unsupported")))
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value="3,2,2,0"))
    assert cli.read_status_info("sensor").parse()["status_text"] == "Normal"
    monkeypatch.setattr(cli, "http_get", MagicMock(side_effect=OSError("offline")))
    assert "unavailable" in cli.read_status_info("sensor").parse()["raw"]


def test_readback_does_not_swallow_programming_errors(readback_sensor):
    _, attributes = readback_sensor
    attributes["roi"] = RuntimeError("programming error")
    with pytest.raises(RuntimeError, match="programming error"):
        cli.read_config_info("127.0.0.1")


def test_trigger_commands_and_failure(monkeypatch):
    raw = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "raw_command", raw)
    assert cli.trigger_streaming("sensor", 2372)
    assert raw.call_args_list == [
        call("sensor", "start"),
        call("sensor", "start direct 2372"),
    ]
    raw.side_effect = OSError("offline")
    assert not cli.trigger_streaming("sensor")


@pytest.fixture
def cli_environment(monkeypatch):
    config = cli.ConfigInfo(
        "192.168.1.2",
        "255.255.255.0",
        "0.0.0.0",
        "192.168.1.3",
        2371,
        2372,
        2373,
        "Single",
        "Intensity",
        "PTP",
        10.0,
        0.0,
        0.0,
    )
    monkeypatch.setattr(cli, "read_device_info", lambda _: cli.DeviceInfo("RobinW", "123", "1"))
    monkeypatch.setattr(cli, "read_config_info", lambda _: config)
    monkeypatch.setattr(cli, "read_status_info", lambda _: cli.StatusInfo({"stream_status": "1"}))
    monkeypatch.setattr(cli, "yesno", lambda _: True)
    monkeypatch.setattr("time.sleep", lambda _: None)
    http, raw = MagicMock(), MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "set_http_attribute", http)
    monkeypatch.setattr(cli, "raw_command", raw)
    return http, raw


@pytest.mark.parametrize("option", [["--time-sync", "PTP"], ["--frame-rate", "10"]])
def test_rejected_measurement_write_exits_nonzero_without_traceback(
    monkeypatch, cli_environment, capsys, option
):
    cli_environment[1].return_value = "ERROR: rejected"
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *option])
    assert cli.run() == 1
    error = capsys.readouterr().err
    assert "Sensor configuration failed: Sensor rejected set_i_config" in error
    assert "Traceback" not in error


def test_successful_run_exits_zero(monkeypatch, cli_environment):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2"])
    assert cli.run() == 0


def test_read_only_cli_does_not_mutate_sensor(monkeypatch, cli_environment):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2"])
    cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


def test_invalid_resolved_network_never_stops_stream(monkeypatch, cli_environment):
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "seyond_config.py",
            "--sensor-ip",
            "192.168.1.2",
            "--new-sensor-ip",
            "192.168.1.5",
            "--gateway",
            "192.168.2.1",
        ],
    )
    with pytest.raises(ValueError, match="mismatch"):
        cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


def test_carried_roi_axis_is_validated_before_any_write(monkeypatch, cli_environment):
    config = cli.read_config_info("unused")
    config.vertical_roi = 7.0
    monkeypatch.setattr(cli, "read_device_info", lambda _: cli.DeviceInfo("FalconK", "123", "1"))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "seyond_config.py",
            "--sensor-ip",
            "192.168.1.2",
            "--horizontal-roi",
            "1",
            "--return-mode",
            "Dual",
        ],
    )
    with pytest.raises(ValueError, match="vertical"):
        cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


def test_measurement_batch_validates_roi_before_writing_other_settings(monkeypatch):
    http, raw = MagicMock(), MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "set_http_attribute", http)
    monkeypatch.setattr(cli, "raw_command", raw)
    with pytest.raises(ValueError, match="finite"):
        cli.apply_measurement_configuration(
            "sensor",
            measurement_args(return_mode="Dual", vertical_roi=float("nan")),
            0.0,
            float("nan"),
        )
    http.assert_not_called()
    raw.assert_not_called()


@pytest.mark.parametrize("reply", ["ERROR: rejected", "failed", "invalid command", "unsupported"])
def test_http_writes_require_a_successful_command_reply(monkeypatch, reply):
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value=reply))
    with pytest.raises(OSError):
        cli.set_http_attribute("sensor", "return_mode", "2")


def test_http_write_retains_empty_success_response_compatibility(monkeypatch):
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value=""))
    cli.set_http_attribute("sensor", "return_mode", "2")


def test_empty_raw_control_reply_is_not_an_acknowledgement():
    with pytest.raises(OSError):
        cli.require_command_reply("", "set_attribute mode=3")


@pytest.mark.parametrize("attribute", ["enabled", "mode"])
def test_failed_stream_prerequisites_never_report_success(monkeypatch, cli_environment, attribute):
    def reject(ip, name, value):
        if name == attribute:
            raise OSError("HTTP rejected")

    cli_environment[0].side_effect = reject
    cli_environment[1].return_value = "ERROR: rejected"
    trigger = MagicMock(return_value=True)
    monkeypatch.setattr(cli, "trigger_streaming", trigger)
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--start"])
    with pytest.raises(OSError):
        cli.main()
    trigger.assert_not_called()


@pytest.mark.parametrize("failure", [OSError("rejected"), KeyboardInterrupt()])
def test_failed_configuration_restarts_the_stopped_output(
    monkeypatch, cli_environment, capsys, failure
):
    http, raw = cli_environment

    def reject(ip, name, value):
        if name == "return_mode":
            raise failure

    http.side_effect = reject
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--return-mode", "Dual"]
    )
    with pytest.raises(type(failure)):
        cli.main()
    assert http.call_args_list == [
        call("192.168.1.2", "enabled", "0"),
        call("192.168.1.2", "return_mode", "2"),
        call("192.168.1.2", "enabled", "1"),
        call("192.168.1.2", "mode", "3"),
    ]
    assert raw.call_args_list == [
        call("192.168.1.2", "start"),
        call("192.168.1.2", "start direct 2371"),
    ]
    assert "point cloud output was restarted" in capsys.readouterr().out


def test_failed_restart_after_failed_configuration_is_reported(
    monkeypatch, cli_environment, capsys
):
    http, raw = cli_environment

    def reject(ip, name, value):
        if name != "enabled" or value != "0":
            raise OSError(f"{name} rejected")

    http.side_effect = reject
    raw.return_value = "ERROR: rejected"
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--return-mode", "Dual"]
    )
    # The configuration error, not the restart error, is the one raised.
    with pytest.raises(OSError, match="return_mode rejected"):
        cli.main()
    assert call("192.168.1.2", "enabled", "1") in http.call_args_list
    error = capsys.readouterr().err
    assert "Could not restart the point cloud output" in error
    assert "still DISABLED" in error


def test_output_that_was_never_stopped_is_not_restarted(monkeypatch, cli_environment):
    http, raw = cli_environment

    def reject(ip, name, value):
        raise OSError(f"{name} rejected")

    http.side_effect = reject
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--return-mode", "Dual"]
    )
    with pytest.raises(OSError, match="return_mode rejected"):
        cli.main()
    assert call("192.168.1.2", "enabled", "1") not in http.call_args_list
    raw.assert_not_called()


@pytest.mark.parametrize("field_count", [4, 6])
@pytest.mark.parametrize("options", [["--start"], ["--return-mode", "Dual"]])
def test_restart_leaves_an_unchanged_destination_alone(
    monkeypatch, cli_environment, field_count, options
):
    """Rebuilding the destination from readback would rewrite a six-field E1X one."""
    cli.read_config_info("sensor").udp_field_count = field_count
    http, raw = cli_environment
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    cli.main()
    for transport in cli_environment:
        for command in transport.call_args_list:
            assert "udp_ports_ip" not in " ".join(map(str, command.args))
    assert raw.call_args_list == [
        call("192.168.1.2", "start"),
        call("192.168.1.2", "start direct 2371"),
    ]


@pytest.mark.parametrize(
    "field_count,expected",
    [
        (4, "2371,2372,2373,192.168.1.4"),
        (6, "2371,2372,2373,192.168.1.4,192.168.1.4,192.168.1.2"),
    ],
)
def test_restart_resends_exactly_the_destination_written(
    monkeypatch, cli_environment, field_count, expected
):
    cli.read_config_info("sensor").udp_field_count = field_count
    http, raw = cli_environment
    monkeypatch.setattr(
        sys,
        "argv",
        ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--destination-ip", "192.168.1.4"],
    )
    cli.main()
    assert call("192.168.1.2", "udp_ports_ip", expected) in http.call_args_list
    assert raw.call_args_list == [
        call("192.168.1.2", f"set_attribute udp_ports_ip={expected}"),
        call("192.168.1.2", "start"),
        call("192.168.1.2", "start direct 2371"),
    ]


def test_destination_rejection_is_a_command_failure(monkeypatch, cli_environment):
    def reject(ip, name, value):
        if name == "udp_ports_ip":
            raise OSError("unsupported destination")

    cli_environment[0].side_effect = reject
    monkeypatch.setattr(
        sys,
        "argv",
        ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--destination-ip", "192.168.1.4"],
    )
    with pytest.raises(OSError, match="destination"):
        cli.main()


def test_destination_format_fallback_does_not_repeat_an_ambiguous_write(
    monkeypatch, cli_environment
):
    cli.read_config_info("unused").udp_field_count = 6

    def fail(ip, name, value):
        if name == "udp_ports_ip":
            raise TimeoutError("lost destination acknowledgement")

    cli_environment[0].side_effect = fail
    monkeypatch.setattr(
        sys,
        "argv",
        ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--destination-ip", "192.168.1.4"],
    )
    with pytest.raises(TimeoutError, match="lost destination acknowledgement"):
        cli.main()
    writes = [args for args in cli_environment[0].call_args_list if args.args[1] == "udp_ports_ip"]
    assert len(writes) == 1


@pytest.mark.parametrize("attribute", ["enabled", "mode"])
@pytest.mark.parametrize("failure", [cli.SensorUnreachableError, cli.SensorCommandRejectedError])
def test_start_control_fallback_is_acknowledged_once(
    monkeypatch, cli_environment, attribute, failure
):
    def reject(ip, name, value):
        if name == attribute:
            raise failure("HTTP unavailable or rejected")

    cli_environment[0].side_effect = reject
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--start"])
    cli.main()
    expected = f"set_attribute {attribute}={'1' if attribute == 'enabled' else '3'}"
    assert cli_environment[1].call_args_list.count(call("192.168.1.2", expected)) == 1


@pytest.mark.parametrize("attribute", ["enabled", "mode"])
def test_stream_setup_does_not_fall_back_after_ambiguous_http_failure(
    monkeypatch, cli_environment, attribute
):
    def fail(ip, name, value):
        if name == attribute:
            raise TimeoutError("lost acknowledgement")

    cli_environment[0].side_effect = fail
    with pytest.raises(TimeoutError):
        cli.start_point_cloud_output("192.168.1.2", 2371)
    cli_environment[1].assert_not_called()


def test_reboot_does_not_fall_back_after_ambiguous_http_failure(
    monkeypatch, cli_environment, capsys
):
    cli_environment[0].side_effect = TimeoutError("lost acknowledgement")
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--reboot"])
    assert cli.run() == 1
    cli_environment[1].assert_not_called()
    assert "Done (via raw command)" not in capsys.readouterr().out


@pytest.mark.parametrize("failure", [cli.SensorUnreachableError, cli.SensorCommandRejectedError])
@pytest.mark.parametrize("reply,exit_code", [("OK", 0), ("ERROR: rejected", 1)])
def test_reboot_safe_fallback_requires_a_successful_reply(
    monkeypatch, cli_environment, capsys, failure, reply, exit_code
):
    cli_environment[0].side_effect = failure("HTTP unavailable or rejected")
    cli_environment[1].return_value = reply
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--reboot"])
    assert cli.run() == exit_code
    cli_environment[1].assert_called_once_with("192.168.1.2", "reboot 1")
    assert ("Done (via raw command)" in capsys.readouterr().out) == (exit_code == 0)


@pytest.mark.parametrize("option", ["--stop", "--reboot"])
def test_control_failures_do_not_report_success(monkeypatch, cli_environment, option):
    cli_environment[0].side_effect = OSError("HTTP rejected")
    cli_environment[1].side_effect = OSError("TCP rejected")
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", option])
    with pytest.raises(OSError):
        cli.main()


@pytest.mark.parametrize("ending", ["interrupt", "error", "eof"])
def test_keep_alive_control_mode_reports_disconnect(monkeypatch, cli_environment, ending):
    connection = MagicMock()
    connection.__enter__.return_value.recv.side_effect = [
        b"OK",
        {"interrupt": KeyboardInterrupt(), "error": OSError("lost"), "eof": b""}[ending],
    ]
    monkeypatch.setattr(cli.socket, "socket", MagicMock(return_value=connection))
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--start", "--keep-alive"]
    )
    if ending != "interrupt":
        with pytest.raises(OSError, match="Keep-alive"):
            cli.main()
    else:
        cli.main()
        assert call("192.168.1.2", "stop") in cli_environment[1].call_args_list


@pytest.mark.parametrize("body", [b"01 02 03", b"\x00\x80\x00binary"])
def test_cli_download_publishes_validated_files(monkeypatch, cli_environment, tmp_path, body):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value=body))
    binary = MagicMock(side_effect=[False, True, True])
    monkeypatch.setattr(cli, "download_binary_file", binary)
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--download"]
    )
    cli.main()
    expected = b"\x01\x02\x03" if body == b"01 02 03" else body
    assert (tmp_path / "anglehv_table.bin").read_bytes() == expected
    assert binary.call_count == 3


def test_download_failure_does_not_replace_existing_calibration(
    monkeypatch, cli_environment, tmp_path
):
    monkeypatch.chdir(tmp_path)
    (tmp_path / "anglehv_table.bin").write_bytes(b"original")
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value=b"error: unsupported"))
    monkeypatch.setattr(cli, "download_binary_file", MagicMock(return_value=False))
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--download"]
    )
    with pytest.raises(OSError, match="No calibration"):
        cli.main()
    assert (tmp_path / "anglehv_table.bin").read_bytes() == b"original"


def test_final_state_verification_failure_is_visible(monkeypatch, cli_environment):
    monkeypatch.setattr(
        cli,
        "read_status_info",
        MagicMock(side_effect=[cli.StatusInfo({"stream_status": "1"}), OSError("offline")]),
    )
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--stop"])
    with pytest.raises(OSError, match="final sensor status"):
        cli.main()


def test_partial_read_only_cli_does_not_mutate_sensor(monkeypatch, cli_environment):
    config = cli.read_config_info("sensor")
    config.frame_rate = config.horizontal_roi = config.vertical_roi = None
    config.data_port = config.mask = None
    config.errors = {"frame_rate": "unsupported", "roi": "unsupported"}
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2"])
    cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


@pytest.mark.parametrize(
    "options",
    [
        ["--return-mode", "Dual"],
        ["--frame-rate", "20"],
        ["--horizontal-roi", "1", "--vertical-roi", "2"],
    ],
)
def test_independent_changes_with_partial_readback(monkeypatch, cli_environment, options):
    config = cli.read_config_info("sensor")
    config.frame_rate = config.horizontal_roi = config.vertical_roi = None
    config.message_port = config.status_port = config.destination_ip = None
    config.errors = {"frame_rate": "unsupported", "roi": "unsupported"}
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    cli.main()
    assert any(transport.called for transport in cli_environment)
    for command in cli_environment[1].call_args_list:
        assert "None" not in command.args[1]
        assert not command.args[1].startswith("set_attribute udp_ports_ip=")


@pytest.mark.parametrize(
    "field,options",
    [
        ("mask", ["--new-sensor-ip", "192.168.1.5"]),
        ("data_port", ["--destination-ip", "192.168.1.4"]),
        ("data_port", ["--start"]),
        ("vertical_roi", ["--horizontal-roi", "1"]),
    ],
)
def test_missing_required_readback_blocks_writes_before_stop(
    monkeypatch, cli_environment, field, options
):
    setattr(cli.read_config_info("sensor"), field, None)
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    with pytest.raises(ValueError, match="Cannot safely apply"):
        cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


@pytest.mark.parametrize("network", [["--new-sensor-ip", "192.168.1.5"], ["--mask", "16"]])
@pytest.mark.parametrize(
    "other",
    [
        ["--return-mode", "Dual"],
        ["--destination-ip", "192.168.1.4"],
        ["--data-port", "2374"],
        ["--frame-rate", "10"],
        ["--start"],
        ["--stop"],
        ["--reboot"],
        ["--download"],
    ],
)
def test_network_change_is_refused_alongside_other_operations(
    monkeypatch, cli_environment, capsys, network, other
):
    """Every later command would still go to the old --sensor-ip."""
    monkeypatch.setattr(
        sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *network, *other]
    )
    with pytest.raises(SystemExit) as raised:
        cli.main()
    assert raised.value.code != 0
    assert "rerun with --sensor-ip <new address>" in capsys.readouterr().err
    for transport in cli_environment:
        transport.assert_not_called()


def test_network_change_alone_sends_set_network_and_points_at_new_address(
    monkeypatch, cli_environment, capsys
):
    http, raw = cli_environment
    reads = MagicMock(wraps=cli.read_config_info)
    monkeypatch.setattr(cli, "read_config_info", reads)
    monkeypatch.setattr(
        sys,
        "argv",
        ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--new-sensor-ip", "192.168.1.5"],
    )
    cli.main()
    # No stop and restart around it: the restart could not reach a moved sensor.
    http.assert_not_called()
    assert raw.call_args_list == [
        call("192.168.1.2", "set_network 192 168 1 5 255 255 255 0 0 0 0 0")
    ]
    # The old address is not read back as if it still described the sensor.
    reads.assert_called_once_with("192.168.1.2")
    output = capsys.readouterr().out
    assert "--sensor-ip 192.168.1.5" in output
    assert "verification skipped" in output


@pytest.mark.parametrize("reply", ["ERROR: network settings rejected", "unsupported", ""])
def test_rejected_network_change_fails_without_announcing_a_new_address(
    monkeypatch, cli_environment, capsys, reply
):
    cli_environment[1].return_value = reply
    monkeypatch.setattr(
        sys,
        "argv",
        ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--new-sensor-ip", "192.168.1.5"],
    )
    assert cli.run() == 1
    cli_environment[0].assert_not_called()
    cli_environment[1].assert_called_once()
    captured = capsys.readouterr()
    assert "Sensor rejected set_network" in captured.err
    assert "Done" not in captured.out
    assert "--sensor-ip 192.168.1.5" not in captured.out
    assert "What's Changed" not in captured.out


def test_declined_network_change_does_not_stop_or_mutate_sensor(monkeypatch, cli_environment):
    monkeypatch.setattr(
        sys,
        "argv",
        ["seyond_config.py", "--sensor-ip", "192.168.1.2", "--new-sensor-ip", "192.168.1.5"],
    )
    monkeypatch.setattr(cli, "yesno", lambda _: False)
    cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


STOP = [("enabled", "0")]
RESTART_HTTP = [("enabled", "1"), ("mode", "3")]
RESTART_RAW = ["start", "start direct 2371"]


@pytest.mark.parametrize(
    "options,http_calls,raw_calls",
    [
        (["--stop"], STOP, []),
        (["--start"], RESTART_HTTP, RESTART_RAW),
        (["--reboot"], [("reboot", "1")], []),
        (
            ["--time-sync", "PTP"],
            STOP + RESTART_HTTP,
            ["set_i_config time time_stamping 1", *RESTART_RAW],
        ),
        (["--return-mode", "Dual"], STOP + [("return_mode", "2")] + RESTART_HTTP, RESTART_RAW),
        (
            ["--reflectance-mode", "Reflectivity"],
            STOP + [("reflectance_mode", "2")] + RESTART_HTTP,
            RESTART_RAW,
        ),
        (
            ["--frame-rate", "20"],
            STOP + RESTART_HTTP,
            ["set_i_config motor galvo_framerate 20.000000", *RESTART_RAW],
        ),
        (
            ["--horizontal-roi", "1"],
            STOP + [("roi", "1.000000,0.000000")] + RESTART_HTTP,
            RESTART_RAW,
        ),
        (
            ["--vertical-roi", "2"],
            STOP + [("roi", "0.000000,2.000000")] + RESTART_HTTP,
            RESTART_RAW,
        ),
        (
            ["--destination-ip", "192.168.1.4"],
            STOP + [("udp_ports_ip", "2371,2372,2373,192.168.1.4")] + RESTART_HTTP,
            ["set_attribute udp_ports_ip=2371,2372,2373,192.168.1.4", *RESTART_RAW],
        ),
        (
            ["--data-port", "2374"],
            STOP + [("udp_ports_ip", "2374,2372,2373,192.168.1.3")] + RESTART_HTTP,
            [
                "set_attribute udp_ports_ip=2374,2372,2373,192.168.1.3",
                "start",
                "start direct 2374",
            ],
        ),
        (
            ["--new-sensor-ip", "192.168.1.5"],
            [],
            ["set_network 192 168 1 5 255 255 255 0 0 0 0 0"],
        ),
    ],
)
def test_cli_mutations(monkeypatch, cli_environment, options, http_calls, raw_calls):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    cli.main()
    http, raw = cli_environment
    assert http.call_args_list == [call("192.168.1.2", *values) for values in http_calls]
    assert raw.call_args_list == [call("192.168.1.2", command) for command in raw_calls]


@pytest.mark.parametrize(
    "options,shown,differs",
    [
        (["--time-sync", "1"], "time_sync: PTP (requested PTP)", False),
        (["--return-mode", "2"], "return_mode: Single (requested Dual)", True),
        (["--frame-rate", "10"], "frame_rate: 10.0 (requested 10.0)", False),
        (["--frame-rate", "20"], "frame_rate: 10.0 (requested 20.0)", True),
        (["--vertical-roi", "2"], "vertical_roi: 0.0 (requested 2.0)", True),
    ],
)
def test_final_verification_reads_back_requested_settings(
    monkeypatch, cli_environment, capsys, options, shown, differs
):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    cli.main()
    output = capsys.readouterr().out
    assert shown in output
    assert ("does not read back" in output) == differs


@pytest.mark.parametrize(
    "options",
    [
        ["--data-port", "65536"],
        ["--sensor-ip", "bad"],
        ["--time-sync", "invalid"],
        ["--return-mode", "invalid"],
        ["--reflectance-mode", "invalid"],
        ["--frame-rate", "nan"],
        ["--horizontal-roi", "nan", "--vertical-roi", "0"],
    ],
)
def test_invalid_cli_never_mutates_sensor(monkeypatch, cli_environment, options):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    with pytest.raises((ValueError, SystemExit)):
        cli.main()
    for transport in cli_environment:
        transport.assert_not_called()

# Copyright 2026 TIER IV, Inc.
# SPDX-License-Identifier: Apache-2.0

import importlib.util
from pathlib import Path
import struct
import sys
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


@pytest.fixture(autouse=True)
def isolated_transport(monkeypatch):
    monkeypatch.setattr(cli, "DETECTED_HTTP_PORT", 80)
    monkeypatch.setattr(cli, "DETECTED_CONTROL_PORT", 8002)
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
        ("", ("192.168.1.2", "255.255.255.0", "0.0.0.0")),
        (
            '{"response":{"IPv4":{"IP":"1.2.3.4","NETWORK":"255.0.0.0","GATEWAY":"1.0.0.1"}}}',
            ("1.2.3.4", "255.0.0.0", "1.0.0.1"),
        ),
        ("IP=1.2.3.4 netmask=255.0.0.0 gateway=1.0.0.1", ("1.2.3.4", "255.0.0.0", "1.0.0.1")),
        ("IP = 1.2.3.4\nmask = 255.0.0.0\ngateway = 1.0.0.1", ("1.2.3.4", "255.0.0.0", "1.0.0.1")),
        ("malformed", ("192.168.1.2", "255.255.255.0", "0.0.0.0")),
    ],
)
def test_network_reply_formats(reply, expected):
    assert cli.parse_network(reply, "192.168.1.2") == expected


@pytest.mark.parametrize(
    "reply,expected",
    [
        ('{"response":{"IP":"1.2.3.4"}}', (0, 0, 0, "1.2.3.4", "", "", 1)),
        ("1,2,3,1.2.3.4", (1, 2, 3, "1.2.3.4", "0.0.0.0", "0.0.0.0", 4)),
        ("1 2 3 a b c", (1, 2, 3, "a", "b", "c", 6)),
        ("bad 2 3 a", (0, 0, 0, "", "", "", 0)),
        ("{", (0, 0, 0, "", "", "", 0)),
        ("", (0, 0, 0, "", "", "", 0)),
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
    return SimpleNamespace(**(values | kwargs))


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


@pytest.mark.parametrize("reply", ["", "error: rejected", "FAIL"])
@pytest.mark.parametrize("option", [{"time_sync": "PTP"}, {"frame_rate": 10}])
def test_measurement_rejections(monkeypatch, reply, option):
    monkeypatch.setattr(cli, "raw_command", MagicMock(return_value=reply))
    with pytest.raises(RuntimeError):
        cli.apply_measurement_configuration("sensor", measurement_args(**option), 0, 0)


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
    response.__enter__.return_value.read.side_effect = [
        b"<html>index</html>",
        b"model: RobinW",
        b"\xff",
        b"\x00\xff",
    ]
    opener = MagicMock(return_value=response)
    monkeypatch.setattr(cli, "urlopen", opener)
    assert cli.http_get("sensor", "/command/?get_model") == "model: RobinW"
    assert cli.DETECTED_HTTP_PORT == 8010
    assert cli.http_get("sensor", "/test", port=8010) == "\xff"
    assert cli.http_get("sensor", "/test", port=8010, as_bytes=True) == b"\x00\xff"
    assert opener.call_args == call("http://sensor:8010/test", timeout=5)
    opener.side_effect = OSError("offline")
    assert cli.http_get("sensor", "/test") == ""
    assert cli.http_get("sensor", "/test", as_bytes=True) == b""


def test_attribute_urls_escape_parameters(monkeypatch):
    getter = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", getter)
    assert cli.get_http_attribute("sensor", "a b") == "OK"
    cli.set_http_attribute("sensor", "a b", "x&y")
    assert getter.call_args_list == [
        call("sensor", "/command/?a%20b"),
        call("sensor", "/command/?set_a%20b=x%26y"),
    ]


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
    assert cli.raw_command("sensor", "get_status") == ""


def test_raw_command_http_fallback(monkeypatch):
    monkeypatch.setattr(cli, "DETECTED_CONTROL_PORT", 8010)
    http = MagicMock(return_value="reply")
    monkeypatch.setattr(cli, "http_get", http)
    assert cli.raw_command("sensor", "get_status") == "reply"
    http.assert_called_once_with("sensor", "/command/?get_status", port=8010, as_bytes=False)


def test_binary_download_and_truncation(monkeypatch, tmp_path):
    connection = mock_socket(monkeypatch, [struct.pack(">I", 5), b"ab", b"cde", b"digest"])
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
    monkeypatch.setattr(cli, "DETECTED_CONTROL_PORT", 8010)
    monkeypatch.setattr(cli, "http_get", MagicMock(return_value=""))
    connection = mock_socket(monkeypatch, [b"TCP reply\n\n"])
    assert cli.raw_command("sensor", "get_status") == "TCP reply"
    connection.connect.assert_called_once_with(("sensor", 8010))


def test_display_helpers():
    assert cli.Syntax("code", "console") is not None
    with pytest.raises(NotImplementedError):
        cli.CommandBase().parse()


@pytest.mark.parametrize(
    "header", [b"", b"\x00", struct.pack(">I", 0), struct.pack(">I", 21 * 1024 * 1024)]
)
def test_binary_download_rejects_invalid_length(monkeypatch, tmp_path, header):
    mock_socket(monkeypatch, [header] * 3)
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
    "model,rate,expected", [("r", "20", 20), ("r", "bad", 10), ("r", "", 10), ("h", "15", 15)]
)
def test_config_readback(monkeypatch, model, rate, expected):
    def raw(_ip, command):
        return {
            "get_network": "",
            "get_i_config time time_stamping": "[time]\ntime_stamping=1",
            "get_model": f"model: {model}",
            "get_framerate": rate,
            "get_i_config spad frame_rate": f"[spad]\nframe_rate={rate}",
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


def test_trigger_commands_and_failure(monkeypatch):
    raw = MagicMock()
    monkeypatch.setattr(cli, "raw_command", raw)
    assert cli.trigger_streaming("sensor", 2372)
    assert raw.call_args_list == [
        call("sensor", "start"),
        call("sensor", "start direct 2372"),
        call("sensor", "set_attribute udp_raw_port=2372"),
        call("sensor", "GET /start/ HTTP/1.0\r\n\r\n"),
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


def test_read_only_cli_does_not_mutate_sensor(monkeypatch, cli_environment):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2"])
    cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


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


@pytest.mark.parametrize(
    "options",
    [
        ["--stop"],
        ["--start"],
        ["--reboot"],
        ["--time-sync", "PTP"],
        ["--return-mode", "Dual"],
        ["--reflectance-mode", "Reflectivity"],
        ["--frame-rate", "20"],
        ["--horizontal-roi", "1"],
        ["--vertical-roi", "2"],
        ["--destination-ip", "192.168.1.4"],
        ["--data-port", "2374"],
        ["--new-sensor-ip", "192.168.1.5"],
    ],
)
def test_cli_mutations(monkeypatch, cli_environment, options):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    cli.main()
    assert any(transport.called for transport in cli_environment)


@pytest.mark.parametrize(
    "options",
    [
        ["--data-port", "65536"],
        ["--sensor-ip", "bad"],
        ["--time-sync", "invalid"],
        ["--return-mode", "invalid"],
        ["--reflectance-mode", "invalid"],
        ["--frame-rate", "nan"],
    ],
)
def test_invalid_cli_never_mutates_sensor(monkeypatch, cli_environment, options):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    with pytest.raises((ValueError, SystemExit)):
        cli.main()
    for transport in cli_environment:
        transport.assert_not_called()

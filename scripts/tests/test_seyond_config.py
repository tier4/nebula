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
    assert cli.http_get("sensor", "/test", port=8010) == "\xff"
    assert cli.http_get("sensor", "/test", port=8010, as_bytes=True) == b"\x00\xff"
    assert opener.call_args == call("http://sensor:8010/test", timeout=5)
    opener.side_effect = OSError("offline")
    with pytest.raises(OSError, match="Sensor HTTP request failed"):
        cli.http_get("sensor", "/test")
    with pytest.raises(OSError, match="Sensor HTTP request failed"):
        cli.http_get("sensor", "/test", as_bytes=True)


def test_attribute_urls_escape_parameters(monkeypatch):
    getter = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", getter)
    assert cli.get_http_attribute("sensor", "a b") == "OK"
    cli.set_http_attribute("sensor", "a b", "x&y")
    assert getter.call_args_list == [
        call("sensor", "/command/?a%20b"),
        call("sensor", "/command/?set_a%20b=x%26y"),
    ]


def test_attribute_lists_preserve_commas_without_query_injection(monkeypatch):
    getter = MagicMock(return_value="OK")
    monkeypatch.setattr(cli, "http_get", getter)
    cli.set_http_attribute("sensor", "roi", "1,2&x=y#%+ \r\n")
    getter.assert_called_once_with("sensor", "/command/?set_roi=1,2%26x%3Dy%23%25%2B%20%0D%0A")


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


def test_raw_command_http_fallback(monkeypatch):
    monkeypatch.setattr(cli, "CONTROL_PORT", 8010)
    http = MagicMock(return_value="reply")
    monkeypatch.setattr(cli, "http_get", http)
    assert cli.raw_command("sensor", "get_status") == "reply"
    http.assert_called_once_with("sensor", "/command/?get_status", port=8010, as_bytes=False)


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
    "model,rate,expected", [("r", "20", 20), ("r", "bad", None), ("r", "", None), ("h", "15", 15)]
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


@pytest.fixture
def readback_sensor(monkeypatch):
    commands = {
        "get_network": "IP=127.0.0.1 netmask=255.0.0.0 gateway=0.0.0.0",
        "get_i_config time time_stamping": "[time]\ntime_stamping=1",
        "get_model": "model: r",
        "get_framerate": "20",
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
        ("get_framerate", "frame_rate"),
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
    commands["get_framerate"] = raw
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


def test_read_only_cli_does_not_mutate_sensor(monkeypatch, cli_environment):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2"])
    cli.main()
    for transport in cli_environment:
        transport.assert_not_called()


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
        ["--horizontal-roi", "nan", "--vertical-roi", "0"],
    ],
)
def test_invalid_cli_never_mutates_sensor(monkeypatch, cli_environment, options):
    monkeypatch.setattr(sys, "argv", ["seyond_config.py", "--sensor-ip", "192.168.1.2", *options])
    with pytest.raises((ValueError, SystemExit)):
        cli.main()
    for transport in cli_environment:
        transport.assert_not_called()

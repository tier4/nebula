# Copyright 2026 TIER IV, Inc.
# SPDX-License-Identifier: Apache-2.0

from contextlib import redirect_stdout
import importlib.util
import io
from pathlib import Path
import socket
import struct
import sys
from unittest.mock import MagicMock

import pytest

_spec = importlib.util.spec_from_file_location(
    "replay", Path(__file__).resolve().parents[1] / "scripts" / "replay_robosense_pcap.py"
)
replay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(replay)


def datagram(payload=b"sensor packet", fragment=0):
    udp = struct.pack(">HHHH", 6699, 7788, 8 + len(payload), 0) + payload
    return ip_packet(udp, fragment)


def ip_packet(payload, fragment=0):
    ip = struct.pack(
        ">BBHHHBBH4s4s",  # cspell:disable-line
        0x45,
        0,
        20 + len(payload),
        1,
        fragment,
        64,
        17,
        0,
        socket.inet_aton("192.168.1.2"),
        socket.inet_aton("192.168.1.3"),
    )
    return bytes(12) + b"\x08\x00" + ip + payload


def pcap_file(tmp_path, endian="<", suffix=b""):
    path = tmp_path / "test.pcap"
    packet = datagram()
    path.write_bytes(
        struct.pack(endian + "IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)
        + struct.pack(endian + "IIII", 1, 2, len(packet), len(packet))
        + packet
        + suffix
    )
    return path


@pytest.mark.parametrize("endian", ["<", ">"])
def test_pcap_reader_and_stream_summary(tmp_path, endian):
    path = pcap_file(tmp_path, endian)
    reader = replay.FastPcapReader(path)
    try:
        assert reader.link_type == 1
        assert list(reader) == [(1000002, datagram())]
    finally:
        reader.close()
    output = io.StringIO()
    with redirect_stdout(output):
        replay.print_stream_summary(path)
    assert "192.168.1.2:6699 -> 192.168.1.3:7788 count=1" in output.getvalue()


@pytest.mark.parametrize("content", [b"", bytes(23), bytes(24)])
def test_invalid_pcap_headers(tmp_path, content):
    path = tmp_path / "bad.pcap"
    path.write_bytes(content)
    with pytest.raises(ValueError):
        replay.FastPcapReader(path)


@pytest.mark.parametrize("suffix", [b"x", struct.pack("<IIII", 1, 2, 10, 10) + b"short"])
def test_truncated_pcap_records(tmp_path, suffix):
    reader = replay.FastPcapReader(pcap_file(tmp_path, suffix=suffix))
    try:
        with pytest.raises(ValueError, match="Truncated"):
            list(reader)
    finally:
        reader.close()


def test_supported_links_and_vlan_headers():
    assert replay.get_link_offset(datagram(), 1) == 14
    vlan = bytes(12) + b"\x81\x00\x00\x01\x08\x00" + datagram()[14:]
    assert replay.get_link_offset(vlan, 1) == 18
    assert replay.get_link_offset(bytes(14) + b"\x08\x00", 113) == 16
    for packet, link in [
        (b"", 1),
        (bytes(14), 1),
        (bytes(12) + b"\x81\x00", 1),
        (b"", 113),
        (bytes(16), 113),
        (datagram(), 99),
    ]:
        assert replay.get_link_offset(packet, link) is None


def test_payload_fields_filters_and_port_maps():
    packet = replay.extract_udp_payload(datagram(), 1, {})
    assert packet == {
        "src_ip": "192.168.1.2",
        "dst_ip": "192.168.1.3",
        "src_port": 6699,
        "dst_port": 7788,
        "payload": b"sensor packet",
    }
    assert replay.should_send(packet, set(), set())
    assert replay.should_send(packet, {7788}, set())
    assert not replay.should_send(packet, {6699}, set())
    assert not replay.should_send(packet, {7788}, {7788})
    assert replay.parse_port_maps(["7788:9000", "6699:9001"]) == {7788: 9000, 6699: 9001}
    with pytest.raises(ValueError):
        replay.parse_port_maps(["invalid"])


def test_fragment_reassembly_and_missing_initial_fragment():
    payload = b"abcdefghijklmnop"
    first = ip_packet(struct.pack(">HHHH", 6699, 7788, 24, 0) + payload[:8], 0x2000)
    last = ip_packet(payload[8:], 2)
    fragments = {}
    assert replay.extract_udp_payload(first, 1, fragments) is None
    assert replay.extract_udp_payload(last, 1, fragments)["payload"] == payload
    assert not fragments
    assert replay.extract_udp_payload(last, 1, fragments) is None


def test_truncated_datagrams_and_fragment_holes_are_never_forwarded():
    truncated = bytearray(datagram())
    truncated[38:40] = struct.pack(">H", 200)
    assert replay.extract_udp_payload(truncated, 1, {}) is None
    fragments = {}
    first = ip_packet(struct.pack(">HHHH", 6699, 7788, 48, 0) + bytes(16), 0x2000)
    overlapping = ip_packet(bytes(16), 0x2002)
    last = ip_packet(bytes(8), 5)
    assert replay.extract_udp_payload(first, 1, fragments) is None
    assert replay.extract_udp_payload(overlapping, 1, fragments) is None
    assert replay.extract_udp_payload(last, 1, fragments) is None
    assert not fragments


@pytest.mark.parametrize(
    "rate,gap",
    [(0, 100), (-1, 100), (float("nan"), 100), (float("inf"), 100), (1, -1), (1, float("nan"))],
)
def test_invalid_pacing_never_opens_a_socket(monkeypatch, rate, gap):
    connection = MagicMock()
    monkeypatch.setattr(replay.socket, "socket", connection)
    with pytest.raises(ValueError):
        replay.replay_pcap("unused", "127.0.0.1", rate, False, gap, False, None, set(), set(), {})
    connection.assert_not_called()


@pytest.mark.parametrize("mutation", ["version", "ihl", "length", "protocol", "udp_length"])
def test_malformed_packets_are_not_forwarded(mutation):
    packet = bytearray(datagram())
    offset, value = {
        "version": (14, 0x65),
        "ihl": (14, 0x44),
        "length": (16, 0xFF),
        "protocol": (23, 6),
        "udp_length": (39, 1),
    }[mutation]
    packet[offset] = value
    assert replay.extract_udp_payload(packet, 1, {}) is None
    assert replay.extract_udp_payload(packet[:20], 1, {}) is None


def test_replay_pacing_mapping_and_socket_cleanup(monkeypatch, tmp_path):
    connection = MagicMock()
    monkeypatch.setattr(replay.socket, "socket", lambda *_: connection)
    path = pcap_file(tmp_path)
    replay.replay_pcap(path, "127.0.0.1", 1, False, 100, True, None, set(), set(), {7788: 9000})
    connection.sendto.assert_called_once_with(b"sensor packet", ("127.0.0.1", 9000))
    connection.close.assert_called_once()
    connection.reset_mock()
    replay.replay_pcap(path, "127.0.0.1", 1, False, 100, False, 9001, {6699}, set(), {})
    connection.sendto.assert_not_called()
    connection.close.assert_called_once()


def test_cli_listing_and_replay_arguments(monkeypatch):
    summary, sender = MagicMock(), MagicMock()
    monkeypatch.setattr(replay, "print_stream_summary", summary)
    monkeypatch.setattr(replay, "replay_pcap", sender)
    monkeypatch.setattr(sys, "argv", ["replay", "test.pcap", "--list-streams"])
    replay.main()
    summary.assert_called_once_with("test.pcap")
    sender.assert_not_called()
    monkeypatch.setattr(sys, "argv", ["replay", "test.pcap", "--port-map", "7788:9000"])
    replay.main()
    assert sender.call_args.kwargs["port_map"] == {7788: 9000}

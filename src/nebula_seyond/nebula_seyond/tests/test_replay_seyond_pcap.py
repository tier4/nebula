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

import importlib.util
from pathlib import Path
import struct
import sys
from unittest.mock import MagicMock

import pytest

_spec = importlib.util.spec_from_file_location(
    "replay_seyond", Path(__file__).resolve().parents[1] / "scripts" / "replay_seyond_pcap.py"
)
replay = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(replay)


def lidar_packet(timestamp=1000000):
    payload = bytearray(32)
    payload[:2] = b"\x6a\x17"
    struct.pack_into("<d", payload, 16, timestamp)
    return bytes(payload)


def ip_packet(payload, flags=0):
    header = bytearray(20)
    header[0] = 0x45
    header[9] = 17
    header[12:20] = b"\x7f\0\0\1\x7f\0\0\2"
    struct.pack_into(">HHH", header, 2, 20 + len(payload), 1, flags)
    return bytes(12) + b"\x08\0" + header + payload


def datagram(payload=None):
    payload = lidar_packet() if payload is None else payload
    return ip_packet(struct.pack(">HHHH", 40050, 8010, len(payload) + 8, 0) + payload)


def pcap_file(tmp_path, endian="<", suffix=b"", payload=None):
    packet = datagram(payload)
    path = tmp_path / "seyond.pcap"
    path.write_bytes(
        struct.pack(endian + "IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)
        + struct.pack(endian + "IIII", 1, 2, len(packet), len(packet))
        + packet
        + suffix
    )
    return path


@pytest.mark.parametrize("endian", ["<", ">"])
def test_reader_supports_both_byte_orders(tmp_path, endian):
    reader = replay.FastPcapReader(pcap_file(tmp_path, endian))
    try:
        assert reader.link_type == 1
        assert list(reader) == [(1000002, datagram())]
    finally:
        reader.close()
    assert reader.f.closed


def test_reader_rejects_oversized_record_before_allocating(tmp_path):
    path = pcap_file(tmp_path, suffix=struct.pack("<IIII", 1, 0, 0xFFFFFFFF, 0xFFFFFFFF))
    reader = replay.FastPcapReader(path)
    try:
        packets = iter(reader)
        next(packets)
        with pytest.raises(ValueError, match="size limit"):
            next(packets)
    finally:
        reader.close()


@pytest.mark.parametrize("data", [b"", bytes(23), bytes(24)])
def test_reader_rejects_invalid_header(tmp_path, data):
    path = tmp_path / "invalid.pcap"
    path.write_bytes(data)
    with pytest.raises(ValueError):
        replay.FastPcapReader(path)


@pytest.mark.parametrize("suffix", [b"x", struct.pack("<IIII", 1, 2, 10, 10) + b"short"])
def test_reader_rejects_truncated_records(tmp_path, suffix):
    reader = replay.FastPcapReader(pcap_file(tmp_path, suffix=suffix))
    try:
        with pytest.raises(ValueError, match="Truncated"):
            list(reader)
    finally:
        reader.close()


def test_ethernet_vlan_and_cooked_capture_links():
    packet = datagram()
    assert replay.extract_seyond_payload(packet, 1, {}) == lidar_packet()
    vlan = packet[:12] + b"\x81\0\0\1\x08\0" + packet[14:]
    assert replay.extract_seyond_payload(vlan, 1, {}) == lidar_packet()
    cooked = bytes(14) + b"\x08\0" + packet[14:]
    assert replay.extract_seyond_payload(cooked, 113, {}) == lidar_packet()
    assert replay.extract_seyond_payload(packet, 99, {}) is None
    assert replay.extract_seyond_payload(bytes(16), 113, {}) is None
    assert replay.extract_seyond_payload(bytes(12) + b"\x81\0", 1, {}) is None


@pytest.mark.parametrize("offset,value", [(14, 0x65), (14, 0x44), (16, 255), (23, 6), (39, 1)])
def test_invalid_headers_are_not_forwarded(offset, value):
    packet = bytearray(datagram())
    packet[offset] = value
    assert replay.extract_seyond_payload(packet, 1, {}) is None
    assert replay.extract_seyond_payload(packet[:20], 1, {}) is None


def test_magic_and_udp_length_are_checked():
    assert replay.extract_seyond_payload(datagram(b"invalid"), 1, {}) is None
    packet = bytearray(datagram())
    packet[38:40] = struct.pack(">H", 200)
    assert replay.extract_seyond_payload(packet, 1, {}) is None
    assert replay.extract_seyond_payload(datagram(bytes(32)), 1, {}) is None


def test_reassembly_waits_for_gaps_and_handles_reordered_final_fragment():
    payload = lidar_packet()
    initial = ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0) + payload[:8], 0x2000)
    middle = ip_packet(payload[8:24], 0x2002)
    last = ip_packet(payload[24:], 4)
    fragments = {}
    assert replay.extract_seyond_payload(last, 1, fragments) is None
    assert replay.extract_seyond_payload(initial, 1, fragments) is None
    assert replay.extract_seyond_payload(last, 1, fragments) is None
    assert replay.extract_seyond_payload(middle, 1, fragments) == payload
    assert not fragments


def test_duplicate_fragments_do_not_fill_missing_bytes():
    payload = lidar_packet()
    first = ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0) + payload[:8], 0x2000)
    middle = ip_packet(payload[8:16], 0x2002)
    last = ip_packet(payload[24:], 4)
    fragments = {}
    for packet in [first, middle, middle, last]:
        assert replay.extract_seyond_payload(packet, 1, fragments) is None


def test_conflicting_fragment_overlap_is_rejected():
    payload = lidar_packet()
    first = ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0) + payload[:16], 0x2000)
    conflict = ip_packet(bytes([255]) * 8 + payload[16:], 2)
    fragments = {}
    assert replay.extract_seyond_payload(first, 1, fragments) is None
    assert replay.extract_seyond_payload(conflict, 1, fragments) is None
    assert not fragments


def test_pending_reassembly_count_is_bounded():
    fragments = {}
    for identifier in range(101):
        first = bytearray(
            ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0) + lidar_packet()[:8], 0x2000)
        )
        struct.pack_into(">H", first, 18, identifier)
        assert replay.extract_seyond_payload(bytes(first), 1, fragments) is None
    assert len(fragments) == 100


def test_fragment_payload_cannot_exceed_declared_udp_length():
    fragments = {}
    oversized = ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0) + bytes(40), 0x2000)
    assert replay.extract_seyond_payload(oversized, 1, fragments) is None
    assert not fragments
    initial = ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0) + lidar_packet()[:8], 0x2000)
    assert replay.extract_seyond_payload(initial, 1, fragments) is None
    assert replay.extract_seyond_payload(ip_packet(bytes(8), 5), 1, fragments) is None
    assert not fragments


def test_udp_header_only_initial_fragment():
    fragments = {}
    initial = ip_packet(struct.pack(">HHHH", 40050, 8010, 40, 0), 0x2000)
    assert replay.extract_seyond_payload(initial, 1, fragments) is None
    assert (
        replay.extract_seyond_payload(ip_packet(lidar_packet(), 1), 1, fragments) == lidar_packet()
    )


@pytest.mark.parametrize(
    "rate,gap,port",
    [
        (0, 100, 8010),
        (-1, 100, 8010),
        (float("nan"), 100, 8010),
        (float("inf"), 100, 8010),
        (1, -1, 8010),
        (1, float("nan"), 8010),
        (1, 100, 0),
        (1, 100, 65536),
    ],
)
def test_invalid_pacing_or_port_does_not_open_socket(monkeypatch, rate, gap, port):
    connection = MagicMock()
    monkeypatch.setattr(replay.socket, "socket", connection)
    with pytest.raises(ValueError):
        replay.replay_seyond("unused", "127.0.0.1", port, rate, max_gap_ms=gap)
    connection.assert_not_called()


@pytest.mark.parametrize("capture_time", [False, True])
def test_replay_sends_payload_and_closes_resources(monkeypatch, tmp_path, capture_time):
    connection = MagicMock()
    monkeypatch.setattr(replay.socket, "socket", lambda *_: connection)
    replay.replay_seyond(pcap_file(tmp_path), "127.0.0.1", 9000, use_pcap_time=capture_time)
    connection.sendto.assert_called_once_with(lidar_packet(), ("127.0.0.1", 9000))
    connection.close.assert_called_once()


@pytest.mark.parametrize("timestamp", [float("nan"), float("inf"), -1])
def test_nonfinite_internal_timestamps_are_not_sent(monkeypatch, tmp_path, timestamp):
    connection = MagicMock()
    monkeypatch.setattr(replay.socket, "socket", lambda *_: connection)
    replay.replay_seyond(pcap_file(tmp_path, payload=lidar_packet(timestamp)), "127.0.0.1", 9000)
    connection.sendto.assert_not_called()
    connection.close.assert_called_once()


def test_loop_interrupt_closes_every_reader_and_socket(monkeypatch, tmp_path):
    connection = MagicMock()
    connection.sendto.side_effect = [None, KeyboardInterrupt]
    readers = []
    original = replay.FastPcapReader

    def open_reader(path):
        reader = original(path)
        readers.append(reader)
        return reader

    monkeypatch.setattr(replay, "FastPcapReader", open_reader)
    monkeypatch.setattr(replay.socket, "socket", lambda *_: connection)
    replay.replay_seyond(pcap_file(tmp_path), "127.0.0.1", 9000, loop=True)
    assert len(readers) == 2
    assert all(reader.f.closed for reader in readers)
    connection.close.assert_called_once()


def test_send_failure_closes_reader_and_propagates(monkeypatch, tmp_path):
    connection = MagicMock()
    connection.sendto.side_effect = OSError("send failed")
    reader = replay.FastPcapReader(pcap_file(tmp_path))
    monkeypatch.setattr(replay, "FastPcapReader", lambda _: reader)
    monkeypatch.setattr(replay.socket, "socket", lambda *_: connection)
    with pytest.raises(OSError, match="send failed"):
        replay.replay_seyond("unused", "127.0.0.1", 9000)
    assert reader.f.closed
    connection.close.assert_called_once()


def test_gap_clamping_and_timestamp_rollover(monkeypatch):
    connection = MagicMock()
    reader = MagicMock(link_type=1)
    reader.__iter__.return_value = iter(
        [(0, datagram(lidar_packet(timestamp))) for timestamp in [1000000, 1500000, 100000]]
    )
    clock = MagicMock(side_effect=[0, 0, 0, 0.2, 0.2, 0.2])
    sleep = MagicMock()
    monkeypatch.setattr(replay, "FastPcapReader", lambda _: reader)
    monkeypatch.setattr(replay.socket, "socket", lambda *_: connection)
    monkeypatch.setattr(replay.time, "perf_counter", clock)
    monkeypatch.setattr(replay.time, "sleep", sleep)
    replay.replay_seyond("unused", "127.0.0.1", 9000)
    assert connection.sendto.call_count == 3
    sleep.assert_called_once()
    assert sleep.call_args.args[0] == pytest.approx(0.099)
    reader.close.assert_called_once()


def test_cli_passes_all_arguments(monkeypatch):
    sender = MagicMock()
    monkeypatch.setattr(replay, "replay_seyond", sender)
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "replay",
            "capture.pcap",
            "--ip",
            "127.0.0.2",
            "--port",
            "9000",
            "--rate",
            "2",
            "--max-gap-ms",
            "10",
            "--loop",
            "--pcap-time",
        ],
    )
    replay.main()
    sender.assert_called_once_with("capture.pcap", "127.0.0.2", 9000, 2, True, 10, True)

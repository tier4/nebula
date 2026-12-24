#!/usr/bin/env python3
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

import argparse
import math
import socket
import struct
import time


class FastPcapReader:
    """Read classic microsecond-resolution PCAP records."""

    def __init__(self, filename):
        self.f = open(filename, "rb")
        header = self.f.read(24)
        if len(header) != 24:
            self.f.close()
            raise ValueError("Invalid PCAP header")
        formats = {b"\xd4\xc3\xb2\xa1": "<", b"\xa1\xb2\xc3\xd4": ">"}
        if header[:4] not in formats:
            self.f.close()
            raise ValueError("Unsupported PCAP format")
        endian = formats[header[:4]]
        self.fmt_header = endian + "IIII"
        self.link_type = struct.unpack(endian + "IHHIIII", header)[-1]
        print(f"PCAP Link Type: {self.link_type}")

    def __iter__(self):
        while True:
            header = self.f.read(16)
            if not header:
                return
            if len(header) != 16:
                raise ValueError("Truncated PCAP record header")
            seconds, microseconds, length, _ = struct.unpack(self.fmt_header, header)
            if length > 16 * 1024 * 1024:
                raise ValueError("PCAP record exceeds the 16 MiB size limit")
            data = self.f.read(length)
            if len(data) != length:
                raise ValueError("Truncated PCAP packet data")
            yield seconds * 1_000_000 + microseconds, data

    def close(self):
        self.f.close()


def extract_seyond_payload(packet_data, link_type, fragments):
    """Extract complete UDP payloads; never concatenate across missing IP fragments."""
    offset = {1: 14, 113: 16}.get(link_type)
    if offset is None or len(packet_data) < offset:
        return None
    protocol = struct.unpack(">H", packet_data[offset - 2 : offset])[0]
    while link_type == 1 and protocol == 0x8100:
        if len(packet_data) < offset + 4:
            return None
        protocol = struct.unpack(">H", packet_data[offset + 2 : offset + 4])[0]
        offset += 4
    if protocol != 0x0800 or len(packet_data) < offset + 20:
        return None
    ip = packet_data[offset:]
    ihl = (ip[0] & 0x0F) * 4
    total = struct.unpack(">H", ip[2:4])[0]
    if ip[0] >> 4 != 4 or ihl < 20 or total < ihl or len(ip) < total or ip[9] != 17:
        return None
    payload = ip[ihl:total]
    identification, flags = struct.unpack(">HH", ip[4:8])
    fragment_offset = (flags & 0x1FFF) * 8
    more = bool(flags & 0x2000)
    key = (ip[12:16], ip[16:20], identification)
    if fragment_offset == 0:
        if len(payload) < 8:
            return None
        expected = struct.unpack(">H", payload[4:6])[0] - 8
        if expected < 26:
            return None
        payload = payload[8:]
        if len(payload) > expected and more:
            return None
        if not more:
            if len(payload) < expected:
                return None
            payload = payload[:expected]
            return payload if payload[:2] == b"\x6a\x17" else None
        if len(fragments) >= 100 and key not in fragments:
            fragments.pop(next(iter(fragments)))
        fragments[key] = {
            "parts": {0: payload} if payload else {},
            "expected": expected,
            "last_seen": False,
        }
        return None
    state = fragments.get(key)
    if state is None:
        return None
    start = fragment_offset - 8
    if start >= state["expected"] or len(payload) > state["expected"] - start:
        del fragments[key]
        return None
    for previous, data in state["parts"].items():
        if start == previous and payload == data:
            return None
        if start < previous + len(data) and previous < start + len(payload):
            del fragments[key]
            return None
    state["parts"][start] = payload
    state["last_seen"] |= not more
    if not state["last_seen"]:
        return None
    output = bytearray(state["expected"])
    written = 0
    for start, chunk in sorted(state["parts"].items()):
        if start != written:
            return None
        end = start + len(chunk)
        output[start:end] = chunk
        written = end
    if written < len(output):
        return None
    del fragments[key]
    payload = bytes(output)
    return payload if payload[:2] == b"\x6a\x17" else None


def replay_seyond(
    pcap_file, target_ip, target_port, rate=1.0, loop=False, max_gap_ms=100.0, use_pcap_time=False
):
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError("Playback rate must be finite and positive")
    if not math.isfinite(max_gap_ms) or max_gap_ms < 0:
        raise ValueError("Maximum gap must be finite and nonnegative")
    if not 1 <= target_port <= 65535:
        raise ValueError("Destination port must be between 1 and 65535")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        while True:
            reader = FastPcapReader(pcap_file)
            print(f"Replaying {pcap_file} (Mode: {'PCAP' if use_pcap_time else 'Internal'} time)")
            fragments = {}
            start_wall = start_timestamp = last_timestamp = None
            count = 0
            try:
                for capture_timestamp, data in reader:
                    payload = extract_seyond_payload(data, reader.link_type, fragments)
                    if payload is None:
                        continue
                    timestamp = (
                        capture_timestamp
                        if use_pcap_time
                        else struct.unpack("<d", payload[16:24])[0]
                    )
                    if not math.isfinite(timestamp) or timestamp < 0:
                        continue
                    if start_wall is None or timestamp < last_timestamp:
                        start_wall = time.perf_counter()
                        start_timestamp = last_timestamp = timestamp
                    gap = timestamp - last_timestamp
                    if max_gap_ms > 0 and gap > max_gap_ms * 1000:
                        start_wall -= (gap - max_gap_ms * 1000) / 1_000_000 / rate
                    last_timestamp = timestamp
                    target = start_wall + (timestamp - start_timestamp) / 1_000_000 / rate
                    while True:
                        remaining = target - time.perf_counter()
                        if remaining <= 0:
                            break
                        if remaining > 0.002:
                            time.sleep(remaining - 0.001)
                    sock.sendto(payload, (target_ip, target_port))
                    count += 1
                    if count % 1000 == 0:
                        print(f"Sent {count} packets...", end="\r")
            finally:
                reader.close()
            print(f"\nFinished replaying {count} packets.")
            if not loop:
                break
            print("Looping PCAP...")
    except KeyboardInterrupt:
        print("\nReplay stopped.")
    finally:
        sock.close()


def main():
    parser = argparse.ArgumentParser(description="High-performance Seyond UDP PCAP Replayer")
    parser.add_argument("pcap", help="Path to PCAP file")
    parser.add_argument("--ip", default="127.0.0.1", help="Target IP address (default: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8010, help="Target UDP port (default: 8010)")
    parser.add_argument("--rate", type=float, default=1.0, help="Playback rate (default: 1.0)")
    parser.add_argument("--loop", action="store_true", help="Loop the PCAP")
    parser.add_argument(
        "--max-gap-ms", type=float, default=100.0, help="Maximum gap between packets in ms"
    )
    parser.add_argument(
        "--pcap-time",
        action="store_true",
        help="Use PCAP recorded timestamps instead of LiDAR internal timestamps",
    )
    args = parser.parse_args()
    replay_seyond(
        args.pcap, args.ip, args.port, args.rate, args.loop, args.max_gap_ms, args.pcap_time
    )


if __name__ == "__main__":
    main()

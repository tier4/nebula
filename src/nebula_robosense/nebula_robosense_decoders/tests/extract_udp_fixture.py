#!/usr/bin/env python3
# Copyright 2026 TIER IV, Inc.
# SPDX-License-Identifier: Apache-2.0

"""Extract reassembled Robosense UDP payloads for optional environmental decoder tests."""

import argparse
import struct

from scapy.all import IP
from scapy.all import UDP
from scapy.all import defragment
from scapy.all import rdpcap


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pcap")
    parser.add_argument("output")
    parser.add_argument("--ports", nargs="+", type=int, default=[6699, 7788, 7766])
    args = parser.parse_args()
    counts = {}
    with open(args.output, "wb") as output:
        for packet in defragment(rdpcap(args.pcap)):
            if IP not in packet or UDP not in packet or packet[UDP].dport not in args.ports:
                continue
            port = packet[UDP].dport
            payload = bytes(packet[UDP].payload)
            output.write(struct.pack("<HH", port, len(payload)))
            output.write(payload)
            key = (port, len(payload))
            counts[key] = counts.get(key, 0) + 1
    print(counts)


if __name__ == "__main__":
    main()

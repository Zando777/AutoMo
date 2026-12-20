#!/usr/bin/env python3
"""Listen to a raw hoverboard feedback port, a saved capture or the old TCP bridge."""

import argparse
import operator
import os
import select
import socket
import struct
import sys
import time
from collections import Counter
from functools import reduce
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2/automo_drive"))
from automo_drive.link import Decoder, open_port


def inspect(data):
    counts = Counter()
    next_start = Counter()
    for start in range(len(data) - 1):
        if data[start : start + 2] != b"\xcd\xab":
            continue
        counts["markers"] += 1
        for size in (18, 22, 26):
            if start >= next_start[size] and start + size <= len(data):
                words = struct.unpack_from("<%dH" % (size // 2), data, start)
                if not reduce(operator.xor, words):
                    counts[size] += 1
                    next_start[size] = start + size
                    if data[start + size : start + size + 2] == b"\xcd\xab":
                        counts["aligned", size] += 1
    return counts


def capture(fd, seconds):
    data = bytearray()
    end = time.monotonic() + seconds
    while time.monotonic() < end and len(data) < 1024 * 1024:
        if select.select([fd], [], [], 0.1)[0]:
            part = os.read(fd, 4096)
            if not part:
                break
            data.extend(part)
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--port", help="115200 baud UART or new ESP USB serial device")
    source.add_argument("--tcp", help="Old ESP Wi-Fi IP. Disconnect any controller first.")
    source.add_argument("--file", type=Path, help="Raw binary capture")
    parser.add_argument("--seconds", type=float, default=5.0)
    args = parser.parse_args()
    if args.port:
        fd = open_port(args.port)
        try:
            data = capture(fd, args.seconds)
        finally:
            os.close(fd)
    elif args.tcp:
        with socket.create_connection((args.tcp, 8880), timeout=3) as sock:
            data = capture(sock.fileno(), args.seconds)
    else:
        data = args.file.read_bytes()
    print(f"{len(data)} bytes received")
    statuses = list(Decoder().feed(data))
    if statuses:
        s = statuses[-1]
        print(
            f"AutoMo USB: {len(statuses)} statuses, ready={s.ready}, "
            f"good={s.good}, bad={s.bad}, armed={s.armed}, fault={s.fault}"
        )
        return 0 if s.ready else 1
    counts = inspect(data)
    print(f"{counts['markers']} raw frame markers")
    for size, label in [(18, "legacy"), (22, "AutoMo"), (26, "current telemetry")]:
        print(
            f"{size} bytes ({label}): {counts[size]} valid XOR, "
            f"{counts['aligned', size]} followed by another marker"
        )
    candidates = [n for n in (18, 22, 26) if counts["aligned", n] >= 3]
    if len(candidates) != 1:
        print("Inconclusive. Check the port, cable, baud rate and FOC firmware variant.")
        return 2
    print(f"Likely feedback size: {candidates[0]} bytes")
    return 0 if candidates == [22] else 1


if __name__ == "__main__":
    sys.exit(main())

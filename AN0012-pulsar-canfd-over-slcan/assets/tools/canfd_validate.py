#!/usr/bin/env python3
"""Delivery check between two Pulsars over the SLCAN bridge (AN0012 Section 6.1).

Start the receiver on Pulsar B first, then the sender on Pulsar A:

    python canfd_validate.py rx <port> <seconds> [expected]
    python canfd_validate.py tx <port> <count> <rate>
    python canfd_validate.py selftest

Both ends open the channel with S6 (500 kbit/s) and Y2 (2 Mbit/s). tx sends
<count> FD frames with BRS, ID 123h, 64 bytes, at <rate> frames/s. Bytes 0-3
hold the big-endian sequence number n; byte 4 + k holds (n + k) mod 256.

tx counts the bridge's answers: a bare CR per accepted frame, BELL (07h) per
refused one. rx logs every frame for <seconds>, then reports missing,
duplicate and out-of-order sequence numbers and payload mismatches. rx exits 1
if any of those is non-zero, or if [expected] is given and the received count
differs; otherwise 0. selftest checks the payload builder and parser offline.

Requires pyserial. Copyright (c) 2026 Binho Inc. Released under the MIT license.
"""

import sys
import time

import serial


def payload(n: int) -> bytes:
    return n.to_bytes(4, "big") + bytes((n + k) & 0xFF for k in range(60))


def frame(n: int) -> bytes:
    return b"b123F" + payload(n).hex().upper().encode() + b"\r"


def parse(buf: bytes) -> tuple[list[int], int]:
    """Sequence numbers in arrival order, and the count of payload mismatches."""
    seen, bad = [], 0
    for line in buf.split(b"\r"):
        if line[:1] == b"b" and len(line) >= 5 + 128:
            data = bytes.fromhex(line[5:5 + 128].decode())
            n = int.from_bytes(data[:4], "big")
            seen.append(n)
            bad += data != payload(n)
    return seen, bad


def summarize(seen: list[int]) -> tuple[int, int, int]:
    """Missing, duplicate, out of order."""
    s = set(seen)
    missing = len(set(range(min(s), max(s) + 1)) - s) if s else 0
    out_of_order = sum(b < a for a, b in zip(seen, seen[1:]))
    return missing, len(seen) - len(s), out_of_order


def open_channel(port: str) -> serial.Serial:
    p = serial.Serial(port, 115200, timeout=0)
    for cmd in (b"C\r", b"S6\r", b"Y2\r", b"O\r"):
        p.write(cmd)
        time.sleep(0.1)
    p.read(65536)
    return p


def tx(p: serial.Serial, count: int, rate: float) -> int:
    buf, t0 = b"", time.perf_counter()
    for n in range(count):
        while time.perf_counter() < t0 + n / rate:  # ponytail: busy-wait pacing, jitter-free enough at <= 500/s
            pass
        p.write(frame(n))
        buf += p.read(65536)
    end = time.time() + 1.0
    while time.time() < end:
        buf += p.read(65536)
        time.sleep(0.01)
    accepted, refused = buf.count(b"\r"), buf.count(b"\x07")
    print(f"tx sent={count} rate={rate}/s elapsed={time.perf_counter() - t0:.2f}s "
          f"accepted={accepted} refused={refused}")
    return 0


def rx(p: serial.Serial, seconds: float, expected: int | None) -> int:
    buf, end = b"", time.time() + seconds
    while time.time() < end:
        buf += p.read(65536)
        time.sleep(0.005)
    seen, bad = parse(buf)
    missing, dup, ooo = summarize(seen)
    print(f"rx received={len(seen)} missing={missing} duplicate={dup} "
          f"out_of_order={ooo} payload_errors={bad}")
    ok = not (missing or dup or ooo or bad) and (expected is None or len(seen) == expected)
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


def selftest() -> int:
    good = frame(0) + frame(1) + frame(2)
    assert parse(good) == ([0, 1, 2], 0)
    assert payload(300)[:4] == b"\x00\x00\x01\x2c" and payload(300)[4] == 300 & 0xFF
    corrupt = frame(5)[:-3] + b"00\r"
    assert parse(corrupt) == ([5], 1)
    assert summarize([0, 2, 2, 1]) == (0, 1, 1)
    assert summarize([0, 3]) == (2, 0, 0)
    print("selftest ok")
    return 0


def main(argv: list[str]) -> int:
    if argv[1:2] == ["selftest"]:
        return selftest()
    if argv[1:2] not in (["tx"], ["rx"]) or len(argv) < (5 if argv[1] == "tx" else 4):
        print(__doc__)
        return 2
    p = open_channel(argv[2])
    try:
        if argv[1] == "tx":
            return tx(p, int(argv[3]), float(argv[4]))
        return rx(p, float(argv[3]), int(argv[4]) if len(argv) > 4 else None)
    finally:
        p.write(b"C\r")


if __name__ == "__main__":
    sys.exit(main(sys.argv))

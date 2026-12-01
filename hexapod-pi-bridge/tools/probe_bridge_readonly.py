#!/usr/bin/env python3
"""Bench-only mutual-TLS probe; sends HELLO and read-only Pico commands only."""

import argparse
import binascii
import ipaddress
import json
import math
import os
import socket
import ssl
import statistics
import struct
import time


PROTOCOL_VERSION = 4
ACK = 0x11


def encode_frame(sequence: int, command: int, payload: bytes = b"") -> bytes:
    body = bytes((3 + len(payload),)) + struct.pack("<HB", sequence, command) + payload
    return b"\x7e" + body + struct.pack("<H", binascii.crc_hqx(body, 0xffff)) + b"\x7f"


def recv_exact(peer: ssl.SSLSocket, count: int) -> bytes:
    result = bytearray()
    while len(result) < count:
        chunk = peer.recv(count - len(result))
        if not chunk:
            raise RuntimeError("bridge closed before a complete response")
        result.extend(chunk)
    return bytes(result)


def receive_frame(peer: ssl.SSLSocket, sequence: int) -> bytes:
    start, length = recv_exact(peer, 2)
    if start != 0x7e or length < 3:
        raise RuntimeError("invalid response header")
    rest = recv_exact(peer, length + 3)
    if rest[-1] != 0x7f:
        raise RuntimeError("invalid response terminator")
    received_crc = struct.unpack("<H", rest[length:length + 2])[0]
    if binascii.crc_hqx(bytes((length,)) + rest[:length], 0xffff) != received_crc:
        raise RuntimeError("response CRC mismatch")
    received_sequence, command = struct.unpack("<HB", rest[:3])
    if received_sequence != sequence or command != ACK:
        raise RuntimeError(f"request {sequence}: unexpected response {received_sequence}/{command:#x}")
    return rest[3:length]


def request(peer: ssl.SSLSocket, sequence: int, command: int,
            timestamp_offset_ms: int, payload: bytes = b"") -> tuple[bytes, float]:
    frame = encode_frame(sequence, command, payload)
    sent = time.monotonic()
    peer.sendall(struct.pack("<HQ", len(frame), time.time_ns() // 1_000_000
                             + timestamp_offset_ms) + frame)
    response = receive_frame(peer, sequence)
    return response, (time.monotonic() - sent) * 1000.0


def checked_outputs(peer: ssl.SSLSocket, sequence: int, timestamp_offset_ms: int) -> float:
    enabled, rtt_ms = request(peer, sequence, 0x16, timestamp_offset_ms)
    if len(enabled) != 18 or any(enabled):
        raise RuntimeError(f"servo outputs are not all disabled: {list(enabled)}")
    return rtt_ms


def percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, math.ceil(len(ordered) * fraction) - 1)]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="Pi numeric IPv4 address to connect to")
    parser.add_argument("--tls-name", help="Pi DNS name in the certificate SAN; defaults to --host")
    parser.add_argument("--port", type=int, default=9872)
    parser.add_argument("--ca", required=True)
    parser.add_argument("--cert", required=True)
    parser.add_argument("--key", required=True)
    parser.add_argument("--samples", type=int, default=30)
    parser.add_argument("--period-ms", type=int, default=50)
    parser.add_argument("--timestamp-offset-ms", type=int, default=0,
                        help="bench-only measured Pi-minus-host clock offset; production must synchronise clocks")
    parser.add_argument("--expect-rail-off-max-v", type=float, default=0.5)
    args = parser.parse_args()
    ipaddress.IPv4Address(args.host)
    if not 1 <= args.port <= 65535 or not 1 <= args.samples <= 1000 or not 0 <= args.period_ms <= 1000:
        parser.error("port, sample count, or period outside safe bounds")
    if abs(args.timestamp_offset_ms) > 2000:
        parser.error("bench clock offset exceeds 2 seconds; synchronise the clocks")
    if not math.isfinite(args.expect_rail_off_max_v) or args.expect_rail_off_max_v <= 0:
        parser.error("invalid rail-off voltage bound")
    if os.stat(args.key).st_mode & 0o077:
        parser.error("client private key must be owner-only")

    context = ssl.create_default_context(cafile=args.ca)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(args.cert, args.key)
    with socket.create_connection((args.host, args.port), timeout=2.0) as sock:
        with context.wrap_socket(sock, server_hostname=args.tls_name or args.host) as peer:
            peer.settimeout(1.0)
            hello, hello_ms = request(peer, 1, 0x10, args.timestamp_offset_ms,
                                      bytes((PROTOCOL_VERSION, 0)))
            if len(hello) not in (3, 4) or hello[:3] != bytes((PROTOCOL_VERSION, 0, 1)):
                raise RuntimeError(f"unexpected Pico HELLO ACK: {hello.hex()}")
            rtts = [hello_ms, checked_outputs(peer, 2, args.timestamp_offset_ms)]
            contact_patterns = set()
            max_voltage = 0.0
            max_current = 0.0
            for index in range(args.samples):
                started = time.monotonic()
                state, rtt_ms = request(peer, index + 3, 0x14, args.timestamp_offset_ms)
                if len(state) != 86:
                    raise RuntimeError(f"unexpected state length {len(state)}")
                joints = struct.unpack("<18f", state[:72])
                contacts = state[72:78]
                voltage, current = struct.unpack("<ff", state[78:86])
                if not all(math.isfinite(value) for value in (*joints, voltage, current)):
                    raise RuntimeError("non-finite Pico state")
                if voltage > args.expect_rail_off_max_v:
                    raise RuntimeError(f"servo rail unexpectedly powered: {voltage:.3f} V")
                contact_patterns.add(contacts.hex())
                max_voltage = max(max_voltage, voltage)
                max_current = max(max_current, abs(current))
                rtts.append(rtt_ms)
                remaining = args.period_ms / 1000.0 - (time.monotonic() - started)
                if remaining > 0:
                    time.sleep(remaining)
            rtts.append(checked_outputs(peer, args.samples + 3, args.timestamp_offset_ms))
            print(json.dumps({
                "status": "read_only_pass", "tls": peer.version(),
                "target_ip": args.host, "verified_tls_name": args.tls_name or args.host,
                "bench_timestamp_offset_ms": args.timestamp_offset_ms,
                "pico_protocol": hello[0], "state_samples": args.samples,
                "servo_outputs_disabled": 18, "contact_patterns": sorted(contact_patterns),
                "max_rail_voltage_v": max_voltage, "max_abs_current_a": max_current,
                "rtt_ms": {"p50": statistics.median(rtts), "p95": percentile(rtts, 0.95),
                           "p99": percentile(rtts, 0.99), "max": max(rtts)},
            }, sort_keys=True))


if __name__ == "__main__":
    main()

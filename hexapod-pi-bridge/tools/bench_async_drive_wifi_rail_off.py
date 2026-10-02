#!/usr/bin/env python3
"""Bench-only cross-host async target check; servo power must be disconnected."""
import argparse
import json
import math
from pathlib import Path
import socket
import ssl
import statistics
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hexapod-pi-bridge/tests"))
from test_async_readonly import async_frame, recv_async  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", required=True, help="Pi IPv4 address in the TLS certificate")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--certificate", type=Path, required=True)
    parser.add_argument("--key", type=Path, required=True)
    parser.add_argument("--clock-bound-us", type=int, required=True)
    parser.add_argument("--target-count", type=int, default=20)
    parser.add_argument("--confirm-servo-rail-disconnected", action="store_true")
    args = parser.parse_args()
    if not args.confirm_servo_rail_disconnected:
        parser.error("physical servo-rail disconnection must be confirmed")
    socket.inet_pton(socket.AF_INET, args.host)
    if not 1 <= args.port <= 65535 or not 1 <= args.target_count <= 100 or \
            not 1 <= args.clock_bound_us <= 50_000:
        parser.error("port, count or clock bound outside bench limits")

    context = ssl.create_default_context(cafile=str(args.certificate))
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.maximum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(args.certificate), str(args.key))
    created_ages_ms = []
    state_ages_ms = []
    epoch = int.from_bytes(__import__("os").urandom(8), "little") or 1
    with socket.create_connection((args.host, args.port), timeout=2) as plain:
        plain.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with context.wrap_socket(plain, server_hostname=args.host) as peer:
            peer.settimeout(0.5)
            peer.sendall(async_frame(6, epoch, 0))
            grant, payload = recv_async(peer)
            if grant[2] != 6 or grant[5] != epoch or payload != b"\x06":
                raise RuntimeError("Pi did not grant the rail-off drive session")
            state_header, state = recv_async(peer)
            if state_header[2] != 4 or len(state) != 86:
                raise RuntimeError("Pi did not provide a complete Pico state")
            angles = struct.unpack_from("<18f", state)
            voltage, current = struct.unpack_from("<ff", state, 78)
            if not all(math.isfinite(x) for x in (*angles, voltage, current)) or \
                    not 0 <= voltage < 0.5:
                raise RuntimeError("servo rail is powered or Pico state is invalid")
            state_age_us = time.time_ns() // 1000 - state_header[7]
            if not -args.clock_bound_us <= state_age_us < 100_000 - args.clock_bound_us:
                raise RuntimeError("initial state age is outside the conservative lease")
            state_ages_ms.append(state_age_us / 1000)
            next_send = time.monotonic()
            for sequence in range(1, args.target_count + 1):
                time.sleep(max(0, next_send - time.monotonic()))
                created_us = time.time_ns() // 1000
                # The payload is exactly the Pico's command echo, not a new pose.
                peer.sendall(async_frame(2, epoch, sequence, state[:72], 100_000,
                                         created_us))
                accepted = applied = False
                deadline = time.monotonic() + 0.25
                while time.monotonic() < deadline and not applied:
                    header, receipt = recv_async(peer)
                    if header[2] == 4:
                        age_us = time.time_ns() // 1000 - header[7]
                        state_ages_ms.append(age_us / 1000)
                        if not -args.clock_bound_us <= age_us < 100_000 - args.clock_bound_us:
                            raise RuntimeError("received state outside conservative lease")
                    elif header[2] == 3 and header[6] == sequence and receipt == b"\x01":
                        accepted = True
                    elif header[2] == 3 and header[6] == sequence and receipt == b"\x02":
                        applied = True
                        created_ages_ms.append((time.time_ns() // 1000 - created_us) / 1000)
                    else:
                        raise RuntimeError("unexpected ACK or message ordering")
                if not accepted or not applied:
                    raise RuntimeError("target lacked Pi acceptance or Pico-applied readback")
                next_send += 0.020
    print(json.dumps({"status": "rail_off_wifi_async_drive_pass", "target_count": args.target_count,
                      "target": "unchanged_command_echo", "servo_rail_voltage_v": voltage,
                      "clock_bound_us": args.clock_bound_us,
                      "applied_age_ms_p50": statistics.median(created_ages_ms),
                      "applied_age_ms_max": max(created_ages_ms),
                      "state_age_ms_p50": statistics.median(state_ages_ms),
                      "state_age_ms_max": max(state_ages_ms)}, sort_keys=True))


if __name__ == "__main__":
    main()

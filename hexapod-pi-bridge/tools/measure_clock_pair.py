#!/usr/bin/env python3
"""Bench-only host/Pi wall-clock offset bounds; no robot protocol or control."""
import argparse
import json
import socket
import statistics
import struct
import time


def receive_exact(peer, count):
    data = bytearray()
    while len(data) < count:
        chunk = peer.recv(count - len(data))
        if not chunk:
            raise RuntimeError("clock peer closed early")
        data.extend(chunk)
    return bytes(data)


def serve(address, port, samples):
    with socket.socket() as listener:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind((address, port))
        listener.listen(1)
        listener.settimeout(20)
        print(f"clock-bench-listening={address}:{port}", flush=True)
        with listener.accept()[0] as peer:
            peer.settimeout(2)
            peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            for _ in range(samples):
                if receive_exact(peer, 1) != b"\x01":
                    raise RuntimeError("invalid clock request")
                received_ns = time.time_ns()
                sent_ns = time.time_ns()
                peer.sendall(struct.pack("<QQ", received_ns, sent_ns))


def probe(address, port, samples, period_ms):
    estimates = []
    with socket.create_connection((address, port), timeout=2) as peer:
        peer.settimeout(2)
        peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        for _ in range(samples):
            start = time.monotonic()
            client_send_ns = time.time_ns()
            peer.sendall(b"\x01")
            pi_receive_ns, pi_send_ns = struct.unpack("<QQ", receive_exact(peer, 16))
            client_receive_ns = time.time_ns()
            lower = pi_send_ns - client_receive_ns
            upper = pi_receive_ns - client_send_ns
            if lower > upper:
                raise RuntimeError("clock step or impossible network timing")
            estimates.append((lower, upper, client_receive_ns - client_send_ns))
            time.sleep(max(0, period_ms / 1000 - (time.monotonic() - start)))
    best = min(estimates, key=lambda value: value[1] - value[0])
    print(json.dumps({
        "status": "bench_clock_bounds_only",
        "samples": samples,
        "pi_minus_host_best_lower_ms": best[0] / 1e6,
        "pi_minus_host_best_upper_ms": best[1] / 1e6,
        "best_interval_width_ms": (best[1] - best[0]) / 1e6,
        "median_interval_midpoint_ms": statistics.median(
            (lower + upper) / 2e6 for lower, upper, _ in estimates),
        "rtt_ms_p50": statistics.median(rtt / 1e6 for _, _, rtt in estimates),
        "rtt_ms_max": max(rtt for _, _, rtt in estimates) / 1e6,
    }, sort_keys=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--serve", action="store_true")
    mode.add_argument("--probe", action="store_true")
    parser.add_argument("--host", required=True, help="explicit Pi IPv4; bind IP in serve mode")
    parser.add_argument("--port", type=int, default=19873)
    parser.add_argument("--samples", type=int, default=50)
    parser.add_argument("--period-ms", type=int, default=20)
    args = parser.parse_args()
    socket.inet_pton(socket.AF_INET, args.host)
    if not 1 <= args.port <= 65535 or not 1 <= args.samples <= 100 or \
            not 0 <= args.period_ms <= 1000:
        parser.error("port, samples or period outside bench bounds")
    if args.serve:
        serve(args.host, args.port, args.samples)
    else:
        probe(args.host, args.port, args.samples, args.period_ms)


if __name__ == "__main__":
    main()

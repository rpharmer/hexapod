#!/usr/bin/env python3
"""Bench-only host/Pi wall-clock offset bounds; no robot protocol or control."""
import argparse
import json
import socket
import statistics
import struct
import sys
import time


def filetime_to_unix_ns(ticks):
    return (ticks - 116444736000000000) * 100


def precise_wall_clock():
    # Python <=3.12 uses a coarse Windows wall clock (typically 15.625 ms).
    # Fast round trips can have identical endpoints and appear impossible.
    if sys.platform == "win32":
        import ctypes
        kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        read = kernel.GetSystemTimePreciseAsFileTime
        read.argtypes = [ctypes.POINTER(ctypes.c_uint64)]
        read.restype = None

        def clock():
            value = ctypes.c_uint64()
            read(ctypes.byref(value))
            return filetime_to_unix_ns(value.value)
        return clock, "GetSystemTimePreciseAsFileTime"
    return time.time_ns, time.get_clock_info("time").implementation


wall_ns, WALL_CLOCK = precise_wall_clock()


def offset_interval(client_send_ns, pi_receive_ns, pi_send_ns, client_receive_ns):
    if client_receive_ns < client_send_ns or pi_send_ns < pi_receive_ns:
        raise RuntimeError("wall clock moved backwards during clock query")
    lower = pi_send_ns - client_receive_ns
    upper = pi_receive_ns - client_send_ns
    if lower > upper:
        raise RuntimeError("clock step or impossible network timing")
    return lower, upper, client_receive_ns - client_send_ns


def summarize(estimates):
    best = min(estimates, key=lambda value: value[1] - value[0])
    common_lower = max(lower for lower, _, _ in estimates)
    common_upper = min(upper for _, upper, _ in estimates)
    return {
        "status": "bench_clock_bounds_only",
        "samples": len(estimates),
        "wall_clock": WALL_CLOCK,
        "pi_minus_host_best_lower_ms": best[0] / 1e6,
        "pi_minus_host_best_upper_ms": best[1] / 1e6,
        "best_interval_width_ms": (best[1] - best[0]) / 1e6,
        "pi_minus_host_observed_envelope_lower_ms": min(lower for lower, _, _ in estimates) / 1e6,
        "pi_minus_host_observed_envelope_upper_ms": max(upper for _, upper, _ in estimates) / 1e6,
        "all_samples_consistent_with_constant_offset": common_lower <= common_upper,
        "pi_minus_host_common_lower_ms": common_lower / 1e6 if common_lower <= common_upper else None,
        "pi_minus_host_common_upper_ms": common_upper / 1e6 if common_lower <= common_upper else None,
        "median_interval_midpoint_ms": statistics.median(
            (lower + upper) / 2e6 for lower, upper, _ in estimates),
        "rtt_ms_p50": statistics.median(rtt / 1e6 for _, _, rtt in estimates),
        "rtt_ms_max": max(rtt for _, _, rtt in estimates) / 1e6,
        "qualifies_future_clock_drift_or_control": False,
    }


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
                received_ns = wall_ns()
                sent_ns = wall_ns()
                peer.sendall(struct.pack("<QQ", received_ns, sent_ns))


def probe(address, port, samples, period_ms):
    estimates = []
    with socket.create_connection((address, port), timeout=2) as peer:
        peer.settimeout(2)
        peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        for _ in range(samples):
            start = time.monotonic()
            client_send_ns = wall_ns()
            peer.sendall(b"\x01")
            pi_receive_ns, pi_send_ns = struct.unpack("<QQ", receive_exact(peer, 16))
            client_receive_ns = wall_ns()
            estimates.append(offset_interval(client_send_ns, pi_receive_ns, pi_send_ns, client_receive_ns))
            time.sleep(max(0, period_ms / 1000 - (time.monotonic() - start)))
    print(json.dumps(summarize(estimates), sort_keys=True))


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

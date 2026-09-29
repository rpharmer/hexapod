#!/usr/bin/env python3
"""Send read-only reader JSONL snapshots over a separate mutual-TLS sensor link.

Input must be from a reader/replay on THIS host (shared monotonic clock).
No serial device, actuator connection, settings or estimator interface.
"""
import argparse
from pathlib import Path
import signal
import socket
import ssl
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hexapod-common/python"))
from imu_observation import (MAX_MESSAGE, VERSION, SourceCache, identifier, integer,
                             private_key, receive_message, send_message, strict_json, token)


def input_loop(stream, cache, failed):
    try:
        while True:
            line = stream.readline(MAX_MESSAGE + 1)
            if not line:
                cache.end()
                return
            if len(line) > MAX_MESSAGE or not line.endswith(b"\n"):
                raise ValueError("oversize/incomplete acquisition line")
            cache.accept(strict_json(line))
    except (ValueError, KeyError, TypeError, OSError, RecursionError):
        cache.end("invalid_source_record")
        failed.set()


def response_for(request, cache, sensor_id):
    if (set(request) != {"schema_version", "type", "request_id", "session_id"}
            or type(request["schema_version"]) is not int or request["schema_version"] != VERSION
            or request["type"] != "imu_observation_request"):
        raise ValueError("invalid sensor request")
    token(request["request_id"])
    token(request["session_id"])
    return {"schema_version": VERSION, "type": "imu_observation_response",
            "request_id": request["request_id"], "session_id": request["session_id"],
            "sensor_id": sensor_id, "snapshot": cache.snapshot()}


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--server-host", required=True, help="IPv4 address matching the TLS certificate IP SAN; no DNS or insecure fallback")
    parser.add_argument("--port", type=int, default=9874, help="separate sensor port, default 9874")
    parser.add_argument("--server-ca", required=True)
    parser.add_argument("--sensor-cert", required=True)
    parser.add_argument("--sensor-key", required=True)
    parser.add_argument("--sensor-id", default="imu", help="1..32 ASCII letters/digits/_.-")
    parser.add_argument("--reconnect-ms", type=int, default=1000, help="10..60000, default 1000")
    parser.add_argument("--timeout-ms", type=int, default=500, help="network/handshake deadline, 10..5000")
    args = parser.parse_args(argv)
    try:
        integer(args.port, 1, 65535)
        integer(args.reconnect_ms, 10, 60000)
        integer(args.timeout_ms, 10, 5000)
        identifier(args.sensor_id)
        private_key(args.sensor_key)
        socket.inet_pton(socket.AF_INET, args.server_host)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    return args


def run(args, stream, stopping):
    context = ssl.create_default_context(ssl.Purpose.SERVER_AUTH, cafile=args.server_ca)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(args.sensor_cert, args.sensor_key)
    cache, failed = SourceCache(), threading.Event()
    threading.Thread(target=input_loop, args=(stream, cache, failed), daemon=True,
                     name="imu-source-input").start()
    while not stopping.is_set() and not failed.is_set():
        try:
            with socket.create_connection((args.server_host, args.port), args.timeout_ms / 1000) as raw:
                with context.wrap_socket(raw, server_hostname=args.server_host) as peer:
                    print("IMU sensor TLS connected; observe-only", file=sys.stderr)
                    while not stopping.is_set() and not failed.is_set():
                        request = receive_message(peer, time.monotonic() + args.timeout_ms / 1000)
                        response = response_for(request, cache, args.sensor_id)
                        send_message(peer, response, time.monotonic() + args.timeout_ms / 1000)
        except (OSError, EOFError, ValueError, KeyError, TypeError, RecursionError):
            if not stopping.is_set() and not failed.is_set():
                print("IMU sensor TLS unavailable/rejected; retrying without cached network records", file=sys.stderr)
                stopping.wait(args.reconnect_ms / 1000)
    if failed.is_set():
        print("IMU source rejected; no sensor data accepted for control", file=sys.stderr)
        return 1
    return 0


def main(argv=None):
    args = options(argv)
    if sys.stdin.isatty():
        raise SystemExit("Pipe acquisition JSONL from a same-host reader or replay; interactive input is not supported")
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    try:
        return run(args, sys.stdin.buffer, stopping)
    except (OSError, ValueError, ssl.SSLError):
        print("IMU TLS credentials/setup failed; nothing connected", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

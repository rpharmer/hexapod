#!/usr/bin/env python3
"""Off-robot observe-only IMU ingress, separate from hexapod-server control.

Mutual TLS plus an exact sensor-certificate pin. Display UDP is loopback only.
No sensor field is available to gait, safety, navigation or the control estimator.
An explicit optional shadow estimate stays inside this separate diagnostic process.
"""
import argparse
import hashlib
from pathlib import Path
import select
import signal
import socket
import ssl
import sys
import threading
import time
import uuid
import json
import os

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hexapod-pi-bridge/tools"))
sys.path.insert(0, str(ROOT / "hexapod-common/python"))
from imu_observation import (VERSION, NAMES, Observer, identifier, integer,
                             private_key, receive_message, send_message)
from imu_shadow import ImuShadowEstimator
from read_imu_linux import BoundedOutput


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--listen", default="127.0.0.1", help="IPv4 bind address; default loopback")
    parser.add_argument("--port", type=int, default=9874)
    parser.add_argument("--sensor-ca", required=True, help="CA for sensor client authentication")
    parser.add_argument("--sensor-cert", required=True, help="exact expected sensor leaf PEM (certificate pin)")
    parser.add_argument("--server-cert", required=True)
    parser.add_argument("--server-key", required=True)
    parser.add_argument("--sensor-id", default="imu")
    parser.add_argument("--visualiser-port", type=int, default=9870, help="loopback UDP only")
    parser.add_argument("--poll-ms", type=int, default=50, help="10..1000, default 50")
    parser.add_argument("--timeout-ms", type=int, default=500, help="complete response/handshake deadline, 10..5000")
    parser.add_argument("--stale-after-ms", type=int, default=200, help="host-receipt upper-age policy, 1..60000")
    parser.add_argument("--shadow-jsonl", action="store_true", help="experimental non-controlling gyro/gravity estimate to stdout; default off")
    parser.add_argument("--shadow-mounting-quaternion", type=float, nargs=4, metavar=("W", "X", "Y", "Z"),
                        help="explicit sensor-to-assumed-server-body unit quaternion; never marks mounting as verified")
    parser.add_argument("--shadow-tilt-tau-s", type=float, default=None, help="shadow-only gravity correction time constant, 0.01..60 s; default 0.5")
    args = parser.parse_args(argv)
    try:
        socket.inet_pton(socket.AF_INET, args.listen)
        for port in (args.port, args.visualiser_port):
            integer(port, 1, 65535)
        integer(args.poll_ms, 10, 1000)
        integer(args.timeout_ms, 10, 5000)
        integer(args.stale_after_ms, 1, 60000)
        identifier(args.sensor_id)
        private_key(args.server_key)
        if not args.shadow_jsonl and (args.shadow_mounting_quaternion is not None or args.shadow_tilt_tau_s is not None):
            raise ValueError("shadow settings require --shadow-jsonl")
        args.shadow_tilt_tau_s = 0.5 if args.shadow_tilt_tau_s is None else args.shadow_tilt_tau_s
        ImuShadowEstimator(args.shadow_mounting_quaternion, args.shadow_tilt_tau_s)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    return args


class Display:
    def __init__(self, args):
        self.args = args
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.identity = uuid.uuid4().hex
        self.sequence = 0
        self.send_failures = 0
        self.shadow = ImuShadowEstimator(args.shadow_mounting_quaternion, args.shadow_tilt_tau_s) if args.shadow_jsonl else None
        self.shadow_output = None
        if self.shadow is not None:
            # Reuse the acquisition writer: bounded queue plus one bounded
            # in-flight record. A blocked stdout cannot stall sensor polling.
            os.set_blocking(sys.stdout.fileno(), False)
            self.shadow_output = BoundedOutput(sys.stdout.fileno(), 65536)

    def emit(self, packet):
        self.sequence += 1
        packet = {**packet, "observer_id": self.identity, "observer_sequence": self.sequence,
                  "observer_send_monotonic_ms": time.monotonic_ns() / 1e6,
                  "display_send_failures": self.send_failures}
        if self.shadow is not None:
            result = self.shadow.observe(packet, packet["observer_send_monotonic_ms"])
            if not result["estimate_available"]:
                self.shadow_output.discard_pending_epoch()
            result["observer_peer_authenticated_report"] = packet["peer_authenticated"]
            result["shadow_output"] = self.shadow_output.statistics()
            self.shadow_output.publish(result)
        wire = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
        if len(wire) > 8192:
            raise ValueError("display packet oversize")
        try:
            self.socket.sendto(wire, ("127.0.0.1", self.args.visualiser_port))
        except OSError:
            self.send_failures += 1

    def disconnected(self, state):
        packet = {"type": "imu_observation", "schema_version": VERSION, "sensor_id": self.args.sensor_id,
                  "transport_state": state, "peer_authenticated": False,
                  "qualified_for_control": False, "frame": "sensor_unmapped", "provenance": "none",
                  "source_stream_id": "none", "source_epoch": 0, "source_record_sequence": 0,
                  "source_record_gaps": 0, "round_trip_ms": 0, "fresh_mask": 0,
                  "source_reason": "transport_unavailable",
                  "age_basis": "host_receipt_plus_round_trip", "stale_after_ms": self.args.stale_after_ms}
        for name in NAMES:
            packet[f"imu_{name}_state"] = "disconnected"
            packet[f"imu_{name}_age_upper_ms"] = -1
        self.emit(packet)

    def failed(self):
        return self.shadow_output is not None and self.shadow_output.statistics()["error"] is not None

    def close(self):
        if self.shadow_output is not None:
            self.shadow_output.stop()
        self.socket.close()


def run(args, stopping):
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.verify_mode = ssl.CERT_REQUIRED
    context.load_verify_locations(args.sensor_ca)
    context.load_cert_chain(args.server_cert, args.server_key)
    expected_cert = ssl.PEM_cert_to_DER_cert(Path(args.sensor_cert).read_text())
    expected_pin = hashlib.sha256(expected_cert).digest()
    display = Display(args)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((args.listen, args.port))
            listener.listen(1)
            print(f"IMU observer listening={args.listen}:{args.port}; display only, not control",
                  file=sys.stderr if args.shadow_jsonl else sys.stdout, flush=True)
            state = "listening"
            while not stopping.is_set():
                display.disconnected(state)
                if display.failed(): return 1
                if not select.select([listener], [], [], 0.25)[0]:
                    continue
                raw, _ = listener.accept()
                raw.settimeout(args.timeout_ms / 1000)
                try:
                    with raw:
                        with context.wrap_socket(raw, server_side=True) as peer:
                            if hashlib.sha256(peer.getpeercert(binary_form=True)).digest() != expected_pin:
                                raise ValueError("sensor certificate pin mismatch")
                            session = uuid.uuid4().hex
                            observer = Observer(args.sensor_id, args.stale_after_ms)
                            while not stopping.is_set():
                                request = {"schema_version": VERSION, "type": "imu_observation_request",
                                           "session_id": session, "request_id": uuid.uuid4().hex}
                                start = time.monotonic()
                                deadline = start + args.timeout_ms / 1000
                                send_message(peer, request, deadline)
                                response = receive_message(peer, deadline)
                                elapsed_ms = (time.monotonic() - start) * 1000
                                packet = observer.validate(request, response, elapsed_ms)
                                display.emit(packet)
                                if display.failed(): return 1
                                stopping.wait(args.poll_ms / 1000)
                    state = "disconnected"
                except (OSError, EOFError, ValueError, KeyError, TypeError, RecursionError):
                    # No values survive protocol/authentication/timeout failure.
                    state = "rejected"
                    display.disconnected(state)
    finally:
        try:
            display.disconnected("stopped")
        finally:
            display.close()
    return 0


def main(argv=None):
    args = options(argv)
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    try:
        return run(args, stopping)
    except (OSError, ValueError, ssl.SSLError):
        print("IMU observer credentials/bind/setup failed; no sensor ingress", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

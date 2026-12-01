#!/usr/bin/env python3
"""Software-only TLS and actual server/UDP telemetry checks; no GPIO or serial."""
import json
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import time
from test_tls_packet_endpoint import certificate


def port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def main():
    mode = sys.argv[4] if len(sys.argv) > 4 else "poll"
    with tempfile.TemporaryDirectory(prefix="hexapod-sonar-test-") as directory:
        root = Path(directory)
        cert, key = certificate(root, "trusted")
        wrong, _ = certificate(root, "wrong")
        subprocess.run([sys.argv[1], str(cert), str(key), str(wrong), str(port())], check=True, timeout=12)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.bind(("127.0.0.1", 0))
            udp.settimeout(.3)
            sonar_port = port()
            producer = subprocess.Popen([sys.argv[1], str(cert), str(key), str(wrong), str(sonar_port), "fixture"],
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            server = None
            try:
                assert producer.stdout.readline().strip() == "synthetic sonar ready"
                context = ssl.create_default_context(cafile=str(cert))
                rejected = False
                try:
                    with socket.create_connection(("127.0.0.1", sonar_port), timeout=1) as raw_peer:
                        with context.wrap_socket(raw_peer, server_hostname="127.0.0.1") as peer:
                            peer.sendall(bytes(16))
                            rejected = peer.recv(1) == b""
                except (ssl.SSLError, ConnectionError):
                    rejected = True
                assert rejected, "client without certificate was accepted"
                # Existing simulator mode has no hardware transport or GPIO opens.
                server = subprocess.Popen([sys.argv[2], "--config", sys.argv[3], "--console-only",
                    "--telemetry-enable", "--telemetry-port", str(udp.getsockname()[1]),
                    "--sonar-host", "127.0.0.1", "--sonar-port", str(sonar_port),
                    "--sonar-ca-file", str(cert), "--sonar-client-cert", str(cert), "--sonar-client-key", str(key),
                    "--sonar-mode", mode],
                    stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
                seen = set()
                last_sonar = None
                packet_count = 0
                until = time.monotonic() + 7
                while time.monotonic() < until:
                    try:
                        raw = udp.recv(65535)
                        try:
                            packet = json.loads(raw)
                        except json.JSONDecodeError as exc:
                            print("telemetry JSON context:", raw[max(0, exc.pos - 80):exc.pos + 100], file=sys.stderr)
                            raise
                    except socket.timeout:
                        continue
                    if "sonar_observation" not in packet:
                        continue
                    sonar = packet["sonar_observation"]
                    last_sonar = sonar
                    packet_count += 1
                    assert sonar["qualified_for_control"] is False and sonar["timing_qualified"] is False
                    assert sonar["frame"] == "sensor_unmapped"
                    seen.add(sonar["health"])
                    if sonar["health"] == "fresh_unqualified":
                        assert sonar["transport"] == ("push_stream" if mode == "stream" else "poll")
                        if mode == "stream":
                            assert sonar["request_round_trip_us"] is None
                            assert 0 <= sonar["freshness_fence_age_us"] <= 300000
                        assert .176 < sonar["beam_distance_m"] < .177
                        assert 0 <= sonar["age_upper_us"] <= 300000
                    else:
                        assert sonar["beam_distance_m"] is None and sonar["pulse_ns"] is None
                    if {"fresh_unqualified", "fault", "disconnected"} <= seen:
                        break
                assert {"fresh_unqualified", "fault", "disconnected"} <= seen, (seen, last_sonar, packet_count, server.poll(), producer.poll())
                assert producer.wait(timeout=2) == 0
                print("actual simulated server sonar UDP telemetry checks passed")
            finally:
                for child in (server, producer):
                    if child and child.poll() is None:
                        child.terminate()
                        try:
                            child.wait(timeout=4)
                        except subprocess.TimeoutExpired:
                            child.kill()
                            child.wait(timeout=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""PTY -> native reader -> mutual TLS -> actual sim server -> UDP, no hardware.

This tests the latest-cache observation path, NOT lossless event delivery to
fusion. Fault phases are retained and scored as faults, never hidden by fitting.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import pty
import select
import socket
import subprocess
import sys
import tempfile
import threading
import time
from test_tls_packet_endpoint import certificate

ROOT = Path(__file__).parents[2]
sys.path.insert(0, str(ROOT / "hexapod-pi-bridge/tools"))
from analyze_yahboom_rate_trial import raw_capture, statistics
from analyze_yahboom_receipt_profile import read_profile, assess
sys.path.insert(0, str(ROOT / "hexapod-pi-bridge/tests"))
from test_yahboom_rate_trial import FRAMES


def stop(child):
    if child is not None and child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=2)


def run(producer_bin, server_bin, config, profile_file, evidence=None):
    profile_data, profile = read_profile(profile_file)
    if evidence:
        evidence.mkdir(mode=0o700, parents=False, exist_ok=False)
    with tempfile.TemporaryDirectory(prefix="imu-100hz-local-") as directory:
        root = Path(directory)
        output = evidence or root
        raw_file = output / "imu-native-raw.jsonl"
        cert, key = certificate(root, "synthetic-only")
        master, slave = pty.openpty()
        os.set_blocking(master, False)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        producer = server = None
        loads = []
        halt = threading.Event()
        errors = []
        origin = time.monotonic()
        proxy_listener = socket.socket()
        proxy_listener.bind(("127.0.0.1", 0))
        proxy_listener.listen(1)
        proxy_listener.settimeout(.1)
        proxy_metrics = {"peak_buffer_bytes": 0, "pause_buffered_bytes": 0, "pause_seen": False, "connection_reset_seen": False}
        sent_cycles = 0
        master_received = bytearray()
        telemetry = {"packets": 0, "fresh": 0, "stale_during_gap": 0, "raw_stale_quaternion_fresh": 0,
                     "recovered_raw": 0, "disconnected": 0, "raw_sequence_skips": 0, "max_fresh_age_us": 0,
                     "fresh_channels_over_50ms": 0, "stale_during_network_pause": 0, "by_phase": {}}
        phase_seen = set()
        previous_raw = 0

        def write_fixture(body):
            remaining = memoryview(body)
            while remaining and not halt.is_set():
                if not select.select([], [master], [], .01)[1]:
                    continue
                try:
                    count = os.write(master, remaining)
                except BlockingIOError:
                    continue
                if count <= 0:
                    raise OSError("fixture PTY write made no progress")
                remaining = remaining[count:]

        def proxy():
            # Encrypted loopback proxy; does not terminate TLS or forge records.
            # At most 64 KiB per direction; pressure back-propagates to sockets.
            peers = []
            try:
                while not halt.is_set():
                    try:
                        downstream, _ = proxy_listener.accept()
                        break
                    except socket.timeout:
                        continue
                else:
                    return
                upstream = socket.create_connection(("127.0.0.1", port), timeout=1)
                peers = [downstream, upstream]
                for peer in peers:
                    peer.setblocking(False)
                pending = {downstream: bytearray(), upstream: bytearray()}
                while not halt.is_set():
                    elapsed = time.monotonic() - origin
                    paused = .8 <= elapsed < 1.1
                    proxy_metrics["pause_seen"] |= paused
                    readable = [peer for peer in peers if len(pending[peers[1 - peers.index(peer)]]) < 65536]
                    writable = [peer for peer in peers if pending[peer] and not (peer is downstream and paused)]
                    ready, writes, _ = select.select(readable, writable, [], .003)
                    for peer in ready:
                        destination = peers[1 - peers.index(peer)]
                        try:
                            body = peer.recv(min(4096, 65536 - len(pending[destination])))
                        except BlockingIOError:
                            continue
                        except ConnectionResetError:
                            proxy_metrics["connection_reset_seen"] = True
                            return # Transport closure, not a parser/program error.
                        if not body:
                            return
                        pending[destination].extend(body)
                        proxy_metrics["peak_buffer_bytes"] = max(proxy_metrics["peak_buffer_bytes"], len(pending[destination]))
                        if paused and destination is downstream:
                            proxy_metrics["pause_buffered_bytes"] += len(body)
                    for peer in writes:
                        try:
                            count = peer.send(pending[peer])
                        except BlockingIOError:
                            continue
                        except ConnectionResetError:
                            proxy_metrics["connection_reset_seen"] = True
                            return
                        if not count:
                            return
                        del pending[peer][:count]
            except OSError as error:
                if not halt.is_set():
                    errors.append("TLS proxy: " + str(error))
            finally:
                for peer in peers:
                    peer.close()

        def feed():
            nonlocal sent_cycles
            next_send = origin
            while not halt.is_set():
                clock = time.monotonic()
                if clock < next_send:
                    halt.wait(min(.002, next_send - clock))
                    continue
                elapsed = clock - origin
                period, batch = (.06, 6) if 2 <= elapsed < 3 else (.01, 1)
                next_send += period
                if next_send < clock - period:
                    next_send = clock + period # No invented catch-up/acquisition stamps.
                if 3 <= elapsed < 3.4:
                    continue
                frames = FRAMES[1:] if 6 <= elapsed < 6.6 else FRAMES
                body = b"".join(frames) * batch
                if 3.4 <= elapsed < 5 and sent_cycles % 10 == 0:
                    body = body[:22] + bytes((body[22] ^ 1,)) + body[23:]
                try:
                    # Split occasional headers while preserving all original bytes.
                    if sent_cycles % 11 == 0:
                        write_fixture(body[:3])
                        halt.wait(.001)
                        write_fixture(body[3:])
                    else:
                        write_fixture(body)
                    sent_cycles += batch
                except OSError as error:
                    if not halt.is_set():
                        errors.append(str(error))
                    return

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp, open(root / "producer.log", "w+") as producer_log, open(root / "server.log", "w+") as server_log:
            udp.bind(("127.0.0.1", 0))
            udp.settimeout(.1)
            worker = None
            proxy_worker = None
            try:
                producer = subprocess.Popen([producer_bin, "--serve", "--confirm-imu-reviewed", "--test-pty",
                    "--serial-device", os.ttyname(slave), "--listen", "127.0.0.1", "--port", str(port),
                    "--ca-file", str(cert), "--server-cert", str(cert), "--server-key", str(key),
                    "--duration-s", "9", "--capture-file", str(raw_file)], stdout=producer_log, stderr=producer_log)
                # The fixture config explicitly selects the in-memory simulator.
                assert 'Runtime.Mode = "sim"' in Path(config).read_text()
                # Readiness without claiming a TLS handshake: /proc socket
                # ownership is not used. Wait until producer raw header exists.
                deadline = time.monotonic() + 2
                while not raw_file.exists():
                    assert producer.poll() is None and time.monotonic() < deadline, "producer startup failed"
                    time.sleep(.005)
                origin = time.monotonic()
                proxy_worker = threading.Thread(target=proxy, daemon=True)
                proxy_worker.start()
                worker = threading.Thread(target=feed, daemon=True)
                worker.start()
                server = subprocess.Popen([server_bin, "--config", config, "--console-only", "--telemetry-enable",
                    "--telemetry-port", str(udp.getsockname()[1]), "--body-imu-host", "127.0.0.1", "--body-imu-port", str(proxy_listener.getsockname()[1]),
                    "--body-imu-ca-file", str(cert), "--body-imu-client-cert", str(cert), "--body-imu-client-key", str(key)],
                    cwd=root, stdout=server_log, stderr=server_log)
                until = origin + 12
                while time.monotonic() < until:
                    elapsed = time.monotonic() - origin
                    if elapsed >= 4.8 and not loads:
                        for _ in range(2):
                            loads.append(subprocess.Popen([sys.executable, "-c",
                                "import time; end=time.monotonic()+2.3\nwhile time.monotonic()<end: sum(i*i for i in range(2000))"],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
                    try:
                        packet = json.loads(udp.recv(65535))
                    except socket.timeout:
                        assert server.poll() is None, "server exited"
                        continue
                    telemetry["packets"] += 1
                    assert "body_imu_shadow" not in packet and "flow_velocity_aid" not in packet, "observation acquired estimator authority"
                    observation = packet.get("body_imu_observation")
                    if not observation:
                        continue
                    assert observation["qualified_for_control"] is False and observation["timing_qualified"] is False
                    channels = observation["channels"]
                    phase = "network_delay" if .8 <= elapsed < 1.3 else "nominal" if elapsed < 2 else "burst" if elapsed < 3 else "all_gap" if elapsed < 3.4 else "corrupt_recovery" if elapsed < 5 else "cpu_load" if elapsed < 6 else "raw_gap" if elapsed < 6.6 else "tail"
                    phase_metrics = telemetry["by_phase"].setdefault(phase, {"observations": 0, "fresh_channels": 0, "fresh_channels_over_50ms": 0, "max_fresh_age_us": 0})
                    phase_metrics["observations"] += 1
                    if observation["health"] == "fresh_unqualified":
                        assert observation["peer_authenticated"] and observation["provenance"] == "recorded"
                        telemetry["fresh"] += 1
                        for channel in channels:
                            if channel["fresh"]:
                                assert channel["age_upper_us"] <= 200000
                                telemetry["max_fresh_age_us"] = max(telemetry["max_fresh_age_us"], channel["age_upper_us"])
                                telemetry["fresh_channels_over_50ms"] += channel["age_upper_us"] > 50000
                                phase_metrics["fresh_channels"] += 1
                                phase_metrics["fresh_channels_over_50ms"] += channel["age_upper_us"] > 50000
                                phase_metrics["max_fresh_age_us"] = max(phase_metrics["max_fresh_age_us"], channel["age_upper_us"])
                        raw_sequence = channels[0]["sequence"]
                        if previous_raw and raw_sequence > previous_raw + 4:
                            telemetry["raw_sequence_skips"] += 1
                        previous_raw = raw_sequence
                    if 3.2 <= elapsed < 3.6 and not any(channel["fresh"] for channel in channels):
                        telemetry["stale_during_gap"] += 1
                    if .95 <= elapsed < 1.3 and not any(channel["fresh"] for channel in channels):
                        telemetry["stale_during_network_pause"] += 1
                    if 6.2 <= elapsed < 6.8 and not channels[0]["fresh"] and channels[1]["fresh"]:
                        telemetry["raw_stale_quaternion_fresh"] += 1
                    if 6.8 <= elapsed < 8 and channels[0]["fresh"]:
                        telemetry["recovered_raw"] += 1
                    if observation["health"] in ("stopped", "disconnected", "protocol_error"):
                        assert all(channel["values"] is None for channel in channels)
                        if observation["health"] == "disconnected":
                            telemetry["disconnected"] += 1
                            break
                    phase_seen.add(observation["health"])
                halt.set()
                worker.join(1)
                assert producer.wait(timeout=3) == 0, "producer failed"
                assert not errors, errors
                # Producer must remain receive-only, even while corruption/load
                # and missing channels are exercised.
                while select.select([master], [], [], 0)[0]:
                    master_received.extend(os.read(master, 4096))
                assert not master_received, "read-only producer wrote to serial"
                assert all(telemetry[key] > 0 for key in ("fresh", "stale_during_gap", "stale_during_network_pause", "raw_stale_quaternion_fresh", "recovered_raw", "disconnected", "raw_sequence_skips")), telemetry
                assert proxy_metrics["pause_buffered_bytes"] > 0 and proxy_metrics["peak_buffer_bytes"] <= 65536, proxy_metrics
                header, end, chunks, digest = raw_capture(raw_file)
                fixture_start = int(origin * 1e6) - header["start_monotonic_us"]
                nominal = statistics(chunks, fixture_start, fixture_start + 2000000)
                burst = statistics(chunks, fixture_start + 2000000, fixture_start + 3000000)
                nominal_profile, burst_profile = assess(profile, nominal), assess(profile, burst)
                assert nominal_profile["receipt_compatible"], nominal_profile
                assert not burst_profile["receipt_compatible"], "six-frame bursts unexpectedly satisfied profile"
                assert statistics(chunks, 0, end["elapsed_us"])["bad_frames"] > 0, "corruption phase was not captured"
                result = {"schema_version": 1, "scope": "local_synthetic_latest_cache_pipeline", "telemetry": telemetry, "network_proxy": proxy_metrics,
                          "nominal_wire": nominal_profile, "burst_wire": burst_profile, "sent_cycles": sent_cycles,
                          "profile_sha256": hashlib.sha256(profile_data).hexdigest(), "capture_sha256": digest,
                          "raw_retained": evidence is not None, "receiver_disconnects_on_source_end": True,
                          "lossless_fusion_delivery_proven": False, "control_authority": False, "native_qualified": False,
                          "timing_qualified": False, "physical_devices_opened": False}
                if evidence:
                    with os.fdopen(os.open(evidence / "pipeline-report.json", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as target:
                        json.dump(result, target, indent=2, allow_nan=False)
                        target.write("\n")
                print(json.dumps(result, allow_nan=False))
                return result
            finally:
                halt.set()
                if worker:
                    worker.join(1)
                if proxy_worker:
                    proxy_worker.join(1)
                stop(server)
                stop(producer)
                for child in loads:
                    stop(child)
                os.close(master)
                os.close(slave)
                proxy_listener.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("producer")
    parser.add_argument("server")
    parser.add_argument("config")
    parser.add_argument("profile", type=Path)
    parser.add_argument("--evidence-dir", type=Path)
    args = parser.parse_args()
    run(args.producer, args.server, args.config, args.profile, args.evidence_dir)

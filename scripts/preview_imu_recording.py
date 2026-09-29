#!/usr/bin/env python3
"""Local recorded IMU preview. No USB, robot server or command socket.

Temporary test-only TLS credentials and random loopback ports; stopped and
removed on exit. Capture is read-only. Linux/WSL shared-clock display only.
"""
import argparse
from contextlib import nullcontext
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT / "hexapod-pi-bridge/tools"
sys.path.insert(0, str(TOOLS))
sys.path.insert(0, str(ROOT / "hexapod-common/python"))
from yahboom_imu import analyze
from imu_observation import strict_json


def credentials(directory):
    """Disposable local-test CA and separate server/client leaves, never provisioned."""
    def run(*args, input=None):
        subprocess.run(["openssl", *map(str, args)], input=input, check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ca, ca_key = directory / "test-ca.pem", directory / "test-ca.key"
    run("req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "1", "-batch",
        "-subj", "/CN=Disposable recorded IMU preview CA", "-keyout", ca_key, "-out", ca,
        "-addext", "basicConstraints=critical,CA:TRUE", "-addext", "keyUsage=critical,keyCertSign,cRLSign")
    for name, usage in (("observer", "serverAuth"), ("sensor", "clientAuth")):
        key, csr, cert = (directory / (name + suffix) for suffix in (".key", ".csr", ".pem"))
        run("req", "-new", "-newkey", "rsa:2048", "-nodes", "-batch", "-subj",
            "/CN=Disposable recorded IMU " + name, "-keyout", key, "-out", csr)
        extensions = ("basicConstraints=critical,CA:FALSE\nkeyUsage=critical,digitalSignature,keyEncipherment\n"
                      "extendedKeyUsage=" + usage + "\nsubjectAltName=IP:127.0.0.1\n")
        run("x509", "-req", "-in", csr, "-CA", ca, "-CAkey", ca_key, "-CAcreateserial",
            "-days", "1", "-out", cert, "-extfile", "/dev/stdin", input=extensions.encode())
        key.chmod(0o600)
    ca_key.chmod(0o600)


def reserve(kind):
    sock = socket.socket(socket.AF_INET, kind)
    sock.bind(("127.0.0.1", 0))
    return sock


def stop(children):
    for child in reversed(children):
        if child.poll() is None:
            child.terminate()
    deadline = time.monotonic() + 2
    for child in reversed(children):
        try:
            child.wait(timeout=max(0.01, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, help="existing bench JSONL; never modified or sent as commands")
    parser.add_argument("--duration-s", type=float, default=30, help="bounded preview duration, 1..600; default 30")
    parser.add_argument("--no-window", action="store_true", help="transport-only host test; no graphical display")
    parser.add_argument("--render-dir", type=Path, help="optional existing empty QA directory; render actual received packet once")
    parser.add_argument("--shadow-output", type=Path, help="optional NEW JSONL file for non-controlling shadow estimates; never overwrites")
    args = parser.parse_args(argv)
    if not sys.platform.startswith("linux"):
        parser.error("Run on Linux/WSL, alongside the Linux visualiser")
    if not math.isfinite(args.duration_s) or not 1 <= args.duration_s <= 600:
        parser.error("duration must be 1..600 seconds")
    if not shutil.which("openssl"):
        parser.error("OpenSSL command-line tool is required for disposable test credentials")
    visualiser = ROOT / "hexapod-opengl-visualiser/build/hexapod-opengl-visualiser"
    renderer = visualiser.with_name("test_imu_panel")
    if not args.no_window and not os.access(visualiser, os.X_OK):
        parser.error("Build the visualiser first; this preview does not install or build dependencies")
    if args.render_dir and (not args.render_dir.is_dir() or any(args.render_dir.iterdir())
                            or not os.access(renderer, os.X_OK)):
        parser.error("render-dir must exist and be empty, and test_imu_panel must be built")
    if args.shadow_output is not None:
        args.shadow_output = args.shadow_output.resolve()
        if args.shadow_output.exists() or not args.shadow_output.parent.is_dir():
            parser.error("shadow-output must be a new file in an existing directory")
    # Check the ENTIRE capture and playback schedule before credentials/listeners/UI.
    capture = args.capture.resolve(strict=True)
    report = analyze(capture)
    previous = 0
    with capture.open(encoding="utf-8-sig") as stream:
        for line in stream:
            record = json.loads(line)
            if record["record"] in ("chunk", "end"):
                elapsed = record["elapsed_ns"]
                if type(elapsed) is not int or elapsed < previous:
                    raise ValueError("non-monotonic capture playback")
                previous = elapsed

    stopping = False
    def request_stop(_signal, _frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    children = []
    fresh_mask = 0
    recorded_packets = 0
    end_seen = False
    rendered = False
    status = 0
    with tempfile.TemporaryDirectory(prefix="hexapod-imu-preview-") as temp:
        directory = Path(temp)
        credentials(directory)
        with reserve(socket.SOCK_STREAM) as tls, reserve(socket.SOCK_DGRAM) as relay, \
                reserve(socket.SOCK_DGRAM) as ui_port_reservation, \
                (directory / "children.log").open("w+") as log, \
                (os.fdopen(os.open(args.shadow_output, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "wb")
                 if args.shadow_output is not None else nullcontext(log)) as observer_stdout:
            tls_port = tls.getsockname()[1]
            relay_port = relay.getsockname()[1]
            ui_port = ui_port_reservation.getsockname()[1]
            def launch(argv, **kwargs):
                child = subprocess.Popen(list(map(str, argv)), cwd=directory, stderr=log,
                                         **kwargs)
                children.append(child)
                return child
            try:
                tls.close()  # If another process wins the startup race, fail; never change its listener.
                observer = launch([sys.executable, ROOT / "hexapod-server/tools/observe_imu_server.py",
                                   "--listen", "127.0.0.1", "--port", tls_port,
                                   "--visualiser-port", relay_port, "--sensor-id", "recorded-preview",
                                   "--sensor-ca", directory / "test-ca.pem", "--sensor-cert", directory / "sensor.pem",
                                   "--server-cert", directory / "observer.pem", "--server-key", directory / "observer.key",
                                   *(["--shadow-jsonl"] if args.shadow_output is not None else [])],
                                  stdout=observer_stdout)
                # Observer publishes loopback status before any acquisition is started.
                if not select.select([relay], [], [], 3)[0] or observer.poll() is not None:
                    raise RuntimeError("local observer did not start")
                if not args.no_window:
                    ui_port_reservation.close()
                    viewer = launch([visualiser, "--udp-port", ui_port, "--observe-only", "--imu-panel"], stdout=log)
                else:
                    viewer = None
                sender = launch([sys.executable, TOOLS / "stream_imu_tls.py", "--server-host", "127.0.0.1",
                                 "--port", tls_port, "--sensor-id", "recorded-preview",
                                 "--server-ca", directory / "test-ca.pem", "--sensor-cert", directory / "sensor.pem",
                                 "--sensor-key", directory / "sensor.key"], stdin=subprocess.PIPE, stdout=log)
                replay = launch([sys.executable, TOOLS / "replay_imu_capture.py", capture], stdout=sender.stdin)
                sender.stdin.close()
                print("RECORDED IMU PREVIEW: no device access or robot commands. Close the window or Ctrl+C to stop.", flush=True)
                print("Capture SHA-256: " + report["capture_sha256"], flush=True)
                deadline = time.monotonic() + args.duration_s
                while not stopping and time.monotonic() < deadline:
                    if viewer and viewer.poll() is not None:
                        if viewer.returncode: raise RuntimeError("visualiser failed")
                        break
                    if observer.poll() is not None or sender.poll() is not None:
                        raise RuntimeError("observation transport stopped unexpectedly")
                    if replay.poll() not in (None, 0): raise RuntimeError("recording replay rejected")
                    if not select.select([relay], [], [], 0.05)[0]: continue
                    wire, _ = relay.recvfrom(8193)
                    packet = strict_json(wire)
                    if packet.get("provenance") == "recorded":
                        recorded_packets += 1
                        fresh_mask |= packet["fresh_mask"]
                        end_seen |= packet.get("source_reason") in ("recorded_end", "reader_eof")
                        if args.render_dir and not rendered and packet["fresh_mask"] == 15:
                            subprocess.run([renderer, "--render-dir", args.render_dir, "--packet-stdin"],
                                           input=wire, check=True, timeout=10, stderr=log)
                            rendered = True
                    if viewer:
                        relay.sendto(wire, ("127.0.0.1", ui_port))
                if not stopping and not recorded_packets:
                    raise RuntimeError("no recorded observations received")
                if args.render_dir and not stopping and not rendered:
                    raise RuntimeError("no all-channel recorded packet available for rendering")
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                print("Recorded preview failed: " + str(error), file=sys.stderr)
                log.flush(); log.seek(0)
                print(log.read(16384), file=sys.stderr)
                status = 1
            finally:
                stop(children)
    if hashlib.sha256(capture.read_bytes()).hexdigest() != report["capture_sha256"]:
        raise RuntimeError("capture changed during preview")
    print(json.dumps({"type": "recorded_preview_summary", "recorded_packets": recorded_packets,
                      "observed_fresh_mask": fresh_mask, "recorded_end_seen": end_seen,
                      "capture_unchanged": True, "qualified_for_control": False,
                      "shadow_output": str(args.shadow_output) if args.shadow_output is not None else None,
                      "status": "failed" if status else "stopped"}))
    return status


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as error:
        print("Recorded preview rejected: " + str(error), file=sys.stderr)
        raise SystemExit(1)

#!/usr/bin/env python3
"""Single-use Pi listener for the rail-disconnected cross-host drive bench."""
import argparse
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

from bench_async_drive_rail_off import rail_off_preflight, watchdog_latched


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True)
    parser.add_argument("--listen", required=True, help="Pi LAN IPv4; never a wildcard")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--certificate", type=Path, required=True)
    parser.add_argument("--key", type=Path, required=True)
    parser.add_argument("--clock-bound-us", type=int, required=True)
    parser.add_argument("--confirm-servo-rail-disconnected", action="store_true")
    args = parser.parse_args()
    if not args.confirm_servo_rail_disconnected:
        parser.error("physical servo-rail disconnection must be confirmed")
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use the explicit Pico /dev/serial/by-id device")
    socket.inet_pton(socket.AF_INET, args.listen)
    if args.listen == "0.0.0.0" or not 1 <= args.port <= 65535 or \
            not 1 <= args.clock_bound_us <= 50_000:
        parser.error("invalid address, port or clock bound")
    rail_off_preflight(args.serial_device)
    executable = Path(__file__).resolve().parents[1] / "build/hexapod-pi-bridge"
    if not executable.is_file():
        parser.error("build the Pi bridge in this staged tree first")
    with tempfile.TemporaryDirectory(prefix="wifi-rail-off-listener-") as temp:
        folder = Path(temp)
        token = folder / "rearm.token"
        token.write_bytes(b"REARM_ASYNC_V1\n")
        token.chmod(0o600)
        log_path = folder / "bridge.log"
        command = [str(executable), "--async-drive", "--allow-actuation",
                   "--rearm-file", str(token), "--clock-uncertainty-us",
                   str(args.clock_bound_us), "--serial-device", args.serial_device,
                   "--listen", args.listen, "--port", str(args.port),
                   "--client-ca", str(args.certificate),
                   "--bridge-cert", str(args.certificate),
                   "--bridge-key", str(args.key)]
        with log_path.open("w+") as log:
            process = subprocess.Popen(command, stdout=log, stderr=log)
            try:
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    log.flush()
                    log.seek(0)
                    if "mode=async-drive" in log.read():
                        break
                    if process.poll() is not None:
                        raise RuntimeError("bridge did not start")
                    time.sleep(0.02)
                else:
                    raise RuntimeError("bridge startup timed out")
                time.sleep(2.25)  # Existing USB owner must expire first.
                print(f"rail-off-wifi-listener-ready={args.listen}:{args.port}", flush=True)
                try:
                    process.wait(timeout=30)
                except subprocess.TimeoutExpired as error:
                    raise RuntimeError("one-use session did not finish") from error
                log.flush()
                log.seek(0)
                record = log.read()
                if process.returncode != 0 or token.exists() or \
                        "async-drive authenticated" not in record or \
                        "async-drive closed=" not in record:
                    raise RuntimeError(f"one-use session failed: {record[-1500:]}")
                time.sleep(2.1)
                if not watchdog_latched(args.serial_device):
                    raise RuntimeError("Pico watchdog did not latch after target stream")
                print("rail-off-wifi-listener=token-consumed,watchdog-latched", flush=True)
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=2)


if __name__ == "__main__":
    main()

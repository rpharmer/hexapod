#!/usr/bin/env python3
"""One-target Pi/Servo 2040 async bench with the servo rail disconnected."""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import termios
import time
import tty

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "hexapod-pi-bridge/tests"))
from test_async_drive import launch  # noqa: E402
from test_async_readonly import async_frame, recv_async  # noqa: E402
from test_bridge import certificate, client, frame, receive  # noqa: E402


def rail_off_preflight(device):
    result = subprocess.run(
        [sys.executable, str(Path(__file__).with_name("probe_pico_rail_off.py")),
         "--serial-device", device],
        check=True, text=True, capture_output=True, timeout=5)
    report = json.loads(result.stdout)
    if report["status"] != "rail_off_read_only_pass" or \
            report["outputs_disabled"] != 18 or report["capabilities"] & 4 != 4:
        raise RuntimeError("Pico is not rail-off, outputs-off and safe-boot capable")
    return report


def watchdog_latched(device):
    fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        os.write(fd, frame(9, 0x10, bytes((4, 0))))
        expected = frame(9, 0x12, bytes((0xA7,)))
        return receive(fd, len(expected), timeout=1) == expected
    finally:
        fcntl.ioctl(fd, termios.TIOCNXCL)
        os.close(fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True)
    parser.add_argument("--confirm-servo-rail-disconnected", action="store_true")
    parser.add_argument("--target-count", type=int, default=1,
                        help="1..100 identical targets at 20 ms spacing; default 1")
    args = parser.parse_args()
    if not args.confirm_servo_rail_disconnected:
        parser.error("explicit rail-disconnected confirmation is required")
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use the explicit Servo 2040 /dev/serial/by-id device")
    if not 1 <= args.target_count <= 100:
        parser.error("target count must be 1..100")
    preflight = rail_off_preflight(args.serial_device)
    executable = ROOT / "hexapod-pi-bridge/build/hexapod-pi-bridge"
    if not executable.is_file():
        parser.error("build the Pi bridge in this staged tree first")
    with tempfile.TemporaryDirectory(prefix="rail-off-async-drive-") as temp:
        folder = Path(temp)
        cert, key = certificate(folder, "bench", "openssl")
        token = folder / "rearm.token"
        token.write_bytes(b"REARM_ASYNC_V1\n")
        token.chmod(0o600)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        process = log = peer = None
        applied_at = None
        applied_ages_ms = []
        state_ages_ms = []
        try:
            process, log, _ = launch(str(executable), folder, port,
                                     args.serial_device, cert, key, token)
            peer = client(port, cert, key)
            epoch = 0xBEEFC001
            peer.sendall(async_frame(6, epoch, 0))
            grant, payload = recv_async(peer)
            if grant[2] != 6 or payload != b"\x06":
                raise RuntimeError("Pi did not grant the explicit drive session")
            state_header, state = recv_async(peer)
            if state_header[2] != 4 or len(state) != 86:
                raise RuntimeError("Pi did not supply a fresh Pico state")
            state_ages_ms.append((time.time_ns() // 1000 - state_header[7]) / 1000)
            angles = struct.unpack_from("<18f", state)
            voltage, current = struct.unpack_from("<ff", state, 78)
            if not all(math.isfinite(value) for value in (*angles, voltage, current)) or \
                    not 0 <= voltage < 0.5:
                raise RuntimeError("rail became powered or Pico state is invalid")
            # Send exactly the last commanded angles; no position step is
            # introduced even though the rail is physically disconnected.
            next_send = time.monotonic()
            for sequence in range(1, args.target_count + 1):
                time.sleep(max(0, next_send - time.monotonic()))
                created_us = time.time_ns() // 1000
                peer.sendall(async_frame(2, epoch, sequence, state[:72], 100_000,
                                         created_us))
                accepted = applied = False
                deadline = time.monotonic() + 0.2
                while time.monotonic() < deadline and not applied:
                    header, receipt = recv_async(peer)
                    if header[2] == 4:
                        state_ages_ms.append((time.time_ns() // 1000 - header[7]) / 1000)
                    elif header[2] == 3 and header[6] == sequence and receipt == b"\x01":
                        accepted = True
                    elif header[2] == 3 and header[6] == sequence and receipt == b"\x02":
                        applied = True
                        applied_at = time.monotonic()
                        applied_ages_ms.append((time.time_ns() // 1000 - created_us) / 1000)
                if not accepted or not applied:
                    raise RuntimeError("target lacked Pi acceptance or Pico-applied readback")
                next_send += 0.020
            process.wait(timeout=2)
            if process.returncode != 0 or token.exists():
                raise RuntimeError("one-use Pi session did not expire cleanly")
            time.sleep(max(0, applied_at + 0.4 - time.monotonic()))
            if not watchdog_latched(args.serial_device):
                raise RuntimeError("Pico did not enter the latched watchdog fault")
            print(json.dumps({"status": "rail_off_async_drive_pass",
                              "outputs_disabled_before": preflight["outputs_disabled"],
                              "rail_voltage_before_v": preflight["rail_voltage_v"],
                              "rail_voltage_at_target_v": voltage,
                              "target": "unchanged_command_echo",
                              "target_count": args.target_count,
                              "applied_age_ms_p50": statistics.median(applied_ages_ms),
                              "applied_age_ms_max": max(applied_ages_ms),
                              "state_age_ms_p50": statistics.median(state_ages_ms),
                              "state_age_ms_max": max(state_ages_ms),
                              "pi_accepted": True, "pico_applied": True,
                              "pico_watchdog_latched": True,
                              "operator_token_consumed": True}, sort_keys=True))
        finally:
            if peer is not None:
                peer.close()
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=2)
            if log is not None:
                log.close()


if __name__ == "__main__":
    main()

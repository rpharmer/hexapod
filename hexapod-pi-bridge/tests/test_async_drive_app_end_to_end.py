#!/usr/bin/env python3
"""Actual server runtime and Pi daemon over TLS, with a virtual USB Pico."""
import argparse
import os
from pathlib import Path
import pty
import select
import signal
import socket
import statistics
import struct
import subprocess
import sys
import tempfile
import time

from test_bridge import VERSION, certificate, frame, receive


def read_pico_request(master, timeout):
    if not select.select([master], [], [], timeout)[0]:
        return None
    start = receive(master, 2, timeout)
    assert start[0] == 0x7e
    packet = start + receive(master, start[1] + 3, timeout)
    assert packet[-1] == 0x7f
    length = start[1]
    sequence = struct.unpack_from("<H", packet, 2)[0]
    return sequence, packet[4], packet[5:2 + length]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bridge_exe")
    parser.add_argument("server_exe")
    parser.add_argument("openssl")
    parser.add_argument("--soak-seconds", type=float, default=0.0,
                        help="optional software-only sustained STAND stream, 0..60 s")
    parser.add_argument("--drop-pico-target-reply-after", type=int, default=0,
                        help="after N virtual-Pico targets, drop one reply and require fail-closed shutdown")
    args = parser.parse_args()
    if not 0 <= args.soak_seconds <= 60:
        parser.error("soak must be 0..60 seconds")
    if args.drop_pico_target_reply_after < 0:
        parser.error("drop target count must be non-negative")
    if args.soak_seconds and args.drop_pico_target_reply_after:
        parser.error("choose a duration soak or fault injection, not both")
    bridge_exe, server_exe, openssl = args.bridge_exe, args.server_exe, args.openssl
    bridge_exe = str(Path(bridge_exe).resolve())
    server_exe = str(Path(server_exe).resolve())
    server_dir = Path(server_exe).resolve().parents[1]
    assert (server_dir / "config.txt").is_file()
    with tempfile.TemporaryDirectory(prefix="async-app-e2e-") as temporary:
        folder = Path(temporary)
        cert, key = certificate(folder, "trusted", openssl)
        token = folder / "rearm.token"
        token.write_bytes(b"REARM_ASYNC_V1\n")
        token.chmod(0o600)
        master, slave = pty.openpty()
        device = os.ttyname(slave)
        os.close(slave)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reservation:
            reservation.bind(("127.0.0.1", 0))
            command_port = reservation.getsockname()[1]
        pi_log_path = folder / "pi.log"
        server_log_path = folder / "server.log"
        with pi_log_path.open("w+") as pi_log, server_log_path.open("w+") as server_log:
            pi = subprocess.Popen([
                bridge_exe, "--async-drive", "--allow-actuation", "--rearm-file", str(token),
                "--clock-uncertainty-us", "2000", "--serial-device", device,
                "--listen", "127.0.0.1", "--port", str(port),
                "--client-ca", str(cert), "--bridge-cert", str(cert),
                "--bridge-key", str(key)], stdout=pi_log, stderr=pi_log)
            server = None
            target_count = 0
            target_times = []
            read_count = 0
            enabled = False
            fault_triggered = False
            angles = bytes(72)
            try:
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    pi_log.flush()
                    pi_log.seek(0)
                    if "mode=async-drive" in pi_log.read():
                        break
                    assert pi.poll() is None
                    time.sleep(0.02)
                else:
                    raise AssertionError("Pi bridge did not start")
                time.sleep(2.25)
                server = subprocess.Popen([
                    server_exe, "--config", str(server_dir / "config.txt"),
                    "--console-only", "--command-enable", "--command-host", "127.0.0.1",
                    "--command-port", str(command_port),
                    "--hardware-link", "wifi-async", "--hardware-host", "127.0.0.1",
                    "--hardware-port", str(port), "--hardware-ca-file", str(cert),
                    "--hardware-client-cert", str(cert), "--hardware-client-key", str(key),
                    "--hardware-clock-bound-us", "2000", "--operator-arm-async"],
                    cwd=server_dir, stdout=server_log, stderr=server_log)
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as command_socket:
                    next_command = time.monotonic()
                    deadline = time.monotonic() + max(5, args.soak_seconds + 5)
                    sent_stop = False
                    sustained_at = None
                    while time.monotonic() < deadline and server.poll() is None and pi.poll() is None:
                        now = time.monotonic()
                        if now >= next_command and not sent_stop:
                            command_socket.sendto(
                                b'{"schema_version":1,"type":"motion.set","mode":"STAND",'
                                b'"gait":"TRIPOD","body_height_m":0.14,"speed_mps":0}',
                                ("127.0.0.1", command_port))
                            next_command = now + 0.05
                        if target_count >= 3 and sustained_at is None:
                            sustained_at = now
                        if sustained_at is not None and not sent_stop and \
                                not args.drop_pico_target_reply_after and \
                                now - sustained_at >= args.soak_seconds:
                            command_socket.sendto(
                                b'{"schema_version":1,"type":"motion.set","mode":"SAFE_IDLE"}',
                                ("127.0.0.1", command_port))
                            sent_stop = True
                        try:
                            request = read_pico_request(master, 0.02)
                        except OSError:
                            if pi.poll() is not None or not token.exists():
                                break
                            raise
                        if request is None:
                            continue
                        sequence, command, payload = request
                        if command == 0x10:  # HELLO with watchdog and safe boot
                            assert payload == bytes((VERSION, 6))
                            reply = bytes((VERSION, 0, 1, 6))
                        elif command == 0x16:  # Output-enable readback
                            reply = bytes([int(enabled)] * 18)
                        elif command == 0x14:  # Full state; angles are command echoes
                            read_count += 1
                            reply = angles + bytes([1] * 6) + struct.pack("<ff", 12.0, 1.0)
                        elif command == 0x13:  # Joint target
                            assert len(payload) == 72
                            target_count += 1
                            target_times.append(time.monotonic())
                            angles = payload
                            reply = b""
                            if args.drop_pico_target_reply_after and \
                                    target_count == args.drop_pico_target_reply_after:
                                fault_triggered = True
                                continue  # Target may apply; its USB ACK never arrives.
                        elif command == 0x15:  # First-target output enable
                            assert payload == bytes([1] * 18) and target_count > 0
                            enabled = True
                            reply = b""
                        else:
                            raise AssertionError(f"unexpected Pico command 0x{command:02x}")
                        os.write(master, frame(sequence, 0x11, reply))
                if args.drop_pico_target_reply_after:
                    assert fault_triggered, "fault injection was never reached"
                    deadline = time.monotonic() + 1
                    while time.monotonic() < deadline:
                        server_log.flush()
                        server_log.seek(0)
                        if "async-drive-server fault=" in server_log.read():
                            break
                        time.sleep(0.02)
                    else:
                        raise AssertionError("server did not fault after missing Pico ACK")
                server.send_signal(signal.SIGTERM)
                server.wait(timeout=3)
                assert server.returncode == 0, "full server did not shut down cleanly"
                pi.wait(timeout=3)
                assert pi.returncode == 0 and not token.exists(), \
                    "Pi did not consume and close the one-use session"
                pi_log.flush()
                pi_log.seek(0)
                pi_record = pi_log.read()
                if fault_triggered:
                    assert ("closed=async-work-or-target-deadline" in pi_record or
                            "closed=pico-timeout" in pi_record), \
                        "Pi did not close on the missing Pico reply or original target deadline"
                    assert target_count == args.drop_pico_target_reply_after, \
                        "a later target reached the virtual Pico after the dropped reply"
                    server_log.flush()
                    server_log.seek(0)
                    assert "safety_fault_transition fault=1" in server_log.read(), \
                        "server did not enter its latched safety fault"
                else:
                    assert "closed=tls-read" in pi_record, \
                        "SAFE_IDLE should close TLS before the Pi target watchdog deadline"
                assert target_count >= 2 and read_count >= 2 and enabled, \
                    ("no sustained full-runtime targets", target_count, read_count, enabled)
                if args.soak_seconds:
                    assert target_count >= args.soak_seconds * 20, \
                        ("target cadence fell below 20 Hz", target_count)
                gaps_ms = [(b - a) * 1000 for a, b in zip(target_times, target_times[1:])]
                print(f"Full async app: fault_triggered={int(fault_triggered)} state_reads={read_count} "
                      f"pico_applied_targets={target_count} one_use_session_closed=1 "
                      f"target_gap_ms_max={max(gaps_ms, default=0):.2f} "
                      f"target_gap_ms_p50={statistics.median(gaps_ms) if gaps_ms else 0:.2f}")
            except Exception:
                print(f"COUNTS target={target_count} read={read_count} enabled={enabled} "
                      f"pi_rc={pi.poll()} server_rc={server.poll() if server else None}",
                      file=sys.stderr)
                pi_log.flush()
                pi_log.seek(0)
                server_log.flush()
                server_log.seek(0)
                print("PI LOG:\n" + pi_log.read()[-3000:], file=sys.stderr)
                server_record = server_log.read()
                transitions = [line for line in server_record.splitlines()
                               if "safety_fault_transition" in line or
                               "mode_transition" in line or "async-drive-server fault=" in line]
                print("SERVER TRANSITIONS:\n" + "\n".join(transitions[:20]), file=sys.stderr)
                print("SERVER LOG TAIL:\n" + server_record[-2000:], file=sys.stderr)
                raise
            finally:
                if server is not None and server.poll() is None:
                    server.terminate()
                    server.wait(timeout=2)
                if pi.poll() is None:
                    pi.terminate()
                    pi.wait(timeout=2)
                os.close(master)


if __name__ == "__main__":
    main()

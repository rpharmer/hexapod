#!/usr/bin/env python3
"""Read-only Servo 2040 rail-off preflight: HELLO, output bits and full state."""
import argparse
import binascii
import fcntl
import json
import math
import os
from pathlib import Path
import select
import struct
import termios
import time
import tty


def packet(sequence, command, payload=b""):
    body = bytes((3 + len(payload),)) + struct.pack("<HB", sequence, command) + payload
    return b"\x7e" + body + struct.pack("<H", binascii.crc_hqx(body, 0xffff)) + b"\x7f"


def read_packet(fd, sequence, deadline):
    buffer = bytearray()
    while time.monotonic() < deadline:
        ready, _, _ = select.select([fd], [], [], max(0, deadline - time.monotonic()))
        if not ready:
            break
        chunk = os.read(fd, 512)
        if not chunk:
            continue
        buffer.extend(chunk)
        while buffer:
            start = buffer.find(0x7e)
            if start < 0:
                buffer.clear()
                break
            del buffer[:start]
            if len(buffer) < 2:
                break
            length = buffer[1]
            size = length + 5
            if length < 3 or length > 96:
                del buffer[0]
                continue
            if len(buffer) < size:
                break
            frame = bytes(buffer[:size])
            del buffer[:size]
            if frame[-1] != 0x7f or binascii.crc_hqx(frame[1:-3], 0xffff) != \
                    struct.unpack("<H", frame[-3:-1])[0]:
                raise RuntimeError("invalid Pico response frame")
            received_sequence, command = struct.unpack_from("<HB", frame, 2)
            if received_sequence != sequence or command != 0x11:
                raise RuntimeError("Pico rejected or mis-sequenced a read-only request")
            return frame[5:-3]
    raise TimeoutError("Pico read-only response deadline expired")


def request(fd, sequence, command, payload=b""):
    command_bytes = packet(sequence, command, payload)
    if os.write(fd, command_bytes) != len(command_bytes):
        raise RuntimeError("incomplete Pico read-only request")
    return read_packet(fd, sequence, time.monotonic() + 1.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True)
    parser.add_argument("--max-rail-v", type=float, default=0.5)
    parser.add_argument("--require-watchdog", action="store_true",
                        help="request both grants without targets; Pico may latch after 2 s until reset")
    bench_flags = parser.add_mutually_exclusive_group()
    bench_flags.add_argument("--require-bench", action="store_true",
                        help="also require isolated one-servo bench capability; no target is sent")
    bench_flags.add_argument("--require-neutral", action="store_true",
                        help="require zero-only sequential bench, watchdog and safe boot; no stage is sent")
    bench_flags.add_argument("--require-neutral-cues", action="store_true",
                        help="also read neutral LED shutdown-override contract; no stage or LED write is sent")
    args = parser.parse_args()
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use an explicit /dev/serial/by-id device")
    if not math.isfinite(args.max_rail_v) or args.max_rail_v <= 0:
        parser.error("invalid rail-voltage limit")
    fd = os.open(args.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        requested_capabilities = 134 if args.require_neutral or args.require_neutral_cues else (14 if args.require_bench else \
            (6 if args.require_watchdog else 0))
        hello = request(fd, 1, 0x10, bytes((4, requested_capabilities)))
        if len(hello) != 4 or hello[:3] != bytes((4, 0, 1)):
            raise RuntimeError("unexpected Pico protocol/version/status")
        if requested_capabilities and hello[3] & requested_capabilities != \
                requested_capabilities:
            raise RuntimeError("Pico did not grant requested safe-boot capabilities")
        outputs = request(fd, 2, 0x16)
        if len(outputs) != 18 or any(outputs):
            raise RuntimeError("servo outputs are not all disabled")
        state = request(fd, 3, 0x14)
        if len(state) != 86:
            raise RuntimeError("unexpected Pico full-state size")
        joint_echo = struct.unpack_from("<18f", state)
        voltage, current = struct.unpack_from("<ff", state, 78)
        if not all(math.isfinite(value) for value in (*joint_echo, voltage, current)):
            raise RuntimeError("non-finite Pico state")
        if not 0 <= voltage < args.max_rail_v:
            raise RuntimeError(f"servo rail is not disconnected: {voltage:.6f} V, "
                               f"{current:.6f} A; required 0 <= voltage < "
                               f"{args.max_rail_v:.6f} V")
        cue_info = {}
        if args.require_neutral_cues:
            if request(fd, 4, 0x1E) != b"\x01\x06\x01":
                raise RuntimeError("neutral cue firmware shutdown-red override unavailable")
            cue_info = {"neutral_cue_contract_version": 1, "neutral_shutdown_red_override": True}
        print(json.dumps({"status": "rail_off_read_only_pass", "protocol": hello[0],
                          "capabilities": hello[3], "outputs_disabled": 18,
                          "rail_voltage_v": voltage, "rail_current_a": current,
                          "joint_angles": "command_echo_not_measured", **cue_info}, sort_keys=True))
    finally:
        fcntl.ioctl(fd, termios.TIOCNXCL)
        os.close(fd)


if __name__ == "__main__":
    main()

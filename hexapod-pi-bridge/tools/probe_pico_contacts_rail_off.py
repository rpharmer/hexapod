#!/usr/bin/env python3
"""Read-only, rail-off Servo 2040 contact-switch census.

Never sends targets, arms outputs, or changes the relay. Requires the current
safe-boot firmware and a physically disconnected servo power rail. The six
sensor indices are reported without assuming the physical foot wiring order.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import struct
import termios
import time
import tty

from probe_pico_rail_off import request


def _finite(value, name):
    if not math.isfinite(value):
        raise RuntimeError(f"non-finite {name}")
    return value


class ReadOnlyContactProbe:
    def __init__(self, request_fn=request, max_rail_v=0.5):
        if not math.isfinite(max_rail_v) or not 0 < max_rail_v <= 0.5:
            raise ValueError("rail-off maximum must be in (0, 0.5] V")
        self.request_fn = request_fn
        self.max_rail_v = max_rail_v
        self.sequence = 0

    def ask(self, fd, command, payload=b""):
        self.sequence = (self.sequence % 65535) + 1
        return self.request_fn(fd, self.sequence, command, payload)

    def handshake(self, fd):
        hello = self.ask(fd, 0x10, b"\x04\x00")  # Version 4; no watchdog/drive request.
        if len(hello) != 4 or hello[:3] != b"\x04\x00\x01" or not hello[3] & 0x04:
            raise RuntimeError("safe-boot protocol capability missing")
        return hello[3]

    def snapshot(self, fd):
        outputs = self.ask(fd, 0x16)
        if len(outputs) != 18 or any(outputs):
            raise RuntimeError("servo outputs not all disabled")
        state = self.ask(fd, 0x14)
        if len(state) != 86:
            raise RuntimeError("unexpected full-state size")
        contacts = list(state[72:78])
        if any(value not in (0, 1) for value in contacts):
            raise RuntimeError("malformed contact bit")
        rail_v, current_a = struct.unpack_from("<ff", state, 78)
        _finite(rail_v, "rail voltage")
        _finite(current_a, "rail current")
        if not 0 <= rail_v < self.max_rail_v:
            raise RuntimeError("servo rail not verified off")
        analog = []
        for index in range(6):
            response = self.ask(fd, 0x07, bytes((index,)))
            if len(response) != 4:
                raise RuntimeError(f"sensor {index} response length invalid")
            value, = struct.unpack("<f", response)
            analog.append(_finite(value, f"sensor {index} voltage"))
        # Read outputs and rail again after the six sensor requests; do not
        # publish a snapshot if a safety state changed while it was collected.
        outputs_after = self.ask(fd, 0x16)
        state_after = self.ask(fd, 0x14)
        if len(outputs_after) != 18 or any(outputs_after) or len(state_after) != 86:
            raise RuntimeError("output or state changed during contact census")
        rail_after, = struct.unpack_from("<f", state_after, 78)
        if not math.isfinite(rail_after) or not 0 <= rail_after < self.max_rail_v:
            raise RuntimeError("rail changed during contact census")
        final_contacts = list(state_after[72:78])
        if any(value not in (0, 1) for value in final_contacts):
            raise RuntimeError("malformed final contact bit")
        coherent = final_contacts == contacts
        return {"contact_bits": final_contacts, "sensor_volts": analog,
                "contact_bits_before": contacts if not coherent else None,
                "coherent_contact_scan": coherent,
                "rail_voltage_v": rail_after, "rail_current_a": current_a,
                "firmware_contact_threshold_v": 1.0,
                "physical_foot_mapping_verified": False,
                "servo_outputs_disabled": 18}


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True,
                        help="explicit /dev/serial/by-id Servo 2040 path")
    parser.add_argument("--duration-s", type=float, default=20.0)
    parser.add_argument("--period-ms", type=int, default=200)
    parser.add_argument("--max-rail-v", type=float, default=0.5)
    args = parser.parse_args(argv)
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use an explicit /dev/serial/by-id device")
    if not math.isfinite(args.duration_s) or not 0 < args.duration_s <= 60:
        parser.error("duration-s must be in (0, 60]")
    if not 50 <= args.period_ms <= 5000:
        parser.error("period-ms must be in 50..5000")
    if not math.isfinite(args.max_rail_v) or not 0 < args.max_rail_v <= 0.5:
        parser.error("max-rail-v must be in (0, 0.5]")
    return args


def main(argv=None):
    args = options(argv)
    probe = ReadOnlyContactProbe(max_rail_v=args.max_rail_v)
    fd = os.open(args.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    exclusive = False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        capabilities = probe.handshake(fd)
        started = time.monotonic()
        deadline = started + args.duration_s
        next_poll = started
        samples = 0
        transitions = [0] * 6
        prior = None
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now < next_poll:
                time.sleep(min(next_poll - now, deadline - now))
                continue
            snapshot = probe.snapshot(fd)
            bits = snapshot["contact_bits"]
            if prior is not None and snapshot["coherent_contact_scan"]:
                transitions = [count + int(old != new)
                               for count, old, new in zip(transitions, prior, bits)]
            prior = bits if snapshot["coherent_contact_scan"] else None
            samples += 1
            print(json.dumps({"schema_version": 1, "record": "contact_sample",
                              "sample_sequence": samples, "receipt_monotonic_ns": time.monotonic_ns(),
                              "safe_boot_capability": bool(capabilities & 0x04),
                              "qualified_for_control": False, **snapshot}), flush=True)
            next_poll += args.period_ms / 1000.0
        print(json.dumps({"schema_version": 1, "record": "summary",
                          "samples": samples, "transitions_by_sensor_index": transitions,
                          "qualified_for_control": False}), flush=True)
        return 0
    finally:
        if exclusive:
            try:
                fcntl.ioctl(fd, termios.TIOCNXCL)
            except OSError:
                # A USB disconnect invalidates the old fd. Preserve the
                # original I/O error rather than masking it during cleanup.
                pass
        os.close(fd)


if __name__ == "__main__":
    raise SystemExit(main())

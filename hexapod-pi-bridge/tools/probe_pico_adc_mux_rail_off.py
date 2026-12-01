#!/usr/bin/env python3
"""Read-only, rail-off comparison of first and repeated Servo 2040 ADC reads.

Only HELLO, GET_SERVOS_ENABLED, GET_FULL_HARDWARE_STATE, GET_SENSOR and
GET_VOLTAGE are sent. This probe cannot energise the relay or servos.
"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import statistics
import struct
import termios
import time
import tty

from probe_pico_rail_off import request


class MuxProbe:
    def __init__(self, request_fn=request, max_rail_v=0.5):
        if not math.isfinite(max_rail_v) or not 0 < max_rail_v <= 0.5:
            raise ValueError("rail-off maximum must be in (0, 0.5] V")
        self.request_fn = request_fn
        self.max_rail_v = max_rail_v
        self.sequence = 0

    def ask(self, fd, command, payload=b""):
        self.sequence = (self.sequence % 65535) + 1
        return self.request_fn(fd, self.sequence, command, payload)

    def safe_state(self, fd):
        outputs = self.ask(fd, 0x16)
        if len(outputs) != 18 or any(outputs):
            raise RuntimeError("servo outputs are not all disabled")
        return self.full_state(fd)

    def full_state(self, fd):
        state = self.ask(fd, 0x14)
        if len(state) != 86:
            raise RuntimeError("unexpected full-state size")
        rail_v, current_a = struct.unpack_from("<ff", state, 78)
        if not math.isfinite(rail_v) or not 0 <= rail_v < self.max_rail_v:
            raise RuntimeError("servo rail is not verified off")
        if not math.isfinite(current_a):
            raise RuntimeError("non-finite current")
        return rail_v, list(state[72:78])

    def handshake(self, fd):
        hello = self.ask(fd, 0x10, b"\x04\x00")
        if len(hello) != 4 or hello[:3] != b"\x04\x00\x01" or not hello[3] & 0x04:
            raise RuntimeError("safe-boot protocol capability missing")

    def scalar(self, fd, command, payload=b""):
        response = self.ask(fd, command, payload)
        if len(response) != 4:
            raise RuntimeError("unexpected scalar response size")
        value, = struct.unpack("<f", response)
        if not math.isfinite(value):
            raise RuntimeError("non-finite ADC response")
        return value

    def cycle(self, fd, sensor_index=5, delay_s=0.0):
        self.safe_state(fd)
        sensor_v = self.scalar(fd, 0x07, bytes((sensor_index,)))
        if delay_s:
            time.sleep(delay_s)
        # The full-state packet itself scans sensors 0..5 and then voltage;
        # that sensor-5 -> voltage transition has only the firmware's 10 us
        # mux pause. Separate USB requests cannot reproduce that timing.
        scan_v, contacts = self.full_state(fd)
        first_v = self.scalar(fd, 0x06)
        second_v = self.scalar(fd, 0x06)
        third_v = self.scalar(fd, 0x06)
        self.safe_state(fd)
        return {"sensor_index": sensor_index, "sensor_v": sensor_v,
                "full_state_voltage_v": scan_v, "contact_bits": contacts,
                "delay_ms": delay_s * 1000,
                "voltage_v": [first_v, second_v, third_v],
                "first_minus_third_v": first_v - third_v,
                "scan_minus_third_v": scan_v - third_v}


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True)
    parser.add_argument("--cycles", type=int, default=20)
    parser.add_argument("--period-ms", type=int, default=100)
    parser.add_argument("--sensor-index", type=int, default=5)
    parser.add_argument("--summary-only", action="store_true")
    args = parser.parse_args(argv)
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use an explicit /dev/serial/by-id device")
    if not 1 <= args.cycles <= 300:
        parser.error("cycles must be in 1..300")
    if not 50 <= args.period_ms <= 5000:
        parser.error("period-ms must be in 50..5000")
    if not 0 <= args.sensor_index < 6:
        parser.error("sensor-index must be in 0..5")
    return args


def main(argv=None):
    args = options(argv)
    probe = MuxProbe()
    fd = os.open(args.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    exclusive = False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        probe.handshake(fd)
        started = time.monotonic()
        observations = []
        for index in range(args.cycles):
            # Alternate delay conditions to avoid confounding slow drift with
            # the extra settling time being tested.
            delay_s = 0.0 if index % 2 == 0 else 0.005
            sample = probe.cycle(fd, args.sensor_index, delay_s)
            sample.update({"record": "mux_cycle", "cycle": index + 1,
                           "monotonic_ns": time.monotonic_ns()})
            if not args.summary_only:
                print(json.dumps(sample), flush=True)
            observations.append(sample)
            target = started + (index + 1) * args.period_ms / 1000
            if target > time.monotonic():
                time.sleep(target - time.monotonic())
        pressed = [item for item in observations if item["contact_bits"][args.sensor_index]]
        released = [item for item in observations if not item["contact_bits"][args.sensor_index]]
        print(json.dumps({"record": "summary", "cycles": len(observations),
                          "sensor_index": args.sensor_index,
                          "pressed_cycles": len(pressed),
                          "released_cycles": len(released),
                          "peak_full_state_sample": max(
                              observations, key=lambda item: item["full_state_voltage_v"]),
                          "max_full_state_voltage_v": max(
                              item["full_state_voltage_v"] for item in observations),
                          "max_standalone_voltage_v": max(
                              max(item["voltage_v"]) for item in observations),
                          "max_full_state_voltage_pressed_v": max(
                              (item["full_state_voltage_v"] for item in pressed),
                              default=None),
                          "max_full_state_voltage_released_v": max(
                              (item["full_state_voltage_v"] for item in released),
                              default=None),
                          "first_minus_third_median_v": statistics.median(
                              item["first_minus_third_v"] for item in observations),
                          "max_abs_first_minus_third_v": max(
                              abs(item["first_minus_third_v"]) for item in observations),
                          "scan_minus_third_median_v": statistics.median(
                              item["scan_minus_third_v"] for item in observations),
                          "max_abs_scan_minus_third_v": max(
                              abs(item["scan_minus_third_v"]) for item in observations)}),
              flush=True)
        return 0
    finally:
        if exclusive:
            try:
                fcntl.ioctl(fd, termios.TIOCNXCL)
            except OSError:
                pass
        os.close(fd)


if __name__ == "__main__":
    raise SystemExit(main())

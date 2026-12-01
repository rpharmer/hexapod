#!/usr/bin/env python3
"""Short supervised relay-only pulse; never enables servos or sends targets.

Requires a supported robot and an operator at the independent physical cutoff.
The Pico's 2-second host-liveness fallback is not a substitute for that cutoff.
"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import struct
import sys
import termios
import time
import tty

from probe_pico_rail_off import packet, read_packet


def bounded_request(fd, sequence, command, payload=b""):
    frame = packet(sequence, command, payload)
    if os.write(fd, frame) != len(frame):
        raise RuntimeError("incomplete Pico request")
    return read_packet(fd, sequence, time.monotonic() + 0.2)


class RelayOnlyProbe:
    def __init__(self, request_fn=bounded_request, sleep_fn=time.sleep,
                 clock=time.monotonic):
        self.request_fn = request_fn
        self.sleep_fn = sleep_fn
        self.sequence = 0
        self.clock = clock
        self.sample_history = []
        self.relay_open_acknowledged = False

    def ask(self, fd, command, payload=b""):
        self.sequence = (self.sequence % 65535) + 1
        return self.request_fn(fd, self.sequence, command, payload)

    def outputs_off(self, fd):
        enabled = self.ask(fd, 0x16)
        if len(enabled) != 18 or any(enabled):
            raise RuntimeError("servo output enabled or invalid readback; use physical cutoff")

    def state(self, fd):
        response = self.ask(fd, 0x14)
        if len(response) != 86:
            raise RuntimeError("invalid Pico state length")
        voltage_v, current_a = struct.unpack_from("<ff", response, 78)
        if not all(math.isfinite(value) for value in (voltage_v, current_a)):
            raise RuntimeError("non-finite rail state")
        return {"rail_voltage_v": voltage_v, "rail_current_a": current_a}

    def run(self, fd, pulse_ms=200, min_v=4.5, max_v=5.5,
            max_current_a=0.5):
        self.sample_history = []
        self.relay_open_acknowledged = False
        hello = self.ask(fd, 0x10, b"\x04\x00")
        if len(hello) != 4 or hello[:3] != b"\x04\x00\x01" or not hello[3] & 0x04:
            raise RuntimeError("safe-boot Pico capability missing")
        self.outputs_off(fd)
        pre = self.state(fd)
        if not 0 <= pre["rail_voltage_v"] < 0.5:
            raise RuntimeError("rail already powered; relay-only starting state unknown")
        # The live low-voltage starting state is observed, not created by a
        # relay command. Enter the protected block before sending: an ACK can
        # be lost after the relay has physically changed state.
        closed = None
        try:
            self.ask(fd, 0x03, b"\x01")
            started = self.clock()
            end = started + pulse_ms / 1000
            while True:
                self.outputs_off(fd)
                closed = self.state(fd)
                self.sample_history.append({"elapsed_s": self.clock() - started,
                                            **closed})
                if not 0 <= closed["rail_voltage_v"] <= max_v or \
                        not -0.05 <= closed["rail_current_a"] <= max_current_a:
                    raise RuntimeError(f"relay pulse outside voltage/current: {closed}")
                remaining = end - self.clock()
                if remaining <= 0:
                    break
                self.sleep_fn(min(0.01, remaining))
        finally:
            try:
                self.ask(fd, 0x03, b"\x00")
                self.relay_open_acknowledged = True
            except Exception as exc:
                raise RuntimeError("RELAY-OPEN UNCONFIRMED: use physical cutoff now") from exc

        post = None
        post_samples = 0
        for _ in range(20):
            self.sleep_fn(0.1)
            self.outputs_off(fd)
            post = self.state(fd)
            post_samples += 1
            if not -0.05 <= post["rail_current_a"] <= max_current_a:
                raise RuntimeError(f"current after relay-open outside limit: {post}; "
                                   "use physical cutoff")
            if 0 <= post["rail_voltage_v"] < 0.5:
                break
        if post is None or not 0 <= post["rail_voltage_v"] < 0.5:
            raise RuntimeError(
                f"during_pulse={closed}; after_open_2s={post}; "
                "capacitor discharge versus relay fault is undetermined; "
                "use physical cutoff")
        if closed is None or not min_v <= closed["rail_voltage_v"] <= max_v or \
                not -0.05 <= closed["rail_current_a"] <= max_current_a:
            raise RuntimeError(f"relay pulse outside expected voltage/current: {closed}")
        return {"status": "relay_only_observation_pass", "outputs_enabled": 0,
                "relay_pulse_ms": pulse_ms, "pre": pre, "closed": closed,
                "post": post, "post_samples": post_samples,
                "sample_history": self.sample_history,
                "max_current_a": max(s["rail_current_a"] for s in self.sample_history),
                "relay_open_acknowledged": self.relay_open_acknowledged,
                "qualified_for_servo_motion": False}


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True)
    parser.add_argument("--pulse-ms", type=int, default=200)
    parser.add_argument("--confirm-robot-supported", action="store_true")
    parser.add_argument("--confirm-cutoff-operator-ready", action="store_true")
    args = parser.parse_args(argv)
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use an explicit /dev/serial/by-id Pico path")
    if not 100 <= args.pulse_ms <= 300:
        parser.error("pulse-ms must be in 100..300")
    if not args.confirm_robot_supported or not args.confirm_cutoff_operator_ready:
        parser.error("supported robot and cutoff operator must both be confirmed")
    return args


def main(argv=None):
    args = options(argv)
    fd = os.open(args.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    exclusive = False
    probe = RelayOnlyProbe()
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        result = probe.run(fd, pulse_ms=args.pulse_ms)
        print(json.dumps(result, sort_keys=True), flush=True)
        return 0
    except Exception as exc:
        print(json.dumps({"status": "relay_only_observation_stopped",
                          "error": str(exc),
                          "sample_history": probe.sample_history,
                          "relay_open_acknowledged": probe.relay_open_acknowledged},
                         sort_keys=True), flush=True)
        print(f"RELAY-ONLY TEST STOPPED: {exc}; use physical cutoff if relay is not open",
              file=sys.stderr, flush=True)
        return 1
    finally:
        if exclusive:
            try:
                fcntl.ioctl(fd, termios.TIOCNXCL)
            except OSError:
                pass
        os.close(fd)


if __name__ == "__main__":
    raise SystemExit(main())

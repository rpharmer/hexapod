#!/usr/bin/env python3
"""Opt-in, supervised direct-USB single-servo bench trial; never a gait driver.

Requires bench-capable Pico firmware. Without --execute, only prints the plan.
The independent physical cutoff must remain within the operator's reach.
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


BENCH_CAPABILITIES = 0x0E  # watchdog, safe boot, one-servo bench isolation
POWERED_BASELINE_CAPABILITY = 0x10
VISIBLE_STEP_CAPABILITY = 0x20
PAIR_CAPABILITY = 0x40
VISIBLE_STEP_MAX_RAD = math.radians(7.0)
SERVO_COUNT = 18
TARGET_COMMAND = 0x1B


def bounded_request(fd, sequence, command, payload=b""):
    frame = packet(sequence, command, payload)
    if os.write(fd, frame) != len(frame):
        raise RuntimeError("incomplete Pico request")
    return read_packet(fd, sequence, time.monotonic() + 0.1)


class BenchSession:
    def __init__(self, request_fn=bounded_request, clock=time.monotonic,
                 sleep=time.sleep):
        self.request_fn = request_fn
        self.clock = clock
        self.sleep = sleep
        self.sequence = 0
        self.sample_history = []
        self.shutdown_confirmed = False
        self.angle_step_acknowledged = False
        self.max_over_limit_s = 0.0
        self.granted_capabilities = None

    def record_sample(self, phase, angle, started, voltage, current):
        self.sample_history.append({
            "phase": phase, "commanded_angle_rad": angle,
            "elapsed_s": self.clock() - started,
            "voltage_v": voltage, "current_a": current})

    def ask(self, fd, command, payload=b""):
        self.sequence = (self.sequence % 65535) + 1
        return self.request_fn(fd, self.sequence, command, payload)

    def mask(self, fd, expected):
        enabled = self.ask(fd, 0x16)
        if len(enabled) != SERVO_COUNT or enabled != expected:
            raise RuntimeError(f"unexpected servo-enable mask {enabled.hex()}; use cutoff")

    def state(self, fd):
        payload = self.ask(fd, 0x14)
        if len(payload) != 86:
            raise RuntimeError("invalid full-state length")
        voltage, current = struct.unpack_from("<ff", payload, 78)
        if not math.isfinite(voltage) or not math.isfinite(current):
            raise RuntimeError("non-finite supply reading")
        return voltage, current

    def target(self, fd, index, angle):
        self.ask(fd, TARGET_COMMAND, struct.pack("<Bf", index, angle))

    def run(self, fd, index, start_rad, delta_rad, hold_ms, max_current_a,
            hold_only=False, transient_current_a=None, transient_ms=0,
            sample_interval_ms=40, powered_baseline_ms=0, extended_hold=False,
            visible_step=False, pair=None):
        # Internal pair frontend reuses the same bounded supply/cleanup loop.
        # A pair target is one atomic firmware command, never two single writes.
        if pair is not None:
            second_index, second_start, second_delta = pair
            limit = VISIBLE_STEP_MAX_RAD if visible_step else 0.035
            if not 0 <= index < second_index < SERVO_COUNT or \
                    not all(math.isfinite(x) for x in
                            (start_rad, delta_rad, second_start, second_delta, max_current_a)) or \
                    abs(start_rad) > 0.75 or abs(second_start) > 0.75 or \
                    abs(start_rad + delta_rad) > math.pi / 4 or \
                    abs(second_start + second_delta) > math.pi / 4 or \
                    not 0.1 <= max_current_a <= 3 or powered_baseline_ms or \
                    transient_current_a is not None or transient_ms or extended_hold or \
                    not 5 <= sample_interval_ms <= 40 or \
                    (hold_only and second_delta != 0) or \
                    (not hold_only and not 0 < abs(second_delta) <= limit):
                raise ValueError("invalid or unreviewed paired bench settings")
        if visible_step and (hold_only or powered_baseline_ms or
                             transient_current_a is not None):
            raise ValueError("visible step requires ordinary step/return, without baseline/transient")
        delta_limit = VISIBLE_STEP_MAX_RAD if visible_step else 0.035
        if not math.isfinite(delta_rad) or (hold_only and delta_rad != 0) or \
                (not hold_only and not 0 < abs(delta_rad) <= delta_limit):
            raise ValueError("invalid or unreviewed step amplitude")
        max_hold_ms = 1000 if extended_hold else 500
        if not 100 <= hold_ms <= max_hold_ms or (extended_hold and
                (not hold_only or transient_current_a is not None)):
            raise ValueError("extended hold requires hold-only, no transient allowance, "
                             "and duration <=1000 ms; ordinary phases remain <=500 ms")
        if powered_baseline_ms and not 50 <= powered_baseline_ms <= 100:
            raise ValueError("powered baseline must be 50..100 ms")
        self.sample_history = []
        self.shutdown_confirmed = False
        self.angle_step_acknowledged = False
        self.max_over_limit_s = 0.0
        self.granted_capabilities = None
        started = self.clock()
        over_limit_since = None

        def current_within_envelope(current):
            nonlocal over_limit_since
            absolute_limit = (max_current_a if transient_current_a is None
                              else transient_current_a)
            if not -0.05 <= current <= absolute_limit:
                return False
            if current <= max_current_a:
                over_limit_since = None
                return True
            if transient_current_a is None:
                return False
            now = self.clock()
            if over_limit_since is None:
                over_limit_since = now
            duration = now - over_limit_since
            self.max_over_limit_s = max(self.max_over_limit_s, duration)
            return duration < transient_ms / 1000.0
        required_capabilities = (0x06 | PAIR_CAPABILITY if pair is not None
                                 else BENCH_CAPABILITIES) | (
            POWERED_BASELINE_CAPABILITY if powered_baseline_ms else 0) | (
            VISIBLE_STEP_CAPABILITY if visible_step else 0)
        hello = self.ask(fd, 0x10, bytes((4, required_capabilities)))
        if len(hello) != 4 or hello[:3] != b"\x04\x00\x01" or \
                hello[3] & required_capabilities != required_capabilities:
            raise RuntimeError("Pico lacks isolated bench/watchdog/safe-boot capability")
        self.granted_capabilities = hello[3]
        zeros = bytes(SERVO_COUNT)
        selected = bytes(1 if i == index or (pair is not None and i == pair[0])
                         else 0 for i in range(SERVO_COUNT))
        self.mask(fd, zeros)
        voltage, current = self.state(fd)
        if not 0 <= voltage < 0.5 or not -0.05 <= current <= 0.1:
            raise RuntimeError("servo rail not disconnected at start")

        def send_target(angle):
            if pair is None:
                self.target(fd, index, angle)
            else:
                other_angle = pair[1] + (pair[2] if angle != start_rad else 0)
                self.ask(fd, 0x1C, struct.pack("<BfBf", index, angle,
                                              pair[0], other_angle))

        def record(phase, angle, voltage, current):
            self.record_sample(phase, angle, started, voltage, current)
            if pair is not None:
                self.sample_history[-1]["commanded_angles_rad"] = [
                    angle, pair[1] + (pair[2] if phase == "small_move" else 0)]
                self.sample_history[-1]["joint_indices"] = [index, pair[0]]

        active = True
        try:
            # This command enables exactly one PWM output. The relay is still
            # disconnected, so no servo receives motor power until readback.
            # Count the margin from sending, not ACK arrival: a slow ACK
            # must not silently extend the pre-enable freshness budget.
            baseline_deadline = self.clock() + 0.2
            send_target(start_rad)
            self.mask(fd, selected)
            if powered_baseline_ms:
                self.ask(fd, 0x15, zeros)
                self.mask(fd, zeros)
            startup_mask = zeros if powered_baseline_ms else selected
            self.ask(fd, 0x03, b"\x01")
            # The ACK can precede physical contact closure. Poll the rail for
            # at most 100 ms, checking current and output isolation throughout
            # rather than assuming that the first ADC sample is powered.
            startup_samples = []
            for attempt in range(11):
                self.mask(fd, startup_mask)
                voltage, current = self.state(fd)
                record("rail_startup_pwm_off" if powered_baseline_ms
                       else "relay_startup", start_rad, voltage, current)
                startup_samples.append((voltage, current))
                if (powered_baseline_ms and not -0.05 <= current <= max_current_a) or \
                        not current_within_envelope(current) or \
                        not 0 <= voltage <= 5.5:
                    raise RuntimeError(
                        f"supply outside bench envelope during relay startup: "
                        f"{voltage:.3f} V, {current:.3f} A")
                if 4.5 <= voltage <= 5.5:
                    break
                if attempt == 10:
                    raise RuntimeError(
                        f"supply outside bench envelope: rail did not rise "
                        f"after relay ACK: {startup_samples}")
                self.sleep(0.01)
            if powered_baseline_ms:
                end = self.clock() + powered_baseline_ms / 1000.0
                while self.clock() < end:
                    self.mask(fd, zeros)
                    voltage, current = self.state(fd)
                    record("powered_pwm_off", start_rad, voltage, current)
                    if not 4.5 <= voltage <= 5.5 or \
                            not -0.05 <= current <= max_current_a:
                        raise RuntimeError("supply outside powered PWM-off baseline envelope")
                    if self.clock() >= baseline_deadline:
                        raise RuntimeError("powered baseline exceeded pre-enable watchdog margin")
                    self.sleep(max(0.0, min(sample_interval_ms / 1000.0,
                                           end - self.clock())))
                if self.clock() >= baseline_deadline:
                    raise RuntimeError("powered baseline exceeded pre-enable watchdog margin")
            observed = []
            start_phase = "motor_enable" if powered_baseline_ms else "start"
            phases = ((start_phase, start_rad),) if hold_only else (
                (start_phase, start_rad),
                ("small_move", start_rad + delta_rad),
                ("return", start_rad))
            for name, angle in phases:
                end = self.clock() + hold_ms / 1000.0
                while self.clock() < end:
                    send_target(angle)
                    if name == "small_move":
                        self.angle_step_acknowledged = True
                    self.mask(fd, selected)
                    voltage, current = self.state(fd)
                    record(name, angle, voltage, current)
                    if not 4.5 <= voltage <= 5.5 or \
                            not current_within_envelope(current):
                        raise RuntimeError(
                            f"supply outside bench envelope during {name} "
                            f"at {angle:.3f} rad, "
                            f"{self.clock() - started:.3f} s: "
                            f"{voltage:.3f} V, {current:.3f} A")
                    observed.append((voltage, current))
                    self.sleep(max(0.0, min(sample_interval_ms / 1000.0,
                                            end - self.clock())))
            return {"status": ("bench_hold_completed_not_motion_qualified"
                               if hold_only else
                               "bench_trial_completed_not_motion_qualified"),
                    "joint_index": index,
                    "max_voltage_v": max(s["voltage_v"] for s in self.sample_history),
                    "min_voltage_v": min(s["voltage_v"] for s in self.sample_history
                                         if s["voltage_v"] >= 4.5),
                    "max_current_a": max(s["current_a"] for s in self.sample_history),
                    "startup_peak_current_a": max(c for _, c in startup_samples),
                    "samples": len(observed), "enabled_channels_during_trial": 2 if pair else 1,
                    "joint_indices": [index, pair[0]] if pair else [index],
                    "rail_startup_samples": len(startup_samples),
                    "powered_baseline_ms": powered_baseline_ms,
                    "extended_hold": extended_hold,
                    "visible_step": visible_step,
                    "granted_capabilities": self.granted_capabilities,
                    "hold_ms_each_phase": hold_ms,
                    "angle_step_acknowledged": self.angle_step_acknowledged,
                    "max_over_limit_s": self.max_over_limit_s,
                    "sample_history": self.sample_history}
        finally:
            if active:
                # Keep trying both independent software shutdowns, even if
                # one request fails. The physical cutoff is the final stop.
                errors = []
                for command, payload in ((0x03, b"\x00"), (0x15, zeros)):
                    try:
                        self.ask(fd, command, payload)
                    except Exception as exc:
                        errors.append(str(exc))
                if errors:
                    raise RuntimeError(
                        "software shutdown unconfirmed; use physical cutoff now: " +
                        "; ".join(errors))
                self.mask(fd, zeros)
                self.shutdown_confirmed = True


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-device", required=True)
    parser.add_argument("--joint-index", type=int, required=True)
    parser.add_argument("--observed-start-rad", type=float, required=True)
    parser.add_argument("--delta-rad", type=float, default=0.0)
    parser.add_argument("--visible-step", action="store_true",
                        help="explicit supervised step/return up to 7 degrees; new bench capability required")
    parser.add_argument("--hold-only", action="store_true",
                        help="command only the start angle once; no deliberate angle change")
    parser.add_argument("--hold-ms", type=int, default=250)
    parser.add_argument("--extended-hold", action="store_true",
                        help="explicit supervised hold-only allowance up to 1000 ms; no steps")
    parser.add_argument("--max-current-a", type=float, required=True)
    parser.add_argument("--transient-current-a", type=float,
                        help="unloaded hold/statistics absolute sampled-current transient limit")
    parser.add_argument("--transient-ms", type=int, default=0,
                        help="allowed consecutive time above max-current-a (1..150 ms)")
    parser.add_argument("--sample-interval-ms", type=int, default=40,
                        help="delay between hold samples (5..40 ms; serial time is additional)")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirm-robot-supported", action="store_true")
    parser.add_argument("--confirm-cutoff-operator-ready", action="store_true")
    parser.add_argument("--confirm-start-angle-observed", action="store_true")
    parser.add_argument("--confirm-servo-unloaded", action="store_true",
                        help="spare servo has no linkage or external load")
    parser.add_argument("--unloaded-statistics", action="store_true",
                        help="capture an unloaded spare's startup, small step and return")
    parser.add_argument("--powered-baseline-ms", type=int, default=0,
                        help="opt-in 50..100 ms rail-on/PWM-off baseline before motor enable")
    args = parser.parse_args(argv)
    if Path(args.serial_device).parent != Path("/dev/serial/by-id"):
        parser.error("use an explicit /dev/serial/by-id Pico path")
    if not 0 <= args.joint_index < SERVO_COUNT:
        parser.error("joint-index must be 0..17")
    if not math.isfinite(args.observed_start_rad) or \
            abs(args.observed_start_rad) > 0.75:
        parser.error("observed-start-rad must be finite and within +/-0.75")
    if args.unloaded_statistics and args.hold_only:
        parser.error("unloaded-statistics requires a step and return, not hold-only")
    if args.visible_step and (args.hold_only or args.unloaded_statistics or
                              args.powered_baseline_ms or args.transient_current_a is not None):
        parser.error("visible-step requires ordinary step/return, no unloaded/baseline/transient path")
    if args.powered_baseline_ms and (
            not args.unloaded_statistics or not 50 <= args.powered_baseline_ms <= 100):
        parser.error("powered-baseline-ms requires unloaded-statistics and 50..100 ms")
    if args.hold_only:
        if args.delta_rad != 0.0:
            parser.error("hold-only requires zero delta-rad")
    elif not math.isfinite(args.delta_rad) or \
            not 0 < abs(args.delta_rad) <= (VISIBLE_STEP_MAX_RAD if args.visible_step else 0.035) or \
            abs(args.observed_start_rad + args.delta_rad) > 0.7853982:
        parser.error("delta-rad must be nonzero, within +/-0.035 (or 7 degrees with visible-step), and in range")
    if args.extended_hold and (not args.hold_only or args.transient_current_a is not None):
        parser.error("extended-hold requires hold-only without a transient allowance")
    if not 100 <= args.hold_ms <= (1000 if args.extended_hold else 500):
        parser.error("hold-ms must be 100..500, or 100..1000 with explicit extended-hold")
    if not math.isfinite(args.max_current_a) or \
            not 0.1 <= args.max_current_a <= 3.0:
        parser.error("max-current-a must be a reviewed limit in 0.1..3.0")
    if args.transient_current_a is not None:
        if not (args.hold_only or args.unloaded_statistics) or \
                not math.isfinite(args.transient_current_a) or \
                not args.max_current_a < args.transient_current_a <= 3.0 or \
                not 1 <= args.transient_ms <= 150:
            parser.error("transient allowance requires hold-only or unloaded-statistics, "
                         "a higher absolute "
                         "current limit <=3 A, and transient-ms in 1..150")
    elif args.transient_ms != 0:
        parser.error("transient-ms requires transient-current-a")
    if not 5 <= args.sample_interval_ms <= 40:
        parser.error("sample-interval-ms must be 5..40")
    start_reviewed = args.confirm_start_angle_observed or \
        ((args.hold_only or args.unloaded_statistics) and args.confirm_servo_unloaded)
    if args.execute and not (args.confirm_robot_supported and
                            args.confirm_cutoff_operator_ready and start_reviewed):
        parser.error("execute requires support, cutoff and either an observed angle "
                     "or an unloaded hold-only spare confirmation")
    if args.execute and args.transient_current_a is not None and \
            not args.confirm_servo_unloaded:
        parser.error("execute with transient allowance requires an unloaded spare")
    if args.execute and args.unloaded_statistics and not args.confirm_servo_unloaded:
        parser.error("unloaded-statistics execution requires an unloaded spare")
    return args


def main(argv=None):
    args = options(argv)
    if not args.execute:
        print(json.dumps({"status": "plan_only_no_serial_access",
                          "joint_index": args.joint_index,
                          "start_rad": args.observed_start_rad,
                          "delta_rad": args.delta_rad,
                          "hold_only": args.hold_only,
                          "hold_ms_each_phase": args.hold_ms,
                          "extended_hold": args.extended_hold,
                          "visible_step": args.visible_step,
                          "transient_current_a": args.transient_current_a,
                          "transient_ms": args.transient_ms,
                          "sample_interval_ms": args.sample_interval_ms,
                          "start_angle_observed": args.confirm_start_angle_observed,
                          "servo_unloaded_confirmed": args.confirm_servo_unloaded,
                          "unloaded_statistics": args.unloaded_statistics,
                          "powered_baseline_ms": args.powered_baseline_ms,
                          "max_current_a": args.max_current_a}, sort_keys=True))
        return 0
    fd = os.open(args.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    session = BenchSession()
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIOFLUSH)
        result = session.run(fd, args.joint_index,
                             args.observed_start_rad, args.delta_rad,
                             args.hold_ms, args.max_current_a,
                             args.hold_only, args.transient_current_a,
                             args.transient_ms, args.sample_interval_ms,
                             args.powered_baseline_ms, args.extended_hold,
                             args.visible_step)
        result["shutdown_confirmed"] = session.shutdown_confirmed
        result["current_policy"] = {
            "max_current_a": args.max_current_a,
            "transient_current_a": args.transient_current_a,
            "transient_ms": args.transient_ms,
            "sample_interval_ms": args.sample_interval_ms}
        result["start_angle_observed"] = args.confirm_start_angle_observed
        result["servo_unloaded_confirmed"] = args.confirm_servo_unloaded
        result["unloaded_statistics"] = args.unloaded_statistics
        result["sample_source"] = "pico_aggregate_servo_rail"
        print(json.dumps(result, sort_keys=True), flush=True)
        return 0
    except Exception as exc:
        print(json.dumps({"status": "bench_trial_stopped",
                          "joint_index": args.joint_index,
                          "error": str(exc),
                          "angle_step_acknowledged": session.angle_step_acknowledged,
                          "shutdown_confirmed": session.shutdown_confirmed,
                          "max_over_limit_s": session.max_over_limit_s,
                          "start_angle_observed": args.confirm_start_angle_observed,
                          "servo_unloaded_confirmed": args.confirm_servo_unloaded,
                          "unloaded_statistics": args.unloaded_statistics,
                          "powered_baseline_ms": args.powered_baseline_ms,
                          "hold_ms_each_phase": args.hold_ms,
                          "extended_hold": args.extended_hold,
                          "visible_step": args.visible_step,
                          "granted_capabilities": session.granted_capabilities,
                          "sample_source": "pico_aggregate_servo_rail",
                          "current_policy": {
                              "max_current_a": args.max_current_a,
                              "transient_current_a": args.transient_current_a,
                              "transient_ms": args.transient_ms,
                              "sample_interval_ms": args.sample_interval_ms},
                          "sample_history": session.sample_history},
                         sort_keys=True), flush=True)
        print(f"BENCH TRIAL STOPPED: {exc}; use physical cutoff if power may be on",
              file=sys.stderr, flush=True)
        return 1
    finally:
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        except OSError:
            pass
        os.close(fd)


if __name__ == "__main__":
    raise SystemExit(main())

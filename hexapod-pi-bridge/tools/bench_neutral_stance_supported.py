#!/usr/bin/env python3
"""Supervised, zero-only sequential centring on a fixed support. Plan-only by default.

Not a gait driver or an unsupported standing controller. Sampled current cannot
replace a fuse or the physical cutoff. Every run ends with torque removed.
"""

import argparse
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import select
import statistics
import sys
import termios
import tty

from bench_single_servo_supported import BenchSession
from bench_servo_pair_supported import persist_capture
from neutral_bench_cues import LocalCues

CAPABILITIES = 0x86
STAGE_COMMAND = 0x1D
ORDER = (5, 4, 3, 2, 1, 0, 11, 10, 9, 8, 7, 6, 17, 16, 15, 14, 13, 12)
NAMES = ("L33", "L32", "L31", "R33", "R32", "R31", "L23", "L22", "L21",
         "R23", "R22", "R21", "L13", "L12", "L11", "R13", "R12", "R11")


def validate(count, hold_ms, max_current_a, sample_interval_ms, operator_transfer=False):
    maximum_hold_ms = 30000 if operator_transfer else 10000
    if type(count) is not int or not 1 <= count <= 18 or \
            type(hold_ms) is not int or not 100 <= hold_ms <= maximum_hold_ms or \
            not math.isfinite(max_current_a) or not 0.1 <= max_current_a <= 3 or \
            not 5 <= sample_interval_ms <= 40 or \
            (operator_transfer and (count != 18 or hold_ms != 30000)):
        raise ValueError("count 1..18, hold 100..10000 ms (guided transfer: all 18, exactly 30000 ms), "
                         "total sampled stop 0.1..3 A, poll 5..40 ms")


class OperatorInput:
    """Nonblocking line input: never stall the firmware watchdog refresh."""
    def __init__(self, fd):
        self.fd = fd
        self.buffer = b""

    def poll(self):
        if not select.select([self.fd], [], [], 0)[0]:
            return None
        chunk = os.read(self.fd, 256)
        if not chunk:
            raise RuntimeError("operator control disconnected")
        self.buffer += chunk
        if len(self.buffer) > 256:
            raise RuntimeError("operator control line too long")
        if b"\n" not in self.buffer:
            return None
        # Reject extra queued instructions rather than carry them into a new run.
        command, remainder = self.buffer.split(b"\n", 1)
        self.buffer = remainder
        if remainder or command.strip() not in (b"raised", b"stop"):
            raise RuntimeError("operator control requires one 'raised' or 'stop' line")
        return command.strip().decode("ascii")


class NeutralSession(BenchSession):
    def run_neutral(self, fd, count, hold_ms, max_current_a, sample_interval_ms=10,
                    operator_transfer=False, operator_poll=None, progress=None,
                    local_cues=False):
        validate(count, hold_ms, max_current_a, sample_interval_ms, operator_transfer)
        if operator_transfer and (operator_poll is None or progress is None):
            raise ValueError("guided transfer requires live operator control and progress cues")
        self.sample_history = []
        self.shutdown_confirmed = False
        self.stage = 0
        self.stage_events = []
        self.operator_events = []
        self.granted_capabilities = None
        zeros = bytes(18)
        started = self.clock()
        deadline = started + 50.0
        powered = False
        cues = LocalCues(self, fd) if local_cues else None
        if local_cues and not operator_transfer:
            raise ValueError("local transfer cues require operator-guided transfer")

        def event(name, **extra):
            record = {"event": name, "elapsed_s": self.clock() - started, **extra}
            self.operator_events.append(record)
            progress(record)

        def control(allow_raised=False):
            if not operator_transfer:
                return False
            command = operator_poll()
            if command == "stop":
                raise RuntimeError("operator requested immediate stop")
            if command == "raised":
                if not allow_raised:
                    raise RuntimeError("premature raised confirmation; transfer not ready")
                event("operator_confirmed_raised")
                return True
            if command is not None:
                raise RuntimeError("unknown operator control")
            return False

        def expected():
            return bytes(int(i in ORDER[:self.stage]) for i in range(18))

        def refresh():
            if self.clock() >= deadline:
                raise RuntimeError("50-second sequence deadline; no automatic extension")
            if self.ask(fd, STAGE_COMMAND, bytes((self.stage,))) != b"":
                raise RuntimeError("invalid neutral stage ACK payload")

        def sample(phase, startup=False):
            if operator_transfer and phase != "neutral_hold":
                control()
            refresh()
            self.mask(fd, expected())
            voltage, current = self.state(fd)
            self.sample_history.append({"phase": phase, "stage": self.stage,
                "joint_indices": list(ORDER[:self.stage]), "commanded_angle_rad": 0.0,
                "elapsed_s": self.clock() - started, "voltage_v": voltage,
                "current_a": current})
            if self.clock() >= deadline:
                raise RuntimeError("50-second sequence deadline; no automatic extension")
            if not -0.05 <= current <= max_current_a or \
                    not (0 <= voltage <= 5.5 if startup else 4.5 <= voltage <= 5.5):
                raise RuntimeError(f"supply outside envelope at stage {self.stage}: "
                                   f"{voltage:.3f} V, {current:.3f} A")
            if cues and phase != "neutral_hold":
                cues.update("supported", self.clock() - started)
            return voltage, current

        # Unsupported firmware, live outputs or unexpected rail voltage never
        # cause a stage/relay command. No normal-drive fallback is permitted.
        hello = self.ask(fd, 0x10, bytes((4, CAPABILITIES)))
        if len(hello) != 4 or hello[:3] != b"\x04\x00\x01" or \
                hello[3] != CAPABILITIES:
            raise RuntimeError("Pico lacks exact neutral-sequence/watchdog/safe-boot capability")
        self.granted_capabilities = hello[3]
        self.mask(fd, zeros)
        voltage, current = self.state(fd)
        if not 0 <= voltage < 0.5 or not -0.05 <= current <= 0.1:
            raise RuntimeError("servo rail not disconnected at start")
        try:
            if cues:
                cues.verify(firmware_override=True)  # Fail before any stage or relay-on.
                cues.update("supported", self.clock() - started)
            refresh()  # Prime stage 0 with no PWM before closing the shared rail.
            if self.ask(fd, 0x03, b"\x01") != b"":
                raise RuntimeError("invalid relay ACK payload")
            startup_end = self.clock() + 0.1
            while True:
                voltage, _ = sample("neutral_rail_startup", startup=True)
                if voltage >= 4.5:
                    powered = True
                    break
                if self.clock() >= startup_end:
                    raise RuntimeError("rail did not rise within 100 ms")
                self.sleep(0.01)

            baseline = 0.0
            # The first window is rail-on/PWM-off. Later windows wait after
            # adding just one joint. Settlement is relative to the previous
            # stable aggregate baseline, not a fictitious per-servo reading.
            for stage in range(count + 1):
                if stage:
                    self.stage = stage
                    refresh()
                    self.stage_events.append({"stage": stage, "joint_index": ORDER[stage - 1],
                        "joint_name": NAMES[stage - 1], "elapsed_s": self.clock() - started,
                        "previous_steady_current_a": baseline})
                phase_started = self.clock()
                window = deque()
                while True:
                    _, current = sample("neutral_baseline" if stage == 0 else "neutral_stage")
                    now = self.clock()
                    window.append((now, current))
                    while len(window) > 1 and window[1][0] <= now - 0.15:
                        window.popleft()
                    stable = now - window[0][0] >= 0.15 and \
                        max(x[1] for x in window) - min(x[1] for x in window) <= 0.15
                    settled = stage == 0 or all(x[1] <= baseline + 0.2 for x in window)
                    if now - phase_started >= 0.5 and stable and settled:
                        baseline = statistics.mean(x[1] for x in window)
                        if stage:
                            self.stage_events[-1]["settled_at_elapsed_s"] = now - started
                            self.stage_events[-1]["steady_current_a"] = baseline
                        break
                    if now - phase_started >= 3.0:
                        raise RuntimeError(f"current did not settle within 3 s at stage {stage}")
                    self.sleep(sample_interval_ms / 1000.0)

            transfer_started = self.clock()
            end = transfer_started + hold_ms / 1000.0
            if operator_transfer:
                # Refuse a transfer if slow centring consumed its bounded window.
                if end > deadline - 1.0:
                    raise RuntimeError("insufficient session time for full transfer window")
                event("neutral_ready_transfer_window", maximum_hold_s=30,
                      raise_cue_after_s=10)
            raised = False
            raise_cued = False
            while self.clock() < end:
                sample("neutral_hold")
                if operator_transfer:
                    elapsed = self.clock() - transfer_started
                    if self.clock() >= end:
                        raise RuntimeError("30-second transfer limit: no raised confirmation; safety shutdown")
                    if cues:
                        cues.update("lower" if elapsed < 10 else "raise", elapsed,
                                    max(0, (transfer_started + 10 if elapsed < 10 else end) - self.clock()))
                    if self.clock() >= end:
                        raise RuntimeError("30-second transfer limit: no raised confirmation; safety shutdown")
                    if not raise_cued and self.clock() - transfer_started >= 10:
                        event("raise_now", remaining_s=max(0, end - self.clock()))
                        raise_cued = True
                    if control(allow_raised=True):
                        raised = True
                        break
                self.sleep(min(sample_interval_ms / 1000.0, max(0, end - self.clock())))
            if operator_transfer and not raised:
                raise RuntimeError("30-second transfer limit: no raised confirmation; safety shutdown")
            return {"status": "bench_neutral_completed_not_load_qualified",
                "joint_indices": list(ORDER[:count]), "enabled_channels_during_trial": count,
                "granted_capabilities": self.granted_capabilities,
                "max_current_a": max(x["current_a"] for x in self.sample_history),
                "min_voltage_v": min(x["voltage_v"] for x in self.sample_history
                                     if x["voltage_v"] >= 4.5),
                "hold_ms": hold_ms, "powered_rail_observed": powered,
                "operator_guided_transfer": operator_transfer,
                "local_led_cues": local_cues,
                "operator_confirmed_raised": raised, "operator_events": self.operator_events,
                "observed_hold_s": self.clock() - transfer_started,
                "stage_events": self.stage_events, "sample_history": self.sample_history}
        finally:
            errors = []
            # Try both stops even if the first ACK is lost. Firmware latches
            # neutral-mode shutdown: a late stage frame cannot re-arm it.
            for command, payload in ((0x03, b"\x00"), (0x15, zeros)):
                try:
                    if self.ask(fd, command, payload) != b"":
                        raise RuntimeError("invalid shutdown ACK payload")
                except Exception as exc:
                    errors.append(str(exc))
            try:
                self.mask(fd, zeros)
            except Exception as exc:
                errors.append(str(exc))
            # Never delay either actuator stop for an LED command. A failed
            # display is not falsely reported as an unconfirmed actuator stop.
            if cues:
                try:
                    cues.update("stopped", self.clock() - started)
                except Exception as exc:
                    print("LED STOP DISPLAY UNCONFIRMED: " + str(exc), file=sys.stderr, flush=True)
            if errors:
                raise RuntimeError("software shutdown unconfirmed; use physical cutoff now: " +
                                   "; ".join(errors))
            self.shutdown_confirmed = True


def options(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--serial-device", required=True)
    p.add_argument("--servo-count", type=int, default=3, help="explicit prefix length, 1..18")
    p.add_argument("--hold-ms", type=int, default=1000, help="final supported hold, 100..10000 ms")
    p.add_argument("--max-current-a", type=float, required=True, help="aggregate sampled stop, <=3 A")
    p.add_argument("--sample-interval-ms", type=int, default=10)
    p.add_argument("--capture-json", type=Path)
    p.add_argument("--execute", action="store_true")
    p.add_argument("--confirm-fixed-support", action="store_true")
    p.add_argument("--confirm-cutoff-operator-ready", action="store_true")
    p.add_argument("--confirm-zero-is-safe-neutral", action="store_true")
    p.add_argument("--confirm-all-joints-clear", action="store_true")
    p.add_argument("--operator-guided-transfer", action="store_true",
                   help="all 18 only; 30-second maximum, raise cue at 10 s; stdin raised/stop")
    p.add_argument("--confirm-catch-support", action="store_true")
    p.add_argument("--local-cues", action="store_true",
                   help="six-LED cues and console countdown; operator enters raised directly, not via chat")
    a = p.parse_args(argv)
    if Path(a.serial_device).parent != Path("/dev/serial/by-id"):
        p.error("use an explicit /dev/serial/by-id Pico path")
    try:
        validate(a.servo_count, a.hold_ms, a.max_current_a, a.sample_interval_ms,
                 a.operator_guided_transfer)
    except ValueError as exc:
        p.error(str(exc))
    if a.execute and not (a.capture_json and a.confirm_fixed_support and
            a.confirm_cutoff_operator_ready and a.confirm_zero_is_safe_neutral and
            a.confirm_all_joints_clear):
        p.error("execute requires new capture file, fixed support, cutoff operator, verified neutral and clearance")
    if a.execute and a.operator_guided_transfer and not a.confirm_catch_support:
        p.error("guided transfer requires a catching support for fault/timeout torque-off")
    if a.operator_guided_transfer and not a.local_cues:
        p.error("guided transfer now requires --local-cues; chat-only cues are not qualified")
    if a.local_cues and not a.operator_guided_transfer:
        p.error("--local-cues requires --operator-guided-transfer")
    return a


def main(argv=None):
    a = options(argv)
    settings = {"joint_indices": list(ORDER[:a.servo_count]),
        "joint_names": list(NAMES[:a.servo_count]), "target_rad": 0.0,
        "hold_ms": a.hold_ms, "max_current_a": a.max_current_a,
        "sample_interval_ms": a.sample_interval_ms, "min_voltage_v": 4.5,
        "max_voltage_v": 5.5, "minimum_stage_dwell_ms": 500,
        "maximum_stage_ms": 3000, "settling_window_ms": 150,
        "settling_increment_a": 0.2, "settling_spread_a": 0.15,
        "maximum_host_session_ms": 50000, "firmware_target_watchdog_ms": 250,
        "firmware_maximum_session_ms": 60000}
    settings["operator_guided_transfer"] = a.operator_guided_transfer
    settings["local_led_cues"] = a.local_cues
    settings["raise_cue_after_ms"] = 10000 if a.operator_guided_transfer else None
    if not a.execute:
        print(json.dumps({"status": "plan_only_no_serial_access", **settings}))
        return 0
    if a.operator_guided_transfer and not sys.stdin.isatty():
        print(json.dumps({"status": "local_terminal_required_no_serial_access",
                          "error": "Use a supervised interactive terminal; do not forward raised through chat."}))
        return 1
    try:
        capture_fd = os.open(a.capture_json, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except OSError as exc:
        print(json.dumps({"status": "capture_unavailable_no_serial_access", "error": str(exc)}))
        return 1
    with os.fdopen(capture_fd, "w") as stream:
        persist_capture(stream, settings,
                        {"status": "capture_pending_not_shutdown_evidence", "shutdown_confirmed": False})
        session = NeutralSession()
        fd = None
        try:
            fd = os.open(a.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            tty.setraw(fd)
            termios.tcflush(fd, termios.TCIOFLUSH)
            guided = {}
            if a.operator_guided_transfer:
                operator = OperatorInput(sys.stdin.fileno())
                guided = {"operator_transfer": True, "operator_poll": operator.poll,
                          "local_cues": a.local_cues,
                          "progress": lambda record: print(json.dumps(record), flush=True)}
            result = session.run_neutral(fd, a.servo_count, a.hold_ms,
                                         a.max_current_a, a.sample_interval_ms, **guided)
            code = 0
        except (Exception, KeyboardInterrupt) as exc:
            observed_stage = max((x["stage"] for x in session.sample_history), default=0)
            result = {"status": "bench_neutral_stopped", "error": str(exc),
                "joint_indices": list(ORDER[:observed_stage]),
                "enabled_channels_during_trial": observed_stage,
                "last_requested_stage": getattr(session, "stage", 0),
                "last_observed_stage": observed_stage,
                "granted_capabilities": session.granted_capabilities,
                "stage_events": getattr(session, "stage_events", []),
                "operator_events": getattr(session, "operator_events", []),
                "sample_history": session.sample_history}
            print("NEUTRAL TRIAL STOPPED: " + str(exc), file=sys.stderr, flush=True)
            code = 1
        finally:
            if fd is not None:
                try:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
                except OSError:
                    pass
                os.close(fd)
        result["shutdown_confirmed"] = session.shutdown_confirmed
        persist_capture(stream, settings, result)
        print(json.dumps({k: v for k, v in result.items() if k != "sample_history"} |
                         {"capture_json": str(a.capture_json)}), flush=True)
        return code


if __name__ == "__main__":
    raise SystemExit(main())

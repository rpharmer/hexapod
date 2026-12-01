#!/usr/bin/env python3
"""Rail-off blue/green/amber/red rehearsal. Never command relay or servos.

During this rehearsal do NOT lower the robot: colours simulate instructions.
Without --execute, this only prints the plan and never opens serial.
"""

import argparse
import fcntl
import json
import os
from pathlib import Path
import sys
import termios
import tty

from bench_single_servo_supported import BenchSession
from bench_servo_pair_supported import persist_capture
from neutral_bench_cues import LocalCues


class CueRehearsal(BenchSession):
    def run(self, fd, stream=None):
        self.sample_history = []
        self.rail_off_confirmed = False
        self.events = []
        started = self.clock()
        # No bench/watchdog target negotiation. The rail and PWM remain off.
        if self.ask(fd, 0x10, b"\x04\x04") != b"\x04\x00\x01\x04":
            raise RuntimeError("expected safe-boot-only Pico grant")
        cues = LocalCues(self, fd, stream)
        self.mask(fd, bytes(18))
        voltage, current = self.state(fd)
        if not 0 <= voltage < .5 or not -.05 <= current <= .1:
            raise RuntimeError("rehearsal requires unpowered servo rail")
        cues.verify()
        last_phase = None
        try:
            while self.clock() - started < 33:
                self.mask(fd, bytes(18))
                voltage, current = self.state(fd)
                elapsed = self.clock() - started
                if not 0 <= voltage < .5 or not -.05 <= current <= .1:
                    raise RuntimeError("rail-off rehearsal electrical preflight no longer holds")
                if elapsed >= 33:
                    break
                phase = "supported" if elapsed < 3 else "lower" if elapsed < 13 else "raise"
                self.sample_history.append({"elapsed_s": elapsed, "phase": phase,
                                            "voltage_v": voltage, "current_a": current})
                if phase != last_phase:
                    self.events.append({"event": "rehearsal_" + phase, "elapsed_s": elapsed})
                    last_phase = phase
                cues.update(phase, elapsed - (3 if phase == "lower" else 13 if phase == "raise" else 0),
                            None if phase == "supported" else max(0, (13 if phase == "lower" else 33) - elapsed))
                self.sleep(.02)
        finally:
            # LED-only cleanup. No stop/relay/enable packets even on failures.
            cues.update("stopped", self.clock() - started)
        self.mask(fd, bytes(18))
        voltage, current = self.state(fd)
        if not 0 <= voltage < .5 or not -.05 <= current <= .1:
            raise RuntimeError("final rehearsal rail-off state unconfirmed")
        self.rail_off_confirmed = True
        return {"status": "led_rehearsal_completed_no_actuation",
                "events": self.events, "sample_history": self.sample_history,
                "final_voltage_v": voltage, "final_current_a": current,
                "outputs_disabled": 18, "no_actuator_commands_sent": True}


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--serial-device", required=True)
    p.add_argument("--execute", action="store_true")
    p.add_argument("--confirm-servo-supply-off", action="store_true")
    p.add_argument("--capture-json", type=Path)
    a = p.parse_args(argv)
    if Path(a.serial_device).parent != Path("/dev/serial/by-id"):
        p.error("use the explicit /dev/serial/by-id Pico path")
    settings = {"rehearsal_only": True, "blue_s": 3, "green_s": 10, "amber_s": 20,
                "leds": 6, "servo_targets": "none", "relay_commands": "none"}
    if not a.execute:
        print(json.dumps({"status": "plan_only_no_serial_access", **settings}))
        return 0
    if not a.confirm_servo_supply_off or not a.capture_json:
        p.error("execute requires servo supply physically OFF and a new capture file")
    try:
        capture_fd = os.open(a.capture_json, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except OSError as exc:
        print(json.dumps({"status": "capture_unavailable_no_serial_access", "error": str(exc)}))
        return 1
    with os.fdopen(capture_fd, "w") as capture:
        persist_capture(capture, settings, {"status": "rehearsal_pending_not_power_evidence"})
        session = CueRehearsal()
        fd = None
        try:
            fd = os.open(a.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            tty.setraw(fd)
            termios.tcflush(fd, termios.TCIOFLUSH)
            print("REHEARSAL ONLY: keep servo supply OFF; do not lower the robot.",
                  file=sys.stderr, flush=True)
            result = session.run(fd)
            code = 0
        except (Exception, KeyboardInterrupt) as exc:
            result = {"status": "led_rehearsal_stopped", "error": str(exc),
                      "events": session.events, "sample_history": session.sample_history,
                      "no_actuator_commands_sent": True}
            code = 1
        finally:
            if fd is not None:
                try:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
                except OSError:
                    pass
                os.close(fd)
        result["rail_off_readback_confirmed"] = session.rail_off_confirmed
        persist_capture(capture, settings, result)
        print(json.dumps({k: v for k, v in result.items() if k != "sample_history"} |
                         {"capture_json": str(a.capture_json)}), flush=True)
        return code


if __name__ == "__main__":
    raise SystemExit(main())

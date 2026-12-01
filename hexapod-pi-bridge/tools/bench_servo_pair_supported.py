#!/usr/bin/env python3
"""Explicit supervised two-servo bench test; plan-only unless --execute.

Never a gait driver. Requires new paired-bench firmware, support and a cutoff
operator. The first pair command can move both joints. Current is aggregate.
"""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import sys
import termios
import tty

from bench_single_servo_supported import BenchSession, VISIBLE_STEP_MAX_RAD


def options(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--serial-device", required=True)
    p.add_argument("--joint-indices", type=int, nargs=2, required=True)
    p.add_argument("--observed-start-rads", type=float, nargs=2, required=True)
    p.add_argument("--delta-rads", type=float, nargs=2, default=[0.0, 0.0])
    p.add_argument("--hold-only", action="store_true")
    p.add_argument("--visible-step", action="store_true")
    p.add_argument("--hold-ms", type=int, default=500)
    p.add_argument("--max-current-a", type=float, required=True,
                   help="reviewed aggregate sampled stop, not a per-servo allowance (0.1..3 A)")
    p.add_argument("--sample-interval-ms", type=int, default=10)
    p.add_argument("--capture-json", type=Path,
                   help="new file for full trace, required for execute; existing files never overwritten")
    p.add_argument("--execute", action="store_true")
    p.add_argument("--confirm-robot-supported", action="store_true")
    p.add_argument("--confirm-cutoff-operator-ready", action="store_true")
    p.add_argument("--confirm-both-start-angles-observed", action="store_true")
    p.add_argument("--confirm-both-arcs-clear", action="store_true")
    a = p.parse_args(argv)
    if Path(a.serial_device).parent != Path("/dev/serial/by-id"):
        p.error("use an explicit /dev/serial/by-id Pico path")
    if not 0 <= a.joint_indices[0] < a.joint_indices[1] < 18:
        p.error("exactly two distinct joint indices in ascending order, 0..17")
    if not all(math.isfinite(x) for x in
               a.observed_start_rads + a.delta_rads + [a.max_current_a]):
        p.error("angles and current must be finite")
    if any(abs(x) > 0.75 for x in a.observed_start_rads) or \
            any(abs(s + d) > math.pi / 4 for s, d in
                zip(a.observed_start_rads, a.delta_rads)):
        p.error("start angles within +/-0.75 rad, end angles within +/-pi/4")
    limit = VISIBLE_STEP_MAX_RAD if a.visible_step else 0.035
    if a.hold_only:
        if a.visible_step or any(a.delta_rads):
            p.error("hold-only requires zero deltas and no visible-step")
    elif any(not 0 < abs(d) <= limit for d in a.delta_rads):
        p.error("both deltas must be nonzero and bounded; 7 degrees requires visible-step")
    if not 100 <= a.hold_ms <= 500 or not 5 <= a.sample_interval_ms <= 40:
        p.error("hold-ms 100..500, sample-interval-ms 5..40")
    if not 0.1 <= a.max_current_a <= 3:
        p.error("aggregate max-current-a must be a reviewed limit in 0.1..3 A")
    if a.execute and not (a.capture_json and a.confirm_robot_supported and
            a.confirm_cutoff_operator_ready and a.confirm_both_start_angles_observed and
            a.confirm_both_arcs_clear):
        p.error("execute requires a new capture-json file and all four physical confirmations")
    return a


def persist_capture(stream, settings, result):
    # This output artifact is deliberately reserved before serial is opened.
    # Keep the full history at source instead of relying on a terminal budget.
    stream.seek(0)
    json.dump({"schema_version": 1, "settings": settings, "capture": result},
              stream, indent=2, allow_nan=False)
    stream.write("\n")
    stream.truncate()
    stream.flush()
    os.fsync(stream.fileno())


def main(argv=None):
    a = options(argv)
    settings = {"joint_indices": a.joint_indices,
                "start_rads": a.observed_start_rads, "delta_rads": a.delta_rads,
                "hold_only": a.hold_only, "visible_step": a.visible_step,
                "hold_ms_each_phase": a.hold_ms, "max_current_a": a.max_current_a,
                "sample_interval_ms": a.sample_interval_ms,
                "min_voltage_v": 4.5, "max_voltage_v": 5.5,
                "firmware_target_watchdog_ms": 250,
                "sample_source": "pico_aggregate_servo_rail"}
    if not a.execute:
        print(json.dumps({"status": "plan_only_no_serial_access", **settings}))
        return 0
    try:
        # O_EXCL refuses both existing files and symlinks. No actuation on failure.
        capture_fd = os.open(a.capture_json, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    except OSError as exc:
        print(json.dumps({"status": "capture_unavailable_no_serial_access", "error": str(exc)}))
        return 1
    with os.fdopen(capture_fd, "w") as capture_stream:
        persist_capture(capture_stream, settings,
                        {"status": "capture_pending_not_shutdown_evidence", "shutdown_confirmed": False})
        fd = None
        session = BenchSession()
        try:
            fd = os.open(a.serial_device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(fd, termios.TIOCEXCL)
            tty.setraw(fd)
            termios.tcflush(fd, termios.TCIOFLUSH)
            result = session.run(fd, a.joint_indices[0], a.observed_start_rads[0],
                                 a.delta_rads[0], a.hold_ms, a.max_current_a,
                                 hold_only=a.hold_only, visible_step=a.visible_step,
                                 sample_interval_ms=a.sample_interval_ms,
                                 pair=(a.joint_indices[1], a.observed_start_rads[1], a.delta_rads[1]))
            result["shutdown_confirmed"] = session.shutdown_confirmed
            code = 0
        except Exception as exc:
            result = {"status": "bench_trial_stopped", "error": str(exc),
                      "joint_indices": a.joint_indices,
                      "shutdown_confirmed": session.shutdown_confirmed,
                      "granted_capabilities": session.granted_capabilities,
                      "angle_step_acknowledged": session.angle_step_acknowledged,
                      "sample_history": session.sample_history}
            print("PAIR TRIAL STOPPED; use physical cutoff if power may be on: " + str(exc),
                  file=sys.stderr, flush=True)
            code = 1
        finally:
            if fd is not None:
                try:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
                except OSError:
                    pass
                os.close(fd)
        persist_capture(capture_stream, settings, result)
        summary = {key: value for key, value in result.items() if key != "sample_history"}
        summary["capture_json"] = str(a.capture_json)
        print(json.dumps(summary), flush=True)
        return code


if __name__ == "__main__":
    raise SystemExit(main())

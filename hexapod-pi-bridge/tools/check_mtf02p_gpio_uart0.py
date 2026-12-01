#!/usr/bin/env python3
"""Read-only Raspberry Pi 5 GPIO14/15 UART0 preflight for MTF-02P capture.

This inspects the running system. It does not enable overlays, open a tty,
alter pin muxing, stop a console, or claim that the sensor is electrically safe.
"""
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import sys


def _read(path):
    try:
        return Path(path).read_bytes().split(b"\0", 1)[0].decode("utf-8", "replace")
    except OSError as error:
        return f"unavailable:{error.errno}"


def _run(runner, argv):
    try:
        return runner(argv, capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.TimeoutExpired) as error:
        return None, str(error)


def inspect(*, model_path="/proc/device-tree/model", cmdline_path="/proc/cmdline",
            tty_path="/dev/ttyAMA0", runner=subprocess.run):
    """Return a fail-closed, JSON-safe report; injectable inputs aid offline tests."""
    checks = []

    def add(name, ok, detail):
        checks.append({"name": name, "ok": bool(ok), "detail": detail})

    model = _read(model_path).strip()
    add("pi5_model", model.startswith("Raspberry Pi 5 "), model)

    for gpio, function in ((14, "TXD0"), (15, "RXD0")):
        result = _run(runner, ["pinctrl", "get", str(gpio)])
        if isinstance(result, tuple):
            add(f"gpio{gpio}_mux", False, result[1])
        else:
            output = result.stdout.strip()
            selected = bool(result.returncode == 0 and re.search(
                rf"^\s*{gpio}:.*\b{function}\b", output, re.MULTILINE))
            add(f"gpio{gpio}_mux", selected, output or result.stderr.strip())

    try:
        info = os.stat(tty_path)
        tty_ok = stat.S_ISCHR(info.st_mode) and os.access(tty_path, os.R_OK)
        detail = f"{tty_path} -> {os.path.realpath(tty_path)}; character_device={stat.S_ISCHR(info.st_mode)}; readable={os.access(tty_path, os.R_OK)}"
    except OSError as error:
        tty_ok, detail = False, f"{tty_path}: unavailable:{error.errno}"
    add("uart0_tty", tty_ok, detail)

    cmdline = _read(cmdline_path).strip()
    tokens = cmdline.split()
    conflicts = [token for token in tokens if token.startswith("console=") and
                 token.split("=", 1)[1].split(",", 1)[0] in ("ttyAMA0", "serial0")]
    add("no_uart0_kernel_console", not cmdline.startswith("unavailable:") and
        not conflicts, "conflicts=" + repr(conflicts) if conflicts else
        "no ttyAMA0/serial0 console" if not cmdline.startswith("unavailable:") else cmdline)

    getty_states = {}
    getty_ok = True
    for unit in ("serial-getty@ttyAMA0.service", "serial-getty@serial0.service",
                 "getty@ttyAMA0.service"):
        result = _run(runner, ["systemctl", "is-active", unit])
        state = result[1] if isinstance(result, tuple) else \
            result.stdout.strip() or result.stderr.strip()
        getty_states[unit] = state
        getty_ok &= state == "inactive"
    add("no_uart0_getty", getty_ok, getty_states)

    return {"schema_version": 1, "device": "mtf02p", "platform": "pi5-gpio-uart0",
            "expected_header_pins": {"gpio14_txd0": 8, "gpio15_rxd0": 10},
            "checks": checks, "ready_to_open_tty": all(item["ok"] for item in checks),
            "electrical_level_verified": False, "sensor_protocol_verified": False,
            "control_qualified": False}


def main():
    report = inspect()
    print(json.dumps(report, separators=(",", ":")))
    return 0 if report["ready_to_open_tty"] else 2


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Receive-only MTF-02P Micolink/MSP-v2 capture to local, unqualified JSONL.

Never transmits configuration bytes, publishes network state, or feeds control.
The protocol must be selected on the module before physical use.
"""
import argparse
import errno
import fcntl
import json
import math
import os
import select
import signal
import stat
import sys
import termios
import threading
import time

from mtf02p import Acquisition
from mtf02p_msp import Acquisition as MspV2Acquisition
from check_mtf02p_gpio_uart0 import inspect as inspect_pi5_gpio_uart0
from read_imu_linux import BoundedOutput


class ReadOnlySerial:
    def __init__(self, path):
        self.fd = None
        self.exclusive = False
        try:
            self.fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
            info = os.fstat(self.fd)
            if not stat.S_ISCHR(info.st_mode):
                raise OSError(errno.ENOTTY, "not a character device")
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.exclusive = True
            settings = termios.tcgetattr(self.fd)
            settings[0] = settings[1] = settings[3] = 0
            settings[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB |
                             termios.CRTSCTS | termios.HUPCL)
            settings[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            settings[4] = settings[5] = termios.B115200
            settings[6][termios.VMIN], settings[6][termios.VTIME] = 1, 0
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
            termios.tcflush(self.fd, termios.TCIFLUSH)
            current = os.stat(path)
            if (current.st_dev, current.st_ino, current.st_rdev) != (info.st_dev, info.st_ino, info.st_rdev):
                raise OSError(errno.ENODEV, "device identity changed while opening")
            self.identity = {"resolved_path": os.path.realpath(path),
                             "major": os.major(info.st_rdev), "minor": os.minor(info.st_rdev),
                             "access": "receive_only_descriptor"}
        except termios.error as error:
            self.close()
            code = error.args[0] if error.args and isinstance(error.args[0], int) else errno.EIO
            raise OSError(code, "serial configuration failed") from error
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.fd is not None:
            if self.exclusive:
                try:
                    fcntl.ioctl(self.fd, termios.TIOCNXCL)
                except OSError:
                    pass
            os.close(self.fd)
            self.fd = None


def options(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    device = parser.add_mutually_exclusive_group(required=True)
    device.add_argument("--serial-device", help="explicit /dev/serial/by-id path; no scanning")
    device.add_argument("--pi5-gpio-uart0", action="store_true",
                        help="preflight GPIO14/15 and use /dev/ttyAMA0 (no broad tty override)")
    parser.add_argument("--allow-unstable-device", action="store_true",
                        help="deliberate opt-in for a direct UART/tty or test PTY")
    parser.add_argument("--stale-after-ms", type=int, default=200)
    parser.add_argument("--status-period-ms", type=int, default=250)
    parser.add_argument("--reconnect-ms", type=int, default=1000)
    parser.add_argument("--queue-bytes", type=int, default=65536)
    parser.add_argument("--include-raw-chunks", action="store_true",
                        help="also record received bytes for protocol identification/replay")
    parser.add_argument("--protocol", choices=("micolink", "msp-v2"), default="micolink",
                        help="expected sensor output; does not configure the module")
    parser.add_argument("--duration-s", type=float,
                        help="finite capture duration; otherwise continuous")
    args = parser.parse_args(argv)
    if args.pi5_gpio_uart0:
        if args.allow_unstable_device:
            parser.error("--pi5-gpio-uart0 cannot be combined with --allow-unstable-device")
        args.serial_device = "/dev/ttyAMA0"
    else:
        args.serial_device = os.path.normpath(args.serial_device)
        if not os.path.isabs(args.serial_device):
            parser.error("serial-device must be an absolute path")
        if (not args.allow_unstable_device and
                os.path.dirname(args.serial_device) != "/dev/serial/by-id"):
            parser.error("use a by-id device or opt into --allow-unstable-device")
    for name, low, high in (("stale_after_ms", 1, 60000),
                            ("status_period_ms", 10, 60000),
                            ("reconnect_ms", 10, 60000),
                            ("queue_bytes", 4096, 1048576)):
        if not low <= getattr(args, name) <= high:
            parser.error(f"{name.replace('_', '-')} must be in {low}..{high}")
    if args.duration_s is not None and (not math.isfinite(args.duration_s)
                                        or not 0 < args.duration_s <= 86400):
        parser.error("duration-s must be finite and in (0, 86400]")
    return args


def run(args, stopping):
    acquisition_type = MspV2Acquisition if args.protocol == "msp-v2" else Acquisition
    acquisition = acquisition_type(args.serial_device, args.stale_after_ms)
    output = BoundedOutput(sys.stdout.fileno(), args.queue_bytes)
    serial = None
    start = time.monotonic_ns()
    deadline = start + int(args.duration_s * 1e9) if args.duration_s is not None else None
    retry_at = next_status = start
    exit_code = 0
    try:
        output.publish(acquisition.record(
            "startup", start, time.time_ns(), read_only=True,
            sensor_settings="unchanged_unknown", mounting="not_established"))
        while not stopping.is_set():
            now = time.monotonic_ns()
            if deadline is not None and now >= deadline:
                break
            if output.statistics()["error"]:
                exit_code = 1
                break
            if serial is None and now >= retry_at:
                try:
                    serial = ReadOnlySerial(args.serial_device)
                    output.publish(acquisition.connect(time.monotonic_ns(), time.time_ns(),
                                                       serial.identity))
                except OSError as error:
                    output.publish(acquisition.record(
                        "open_failure", time.monotonic_ns(), time.time_ns(),
                        reason="device_busy" if error.errno in (errno.EBUSY, errno.EAGAIN)
                        else f"open_failed:{error.errno or 'serial_configuration'}"))
                retry_at = time.monotonic_ns() + args.reconnect_ms * 1_000_000
            now = time.monotonic_ns()
            if now >= next_status:
                output.publish(acquisition.status(now, time.time_ns()))
                next_status = now + args.status_period_ms * 1_000_000
            waits = [50_000_000, max(0, next_status - now)]
            if deadline is not None:
                waits.append(max(0, deadline - now))
            if serial is None:
                waits.append(max(0, retry_at - now))
                stopping.wait(min(waits) / 1e9)
                continue
            poller = select.poll()
            poller.register(serial.fd, select.POLLIN | select.POLLERR | select.POLLHUP | select.POLLNVAL)
            events = poller.poll(max(1, math.ceil(min(waits) / 1e6)))
            if not events:
                continue
            try:
                if events[0][1] & (select.POLLERR | select.POLLHUP | select.POLLNVAL):
                    raise OSError(errno.ENODEV, "serial disconnect")
                data = os.read(serial.fd, 4096)
                if not data:
                    raise OSError(errno.ENODEV, "serial EOF")
                receipt_ns, unix_ns = time.monotonic_ns(), time.time_ns()
                if args.include_raw_chunks:
                    output.publish(acquisition.record("raw_chunk", receipt_ns, unix_ns,
                                                      wire_hex=data.hex()))
                for record in acquisition.ingest(data, receipt_ns, unix_ns):
                    output.publish(record)
            except BlockingIOError:
                continue
            except OSError as error:
                serial.close()
                serial = None
                output.discard_pending_epoch()
                output.publish(acquisition.disconnect(time.monotonic_ns(), time.time_ns(),
                                                      f"serial_lost:{error.errno or 'read_error'}"))
                retry_at = time.monotonic_ns() + args.reconnect_ms * 1_000_000
    finally:
        if serial:
            serial.close()
        if acquisition.connected:
            output.publish(acquisition.disconnect(time.monotonic_ns(), time.time_ns(),
                                                  "reader_stopped"))
        output.publish(acquisition.status(time.monotonic_ns(), time.time_ns()))
        output.stop()
        if output.statistics()["error"]:
            print("MTF-02P output failed; serial port released", file=sys.stderr)
            exit_code = 1
    return exit_code


def main(argv=None):
    args = options(argv)
    if args.pi5_gpio_uart0:
        report = inspect_pi5_gpio_uart0()
        if not report["ready_to_open_tty"]:
            print("Pi 5 GPIO UART0 preflight failed: " + json.dumps(report), file=sys.stderr)
            return 2
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    return run(args, stopping)


if __name__ == "__main__":
    raise SystemExit(main())

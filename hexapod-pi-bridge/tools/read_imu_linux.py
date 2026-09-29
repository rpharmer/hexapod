#!/usr/bin/env python3
"""Read-only Linux/Pi Yahboom IMU acquisition, with local JSONL output only.

No device commands, network transport, estimator input or actuator interface.
Host receipt times and structural freshness are not sensor/control qualification.
"""
import argparse
from collections import Counter, deque
import errno
import fcntl
import json
import math
import os
import select
import signal
import stat
import struct
import sys
import termios
import threading
import time
import uuid

from yahboom_imu import Decoder


CHANNELS = ("0x04", "0x16", "0x26", "0x32")
READ_BYTES = 4096


class Acquisition:
    """Per-connection data; age is computed only from the monotonic clock."""
    def __init__(self, device, stale_ns, *, expect_barometer=False):
        self.device = device
        self.stale_ns = stale_ns
        self.required = CHANNELS if expect_barometer else CHANNELS[:3]
        self.stream_id = uuid.uuid4().hex
        self.epoch = self.sequence = self.frame_sequence = 0
        self.connected = False
        self.decoder = None
        self.channels = {}
        self.counts = Counter()
        self.bytes_received = 0
        self.reason = "not_connected"
        self.last_clock = 0

    def record(self, record_type, now, unix_ns, **fields):
        if now < self.last_clock:
            raise ValueError("monotonic clock regressed")
        self.last_clock = now
        self.sequence += 1
        return {"schema_version": 1, "format": "hexapod_imu_acquisition",
                "record": record_type, "stream_id": self.stream_id, "epoch": self.epoch,
                "record_sequence": self.sequence, "receipt_monotonic_ns": now,
                "receipt_unix_ns": unix_ns, "device": self.device,
                "frame": "sensor_unmapped", "qualified_for_control": False, **fields}

    def connect(self, now, unix_ns, identity):
        if self.connected:
            raise ValueError("connection already active")
        self.epoch += 1
        self.frame_sequence = 0
        self.channels.clear()
        self.decoder = Decoder(include_wire=True, include_invalid=True)
        self.connected = True
        self.reason = None
        return self.record("connection", now, unix_ns, event="connected", identity=identity,
                           baud=115200, required_channels=list(self.required),
                           stale_after_ms=self.stale_ns / 1e6,
                           timing="host receipt, not device acquisition; clocks not synchronised to server")

    def disconnect(self, now, unix_ns, reason):
        partial = len(self.decoder.buffer) if self.decoder else 0
        if self.decoder:
            self.counts.update(self.decoder.counts)
        self.decoder = None
        self.connected = False
        self.channels.clear()
        self.reason = reason
        return self.record("connection", now, unix_ns, event="disconnected", reason=reason,
                           discarded_partial_bytes=partial)

    def ingest(self, data, now, unix_ns):
        if not self.connected:
            raise ValueError("data outside a connection epoch")
        if now < self.last_clock:
            raise ValueError("monotonic clock regressed")
        self.bytes_received += len(data)
        output = []
        for sample in self.decoder.feed(data, now):
            self.frame_sequence += 1
            kind, values = sample["kind"], sample["values"]
            invalid = sample.get("invalid_reason")
            if kind == "0x16" and values is not None and not any(values.values()):
                invalid = "zero_quaternion"
            if kind in CHANNELS:
                self.channels[kind] = {"receipt_ns": now, "valid": invalid is None,
                                       "invalid_reason": invalid,
                                       "frame_sequence": self.frame_sequence}
            output.append(self.record(
                "invalid_frame" if invalid else "sample" if kind in CHANNELS else "diagnostic",
                now, unix_ns, kind=kind, frame_sequence=self.frame_sequence,
                wire_hex=sample["wire_hex"], values=None if invalid else values,
                invalid_reason=invalid))
        return output

    def status_fields(self, now, output_stats):
        if now < self.last_clock:
            raise ValueError("monotonic clock regressed")
        channels = {}
        for kind in CHANNELS:
            previous = self.channels.get(kind)
            age = now - previous["receipt_ns"] if previous else None
            if age is not None and age < 0:
                raise ValueError("negative sample age")
            state = ("disconnected" if not self.connected else "missing" if previous is None
                     else "invalid" if not previous["valid"]
                     else "fresh" if age < self.stale_ns else "stale")
            channels[kind] = {"state": state, "required": kind in self.required,
                              "receipt_age_ms": age / 1e6 if age is not None else None,
                              "last_frame_sequence": previous["frame_sequence"] if previous else None,
                              "invalid_reason": previous["invalid_reason"] if previous else None}
        states = {channels[k]["state"] for k in self.required}
        health = ("disconnected" if not self.connected else "invalid" if "invalid" in states
                  else "stale" if "stale" in states else "waiting" if "missing" in states else "fresh")
        counts = self.counts + (self.decoder.counts if self.decoder else Counter())
        return {"connection": "connected" if self.connected else "disconnected",
                "inertial_stream": health, "reason": self.reason, "channels": channels,
                "bytes_received": self.bytes_received, "decoder_counts": dict(counts),
                "parser_buffer_bytes": len(self.decoder.buffer) if self.decoder else 0,
                "output": output_stats}

    def status(self, now, unix_ns, output_stats):
        return self.record("status", now, unix_ns, **self.status_fields(now, output_stats))


class BoundedOutput:
    """Reader never waits for writes. Queue plus one in-flight record is bounded.

    Overflow drops oldest whole queued records, not a partially written line.
    Every record carries epoch/sequence; a future consumer must enforce them.
    """
    def __init__(self, fd, max_bytes, *, write=os.write):
        self.fd, self.max_bytes, self.write = fd, max_bytes, write
        self.condition = threading.Condition()
        self.queue = deque()
        self.queued_bytes = self.peak_bytes = self.dropped = self.written = 0
        self.epoch_drops = self.inflight_bytes = 0
        self.error = None
        self.closed = False
        self.thread = threading.Thread(target=self._run, daemon=True, name="imu-jsonl-writer")
        self.thread.start()

    def publish(self, record):
        data = (json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n").encode()
        with self.condition:
            if self.closed or self.error or len(data) > self.max_bytes:
                self.dropped += 1
                return False
            while self.queue and self.queued_bytes + len(data) > self.max_bytes:
                self.queued_bytes -= len(self.queue.popleft())
                self.dropped += 1
            self.queue.append(data)
            self.queued_bytes += len(data)
            self.peak_bytes = max(self.peak_bytes, self.queued_bytes)
            self.condition.notify()
            return True

    def discard_pending_epoch(self):
        with self.condition:
            self.epoch_drops += len(self.queue)
            self.dropped += len(self.queue)
            self.queue.clear()
            self.queued_bytes = 0

    def statistics(self):
        with self.condition:
            return {"queue_limit_bytes": self.max_bytes, "queued_bytes": self.queued_bytes,
                    "peak_queued_bytes": self.peak_bytes, "inflight_bytes": self.inflight_bytes,
                    "dropped_records": self.dropped, "epoch_discarded_records": self.epoch_drops,
                    "written_records": self.written, "error": self.error}

    def _run(self):
        while True:
            with self.condition:
                while not self.queue and not self.closed:
                    self.condition.wait()
                if not self.queue:
                    return
                data = self.queue.popleft()
                self.queued_bytes -= len(data)
                self.inflight_bytes = len(data)
            offset = 0
            try:
                while offset < len(data):
                    try:
                        count = self.write(self.fd, data[offset:])
                    except InterruptedError:
                        continue
                    except BlockingIOError:
                        if self.closed:
                            raise OSError("output would block during shutdown")
                        select.select([], [self.fd], [], 0.05)
                        continue
                    if count <= 0:
                        raise OSError("output write made no progress")
                    offset += count
            except OSError as error:
                with self.condition:
                    self.error = f"output_error:{error.errno or 'write_failed'}"
                    self.dropped += len(self.queue) + 1
                    self.queue.clear()
                    self.queued_bytes = self.inflight_bytes = 0
                return
            with self.condition:
                self.written += 1
                self.inflight_bytes = 0

    def stop(self, timeout=0.25):
        with self.condition:
            self.closed = True
            self.condition.notify()
        self.thread.join(timeout)
        # A permanently blocked sink cannot hold the device open or prevent exit.
        # Final output is best-effort; an in-flight partial line may be incomplete.
        with self.condition:
            self.dropped += len(self.queue)
            self.queue.clear()
            self.queued_bytes = 0


class LinuxSerial:
    """Receive-only descriptor: serial write(2) is denied by O_RDONLY."""
    def __init__(self, path, *, allow_unstable=False):
        self.fd = None
        self.exclusive = False
        self.identity = None
        try:
            self.fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
            info = os.fstat(self.fd)
            if not stat.S_ISCHR(info.st_mode):
                raise OSError(errno.ENOTTY, "not a character device")
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.exclusive = True
            config = termios.tcgetattr(self.fd)
            config[0] = config[1] = config[3] = 0  # Raw input/output, including no echo.
            config[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB |
                           termios.CRTSCTS | termios.HUPCL)
            config[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            config[4] = config[5] = termios.B115200
            config[6][termios.VMIN], config[6][termios.VTIME] = 1, 0
            termios.tcsetattr(self.fd, termios.TCSANOW, config)
            modem = "dtr_rts_cleared"
            try:
                fcntl.ioctl(self.fd, termios.TIOCMBIC,
                            struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS))
            except OSError as error:
                if not (allow_unstable and os.path.realpath(path).startswith("/dev/pts/")
                        and error.errno == errno.ENOTTY):
                    raise
                modem = "unsupported_on_test_pty"
            termios.tcflush(self.fd, termios.TCIFLUSH)  # Discard pre-epoch input, never output.
            current = os.stat(path)
            if (current.st_dev, current.st_ino, current.st_rdev) != (info.st_dev, info.st_ino, info.st_rdev):
                raise OSError(errno.ENODEV, "device identity changed while opening")
            self.identity = {"resolved_path": os.path.realpath(path),
                             "major": os.major(info.st_rdev), "minor": os.minor(info.st_rdev),
                             "modem_control": modem, "access": "receive_only_descriptor"}
        except termios.error as error:
            # termios.error is not an OSError in Python. Treat unplug/config
            # failures like other open failures, after releasing our ownership.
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
    parser.add_argument("--serial-device", required=True, help="explicit /dev/serial/by-id path; no scanning")
    parser.add_argument("--allow-unstable-device", action="store_true",
                        help="explicit bench opt-in for direct tty/PTY paths")
    parser.add_argument("--stale-after-ms", type=int, default=200,
                        help="host receipt freshness policy, 1..60000, default 200; not a control guarantee")
    parser.add_argument("--status-period-ms", type=int, default=250, help="periodic status, 10..60000, default 250")
    parser.add_argument("--reconnect-ms", type=int, default=1000, help="retry interval, 10..60000, default 1000")
    parser.add_argument("--queue-bytes", type=int, default=65536, help="output queue bound, 4096..1048576")
    parser.add_argument("--expect-barometer", action="store_true", help="also require fresh 10-axis barometer packets")
    parser.add_argument("--duration-s", type=float, help="optional finite positive bench duration; otherwise continuous")
    args = parser.parse_args(argv)
    args.serial_device = os.path.normpath(args.serial_device)
    if not os.path.isabs(args.serial_device):
        parser.error("serial-device must be an absolute path")
    if not args.allow_unstable_device and os.path.dirname(args.serial_device) != "/dev/serial/by-id":
        parser.error("use a by-id device or deliberately opt into --allow-unstable-device for bench tests")
    for field, low, high in (("stale_after_ms", 1, 60000), ("status_period_ms", 10, 60000),
                             ("reconnect_ms", 10, 60000), ("queue_bytes", 4096, 1048576)):
        if not low <= getattr(args, field) <= high:
            parser.error(f"{field.replace('_', '-')} must be in {low}..{high}")
    if args.duration_s is not None and (not math.isfinite(args.duration_s) or not 0 < args.duration_s <= 86400):
        parser.error("duration-s must be finite and in (0, 86400]")
    return args


def run(args, stopping):
    acquisition = Acquisition(args.serial_device, args.stale_after_ms * 1_000_000,
                              expect_barometer=args.expect_barometer)
    output = BoundedOutput(sys.stdout.fileno(), args.queue_bytes)
    serial = None
    start = time.monotonic_ns()
    deadline = start + int(args.duration_s * 1e9) if args.duration_s is not None else None
    retry_at = next_status = start
    last_signature = None
    exit_code = 0
    try:
        output.publish(acquisition.record("startup", start, time.time_ns(), read_only=True,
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
                    serial = LinuxSerial(args.serial_device, allow_unstable=args.allow_unstable_device)
                    output.publish(acquisition.connect(time.monotonic_ns(), time.time_ns(), serial.identity))
                except OSError as error:
                    acquisition.reason = ("device_busy" if error.errno in (errno.EBUSY, errno.EAGAIN)
                                          else f"open_failed:{error.errno or 'serial_configuration'}")
                retry_at = time.monotonic_ns() + args.reconnect_ms * 1_000_000
            now = time.monotonic_ns()
            status = acquisition.status_fields(now, output.statistics())
            signature = (status["connection"], status["reason"],
                         tuple(c["state"] for c in status["channels"].values()))
            if signature != last_signature or now >= next_status:
                output.publish(acquisition.record("status", now, time.time_ns(), **status))
                last_signature = signature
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
                data = os.read(serial.fd, READ_BYTES)
                if not data:
                    raise OSError(errno.ENODEV, "serial EOF")
                for record in acquisition.ingest(data, time.monotonic_ns(), time.time_ns()):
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
            output.publish(acquisition.disconnect(time.monotonic_ns(), time.time_ns(), "reader_stopped"))
        output.publish(acquisition.status(time.monotonic_ns(), time.time_ns(), output.statistics()))
        output.stop()
        if output.statistics()["error"]:
            print("IMU output closed/failed; reader stopped and serial port released", file=sys.stderr)
            exit_code = 1
    return exit_code


def main(argv=None):
    args = options(argv)
    stopping = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopping.set())
    return run(args, stopping)


if __name__ == "__main__":
    raise SystemExit(main())

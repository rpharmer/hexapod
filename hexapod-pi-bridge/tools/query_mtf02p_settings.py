#!/usr/bin/env python3
"""Bounded MTF-02 family identity/settings read; never sends SET or reset.

Independent implementation of the official MicoAssistant read exchange.
AUTO output can temporarily change format in response to a heartbeat even
without SET commands. Run only with acquisition/control consumers stopped.
Default is dry-run. The existing acquisition reader remains receive-only.
Live access is restricted to preflighted Pi 5 UART0; PTYs are for tests only.
"""
import argparse
from collections import Counter
import fcntl
import json
import os
import re
import select
import statistics
import struct
import subprocess
import sys
import termios
import time

from check_mtf02p_gpio_uart0 import inspect
from mtf02p_msp import MspV2Decoder

SOURCE = "https://micoair.cn/assistant/assets/index-BHmxjaQJ.js"
SOURCE_SHA256 = "4b64a152e45238330ef6da63832b04f72af661044c5ccc52a444d442295a43fb"


def read_packet(kind, sequence, system_id=0, unix_ms=0):
    """Fixed transmit allowlist, not a general-purpose command encoder."""
    if not 0 <= sequence <= 255 or not 0 <= system_id <= 255:
        raise ValueError("invalid sequence/system ID")
    if kind == "heartbeat":
        message = 1
        payload = struct.pack("<I5BI", unix_ms & 0xffffffff, 30, 0, 1, 0, 1, 0)
    elif kind == "get_params_1":
        message, payload = 2, b"\x01\x00"
    else:
        raise ValueError("only heartbeat and GET_PARAMS_1 are allowed")
    prefix = bytes((239, 1, system_id, message, sequence, len(payload))) + payload
    return prefix + bytes((sum(prefix) & 255,))


class Frames:
    def __init__(self):
        self.buffer = bytearray()
        self.counts = Counter()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while self.buffer:
            start = self.buffer.find(b"\xef")
            if start < 0:
                self.buffer.clear()
                break
            del self.buffer[:start]
            if len(self.buffer) < 6:
                break
            length = self.buffer[5]
            if length > 100:
                self.counts["bad_length"] += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < length + 7:
                break
            frame = bytes(self.buffer[:length + 7])
            if sum(frame[:-1]) & 255 != frame[-1]:
                self.counts["bad_checksum"] += 1
                del self.buffer[0]
                continue
            del self.buffer[:length + 7]
            frames.append({"device_id": frame[1], "system_id": frame[2],
                           "message_id": frame[3], "sequence": frame[4],
                           "payload": frame[6:-1], "wire_hex": frame.hex()})
        return frames


def settings(payload):
    if len(payload) < 12 or payload[:2] != b"\x01\x00":
        raise ValueError("not a complete GET_PARAMS_1 acknowledgement")
    values = struct.unpack_from("<BBBHBBBBB", payload, 2)
    names = ("output_protocol", "uart_baud_rate_code", "flow_direction",
             "flow_scale_raw", "id", "range_frequency_code", "range_orientation",
             "interface_type", "query_mode")
    result = dict(zip(names, values))
    result.update(raw_params_hex=payload[2:].hex(), range_offset_exposed=False,
                  flow_scale_multiplier=result["flow_scale_raw"] * 0.01)
    result["output_protocol_name"] = {0: "MicoLink", 1: "MSP", 2: "MAVLink (APM)",
                                      3: "MAVLink (PX4)", 4: "AUTO"}.get(values[0], "unknown")
    result["range_frequency_hz"] = dict(enumerate((800, 400, 200, 100, 50, 25, 10, 5))).get(values[5])
    for index, name in ((12, "mav_system_id"), (13, "mav_component_id")):
        result[name] = payload[index] if len(payload) > index else None
    result["unparsed_extension_hex"] = payload[14:].hex()
    return result


class Exchange:
    def __init__(self):
        self.identity = self.params = None
        self.query_sent = False

    def accept(self, frame):
        payload = frame["payload"]
        if frame["device_id"] != 15:
            return None
        if frame["message_id"] == 1 and len(payload) >= 13 and payload[4] == 3:
            if self.identity is None:
                self.identity = {"device_id": 15, "system_id": frame["system_id"],
                                 "product_model": 3, "product_family": "MTF-02",
                                 "p_variant_independently_identified": False,
                                 "hardware_version_raw": payload[5],
                                 "software_version": f"{payload[8]}.{payload[7]}.{payload[6]}",
                                 "wire_hex": frame["wire_hex"]}
                return "identity"
        if (self.query_sent and self.identity is not None and frame["message_id"] == 3
                and frame["system_id"] == self.identity["system_id"]):
            try:
                self.params = settings(payload)
                return "settings"
            except ValueError:
                pass
        return None


def audit_ranges(chunks):
    """Offline dual-format replay; neither decoder changes device settings."""
    frames, msp = Frames(), MspV2Decoder()
    ranges = {phase: {protocol: [] for protocol in ("msp-v2", "micolink")}
              for phase in ("before", "query", "after")}
    messages, transitions = Counter(), []
    last_protocol = None
    for chunk in chunks:
        data = bytes.fromhex(chunk["wire_hex"])
        samples = [("msp-v2", sample["distance_mm"]) for sample in msp.feed(data)
                   if sample["kind"] == "range"]
        for frame in frames.feed(data):
            messages[f"{frame['message_id']}:{len(frame['payload'])}"] += 1
            if (frame["device_id"] == 15 and frame["message_id"] == 81
                    and len(frame["payload"]) == 20):
                samples.append(("micolink", struct.unpack_from("<I", frame["payload"], 4)[0]))
        for protocol, distance in samples:
            ranges[chunk["phase"]][protocol].append(distance)
            if protocol != last_protocol:
                transitions.append({"elapsed_s": chunk["elapsed_s"], "protocol": protocol})
                last_protocol = protocol
    return {"micolink_counts": dict(frames.counts), "micolink_messages": dict(messages),
            "msp_counts": dict(msp.counts), "range_protocol_transitions": transitions,
            "range_statistics": {phase: {protocol: {"count": len(values),
                "median_mm": statistics.median(values) if values else None,
                "min_mm": min(values) if values else None,
                "max_mm": max(values) if values else None}
                for protocol, values in protocols.items()} for phase, protocols in ranges.items()},
            "noise_counter_note": "Parallel decoders count the other protocol as noise; not a transport-loss count."}


def probe(fd, duration_s=7):
    if not 0.5 <= duration_s <= 8:
        raise ValueError("duration must be bounded to 0.5..8 seconds")
    exchange, frames = Exchange(), Frames()
    start = time.monotonic()
    report = {"schema_version": 1, "format": "hexapod_mtf02p_settings_query",
              "source": SOURCE, "source_sha256": SOURCE_SHA256,
              "started_unix_ns": time.time_ns(), "transmitted": [], "received": [],
              "settings_writes": 0, "qualified_for_control": False}
    query_start, query_end = duration_s * 2 / 7, duration_s * 5 / 7
    next_heartbeat, seq = query_start, 0

    def transmit(kind, now, system_id=0):
        nonlocal seq
        wire = read_packet(kind, seq, system_id, int(time.time() * 1000))
        # Frames are tiny; reject partial writes rather than completing a command later.
        if os.write(fd, wire) != len(wire):
            raise OSError("partial settings-query write")
        report["transmitted"].append({"kind": kind, "elapsed_s": now,
                                      "wire_hex": wire.hex()})
        seq = (seq + 1) & 255

    while (now := time.monotonic() - start) < duration_s:
        phase = "before" if now < query_start else "after" if now >= query_end else "query"
        if query_start <= now < query_end and now >= next_heartbeat:
            transmit("heartbeat", now)
            next_heartbeat = now + 1
        if not select.select([fd], [], [], min(0.05, duration_s - now))[0]:
            continue
        data = os.read(fd, 4096)
        if not data:
            raise OSError("UART disconnected")
        if sum(len(chunk["wire_hex"]) // 2 for chunk in report["received"]) + len(data) > 262144:
            raise OSError("capture byte budget exceeded")
        report["received"].append({"elapsed_s": time.monotonic() - start,
                                   "phase": phase, "wire_hex": data.hex()})
        for frame in frames.feed(data):
            event = exchange.accept(frame) if phase == "query" else None
            if event == "identity" and not exchange.query_sent:
                transmit("get_params_1", time.monotonic() - start,
                         exchange.identity["system_id"])
                exchange.query_sent = True
    report.update(identity=exchange.identity, settings=exchange.params,
                  status="settings_read" if exchange.params is not None else
                  "identity_only" if exchange.identity is not None else "no_micolink_identity",
                  duration_s=time.monotonic() - start, **audit_ranges(report["received"]))
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute-read-query", action="store_true")
    parser.add_argument("--test-pty", help="test-only /dev/pts/N, never a hardware tty")
    args = parser.parse_args(argv)
    if args.test_pty and not re.fullmatch(r"/dev/pts/[0-9]+", args.test_pty):
        parser.error("test-pty must be /dev/pts/N")
    if not args.execute_read_query:
        print(json.dumps({"status": "dry_run", "transmit_allowlist": ["heartbeat", "GET_PARAMS_1"],
                          "query_requires_fresh_mtf02_identity": True, "settings_writes": 0}))
        return 0
    if not args.test_pty:
        states = [subprocess.run(["systemctl", "is-active", unit], capture_output=True,
                                 text=True, timeout=3).stdout.strip() for unit in
                  ("hexapod-pi-bridge.service", "hexapod-pi-bridge-drive.service")]
        if states != ["inactive", "inactive"]:
            print(json.dumps({"status": "services_not_inactive", "states": states}))
            return 2
        preflight = inspect()
        if not preflight["ready_to_open_tty"]:
            print(json.dumps({"status": "preflight_rejected", "preflight": preflight}))
            return 2
    fd, saved, exclusive = None, None, False
    try:
        fd = os.open(args.test_pty or "/dev/ttyAMA0", os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        saved = termios.tcgetattr(fd)
        config = termios.tcgetattr(fd)
        config[0] = config[1] = config[3] = 0
        config[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS | termios.HUPCL)
        config[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        config[4] = config[5] = termios.B115200
        config[6][termios.VMIN], config[6][termios.VTIME] = 1, 0
        termios.tcsetattr(fd, termios.TCSANOW, config)
        termios.tcflush(fd, termios.TCIFLUSH)
        report = probe(fd)
        print(json.dumps(report))
        return 0 if report["status"] == "settings_read" else 3
    except (OSError, termios.error) as error:
        print(json.dumps({"status": "query_error", "error": str(error), "qualified_for_control": False}))
        return 2
    finally:
        if fd is not None:
            try:
                if saved is not None:
                    termios.tcsetattr(fd, termios.TCSANOW, saved)
            finally:
                try:
                    if exclusive:
                        fcntl.ioctl(fd, termios.TIOCNXCL)
                finally:
                    os.close(fd)


if __name__ == "__main__":
    sys.exit(main())

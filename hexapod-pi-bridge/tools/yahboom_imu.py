#!/usr/bin/env python3
"""Offline decoder and configuration preview for Yahboom's 7e 23 protocol.

No device writes, estimator injection, quaternion normalisation or mounting
rotation. Receipt time is a host timestamp, not a sensor acquisition time.
"""
import argparse
import bisect
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct


LENGTHS = {0x01: 8, 0x04: 23, 0x16: 21, 0x26: 17, 0x32: 21, 0x81: 7}
VERSION_QUERY = bytes.fromhex("7e230780010029")
MAGNETOMETER_CALIBRATION_START = bytes.fromhex("7e230771015f79")
COMMAND_CAPTURE_MODES = frozenset(("firmware-query", "magnetometer-calibration",
                                   "report-rate-configuration", "algorithm-configuration"))


def _setting_command(function, value):
    body = bytes((0x7e, 0x23, 0, function, value, 0x5f))
    body = body[:2] + bytes((len(body) + 1,)) + body[3:]
    return body + bytes((sum(body) & 255,))


def encode_report_rate(rate_hz):
    """Encode only documented integer output rates; never silently clamp."""
    if type(rate_hz) is not int or not 10 <= rate_hz <= 100:
        raise ValueError("report rate must be an integer in 10..100 Hz")
    return _setting_command(0x60, rate_hz)


def encode_algorithm(algorithm):
    """Encode a request, not readback; switching requires a 9/10-axis module."""
    if type(algorithm) is not int or algorithm not in (6, 9):
        raise ValueError("algorithm must be integer 6 or 9")
    return _setting_command(0x61, algorithm)


def configuration_preview(*, report_rate_hz=None, algorithm=None):
    if (report_rate_hz is None) == (algorithm is None):
        raise ValueError("preview exactly one of report rate or algorithm")
    rate = report_rate_hz is not None
    command = encode_report_rate(report_rate_hz) if rate else encode_algorithm(algorithm)
    return {"schema_version": 1, "mode": "configuration-preview",
            "setting": "report_rate_hz" if rate else "algorithm",
            "requested": report_rate_hz if rate else algorithm,
            "command_hex": command.hex().upper(), "command_bytes": len(command),
            "opens_port": False, "transmits": False,
            "status": "preview_only", "module_acknowledgement": "not_documented",
            "serial_readback_available": False,
            "hardware_requirement": "IMU-Sensor family" if rate else "9_or_10_axis_module",
            "limit": "encoding preview only; no device setting was applied or confirmed"}


def _capture_command(header):
    mode = header.get("mode")
    if mode == "report-rate-configuration":
        if "requested_algorithm" in header:
            raise ValueError("capture must describe only one configuration request")
        return encode_report_rate(header.get("requested_report_rate_hz")), "command_hex"
    if mode == "algorithm-configuration":
        if "requested_report_rate_hz" in header:
            raise ValueError("capture must describe only one configuration request")
        return encode_algorithm(header.get("requested_algorithm")), "command_hex"
    return {"firmware-query": (VERSION_QUERY, "query_hex"),
            "magnetometer-calibration": (MAGNETOMETER_CALIBRATION_START, "command_hex")
            }.get(mode, (None, None))


def configuration_evidence(header, transmission, samples):
    """No-ack setters remain unconfirmed even if observed cadence matches."""
    rate = header["mode"] == "report-rate-configuration"
    result = {"setting": "report_rate_hz" if rate else "algorithm",
              "requested": header["requested_report_rate_hz"] if rate else header["requested_algorithm"],
              "status": "requested_unconfirmed", "transmission_recorded": True,
              "module_acknowledgement": "not_documented", "serial_readback_available": False,
              "limit": "host transmit evidence is not module acceptance, readback or persistence"}
    if not rate:
        result["hardware_requirement"] = "9_or_10_axis_module"
        return result
    channels = defaultdict(list)
    for sample in samples:
        if (sample["receipt_ns"] >= transmission["elapsed_ns"] and
                sample["kind"] in ("0x04", "0x16", "0x26", "0x32")):
            channels[sample["kind"]].append(sample["receipt_ns"] / 1e9)
    result["observed_post_command_receipt_cadence"] = {}
    for kind, times in sorted(channels.items()):
        if any(b < a for a, b in zip(times, times[1:])):
            raise ValueError("non-monotonic configuration receipt times")
        span = times[-1] - times[0]
        estimate = (len(times) - 1) / span if span > 0 else None
        result["observed_post_command_receipt_cadence"][kind] = {
            "packets": len(times), "receipt_groups": len(set(times)),
            "repeated_receipts": len(times) - len(set(times)), "span_s": span,
            "interval_rate_estimate_hz": estimate,
            "difference_from_requested_hz": estimate - result["requested"] if estimate is not None else None,
            "max_receipt_gap_s": max((b - a for a, b in zip(times, times[1:])), default=0)}
    result["cadence_limit"] = ("host receipt estimates, not sensor sampling frequency; "
                               "buffered pre-command acquisitions may arrive after transmission; "
                               "batching, gaps and settling are not filtered or a qualification gate")
    return result


class Decoder:
    def __init__(self, *, include_wire=False, include_invalid=False):
        self.buffer = bytearray()
        self.counts = Counter()
        self.include_wire = include_wire
        self.include_invalid = include_invalid

    def feed(self, data, receipt_ns):
        self.buffer.extend(data)
        output = []
        while self.buffer:
            start = self.buffer.find(b"\x7e\x23")
            if start < 0:
                keep = int(self.buffer[-1] == 0x7e)
                self.counts["discarded_bytes"] += len(self.buffer) - keep
                self.buffer[:] = self.buffer[-1:] if keep else b""
                break
            self.counts["discarded_bytes"] += start
            del self.buffer[:start]
            if len(self.buffer) < 4:
                break
            length, kind = self.buffer[2:4]
            if length < 5 or (kind in LENGTHS and length != LENGTHS[kind]):
                self.counts["length_errors"] += 1
                del self.buffer[0]
                continue
            if len(self.buffer) < length:
                break
            frame = bytes(self.buffer[:length])
            if sum(frame[:-1]) & 255 != frame[-1]:
                self.counts["checksum_errors"] += 1
                del self.buffer[0]
                continue
            del self.buffer[:length]
            self.counts["checksum_valid_frames"] += 1
            values = self.decode(kind, frame[4:-1])
            if values is None:
                self.counts["unknown_frames"] += 1
                continue
            if not all(math.isfinite(v) for v in values.values()):
                self.counts["nonfinite_frames"] += 1
                if self.include_invalid:
                    output.append({"kind": f"0x{kind:02x}", "receipt_ns": receipt_ns,
                                   "wire_hex": frame.hex(), "values": None,
                                   "invalid_reason": "nonfinite_values"})
                continue
            sample = {"kind": f"0x{kind:02x}", "receipt_ns": receipt_ns, "values": values}
            if self.include_wire:
                sample["wire_hex"] = frame.hex()
            output.append(sample)
        return output

    @staticmethod
    def decode(kind, payload):
        if kind == 0x04:
            raw = struct.unpack("<9h", payload)
            scales = (16 / 32767 * 9.80665, 2000 / 32767 * math.pi / 180,
                      800 / 32767)
            names = ("accel_m_s2", "gyro_rad_s", "mag_vendor_scaled")
            return {f"{names[group]}_{axis}": raw[3 * group + i] * scales[group]
                    for group in range(3) for i, axis in enumerate("xyz")}
        names = {0x16: ("quat_w", "quat_x", "quat_y", "quat_z"),
                 0x26: ("roll_rad", "pitch_rad", "yaw_rad"),
                 0x32: ("baro_relative_height_m", "temperature_c", "pressure_pa",
                        "reference_pressure_pa")}.get(kind)
        if names:
            return dict(zip(names, struct.unpack("<" + "f" * len(names), payload)))
        if kind == 0x01:
            return dict(zip(("version_major", "version_minor", "version_patch"), payload))
        if kind == 0x81:
            return dict(zip(("status_function", "status"), payload))
        return None


def summarize(samples, decoder, header, capture_seconds):
    channels = defaultdict(list)
    for sample in samples:
        channels[sample["kind"]].append(sample)
    result = {"schema_version": 1, "source": header,
              "capture_seconds": capture_seconds,
              "timestamp_convention": "host chunk receipt; not acquisition or per-packet time",
              "frame_convention": "sensor axes; robot mounting transform not established",
              "decoder": dict(decoder.counts), "trailing_bytes": len(decoder.buffer),
              "channels": {}}
    for kind, channel in sorted(channels.items()):
        keys = channel[0]["values"].keys()
        stats = {}
        for key in keys:
            values = [s["values"][key] for s in channel]
            stats[key] = {"mean": statistics.fmean(values), "stddev": statistics.pstdev(values),
                          "min": min(values), "max": max(values), "last": values[-1]}
        derived = {}
        prefixes = {"0x04": (("accel_m_s2", "xyz"), ("gyro_rad_s", "xyz")),
                    "0x16": (("quat", "wxyz"),)}.get(kind, ())
        for prefix, axes in prefixes:
            norms = [math.sqrt(sum(s["values"][f"{prefix}_{axis}"] ** 2 for axis in axes))
                     for s in channel]
            derived[prefix + "_norm"] = {"mean": statistics.fmean(norms),
                                          "min": min(norms), "max": max(norms)}
        times = [s["receipt_ns"] / 1e9 for s in channel]
        gaps = [b - a for a, b in zip(times, times[1:])]
        result["channels"][kind] = {
            "count": len(channel), "observed_hz": len(channel) / capture_seconds,
            "max_receipt_gap_s": max(gaps, default=0), "statistics": stats, "derived": derived}
    result["motion"] = motion_summary(channels["0x04"], channels["0x26"])
    result["orientation_checks"] = orientation_checks(
        channels["0x04"], channels["0x26"], channels["0x16"])
    return result


def unwrap_angles(angles):
    if not angles:
        return []
    result = [angles[0]]
    for previous, current in zip(angles, angles[1:]):
        result.append(result[-1] + math.atan2(math.sin(current - previous),
                                            math.cos(current - previous)))
    return result


def quaternion_euler(values):
    """Scale-invariant ZYX diagnostic; never change the recorded quaternion."""
    w, x, y, z = (values[f"quat_{a}"] for a in "wxyz")
    norm2 = w*w + x*x + y*y + z*z
    if not math.isfinite(norm2) or norm2 <= 1e-24:
        raise ValueError("invalid diagnostic quaternion")
    return (math.atan2(2*(w*x + y*z), norm2 - 2*(x*x + y*y)),
            math.asin(max(-1, min(1, 2*(w*y - z*x) / norm2))),
            math.atan2(2*(w*z + x*y), norm2 - 2*(y*y + z*z)))


def euler_yaw_rate(gyro_y, gyro_z, roll, pitch):
    """ZYX Euler yaw rate from body angular velocity, away from gimbal lock."""
    if not all(math.isfinite(v) for v in (gyro_y, gyro_z, roll, pitch)):
        raise ValueError("nonfinite yaw-rate input")
    if abs(math.cos(pitch)) < 1e-3:
        raise ValueError("yaw-rate diagnostic near gimbal lock")
    return (gyro_y * math.sin(roll) + gyro_z * math.cos(roll)) / math.cos(pitch)


def orientation_checks(raw, euler, quaternion):
    """Offline consistency evidence, NOT an accuracy gate or fusion output.

    Attitude is interpolated by host receipt time. Frames in one USB chunk
    share a time; this does not establish simultaneous device acquisition.
    """
    result = {"timing_limit": "host receipt alignment, not device acquisition time",
              "tilt_corrected_gyro": {"available": False},
              "quaternion_euler": {"available": False},
              "magnetic_endpoints": {"available": False}}
    if len(euler) >= 2:
        if any(b["receipt_ns"] < a["receipt_ns"] for a, b in zip(euler, euler[1:])):
            raise ValueError("non-monotonic Euler receipt times")
        # Keep the last attitude in a duplicate host-time group. Do not invent
        # per-packet timestamps within a chunk or extrapolate beyond coverage.
        attitudes = list({s["receipt_ns"]: s for s in euler}.values())
        times = [s["receipt_ns"] for s in attitudes]
        roll = unwrap_angles([s["values"]["roll_rad"] for s in attitudes])
        pitch = [s["values"]["pitch_rad"] for s in attitudes]
        yaw = unwrap_angles([s["values"]["yaw_rad"] for s in attitudes])

        def interpolate(values, t):
            i = bisect.bisect_right(times, t) - 1
            if i < 0 or t > times[-1]:
                return None
            if i == len(times) - 1:
                return values[i], 0
            gap = times[i+1] - times[i]
            u = (t - times[i]) / gap
            return (1-u)*values[i] + u*values[i+1], gap / 1e9

        rates = []
        invalid_rates = 0
        max_gap = 0
        for sample in raw:
            t = sample["receipt_ns"]
            r, p = interpolate(roll, t), interpolate(pitch, t)
            if r is None or p is None:
                continue
            v = sample["values"]
            try:
                rate = euler_yaw_rate(v["gyro_rad_s_y"], v["gyro_rad_s_z"], r[0], p[0])
            except ValueError:
                invalid_rates += 1
                continue
            rates.append((t, rate, v["gyro_rad_s_z"]))
            max_gap = max(max_gap, r[1], p[1])
        if len(rates) >= 2 and rates[-1][0] > rates[0][0] and not invalid_rates:
            totals = [0.0, 0.0]
            for a, b in zip(rates, rates[1:]):
                dt = (b[0] - a[0]) / 1e9
                if dt < 0:
                    raise ValueError("non-monotonic gyro receipt times")
                for i in range(2):
                    totals[i] += (a[i+1] + b[i+1]) * dt / 2
            result["tilt_corrected_gyro"] = {
                "available": True, "aligned_samples": len(rates),
                "receipt_span_s": (rates[-1][0] - rates[0][0]) / 1e9,
                "max_attitude_bracket_gap_s": max_gap,
                "yaw_integral_deg": math.degrees(totals[0]),
                "gyro_z_same_span_deg": math.degrees(totals[1]),
                "tilt_correction_deg": math.degrees(totals[0] - totals[1]),
                "euler_yaw_same_span_deg": math.degrees(
                    interpolate(yaw, rates[-1][0])[0] - interpolate(yaw, rates[0][0])[0])}
        else:
            result["tilt_corrected_gyro"]["invalid_rate_samples"] = invalid_rates

        errors = {a: [] for a in ("roll", "pitch", "yaw")}
        gaps = []
        invalid_quaternions = 0
        for sample in quaternion:
            t = sample["receipt_ns"]
            i = bisect.bisect_left(times, t)
            candidates = [j for j in (i-1, i) if 0 <= j < len(times)]
            j = min(candidates, key=lambda j: abs(times[j] - t))
            gap = abs(times[j] - t) / 1e9
            if gap > 0.025:  # Pairing window only; not an accuracy acceptance gate.
                continue
            try:
                angles = quaternion_euler(sample["values"])
            except ValueError:
                invalid_quaternions += 1
                continue
            gaps.append(gap)
            for axis, angle in zip(errors, angles):
                difference = angle - attitudes[j]["values"][f"{axis}_rad"]
                errors[axis].append(abs(math.degrees(math.atan2(
                    math.sin(difference), math.cos(difference)))))
        if gaps:
            result["quaternion_euler"] = {
                "available": True, "paired_samples": len(gaps),
                "max_receipt_pair_gap_s": max(gaps),
                "invalid_quaternions": invalid_quaternions,
                "max_wrapped_error_deg": {a: max(v) for a, v in errors.items()},
                "median_wrapped_error_deg": {a: statistics.median(v) for a, v in errors.items()}}

    if raw and all(f"mag_vendor_scaled_{a}" in s["values"] for s in raw for a in "xyz"):
        endpoints = {}
        for name, begin, end in (("first_3s", raw[0]["receipt_ns"], raw[0]["receipt_ns"] + 3e9),
                                ("last_3s", raw[-1]["receipt_ns"] - 3e9, raw[-1]["receipt_ns"])):
            norms = [math.sqrt(sum(s["values"][f"mag_vendor_scaled_{a}"]**2 for a in "xyz"))
                     for s in raw if begin <= s["receipt_ns"] <= end]
            endpoints[name] = {"mean_norm_vendor_scaled": statistics.fmean(norms),
                               "min_norm_vendor_scaled": min(norms),
                               "max_norm_vendor_scaled": max(norms)}
        before = endpoints["first_3s"]["mean_norm_vendor_scaled"]
        after = endpoints["last_3s"]["mean_norm_vendor_scaled"]
        result["magnetic_endpoints"] = {"available": True, **endpoints,
                                        "norm_ratio_after_before": after / before if before else None,
                                        "limit": "uncalibrated vendor units; field source unknown"}
    return result


def motion_summary(raw, euler):
    """Diagnostic only: body gyro Z is NOT generally the Euler yaw rate.

Compare them only for a near-flat yaw test. Times are host chunk receipts;
integration is an estimate, not a calibrated angle or timing validation.
"""
    if len(raw) < 2 or len(euler) < 2:
        return {"available": False, "reason": "need raw and Euler trajectories"}
    integrals = dict.fromkeys("xyz", 0.0)
    absolute_integrals = dict.fromkeys("xyz", 0.0)
    gyro_z_trajectory = [0.0]
    for previous, current in zip(raw, raw[1:]):
        dt = (current["receipt_ns"] - previous["receipt_ns"]) / 1e9
        if dt < 0:
            raise ValueError("non-monotonic receipt times")
        for axis in "xyz":
            a, b = (s["values"][f"gyro_rad_s_{axis}"] for s in (previous, current))
            integrals[axis] += 0.5 * (a + b) * dt
            absolute_integrals[axis] += 0.5 * (abs(a) + abs(b)) * dt
        gyro_z_trajectory.append(integrals["z"])
    yaw = unwrap_angles([s["values"]["yaw_rad"] for s in euler])
    elapsed = [s["receipt_ns"] / 1e9 for s in euler]
    # Median endpoint holds reduce single-packet noise; holds must be performed
    # by the operator. These windows do not prove the device was stationary.
    before = [a for a, t in zip(yaw, elapsed) if t <= elapsed[0] + 3]
    after = [a for a, t in zip(yaw, elapsed) if t >= elapsed[-1] - 3]
    baseline = statistics.median(before)
    total_abs = sum(absolute_integrals.values())
    return {
        "available": True,
        "convention": "sensor-frame gyro; unwrapped Euler yaw; no mounting transform",
        "timing_limit": "host receipt estimate; no sensor acquisition timestamps",
        "comparison_limit": "gyro Z approximates yaw rate only for near-flat yaw motion",
        "gyro_integral_deg": {a: math.degrees(v) for a, v in integrals.items()},
        "gyro_z_excursion_deg": [math.degrees(min(gyro_z_trajectory)),
                                 math.degrees(max(gyro_z_trajectory))],
        "gyro_absolute_integral_deg": {a: math.degrees(v) for a, v in absolute_integrals.items()},
        "gyro_z_absolute_share": absolute_integrals["z"] / total_abs if total_abs else None,
        "gyro_nonzero_packets": {a: sum(s["values"][f"gyro_rad_s_{a}"] != 0 for s in raw)
                                 for a in "xyz"},
        "gyro_range_deg_s": {
            a: [math.degrees(min(s["values"][f"gyro_rad_s_{a}"] for s in raw)),
                math.degrees(max(s["values"][f"gyro_rad_s_{a}"] for s in raw))]
            for a in "xyz"},
        "yaw_endpoint_change_deg": math.degrees(statistics.median(after) - baseline),
        "yaw_first_last_change_deg": math.degrees(yaw[-1] - yaw[0]),
        "yaw_excursion_deg": [math.degrees(min(yaw) - baseline),
                              math.degrees(max(yaw) - baseline)],
        "endpoint_window_note": "3-second windows; stationary holds are not assumed or certified",
        "endpoint_gyro_peak_deg_s": {
            name: max((math.degrees(math.sqrt(sum(s["values"][f"gyro_rad_s_{a}"] ** 2
                                                 for a in "xyz")))
                       for s in raw if begin <= s["receipt_ns"] / 1e9 <= end),
                      default=None)
            for name, begin, end in (("first_3s", raw[0]["receipt_ns"] / 1e9,
                                     raw[0]["receipt_ns"] / 1e9 + 3),
                                    ("last_3s", raw[-1]["receipt_ns"] / 1e9 - 3,
                                     raw[-1]["receipt_ns"] / 1e9))},
        "roll_pitch_range_deg": {
            a: [math.degrees(min(s["values"][f"{a}_rad"] for s in euler)),
                math.degrees(max(s["values"][f"{a}_rad"] for s in euler))]
            for a in ("roll", "pitch")},
    }


def analyze(path):
    decoder = Decoder()
    samples = []
    header = trailer = None
    queries = []
    with path.open(encoding="utf-8-sig") as stream:
        for line in stream:
            record = json.loads(line)
            if record.get("record") == "header":
                if header is not None or record.get("schema_version") != 1:
                    raise ValueError("invalid capture header")
                header = record
                _capture_command(header)  # Reject invalid requested settings even without a TX.
            elif record.get("record") == "end":
                trailer = record
            elif record.get("record") == "chunk" and header is not None:
                samples.extend(decoder.feed(bytes.fromhex(record["hex"]),
                                             record["elapsed_ns"]))
            elif record.get("record") == "tx" and header is not None:
                expected, field = _capture_command(header)
                if (expected is None or queries or bytes.fromhex(record["hex"]) != expected or
                        bytes.fromhex(header.get(field, "")) != expected):
                    raise ValueError("unexpected device-write record")
                queries.append(record)
            else:
                raise ValueError("invalid capture record")
    if header is None or trailer is None or trailer["elapsed_ns"] <= 0:
        raise ValueError("incomplete capture")
    if header.get("mode") in COMMAND_CAPTURE_MODES and len(queries) != 1:
        raise ValueError("device command missing transmit evidence")
    result = summarize(samples, decoder, header, trailer["elapsed_ns"] / 1e9)
    result["capture_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    if queries:
        result["device_commands"] = queries
        if (type(queries[0]["elapsed_ns"]) is not int or
                not 0 <= queries[0]["elapsed_ns"] <= trailer["elapsed_ns"]):
            raise ValueError("command timestamp outside capture")
        after_command = [s for s in samples if s["receipt_ns"] >= queries[0]["elapsed_ns"]]
        if header.get("mode") == "firmware-query":
            result["firmware_responses"] = [s for s in after_command if s["kind"] == "0x01"]
            versions = sorted({tuple(s["values"][f"version_{a}"] for a in ("major", "minor", "patch"))
                               for s in result["firmware_responses"]})
            result["firmware_versions_after_query"] = [".".join(map(str, v)) for v in versions]
        elif header.get("mode") in ("report-rate-configuration", "algorithm-configuration"):
            result["configuration"] = configuration_evidence(header, queries[0], samples)
        else:
            replies = [s for s in after_command if s["kind"] == "0x81" and
                       s["values"]["status_function"] == 0x71]
            statuses = {s["values"]["status"] for s in replies}
            result["magnetometer_calibration"] = {
                "status": "success" if statuses == {1} else "failure" if statuses == {0}
                          else "unconfirmed" if not statuses else "invalid_or_conflicting",
                "replies": replies,
                "limit": "reported module status, not heading accuracy; host timeout does not cancel calibration"}
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="?", help="recorded JSONL capture to replay")
    parser.add_argument("--report", type=Path, help="create a new JSON report; never overwrite")
    previews = parser.add_mutually_exclusive_group()
    previews.add_argument("--preview-report-rate-hz", type=int, metavar="HZ",
                          help="offline command preview, integer 10..100; no serial access")
    previews.add_argument("--preview-algorithm", type=int, metavar="6_OR_9",
                          help="offline command preview for 9/10-axis modules; no serial access")
    args = parser.parse_args(argv)
    preview = args.preview_report_rate_hz is not None or args.preview_algorithm is not None
    if preview:
        if args.capture is not None:
            parser.error("configuration preview cannot be combined with capture replay")
        try:
            report = configuration_preview(report_rate_hz=args.preview_report_rate_hz,
                                           algorithm=args.preview_algorithm)
        except ValueError as error:
            parser.error(str(error))
    else:
        if args.capture is None:
            parser.error("provide a capture or one configuration preview option")
        report = analyze(args.capture)
    rendered = json.dumps(report, indent=2, allow_nan=False)
    if args.report:
        with args.report.open("x", encoding="utf-8") as output:
            output.write(rendered + "\n")
    print(rendered)
    if preview:
        return
    if (report["source"].get("mode") == "firmware-query" and
            len(report["firmware_versions_after_query"]) != 1):
        raise SystemExit("missing or inconsistent firmware-version reply")
    if (report["source"].get("mode") == "magnetometer-calibration" and
            report["magnetometer_calibration"]["status"] != "success"):
        raise SystemExit("magnetometer calibration not confirmed successful")
    if not all(kind in report["channels"] for kind in ("0x04", "0x16", "0x26")):
        raise SystemExit("missing inertial/orientation channels; not qualified")
    if report["decoder"].get("nonfinite_frames", 0):
        raise SystemExit("nonfinite values; not qualified")


if __name__ == "__main__":
    main()

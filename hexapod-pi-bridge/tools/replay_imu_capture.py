#!/usr/bin/env python3
"""Replay a verified Windows bench capture as explicitly recorded acquisition.

No serial devices or network writes. Output uses NEW same-host receipt times
at playback, not capture/acquisition time. Not evidence of live sensor health.
"""
import argparse
import json
from pathlib import Path
import time
import sys

from read_imu_linux import Acquisition
from yahboom_imu import analyze


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args(argv)
    # Full capture/transaction validation before any output; read-only.
    report = analyze(args.capture)
    # Validate the entire playback schedule before emitting any records.
    previous = 0
    with args.capture.open(encoding="utf-8-sig") as stream:
        for line in stream:
            record = json.loads(line)
            if record["record"] in ("chunk", "end"):
                elapsed = record["elapsed_ns"]
                if type(elapsed) is not int or elapsed < previous:
                    raise ValueError("non-monotonic capture playback")
                previous = elapsed
    state = Acquisition("recorded:" + args.capture.name, 200_000_000)
    def emit(record):
        print(json.dumps({**record, "provenance": "recorded"}, allow_nan=False), flush=True)
    start = time.monotonic_ns()
    emit(state.record("startup", start, time.time_ns(), read_only=True,
                      sensor_settings="recorded_unknown", mounting="not_established",
                      capture_sha256=report["capture_sha256"]))
    emit(state.connect(time.monotonic_ns(), time.time_ns(), {"source": "recorded_capture"}))
    previous = 0
    with args.capture.open(encoding="utf-8-sig") as stream:
        for line in stream:
            record = json.loads(line)
            if record["record"] not in ("chunk", "end"):
                continue
            elapsed = record["elapsed_ns"]
            if type(elapsed) is not int or elapsed < previous:
                raise ValueError("non-monotonic capture playback")
            previous = elapsed
            delay = (start + elapsed - time.monotonic_ns()) / 1e9
            if delay > 0:
                time.sleep(delay)
            now = time.monotonic_ns()
            if record["record"] == "chunk":
                for sample in state.ingest(bytes.fromhex(record["hex"]), now, time.time_ns()):
                    emit(sample)
            else:
                emit(state.disconnect(now, time.time_ns(), "recorded_end"))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (BrokenPipeError, KeyboardInterrupt):
        raise SystemExit(1)
    except (OSError, ValueError, KeyError, TypeError, RecursionError):
        print("IMU capture replay rejected; no device accessed", file=sys.stderr)
        raise SystemExit(1)

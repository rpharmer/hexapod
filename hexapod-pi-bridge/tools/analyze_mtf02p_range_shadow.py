#!/usr/bin/env python3
"""Apply an explicit experimental range profile to an EXISTING capture, offline."""
import argparse
import json

from mtf02p_range_calibration import analyze_shadow


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", help="existing acquisition JSONL, never a serial device")
    parser.add_argument("--profile", required=True)
    parser.add_argument("--sensor-label", required=True, help="operator-assigned sensor association")
    parser.add_argument("--mount-id", required=True, help="operator-confirmed mounting session")
    parser.add_argument("--firmware-version", required=True, help="previously read identity version")
    args = parser.parse_args()
    try:
        result = analyze_shadow(args.capture, args.profile, args.sensor_label,
                                args.mount_id, args.firmware_version)
    except (OSError, ValueError) as error:
        parser.exit(2, f"shadow range rejected: {error}\n")
    print(json.dumps(result, allow_nan=False, separators=(",", ":")))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

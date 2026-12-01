#!/usr/bin/env python3
"""Offline exact point-to-integral capability screen; no real packet producer."""
import argparse
from fractions import Fraction as Q
import hashlib
import json
from pathlib import Path
from support.native_point_integral_envelope import enclose


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--force-norm", required=True)
    p.add_argument("--force-rate", required=True)
    p.add_argument("--point-error", required=True)
    p.add_argument("--start", default="0")
    p.add_argument("--end", default="0")
    p.add_argument("--gap-us", type=int, nargs="+", required=True)
    args = p.parse_args()
    rows = []
    for gap in args.gap_us:
        lo, hi = enclose(args.start, args.end, Q(gap, 1000000),
            args.point_error, args.force_norm, args.force_rate)
        rows.append({"gap_us": gap, "integral_interval_exact_mps":
            [[str(x.numerator), str(x.denominator)] for x in (lo, hi)],
            "integral_interval_display_mps": [float(lo), float(hi)],
            "full_width_display_mps": float(hi-lo)})
    paths = [Path(__file__).resolve(), Path(__file__).resolve().parent/"support/native_point_integral_envelope.py"]
    print(json.dumps({"schema_version": 1, "kind": "declared_scalar_point_integral_screen_not_native_score",
        "parameters": vars(args), "results": rows,
        "input_class": "hypothetical_exact_acquisition_endpoint_points",
        "actual_bridge_acquisition_bounds_available": False,
        "measured_force_exposure_produced": False, "full_model_feasibility_proved": False,
        "control_authority": False,
        "source_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}}, indent=2))


if __name__ == "__main__":
    main()

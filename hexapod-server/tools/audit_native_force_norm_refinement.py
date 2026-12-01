#!/usr/bin/env python3
"""E28 source-only refinement of the complete E24 force-norm certificate.

The integration observations and their error certificates are immutable.
Subdivide the entire continuous source, not sampled force values or selected
easy windows. No observer, hardware or production selection is invoked.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from fractions import Fraction as F
import json
import math
import multiprocessing
from pathlib import Path
import sys
import time

import audit_native_gait_force_exposures as old
import audit_native_motion_enclosure as m
import audit_native_position_enclosure as p
import audit_native_source_closure as c
from support import native_force_quadrature as q

ROOT = Path(__file__).resolve().parents[2]
FORCE_POLICY = ROOT / "docs/testing-baselines/gates/native-gait-force-exposure-development-v1.json"


def norm_bound(position, orientation, geometry, dt, panels):
    p.require(type(panels) is int and 1 <= panels <= 64 and dt > 0, "invalid force-norm subdivision")
    bound = F(0)
    for k in range(panels):
        lo, hi = dt*k/panels, dt*(k+1)/panels
        # Force VALUES need normalized quaternion derivatives through order
        # two, not the sixth-order Gauss-remainder calculation. Every panel
        # is a whole interval; no pointwise samples certify a global cap.
        force = q.inertial_jets(q.derivatives(position, lo, hi, 2),
                                q.derivatives(orientation, lo, hi, 2), geometry, 0)["force"]
        bound = max(bound, m.norm_bound([v.c[0] for v in force]))
    return bound


_KNOTS, _GEOMETRY, _PANELS, _ORIGINAL = None, None, None, None


def initialize(knots, geometry, panels, original, identities):
    global _KNOTS, _GEOMETRY, _PANELS, _ORIGINAL
    p.require(all(p.digest(Path(path).read_bytes()) == value for path, value in identities.items()), "source changed in norm worker")
    _KNOTS, _GEOMETRY, _PANELS, _ORIGINAL = knots, geometry, panels, original


def segment(index):
    start, end = _KNOTS[index-1]["time_us"], _KNOTS[index]["time_us"]
    try:
        pc, qc, dt = c.reference_segment(*_KNOTS[index-1:index+1])
        position, orientation = ([[v/dt**k for v in row] for k, row in enumerate(power)] for power in (pc, qc))
        bound = p.up(norm_bound(position, orientation, _GEOMETRY, dt, _PANELS))
        original = _ORIGINAL[index-1]
        p.require(original["segment"] == index and original["start_us"] == start and original["end_us"] == end, "original force certificate misaligned")
        return {"segment": index, "start_us": start, "end_us": end, "certified": True,
                "panels": _PANELS, "subdivided_norm_upper_mps2": bound,
                "original_norm_upper_mps2": original["force_norm_upper_mps2"],
                "intersected_norm_upper_mps2": min(bound, original["force_norm_upper_mps2"])}
    except (ValueError, ArithmeticError) as error:
        return {"segment": index, "start_us": start, "end_us": end, "certified": False, "error": str(error)}


def self_test():
    geometry = {"gravity_mps2": 9.80665, "imu_origin_body_m": [0, 0, 0], "body_from_imu_wxyz": [1, 0, 0, 0]}
    position = [[F(0), F(0), F(1, 5)], [F(0)]*3, [F(1, 2), F(0), F(0)]]
    orientation = [[F(1), F(0), F(0), F(0)], [F(0), F(3, 10), F(0), F(0)]]
    # Body acceleration=(1,0,0), zero lever: rotation preserves the exact
    # force norm sqrt(1+g^2) despite changing sensor axes.
    exact_squared = 1+F(geometry["gravity_mps2"])**2
    for panels in (1, 2, 8, 16):
        bound = norm_bound(position, orientation, geometry, F(1, 200), panels)
        p.require(bound >= 0 and bound**2 >= exact_squared, "changing-axis norm below exact rotation-invariant value")
    bad = [[F(0)]*4]
    try:
        norm_bound(position, bad, geometry, F(1, 200), 8)
    except ValueError:
        pass
    else:
        raise ValueError("singular orientation silently certified")
    print(json.dumps({"kind": "E28_norm_refinement_self_test", "rotation_invariant_cases": 4,
                      "singular_domain_rejected": True, "control_authority": False}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("motion-export", "source", "closure-report", "reference-report", "force-report"):
        parser.add_argument("--"+name, type=Path)
    parser.add_argument("--panels", type=int, default=16)
    parser.add_argument("--workers", type=int, default=1)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    inputs = [args.motion_export, args.source, args.closure_report, args.reference_report, args.force_report]
    if args.self_test:
        p.require(not any(inputs), "self-test takes no source inputs")
        self_test()
        return
    p.require(all(inputs) and 1 <= args.panels <= 64 and 1 <= args.workers <= 8, "all source/proof inputs and bounded worker/panel counts required")
    paths = [Path(__file__), Path(old.__file__), Path(q.__file__), Path(old.reference.__file__),
             *c._SOURCE_PATHS, old.POLICY, old.CLOSURE_POLICY, FORCE_POLICY, *inputs]
    identities = {str(path): p.digest(path.read_bytes()) for path in paths}
    started = time.perf_counter()
    header, knots, segments, footer = m.load_verified_motion(args.motion_export.read_bytes(), args.source.read_bytes())
    closure = old.reference.checked_closure(args.closure_report.read_bytes(), header, old.CLOSURE_POLICY.read_bytes())
    reference = old.approved_reference(args.reference_report.read_bytes(), header)
    p.require(closure["export_payload_sha256"] == reference["export_payload_sha256"] == footer["payload_sha256"], "norm proof/export identity mismatch")
    original = json.loads(args.force_report.read_bytes())
    policy = json.loads(FORCE_POLICY.read_bytes())
    p.require(any(row["source_trace_sha256"] == header["source_trace_sha256"] and row["report_sha256"] == p.digest(args.force_report.read_bytes())
                  for row in policy["approved_full_force_reports"]), "force report not independently pinned")
    p.require(original["source_trace_sha256"] == header["source_trace_sha256"] and original["export_payload_sha256"] == footer["payload_sha256"]
              and original["full_source_generated"] is True and original["source_error_failures"] == 0
              and original["all_segments_attempted"] is True and len(original["segments"]) == len(segments), "partial/failed original source")
    rows, indices = [], list(range(1, len(segments)+1))
    arguments = (knots, header["geometry"], args.panels, original["segments"], identities)
    if args.workers == 1:
        initialize(*arguments)
        rows = list(map(segment, indices))
    else:
        with ProcessPoolExecutor(max_workers=args.workers, mp_context=multiprocessing.get_context("spawn"),
                                 initializer=initialize, initargs=arguments) as pool:
            for row in pool.map(segment, indices, chunksize=1):
                rows.append(row)
                if len(rows) % 256 == 0 or len(rows) == len(indices):
                    print(json.dumps({"segments": len(rows), "total": len(indices), "elapsed_s": time.perf_counter()-started}), file=sys.stderr, flush=True)
    p.require([row["segment"] for row in rows] == indices and identities == {str(path): p.digest(path.read_bytes()) for path in paths}, "norm source changed or segments omitted")
    failures = sum(not row["certified"] for row in rows)
    maximum = max((row["intersected_norm_upper_mps2"] for row in rows if row["certified"]), default=None)
    print(json.dumps({"kind": "E28_complete_force_norm_refinement_not_qualification", "schema_version": 1,
                      "source_trace_sha256": header["source_trace_sha256"], "original_force_report_sha256": p.digest(args.force_report.read_bytes()),
                      "source_and_input_sha256": identities, "panels_per_segment": args.panels, "workers": args.workers,
                      "segments": rows, "processed_segments": len(rows), "total_source_segments": len(segments),
                      "source_failures": failures, "complete_source_certified": failures == 0,
                      "maximum_norm_upper_mps2": maximum, "rounded_global_norm_cap_mps2": math.ceil(maximum) if failures == 0 else None,
                      "original_observations_changed": False, "physical_force_peak_measured": False,
                      "observer_invoked": False, "control_admission": False, "physical_operations": False,
                      "elapsed_s": time.perf_counter()-started}, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, ArithmeticError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)

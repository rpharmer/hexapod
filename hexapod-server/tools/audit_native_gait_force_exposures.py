#!/usr/bin/env python3
"""E24 source-only force-exposure pilot on the retained exact C2 reference.

Default: three consecutive segments around the pinned E14 worst force-rate
panel. --all-segments is explicit and can be expensive. No estimator or old
packet file is invoked/modified, and a pilot is never labelled a full replay.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from fractions import Fraction as F
import json
import multiprocessing
from pathlib import Path
import sys
import time

import audit_native_motion_enclosure as m
import audit_native_position_enclosure as p
import audit_native_reference_motion as reference
import audit_native_source_closure as c
from support import native_force_quadrature as q

ROOT = Path(__file__).resolve().parents[2]
POLICY = ROOT / "docs/testing-baselines/gates/native-reference-motion-development-v1.json"
CLOSURE_POLICY = ROOT / "docs/testing-baselines/gates/native-source-closure-development-v1.json"


def approved_reference(data, header):
    policy = json.loads(POLICY.read_bytes())
    # Reuse the already reviewed source identities, not an unpinned claim in
    # the reference JSON. Policy schema is checked explicitly below.
    p.require(policy["purpose"] == "development_not_qualification", "wrong reference declaration")
    allowed = [row for row in policy["approved_motion_reports"]
               if row["source_trace_sha256"] == header["source_trace_sha256"] and row["motion_report_sha256"] == p.digest(data)]
    p.require(len(allowed) == 1, "reference report not pinned by existing declaration")
    result = json.loads(data)
    p.require(result["kind"] == "E14_exact_reference_motion_enclosure_not_qualification" and result["source_trace_sha256"] == header["source_trace_sha256"], "wrong reference report")
    return result


def certify_segment(knots, index, geometry):
    pc, qc, dt = c.reference_segment(*knots[index-1:index+1])
    position = [[v/dt**k for v in row] for k, row in enumerate(pc)]
    orientation = [[v/dt**k for v in row] for k, row in enumerate(qc)]
    attempts, accepted = [], False
    for panels in (2, 4, 8, 16, 32):
        diagnostics = {}
        force, remainder = q.integrate_force(position, orientation, geometry, F(0), dt, panels, diagnostics)
        measured = [float((v.lo+v.hi)/2) for v in force]
        radius_squared = sum((max(abs(F(value)-v.lo), abs(F(value)-v.hi))**2 for value, v in zip(measured, force)), F(0))
        radius = m.sqrt_endpoint(radius_squared, True)
        attempts.append({"panels": panels, "certified_integral_error_norm_upper_mps": p.up(radius)})
        if radius <= F(1, 10000000):
            accepted = True
            break
    return {"segment": index, "start_us": knots[index-1]["time_us"], "end_us": knots[index]["time_us"],
            "accepted_source_error": accepted, "attempts": attempts, "sensor_axis_integral_mps": measured,
            "certified_integral_mps": [[float(v.lo), float(v.hi)] for v in force],
            "force_norm_upper_mps2": p.up(diagnostics["force_norm_upper_mps2"]),
            "gauss_fourth_derivative_remainder_mps": list(map(p.up, remainder))}


_WORKER_KNOTS, _WORKER_GEOMETRY = None, None


def worker_init(knots, geometry, source_hashes):
    global _WORKER_KNOTS, _WORKER_GEOMETRY
    p.require(all(p.digest(Path(path).read_bytes()) == value for path, value in source_hashes.items()), "worker source/input changed")
    _WORKER_KNOTS, _WORKER_GEOMETRY = knots, geometry


def worker_segment(index):
    try:
        return certify_segment(_WORKER_KNOTS, index, _WORKER_GEOMETRY)
    except (ValueError, ArithmeticError) as error:
        # Keep a domain/certificate failure visible. Never omit a difficult
        # segment, silently substitute raw samples, or mark the source full.
        return {"segment": index, "start_us": _WORKER_KNOTS[index-1]["time_us"],
                "end_us": _WORKER_KNOTS[index]["time_us"], "accepted_source_error": False,
                "status": "source_domain_or_certificate_failure", "error": str(error)}


def certify_indices(knots, geometry, indices, source_hashes, workers=1):
    if workers == 1:
        worker_init(knots, geometry, source_hashes)
        yield from map(worker_segment, indices)
        return
    # Explicit process parallelism, not delegated agents. Spawned workers
    # verify source identities and map preserves canonical segment order.
    with ProcessPoolExecutor(max_workers=workers, mp_context=multiprocessing.get_context("spawn"),
                             initializer=worker_init, initargs=(knots, geometry, source_hashes)) as pool:
        yield from pool.map(worker_segment, indices, chunksize=1)


def self_test():
    geometry = {"gravity_mps2": 9.80665, "imu_origin_body_m": [.04, -.025, .04],
        "sonar_origin_body_m": [.02, -.01, .015], "camera_origin_body_m": [.035, .01, .04],
        "body_from_imu_wxyz": [1, 0, 0, 0], "body_from_sonar_wxyz": [1, 0, 0, 0],
        "body_from_camera_wxyz": [0, 1, 0, 0], "range_bias_m": .005}
    knots = [{"time_us": t, "position": [0, 0, .2], "velocity": [0, 0, 0], "acceleration": [0, 0, 0],
              "quaternion": [1, 0, 0, 0], "omega": [0, 0, 0], "alpha": [0, 0, 0]} for t in (1000000, 1005000)]
    row = certify_segment(knots, 1, geometry)
    p.require(row["accepted_source_error"], "exact constant C2 source rejected")
    for interval, exact in zip(row["certified_integral_mps"], (F(0), F(0), F(9.80665)/200)):
        p.require(F(interval[0]) <= exact <= F(interval[1]), "local-u to seconds rescaling lost force integral")
    # Nonzero endpoint derivatives make the rescaling check non-vacuous;
    # the constant-force case above alone would not detect a missing dt^k.
    varied = [dict(row) for row in knots]
    varied[0].update(velocity=[.1, -.04, .005], acceleration=[.2, .08, .004], omega=[.3, .1, .2], alpha=[.1, .2, .3])
    varied[1].update(position=[.0006, -.0002, .20003], velocity=[.11, -.03, .006], acceleration=[.21, .09, .003],
                     quaternion=[1, .001, -.0002, .0003], omega=[.31, .12, .22], alpha=[.11, .21, .29])
    pc, qc, dt = c.reference_segment(*varied)
    # Verify exact endpoint identities also survive the local-seconds mapping.
    count, nonzero = 0, 0
    for power in (pc, qc):
        scaled = [[v/dt**k for v in values] for k, values in enumerate(power)]
        for right in (False, True):
            at = dt if right else F(0)
            enclosed = q.derivatives(scaled, at, at)
            for order in range(3):
                exact = c.endpoint_value(power, dt, order, right)
                for interval, value in zip(enclosed[order], exact):
                    p.require(interval.lo <= value <= interval.hi, "rescaled endpoint derivative excluded")
                    count += 1
                    nonzero += value != 0
    p.require(nonzero >= 30, "endpoint rescaling challenge is vacuous")
    for data in (b"{}", b'{"kind":"wrong"}'):
        try:
            approved_reference(data, {"source_trace_sha256": "0"*64})
        except ValueError:
            continue
        raise ValueError("unpinned reference report accepted")
    standing = [dict(knots[0], time_us=1000000+5000*k) for k in range(4)]
    serial = list(certify_indices(standing, geometry, [1, 2, 3], {}, 1))
    parallel = list(certify_indices(standing, geometry, [1, 2, 3], {}, 2))
    p.require(serial == parallel and [row["segment"] for row in parallel] == [1, 2, 3], "parallel certificate/order differs")
    bad_geometry = dict(geometry, body_from_imu_wxyz=[0, 1, 0, 0])
    failures = list(certify_indices(standing, bad_geometry, [1, 2, 3], {}, 1))
    p.require(len(failures) == 3 and all(not row["accepted_source_error"] for row in failures), "source failures omitted")
    return {"kind": "E24_source_schema_self_test_not_qualification", "rescaled_endpoint_checks": count,
            "nonzero_rescaled_endpoint_checks": nonzero,
            "force_integral_checks": 3, "unpinned_reports_rejected": 2,
            "serial_parallel_identical_segments": 3, "domain_failures_retained": 3, "control_authority": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion-export", type=Path)
    parser.add_argument("--source", type=Path)
    parser.add_argument("--closure-report", type=Path)
    parser.add_argument("--reference-report", type=Path)
    parser.add_argument("--all-segments", action="store_true")
    parser.add_argument("--workers", type=int, default=1, help="1..8 independent certificate processes, deterministic output order")
    parser.add_argument("--progress-every", type=int, default=128, help="progress frequency on stderr; no effect on equations")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        p.require(not any((args.motion_export, args.source, args.closure_report, args.reference_report, args.all_segments, args.workers != 1)), "self-test cannot conceal a partial source audit")
        print(json.dumps(self_test()))
        return
    p.require(all((args.motion_export, args.source, args.closure_report, args.reference_report)), "all four source/proof inputs are required")
    p.require(1 <= args.workers <= 8 and 1 <= args.progress_every <= 100000, "invalid worker/progress count")
    paths = [Path(__file__), Path(q.__file__), Path(reference.__file__), *c._SOURCE_PATHS, POLICY, CLOSURE_POLICY,
             args.motion_export, args.source, args.closure_report, args.reference_report]
    before = {str(path): p.digest(path.read_bytes()) for path in paths}
    started = time.perf_counter()
    data, source = args.motion_export.read_bytes(), args.source.read_bytes()
    header, knots, segments, footer = m.load_verified_motion(data, source)
    closure = reference.checked_closure(args.closure_report.read_bytes(), header, CLOSURE_POLICY.read_bytes())
    p.require(closure["export_payload_sha256"] == footer["payload_sha256"], "export/closure mismatch")
    proof = approved_reference(args.reference_report.read_bytes(), header)
    p.require(proof["export_payload_sha256"] == footer["payload_sha256"], "reference/export mismatch")
    worst = proof["worst_panels"]["force_rate_mps3"]["segment"]
    indices = list(range(1, len(segments)+1)) if args.all_segments else list(range(max(1, worst-1), min(len(segments), worst+1)+1))
    output = []
    for row in certify_indices(knots, header["geometry"], indices, before, args.workers):
        output.append(row)
        if len(output) % args.progress_every == 0 or len(output) == len(indices):
            print(json.dumps({"completed_segments": len(output), "total_segments": len(indices),
                              "elapsed_s": time.perf_counter()-started}), file=sys.stderr, flush=True)
    p.require([row["segment"] for row in output] == indices, "missing/reordered source segment")
    p.require(before == {str(path): p.digest(path.read_bytes()) for path in paths}, "source or proof input changed during audit")
    print(json.dumps({"kind": "E24_retained_reference_force_exposures_not_qualification", "schema_version": 1,
        "source_trace_sha256": header["source_trace_sha256"], "export_payload_sha256": footer["payload_sha256"],
        "selection": "all_segments" if args.all_segments else "three_segments_around_pinned_worst_force_rate",
        "certificate_workers": args.workers, "deterministic_segment_order": True,
        "total_source_segments": len(segments), "processed_segments": len(output), "segments": output,
        "source_error_target_mps": 1e-7, "source_error_failures": sum(not v["accepted_source_error"] for v in output),
        "all_segments_attempted": args.all_segments, "full_source_generated": args.all_segments and all(v["accepted_source_error"] for v in output),
        "old_packets_modified": False, "observer_invoked": False,
        "native_qualified": False, "control_authority": False, "physical_operations": False,
        "elapsed_s": time.perf_counter()-started, "input_and_source_sha256": before}, indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError, RuntimeError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)

#!/usr/bin/env python3
"""Bounded deterministic angular/translation candidate search; NOT admission.

The C++ worker integrates a continuous force-preserving family, rather than
fitting independent lifted moments. Both signs, all arrived original packets,
and all unchanged sampled motion limits remain in each numerical screen.
Fixed calibration/bias variables are nominal in this restricted search family;
other explanations are NOT removed from the estimator or declared impossible.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

import native_acquisition_contract as ac
from support import native_angular_witness_contract as contract

ROOT = Path(__file__).resolve().parents[2]
sha = lambda data: hashlib.sha256(data).hexdigest()


class Worker:
    def __init__(self, binary, trace, packets):
        self.process = subprocess.Popen([str(binary.resolve()), "--development-only", str(trace), str(packets)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)

    def request(self, value):
        self.process.stdin.write(json.dumps(value, allow_nan=False)+"\n")
        self.process.stdin.flush()
        line = self.process.stdout.readline()
        if not line:
            raise ValueError("candidate worker stopped: "+self.process.stderr.read())
        result = ac.load(line)
        if value["kind"] == "configure":
            ac.need(result["compiled_source_sha256"] == sha((ROOT/"hexapod-server/tools/probe_native_angular_translation.cpp").read_bytes())
                    and result["compiled_forward_sha256"] == sha((ROOT/"hexapod-server/tools/support/native_gait_forward.hpp").read_bytes()),
                    "stale worker binary/source binding")
        return result

    def close(self):
        self.process.stdin.close()
        code = self.process.wait(timeout=20)
        error = self.process.stderr.read()
        self.process.stdout.close();self.process.stderr.close()
        ac.need(code == 0, "candidate worker failed: "+error)


def check_guards(report):
    for name, digest in report["source_and_input_sha256"].items():
        path = Path(name)
        if not path.is_absolute():
            ac.need(name.startswith("build-tests/"), "unsupported relative parent guard path")
            path = ROOT/"hexapod-server"/path
        ac.need(sha(path.read_bytes()) == digest, "stale parent input/source: "+name)


def setup(values, sequence):
    witness, graph_bytes, parent, motion, closure, policy, packet_bytes = values
    check_guards(witness);check_guards(parent)
    graph = [ac.load(line) for line in graph_bytes.splitlines()]
    header = graph[0]
    ac.need(witness["kind"] == "original_history_constant_translation_witness_not_qualification"
            and witness["control_admission"] is False and witness["original_history_changed_or_downsampled"] is False,
            "missing original-history witness foundation")
    ac.need(header["source_trace_sha256"] == witness["source_trace_sha256"] == motion["source_trace_sha256"]
            and header["packets_sha256"] == witness["packets_sha256"] == sha(packet_bytes),
            "source context mismatch")  # Raw-byte motion binding is checked by main().
    ac.need(header["kind"] == "E16_shared_rotation_motion_graph_not_qualification"
            and graph[-1]["kind"] == "E16_complete", "wrong/incomplete original graph")
    frames = {row["sequence"]: row for row in graph[1:-1]}
    ac.need(sequence in frames and sequence-1 in frames, "two original consecutive exposures required")
    frame, previous = frames[sequence], frames[sequence-1]
    end, query, start = frame["latest_end_us"], frame["evaluated_us"], previous["nodes"][0]["time_us"]
    ac.need(end-start == 40000 and query-end == 2000 and previous["latest_end_us"] == frame["nodes"][0]["time_us"],
            "unsupported original chronological support")
    for name in ("observer_invoked", "control_admission", "physical_operations"):
        ac.need(motion[name] is False and closure[name] is False, "parent authority changed")
    ac.need(closure["full_packet_motion_contract_certified"] is True
            and motion["exact_reference_coefficients_enclosed_directly"] is True,
            "unverified original continuous source")
    models = parent["projection"]["lift_model"]
    rates = motion["continuous_reference_bounds"]
    body_cap = max(abs(x) for edge in frame["edges"]+previous["edges"] for box in edge["body_a"] for x in box)
    ac.need(all(box == [-body_cap, body_cap] for edge in frame["edges"]+previous["edges"] for box in edge["body_a"]),
            "nonuniform component cap needs explicit support")
    remaining_flow = min(closure["flow_quadrature"]["remaining_budget_after_numerics_rad"])
    limits = {"point_force": policy["force_base_error_mps2"], "point_gyro": policy["gyro_base_error_radps"],
        "point_angle": policy["attitude_base_error_rad"]-closure["numerical_plus_time_residual_norm_bounds"]["attitude_angle_rad"],
        "point_range": policy["range_base_error_m"], "flow": min(policy["flow_integral_error_rad"]),
        "earlier_flow": remaining_flow, "body_acceleration": body_cap,
        "angular_speed": models["attitude_rate_radps"], "angular_acceleration": frame["angular_acceleration_bound_radps2"],
        "angular_jerk": rates["angular_jerk_radps3"], "force_rate": rates["force_rate_mps3"],
        "range_rate": rates["range_rate_mps"], "force_norm": parent["force_norm_bound_mps2"],
        "source_height_lo": closure["reference_height_enclosure_m"][0]}
    ac.need(all(type(v) in (int, float) and v > 0 for v in limits.values()), "invalid original limit")
    return {"kind": "configure", "start_us": start, "end_us": end, "query_us": query,
            "world_axis": 1, "step_us": 250, "limits": limits}


def feasible(result):
    return all(branch["numerical_screen_pass"] for branch in result["branches"])


def search(worker, config, budget, axis, tail_only=False, endpoint_only=False):
    config = dict(config, world_axis=1-axis)
    worker.request(config)
    attempts, best_parameters, best, best_local = [], [0.]*14, None, None

    def evaluate(parameters, origin):
        nonlocal best, best_parameters, best_local
        if len(attempts) >= budget: return None
        domain = [.02]*9+[4.,20.,20.,.2,.2]
        if any(abs(v)>bound or not math.isfinite(v) for v,bound in zip(parameters,domain)):
            entry={"parameters":parameters[:],"origin":origin,"domain_refused":True,
                   "prototype_domain_refusal_is_model_exclusion":False}
            attempts.append(entry)
            return entry
        result = worker.request({"kind": "evaluate", "parameters": parameters})
        score = result["pair_component_separation_mps"][axis]
        entry = {"parameters": parameters[:], "origin": origin, "score_mps": score, "result": result}
        attempts.append(entry)
        if best_local is None or score > best_local["score_mps"]: best_local = entry
        if feasible(result) and (best is None or score > best["score_mps"]):
            best, best_parameters = entry, parameters[:]
        return entry

    baseline = evaluate([0.]*14, "zero-control")
    ac.need(feasible(baseline["result"]), "unchanged reference fails numerical screen; search refused")
    # Coherent tail seeds: angular position and rate are varied together.
    # No motor/contact constraints or sensor thresholds are retuned.
    if endpoint_only:
        for amplitude in (-.001,-.0005,-.00025,.00025,.0005,.001):
            x=[amplitude*math.sin(math.pi*(k+1)/8) for k in range(8)]+[0.]*6
            x[8]=x[7]
            evaluate(x,"pre_acquisition_shape_seed")
    else:
        for rate in (-.4, -.2, -.1, .1, .2, .4):
            for acceleration in (-8., 0., 8.):
                x = [0.]*14;x[8] = .001*rate;x[9] = rate;x[10+axis] = acceleration
                evaluate(x, "coupled-tail-seed")
    steps = [.00025]*8+[.0001, .025, .5, .5, 1e-5, 1e-5]
    while len(attempts) < budget:
        improved = False
        indices = (9, 10, 11) if tail_only else (*range(8),12,13) if endpoint_only else range(14)
        for k in indices:
            step = steps[k]
            current = best_parameters[:]
            for sign in (-1, 1):
                x = current[:];x[k] += sign*step
                if tail_only: x[8] = .001*x[9]  # Integral of a smoothstep rate over the original 2ms.
                if endpoint_only: x[8]=x[7];x[9]=x[10]=x[11]=0.
                old = best
                evaluate(x, "coordinate-"+str(k))
                improved |= best is not old
                if len(attempts) >= budget: break
            if len(attempts) >= budget: break
        if not improved: steps = [step*.5 for step in steps]
    worker.request(dict(config, step_us=50))
    fine = worker.request({"kind": "evaluate", "parameters": best_parameters})
    difference = max(abs(x-y) for a, b in zip(best["result"]["branches"], fine["branches"])
                     for x, y in zip(a["query_velocity_world_mps"], b["query_velocity_world_mps"]))
    return {"baseline": baseline, "attempts": attempts, "best_numerical": best,
            "largest_sampled_objective_including_rejected": best_local,
            "finer_replay_50us": fine, "query_velocity_250_vs_50us_max_difference_mps": difference,
            "axis": axis, "configuration": config, "tail_only_search_family": tail_only,
            "endpoint_only_search_family": endpoint_only,
            "tail_profile": "quintic_query_angle_proposed_as_half_duration_times_rate" if tail_only else "general_quintic_controls",
            "all_time_certificate": False, "numerical_search_failure_is_exclusion": False}


def self_test():
    fake = {"branches": [{"numerical_screen_pass": True}, {"numerical_screen_pass": False}]}
    ac.need(not feasible(fake), "one failed sign discarded")
    return {"kind": "angular_translation_search_self_test_not_qualification",
            "all_signs_required": True, "control_admission": False, "physical_operations": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    for name in ("witness", "graph", "parent", "motion", "closure", "policy", "packets", "trace", "position", "manifest", "worker", "output-dir"):
        parser.add_argument("--"+name, type=Path)
    parser.add_argument("--sequence", type=int)
    parser.add_argument("--axis", type=int, choices=(0, 1), default=0)
    parser.add_argument("--budget", type=int, default=160)
    families=parser.add_mutually_exclusive_group()
    families.add_argument("--tail-only", action="store_true",
                        help="restrict candidate search to the unobserved 2ms tail; not estimator hypothesis pruning")
    families.add_argument("--endpoint-only",action="store_true",
                        help="vary pre-acquisition shape but introduce no new tail acceleration/rate; original query time unchanged")
    args = parser.parse_args()
    if args.self_test: return self_test()
    names = ("witness", "graph", "parent", "motion", "closure", "policy", "packets", "trace", "position")
    paths = [getattr(args, name) for name in names]
    ac.need(all(paths) and args.manifest and args.worker and args.output_dir and args.sequence
            and 32 <= args.budget <= 2048, "explicit pinned inputs, query, worker and bounded budget required")
    ac.need(not args.output_dir.exists(), "refusing to overwrite search evidence")
    raw = [path.read_bytes() for path in paths]
    manifest_bytes = args.manifest.read_bytes();manifest = ac.load(manifest_bytes)
    ac.need(all(manifest.get(str(path.resolve())) == sha(data) for path, data in zip(paths, raw)), "input checksum mismatch")
    loaded = [raw[1] if k == 1 else data if k >= 6 else ac.load(data) for k, data in enumerate(raw)]
    config = setup(loaded[:7], args.sequence)
    header = ac.load(raw[1].splitlines()[0])
    ac.need(header["motion_proof_sha256"] == sha(raw[3]) and header["source_trace_sha256"] == sha(raw[7])
            and loaded[0]["closure_sha256"] == sha(raw[4]), "crossed motion/trace/closure context")
    sources = [Path(__file__), Path(ac.__file__), ROOT/"hexapod-server/tools/probe_native_angular_translation.cpp",
               ROOT/"hexapod-server/tools/support/native_gait_forward.hpp", Path(contract.__file__), args.worker]
    guards = {str(path.resolve()): sha(path.read_bytes()) for path in sources+paths}
    started = time.perf_counter();worker = Worker(args.worker, args.trace, args.packets)
    try: result = search(worker, config, args.budget, args.axis, args.tail_only, args.endpoint_only)
    finally: worker.close()
    ac.need(guards == {str(path.resolve()): sha(path.read_bytes()) for path in sources+paths}
            and args.manifest.read_bytes() == manifest_bytes, "input/source/binary changed during search")
    result.update(kind="original_history_angular_translation_numerical_search_not_admission", schema_version=1,
        sequence=args.sequence, source_and_input_sha256=guards, budget=args.budget, elapsed_s=time.perf_counter()-started,
        input_paths={name: str(path.resolve()) for name, path in zip(names, paths)},
        original_history_downsampled=False, original_error_or_motion_bounds_changed=False,
        reference_before_patch_changes="constant horizontal world velocity shift only; all earlier arrived flow constraints retained",
        restricted_family_not_all_explanations=True, continuous_physical_robot_feasibility="unresolved",
        native_profile_admitted=False, control_admission=False, physical_operations=False)
    contract.validate_report(result)
    args.output_dir.mkdir()
    with (args.output_dir/"report.json").open("x") as out: out.write(json.dumps(result, allow_nan=False)+"\n")
    return {"report": str((args.output_dir/"report.json").resolve()), "attempts": len(result["attempts"]),
        "best_numerical_pair_component_separation_mps": result["best_numerical"]["score_mps"],
        "fine_numerical_screen_pass": feasible(result["finer_replay_50us"]),
        "certified": False, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    print(json.dumps(main(), allow_nan=False))

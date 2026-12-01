"""Isolated stdin-only candidate replay, then independent DEVELOPMENT scoring."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time

from audit_practical_probabilistic_contract import CONTRACT, read_json
from check_practical_probabilistic_trial import causal_messages, finite_vector, load_bundle
from score_practical_probabilistic_replay import score
from audit_practical_probabilistic_contract import wilson_lower


def write(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, sort_keys=True, indent=2, allow_nan=False)
        stream.write("\n")


def candidate_json(line):
    def constant(value):
        raise ValueError("nonfinite candidate JSON: "+value)
    def pairs(items):
        out = {}
        for key, value in items:
            if key in out:
                raise ValueError("duplicate candidate field: "+key)
            out[key] = value
        return out
    return json.loads(line, object_pairs_hook=pairs, parse_constant=constant)


def run(bundle_dir, candidate, output_dir, timeout=120, candidate_arguments=()):
    contract = read_json(Path(__file__).resolve().parents[2]/CONTRACT)
    inputs, refs, aux_refs, manifest = load_bundle(bundle_dir, contract)
    candidate = Path(candidate).resolve()
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=False)
    # No reference path, seed, scenario label or actual noise regime is passed.
    payload = "".join(json.dumps(message, allow_nan=False)+"\n" for message in causal_messages(inputs))
    begin = time.monotonic()
    try:
        if tuple(candidate_arguments) not in ((), ("--tilt-region-99",)):
            raise ValueError("unsupported test candidate arguments")
        process = subprocess.run([str(candidate), *candidate_arguments], input=payload, text=True, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired as error:
        def text(value):
            return value.decode(errors="replace") if isinstance(value, bytes) else (value or "")
        (output/"candidate.jsonl").write_text(text(error.stdout))
        (output/"candidate.stderr").write_text(text(error.stderr))
        write(output/"run.json", {"scope": "development_only", "incomplete": True, "reason": "candidate_timeout", "control_authority": False})
        raise
    (output/"candidate.jsonl").write_text(process.stdout)
    (output/"candidate.stderr").write_text(process.stderr)
    write(output/"run.json", {"scope": "development_only", "candidate_sha256": hashlib.sha256(candidate.read_bytes()).hexdigest(), "candidate_arguments": list(candidate_arguments),
                             "input_sha256": manifest["artifact_sha256"]["inputs.json"], "returncode": process.returncode,
                             "elapsed_wall_s": time.monotonic()-begin, "control_authority": False})
    if process.returncode:
        raise ValueError("candidate rejected replay; partial logs retained")
    rows = [candidate_json(line) for line in process.stdout.splitlines()]
    return score_rows(inputs, refs, aux_refs, manifest, rows, output, tilt_probability=.99 if candidate_arguments else .95)


def score_rows(inputs, refs, aux_refs, manifest, rows, output=None, *, tilt_probability=.95):
    """Rescore saved raw outputs without executing the estimator a second time.

    With output=None this is read-only. The qualification wrapper owns its new
    independent manifest and admission decision; these low-level scores remain
    development diagnostics and cannot grant authority.
    """
    contract = read_json(Path(__file__).resolve().parents[2]/CONTRACT)
    if type(tilt_probability) is not float or tilt_probability not in (.95, .99):
        raise ValueError("explicit supported tilt probability required")
    tilt_chi2 = -2*math.log1p(-tilt_probability)
    if any(set(row) != {"estimate", "auxiliary", "diagnostics"} for row in rows):
        raise ValueError("candidate result schema")
    if any(row["diagnostics"]["control_authority"] is not False for row in rows):
        raise ValueError("test candidate claims authority")
    estimates = [row["estimate"] for row in rows]
    auxiliaries = [row["auxiliary"] for row in rows]
    if output is not None:
        write(output/"estimates.json", estimates)
        write(output/"auxiliary-estimates.json", auxiliaries)
    result = score(refs, estimates, contract)
    if len(rows) != len(inputs["queries_us"]) or any(row["estimate"]["query_us"] != q for row, q in zip(rows, inputs["queries_us"])):
        raise ValueError("candidate omitted/reordered complete schedule")
    tilt, position, tilt_coverage = [], [], []
    tilt_published = 0
    by_time = {}
    for ref, est, primary in zip(aux_refs, auxiliaries, rows):
        fields = {"trial", "epoch", "query_us", "tilt_rp_rad", "position_xy_m", "tilt_covariance_rp", "tilt_status"}
        if tilt_probability == .99:
            fields |= {"tilt_region_probability", "tilt_region_chi2_limit", "tilt_region_profile"}
        if set(est) != fields:
            raise ValueError("auxiliary output fields")
        if tilt_probability == .99 and (type(est["tilt_region_probability"]) is not float or est["tilt_region_probability"] != .99 or
                type(est["tilt_region_chi2_limit"]) is not float or not math.isfinite(est["tilt_region_chi2_limit"]) or
                abs(est["tilt_region_chi2_limit"]-tilt_chi2)>1e-12 or est["tilt_region_profile"] != "nominal_gaussian_99_not_certified_coverage"):
            raise ValueError("tilt confidence metadata does not match prospective profile")
        if (ref["trial"], ref["epoch"], ref["query_us"]) != (est["trial"], est["epoch"], est["query_us"]):
            raise ValueError("auxiliary output identity mismatch")
        if est["tilt_status"] not in ("initializing", "valid", "degraded", "unavailable"):
            raise ValueError("unknown tilt publication status")
        if est["position_xy_m"] is not None:
            finite_vector(est["position_xy_m"], 2)
        post_startup = ref["query_us"]-manifest["start_us"] >= contract["startup"]["allowance_us"]
        covered = False
        if est["tilt_rp_rad"] is not None:
            finite_vector(est["tilt_rp_rad"], 2)
            r, p = est["tilt_rp_rad"]
            rt, pt = ref["tilt_rp_rad"]
            # Angle between estimated and true gravity directions in body axes.
            cosine = math.sin(p)*math.sin(pt)+math.cos(p)*math.cos(pt)*math.cos(r-rt)
            if post_startup:
                tilt.append(math.acos(max(-1., min(1., cosine))))
            covariance = est["tilt_covariance_rp"]
            if type(covariance) is not list or len(covariance) != 2:
                raise ValueError("tilt covariance shape")
            for row in covariance:
                finite_vector(row, 2)
            a, b, c = covariance[0][0], covariance[0][1], covariance[1][1]
            if not all(math.isfinite(v) for row in covariance for v in row) or covariance[1][0] != b or a <= 0:
                raise ValueError("tilt covariance invalid")
            l11, l21 = math.sqrt(a), b/math.sqrt(a)
            if c-l21*l21 <= 0:
                raise ValueError("tilt covariance not positive definite")
            e1 = (r-rt)/l11
            e2 = ((p-pt)-l21*e1)/math.sqrt(c-l21*l21)
            major = .5*a+.5*c+math.hypot(.5*(a-c), b)
            usable = est["tilt_status"] == "valid" and math.sqrt(tilt_chi2*major) <= math.radians(contract["useful_uncertainty"]["tilt_region_radius_max_deg"])
            q, completed = primary["estimate"]["query_us"], primary["estimate"]["completed_us"]
            fast = primary["estimate"]["last_fast_us"]
            usable = usable and 0 < fast <= q <= completed and completed-fast <= contract["timing"]["fast_evidence_max_age_us"] and completed-q <= contract["timing"]["completion_deadline_us"]
            if post_startup:
                tilt_published += usable
            covered = bool(usable and math.hypot(e1, e2) <= math.sqrt(tilt_chi2))
        elif est["tilt_covariance_rp"] is not None or est["tilt_status"] == "valid":
            raise ValueError("missing tilt estimate marked valid")
        if ref["query_us"] == manifest["coverage_query_us"]:
            tilt_coverage.append(covered)
        by_time[ref["query_us"]] = est["position_xy_m"]
    window = contract["targets"]["displacement_window_us"]
    ref_by_time = {r["query_us"]: r for r in aux_refs}
    missing_windows = 0
    for t, start in ref_by_time.items():
        end = ref_by_time.get(t+window)
        if end is None:
            continue
        a, b = by_time[t], by_time[t+window]
        if a is None or b is None:
            missing_windows += 1
            continue
        error = math.hypot(*[(b[i]-a[i])-(end["position_xy_m"][i]-start["position_xy_m"][i]) for i in range(2)])
        limit = contract["targets"]["displacement_base_m"]+contract["targets"]["displacement_path_fraction"]*(end["path_length_m"]-start["path_length_m"])
        position.append({"start_us": t, "error_m": error, "limit_m": limit, "meets_error_target": error <= limit})
    timings = sorted(row["diagnostics"]["query_compute_us"] for row in rows)
    batch_timings = sorted(row["diagnostics"]["query_compute_us"]+row["diagnostics"]["event_compute_since_previous_query_us"] for row in rows)
    result["development_auxiliary_accuracy"] = {
        "tilt_finite_post_startup_queries": len(tilt), "tilt_published_post_startup_queries": tilt_published,
        "tilt_missing_post_startup_queries": len([r for r in refs if r["query_us"]-manifest["start_us"] >= contract["startup"]["allowance_us"]])-len(tilt),
        "tilt_error_p95_deg": math.degrees(sorted(tilt)[math.ceil(.95*len(tilt))-1]) if tilt else None,
        "displacement_windows": position, "missing_displacement_windows": missing_windows,
        "tilt_coverage_successes": sum(tilt_coverage), "tilt_independent_coverage_trials": len(tilt_coverage),
        "tilt_coverage_wilson_lower": wilson_lower(sum(tilt_coverage), len(tilt_coverage)),
        "tilt_region_semantics": "joint_Gaussian_roll_pitch_coordinates_geodesic_accuracy_separate"}
    result["replay_diagnostics"] = {
        "retained_events_peak": max(row["diagnostics"]["retained"] for row in rows),
        "rejected_events": rows[-1]["diagnostics"]["rejected_events"],
        "query_compute_p99_us": timings[math.ceil(.99*len(timings))-1],
        "events_and_query_compute_p99_us": batch_timings[math.ceil(.99*len(batch_timings))-1],
        "not_worker_or_end_to_end_timing": True,
        "source_sha256": {str(p.relative_to(Path(__file__).resolve().parents[2])): hashlib.sha256(p.read_bytes()).hexdigest()
                          for p in (Path(__file__), Path(__file__).with_name("generate_practical_probabilistic_trial.py"),
                                    Path(__file__).with_name("check_practical_probabilistic_trial.py"),
                                    Path(__file__).with_name("replay_practical_probabilistic_filter.cpp"),
                                    Path(__file__).parent/"support/practical_probabilistic_filter.hpp",
                                    Path(__file__).parent/"support/practical_probabilistic_publication.hpp",
                                    Path(__file__).parent/"support/practical_probabilistic_json.hpp",
                                    Path(__file__).parent.parent/"include/observation/practical_v1/relative_navigation_covariance.hpp")}}
    # Accuracy diagnostics are not tilt covariance, lifecycle or qualification.
    result["unscored_outputs"] = ["displacement_temporal_uncertainty", "full_fault_and_resource_campaign", "qualification_campaign"]
    if output is not None:
        write(output/"score.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle-dir", type=Path, required=True)
    parser.add_argument("--candidate", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--timeout", type=int, default=120)
    args = parser.parse_args()
    try:
        result = run(args.bundle_dir, args.candidate, args.output_dir, args.timeout)
        print(json.dumps({k: result[k] for k in ("scope", "groups", "replay_diagnostics", "control_authority")}, indent=2))
    except (ValueError, OSError, KeyError, subprocess.TimeoutExpired) as error:
        parser.exit(2, f"development replay failed: {error}\n")


if __name__ == "__main__":
    main()

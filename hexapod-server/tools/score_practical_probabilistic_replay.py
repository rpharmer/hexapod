"""Independent offline height/velocity development scorer; never grants admission.

Both inputs are JSON arrays, one record per scheduled query. References stay
in this scorer, not in an estimator input stream. See the README for semantics.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path

from audit_practical_probabilistic_contract import read_json, validate, wilson_lower


REFERENCE_FIELDS = {
    "trial", "scenario", "regime", "epoch", "trial_start_us", "query_us",
    "coverage_query", "height_m", "velocity_xy_mps",
    "frame", "profile_id",
}
ESTIMATE_FIELDS = {
    "trial", "epoch", "query_us", "estimate_us", "completed_us", "last_fast_us",
    "last_range_us", "status", "kind", "mean_h_vx_vy", "covariance_h_vx_vy",
    "frame", "profile_id",
}
Z95 = 1.959963984540054
CHI2_2_95 = 5.99146454710798


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("finite numeric value required")
    return value


def uint(value, positive=False):
    if type(value) is not int or value < (1 if positive else 0) or value > 2**64-1:
        raise ValueError("unsigned integer timestamp/epoch required")
    return value


def key(row):
    if type(row["trial"]) is not str or not row["trial"]:
        raise ValueError("nonempty trial ID required")
    return row["trial"], uint(row["epoch"], True), uint(row["query_us"], True)


def check_fields(row, fields):
    if type(row) is not dict or set(row) != fields:
        raise ValueError("missing/unknown record fields")


def check_profile(row, contract):
    if row["frame"] != contract["frames"]["navigation"] or row["profile_id"] != contract["profiles"]["software"]["id"]:
        raise ValueError("wrong frame or unsupported input profile")


def vector(value, count):
    if type(value) is not list or len(value) != count:
        raise ValueError("vector dimension mismatch")
    return [number(v) for v in value]


def covariance(value):
    if type(value) is not list or len(value) != 3:
        raise ValueError("joint covariance must be 3x3")
    p = [vector(row, 3) for row in value]
    lower = [[0.] * 3 for _ in range(3)]
    for i in range(3):
        for j in range(i+1):
            # Reject rather than silently symmetrize an estimator's output.
            if p[i][j] != p[j][i]:
                raise ValueError("asymmetric covariance")
            s = p[i][j] - sum(lower[i][k]*lower[j][k] for k in range(j))
            if i == j:
                if s <= 0 or not math.isfinite(s):
                    raise ValueError("nonpositive covariance")
                lower[i][j] = math.sqrt(s)
            else:
                lower[i][j] = s/lower[j][j]
    return p


def summary(errors, scheduled, published, coverage):
    ordered = sorted(errors)
    n = len(ordered)
    good = sum(coverage)
    scale = max(ordered, default=0.)
    rms = scale*math.sqrt(sum((e/scale)**2 for e in errors)/n) if scale else (0. if n else None)
    return {
        "scheduled_queries": scheduled,
        "finite_current_estimates": n,
        "missing_or_wrong_time_estimates": scheduled-n,
        "published_usable_queries": published,
        "availability": published/scheduled if scheduled else None,
        "rmse": rms,
        "p95_nearest_rank": ordered[math.ceil(.95*n)-1] if n else None,
        "independent_coverage_trials": len(coverage),
        "coverage_successes": good,
        "coverage_fraction": good/len(coverage) if coverage else None,
        "coverage_wilson_lower": wilson_lower(good, len(coverage)) if coverage else None,
    }


def score(references, estimates, contract):
    validate(contract)
    if type(references) is not list or type(estimates) is not list or not references:
        raise ValueError("nonempty reference array and estimate array required")
    by_key = {}
    for row in estimates:
        check_fields(row, ESTIMATE_FIELDS)
        check_profile(row, contract)
        k = key(row)
        if k in by_key:
            raise ValueError("duplicate estimator query")
        by_key[k] = row
    seen, trials, coverage_count = set(), {}, defaultdict(int)
    groups = defaultdict(lambda: {"height": [], "velocity": [], "scheduled": 0,
                                 "height_published": 0, "velocity_published": 0,
                                 "height_coverage": [], "velocity_coverage": [],
                                 "startup": 0, "startup_height_published": 0,
                                 "startup_velocity_published": 0,
                                 "integrity": 0, "reasons": defaultdict(int)})
    per_query = []
    for ref in references:
        check_fields(ref, REFERENCE_FIELDS)
        check_profile(ref, contract)
        k = key(ref)
        if k in seen:
            raise ValueError("duplicate reference query")
        seen.add(k)
        if k not in by_key:
            raise ValueError("estimator omitted scheduled query; provide unavailable record")
        if ref["scenario"] not in contract["scenarios"] or ref["regime"] not in contract["regimes"]:
            raise ValueError("undeclared scenario/regime")
        start = uint(ref["trial_start_us"], True)
        elapsed = k[2] - start
        if elapsed < 0 or elapsed > contract["startup"]["trial_duration_us"]:
            raise ValueError("reference query outside declared trial")
        identity = (ref["scenario"], ref["regime"], ref["epoch"], start)
        if k[0] in trials and trials[k[0]] != identity:
            raise ValueError("trial changes scenario/regime/epoch/start")
        trials[k[0]] = identity
        h = number(ref["height_m"])
        vx, vy = vector(ref["velocity_xy_mps"], 2)
        env = contract["envelope"]
        if not env["min_chassis_height_m"] <= h <= env["max_chassis_height_m"] or math.hypot(vx, vy) > env["max_planar_speed_mps"]:
            raise ValueError("nominal reference exceeds declared envelope")
        if type(ref["coverage_query"]) is not bool:
            raise ValueError("coverage selector must be boolean")
        after_startup = elapsed >= contract["startup"]["allowance_us"]
        if ref["coverage_query"]:
            if not after_startup:
                raise ValueError("coverage query selected in startup")
            coverage_count[k[0]] += 1
        est = by_key[k]
        states = est["status"]
        if type(states) is not dict or set(states) != {"height", "velocity"}:
            raise ValueError("output-specific height/velocity status required")
        if any(s not in ("initializing", "valid", "degraded", "unavailable") for s in states.values()):
            raise ValueError("unknown publication status")
        if est["kind"] not in ("current_prediction", "exposure_mean", "delayed_observation", "none"):
            raise ValueError("unknown output semantics")
        for name in ("estimate_us", "completed_us", "last_fast_us", "last_range_us"):
            uint(est[name])
        if est["completed_us"] < est["query_us"]:
            raise ValueError("completion before request")
        mean, p = est["mean_h_vx_vy"], est["covariance_h_vx_vy"]
        if mean is None:
            if p is not None or "valid" in states.values():
                raise ValueError("missing mean with covariance or valid status")
        else:
            mean = vector(mean, 3)
            p = covariance(p)
        current = mean is not None and est["kind"] == "current_prediction" and est["estimate_us"] == ref["query_us"]
        reasons = []
        if not current:
            reasons.append("missing_or_not_current")
        now, q = est["completed_us"], est["query_us"]
        timing = contract["timing"]
        if now-q > timing["completion_deadline_us"]:
            reasons.append("deadline_miss")
        for name, bound in (("last_fast_us", timing["fast_evidence_max_age_us"]),
                            ("last_range_us", timing["range_evidence_max_age_us"])):
            if not 0 < est[name] <= q or now-est[name] > bound:
                reasons.append(name + "_stale_or_future")
        hc = vc = False
        height_reasons, velocity_reasons = [], []
        if mean is not None:
            dx, dy = mean[1]-vx, mean[2]-vy
            # Whiten instead of forming a determinant that may underflow.
            l11 = math.sqrt(p[1][1])
            l21 = p[1][2]/l11
            conditional = p[2][2]-l21*l21
            if conditional <= 0:
                raise ValueError("singular velocity marginal")
            l22 = math.sqrt(conditional)
            e1 = dx/l11
            e2 = (dy-l21*e1)/l22
            major = .5*p[1][1]+.5*p[2][2]+math.hypot(.5*(p[1][1]-p[2][2]), p[1][2])
            hc = abs(mean[0]-h) <= Z95*math.sqrt(p[0][0])
            vc = math.hypot(e1, e2) <= math.sqrt(CHI2_2_95)
            caps = contract["useful_uncertainty"]
            if Z95*math.sqrt(p[0][0]) > caps["height_region_half_width_max_m"]:
                height_reasons.append("height_uncertainty_envelope")
            if math.sqrt(CHI2_2_95)*math.sqrt(major) > caps["planar_joint_region_major_radius_max_mps"]:
                velocity_reasons.append("velocity_uncertainty_envelope")
        usable_h = states["height"] == "valid" and not reasons and not height_reasons
        usable_v = states["velocity"] == "valid" and not reasons and not velocity_reasons
        group = groups[(ref["regime"], ref["scenario"])]
        if (states["height"] == "valid" and (reasons or height_reasons)) or (states["velocity"] == "valid" and (reasons or velocity_reasons)):
            group["integrity"] += 1
        if after_startup:
            group["scheduled"] += 1
            group["height_published"] += usable_h
            group["velocity_published"] += usable_v
            if current:
                group["height"].append(abs(mean[0]-h))
                group["velocity"].append(math.hypot(mean[1]-vx, mean[2]-vy))
        else:
            group["startup"] += 1
            group["startup_height_published"] += usable_h
            group["startup_velocity_published"] += usable_v
        if ref["coverage_query"]:
            group["height_coverage"].append(bool(usable_h and hc))
            group["velocity_coverage"].append(bool(usable_v and vc))
        for reason in reasons+height_reasons+velocity_reasons:
            group["reasons"][reason] += 1
        per_query.append({"trial": k[0], "query_us": q, "startup": not after_startup,
                          "usable": {"height": usable_h, "velocity": usable_v},
                          "current_estimate": current,
                          "reasons": reasons+height_reasons+velocity_reasons})
    if set(by_key) != seen:
        raise ValueError("estimator query has no independent reference")
    if any(coverage_count[t] != 1 for t in trials):
        raise ValueError("each independent trajectory needs exactly one preselected coverage query")
    result = []
    for (regime, scenario), g in sorted(groups.items()):
        result.append({"regime": regime, "scenario": scenario,
                       "height": summary(g["height"], g["scheduled"], g["height_published"], g["height_coverage"]),
                       "velocity": summary(g["velocity"], g["scheduled"], g["velocity_published"], g["velocity_coverage"]),
                       "startup_queries": g["startup"],
                       "startup_usable_queries": {"height": g["startup_height_published"], "velocity": g["startup_velocity_published"]},
                       "invalid_valid_publications": g["integrity"], "reason_counts": dict(g["reasons"])})
    return {"schema_version": 1, "contract_id": contract["contract_id"],
            "scope": "development_height_velocity_scoring_not_qualification",
            "independent_trajectories": len(trials), "scheduled_queries": len(references),
            "groups": result, "queries": per_query,
            "unscored_outputs": ["tilt", "relative_displacement", "runtime_resource_campaign",
                                 "independent_generator_full_schedule_and_campaign"],
            "software_qualified": False, "uncertainty_qualified": False, "control_authority": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--references", type=Path, required=True)
    parser.add_argument("--estimates", type=Path, required=True)
    parser.add_argument("--contract", type=Path, default=Path(__file__).resolve().parents[2] / "docs/testing-baselines/gates/practical-probabilistic-v1.json")
    args = parser.parse_args()
    try:
        print(json.dumps(score(read_json(args.references), read_json(args.estimates), read_json(args.contract)),
                         indent=2, allow_nan=False))
    except (ValueError, OSError, KeyError, OverflowError) as error:
        parser.exit(2, f"replay score rejected: {error}\n")


if __name__ == "__main__":
    main()

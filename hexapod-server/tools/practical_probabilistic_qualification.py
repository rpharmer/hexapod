"""Prospective height/velocity synthetic statistical component; never grants control.

Freeze/validate first. Each trajectory is executed once; independent scoring
reopens and checks raw artifacts, not just previously computed green summaries.
Runtime/physical admission and the full resource/load campaign remain separate.
"""
from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
import copy
import hashlib
import json
import math
from pathlib import Path
import platform
import re
import shutil
import subprocess

from audit_practical_probabilistic_contract import CONTRACT, read_json, wilson_lower
from check_practical_probabilistic_trial import canonical_hash, check_bundle, load_bundle
from generate_practical_probabilistic_trial import make_trial, START_US, write_trial
from run_practical_probabilistic_development import candidate_json, run, score_rows, write

ROOT = Path(__file__).resolve().parents[2]
SCHEMA = "practical-probabilistic-height-velocity-launch-v3-200"
SCOPE = "synthetic_height_velocity_accuracy_coverage_component_only"
SCOPE_CONTRACT = Path("docs/testing-baselines/gates/practical-probabilistic-height-velocity-v3.json")
REQUIRED_OUTPUTS = ("height", "velocity")
EXPECTED_SCOPE = {
    "schema": "practical-probabilistic-output-scope-v1",
    "id": "practical-probabilistic-height-velocity-v3",
    "base_contract": str(CONTRACT),
    "base_contract_sha256": "4c3184da77666dc0e20f75efbd3f7f126e9b85b95b5b7e26ed803b3473120560",
    "required_outputs": list(REQUIRED_OUTPUTS),
    "auxiliary_outputs": {"tilt": "diagnostic_only_not_qualified"},
    "retained_checks": [
        "base_height_velocity_accuracy_availability_freshness_and_useful_region_limits",
        "base_per_output_per_regime_one_sided_wilson_lower_0.90",
        "all_displacement_accuracy_windows",
        "shared_state_context_identity_finiteness_and_covariance_integrity",
        "auxiliary_publication_integrity",
    ],
    "retained_model": "unchanged_attitude_persistent_shared_noise_and_cross_covariance_propagation",
    "sampling": {"total_trials": 200, "regime_allocation": [67, 67, 66]},
    "prior_full_profile_result": "practical-b4-v2-200-20261103-01_remains_failed_not_regraded",
    "new_data_required": True,
    "software_qualified": False, "uncertainty_qualified": False,
    "hardware_qualified": False, "control_authority": False,
}
TILT_PROFILE = "tilt99_v4"
TILT_CONTRACT = Path("docs/testing-baselines/gates/practical-probabilistic-tilt99-v4.json")
EXPECTED_TILT_SCOPE = {
    "schema": "practical-probabilistic-output-scope-v1", "id": "practical-probabilistic-tilt99-v4",
    "base_contract": str(CONTRACT), "base_contract_sha256": EXPECTED_SCOPE["base_contract_sha256"],
    "required_outputs": ["height", "velocity", "tilt"], "auxiliary_outputs": {},
    "tilt_region_probability": .99, "tilt_region_semantics": "nominal_gaussian_99_not_certified_coverage",
    "other_regions_probability": .95,
    "retained_model": EXPECTED_SCOPE["retained_model"],
    "retained_gates": "all_base_accuracy_availability_freshness_integrity_useful_radius_displacement_and_per_regime_wilson_gates",
    "sampling": {"total_trials": 200, "regime_allocation": [67, 67, 66]},
    "old_results_regraded": False, "new_data_required": True, "certified_99_coverage_claim": False,
    "software_qualified": False, "uncertainty_qualified": False, "hardware_qualified": False, "control_authority": False,
}
TILT_ONLY_PROFILE = "tilt_only_v5"
TILT_ONLY_CONTRACT = Path("docs/testing-baselines/gates/practical-probabilistic-tilt-only-v5.json")
EXPECTED_TILT_ONLY_SCOPE = dict(EXPECTED_TILT_SCOPE, **{
    "id": "practical-probabilistic-tilt-only-v5", "required_outputs": ["tilt"],
    "auxiliary_outputs": {"height": "recorded_coverage_not_requalified_here", "velocity": "recorded_coverage_not_requalified_here"},
    "retained_gates": "all_base_accuracy_availability_freshness_integrity_useful_radius_displacement_and_tilt_per_regime_wilson_gates",
    "reused_height_velocity_certificate": "docs/testing-baselines/hardware/practical-probabilistic-hv-v3-200-result-2026-11-03.json",
    "reused_height_velocity_certificate_sha256": "4a20f4a4de32a34e2372fb16a9313a13563c8f64c201c3cbdc78c88e26b85c08",
    "required_unchanged_filter_sha256": "b831fc515a06a3c12860c595e68210f7bd810abeb372067f8c681127766d637c",
    "required_equivalence_tested_candidate_sha256": "27b8f3a8cb2618ab4db86ad8c9ff9484d0653b06848e13ac3422323da98b32f1",
    "required_replay_source_sha256": "1318030eb6cfc440f4d8602ac624e85fa06f1ce40ccfa246ab78c1e1ab36b0b7",
    "cross_version_equivalence_evidence_sha256": "69aefbabeed2d6a2aef061ab4d476ca558180912954635b04085481adb59e3d5",
    "joint_package_admission": False,
})


def profile_info(profile="height_velocity_v3"):
    if profile == "height_velocity_v3":
        return SCHEMA, SCOPE, SCOPE_CONTRACT, EXPECTED_SCOPE, REQUIRED_OUTPUTS, .95
    if profile == TILT_PROFILE:
        return ("practical-probabilistic-tilt99-launch-v4-200", "synthetic_height_velocity_tilt99_component_only",
                TILT_CONTRACT, EXPECTED_TILT_SCOPE, ("height", "velocity", "tilt"), .99)
    if profile == TILT_ONLY_PROFILE:
        return ("practical-probabilistic-tilt-only-launch-v5-200", "synthetic_tilt99_output_only_with_reused_hv_certificate",
                TILT_ONLY_CONTRACT, EXPECTED_TILT_ONLY_SCOPE, ("tilt",), .99)
    raise ValueError("unsupported qualification profile")


def manifest_profile(manifest):
    for profile in ("height_velocity_v3", TILT_PROFILE, TILT_ONLY_PROFILE):
        if manifest.get("schema") == profile_info(profile)[0]:return profile
    raise ValueError("unsupported qualification profile/schema")
CANDIDATE = "hexapod-server/build-tests/replay_practical_probabilistic_filter"
CASES = tuple(("nominal", s) for s in ("stationary", "forward", "reverse", "strafe_left", "strafe_right", "diagonal", "turn_in_place", "changing_velocity", "heave_tilt", "moving_start"))+(
    ("height_low", "moving_start"), ("height_low", "reverse"), ("height_low", "strafe_right"),
    ("height_high", "forward"), ("height_high", "strafe_left"), ("height_high", "diagonal"),
    ("tilt_turn", "heave_tilt"), ("tilt_turn", "turn_in_place"), ("tilt_turn", "changing_velocity"),
    ("rapid_changes", "changing_velocity"))
SOURCES = (
    "hexapod-server/tools/practical_probabilistic_qualification.py",
    "hexapod-server/tools/audit_practical_probabilistic_contract.py",
    "hexapod-server/tools/score_practical_probabilistic_replay.py",
    "hexapod-server/tools/generate_practical_probabilistic_trial.py",
    "hexapod-server/tools/check_practical_probabilistic_trial.py",
    "hexapod-server/tools/run_practical_probabilistic_development.py",
    "hexapod-server/tools/audit_native_point_alias.py",
    "hexapod-server/tools/check_native_point_alias.py",
    "hexapod-server/tools/replay_practical_probabilistic_filter.cpp",
    "hexapod-server/tools/support/practical_probabilistic_filter.hpp",
    "hexapod-server/tools/support/practical_probabilistic_publication.hpp",
    "hexapod-server/tools/support/practical_probabilistic_json.hpp",
    "hexapod-server/tools/support/practical_probabilistic_session.hpp",
    "hexapod-server/tools/support/practical_probabilistic_worker.hpp",
    "hexapod-server/tools/support/practical_probabilistic_tilt.hpp",
    "hexapod-server/include/observation/practical_v1/relative_navigation_covariance.hpp",
    "hexapod-server/tests/test_practical_probabilistic_qualification.py",
    "hexapod-server/tests/test_practical_probabilistic_tilt_profile.py",
    "hexapod-server/tests/test_practical_probabilistic_modular_scope.py",
    "hexapod-server/CMakeLists.txt",
    "hexapod-server/build-tests/CMakeFiles/replay_practical_probabilistic_filter.dir/flags.make",
    str(CONTRACT),
    str(SCOPE_CONTRACT),
    str(TILT_CONTRACT),
    str(TILT_ONLY_CONTRACT),
    EXPECTED_TILT_ONLY_SCOPE["reused_height_velocity_certificate"],
)
POLICY = {
    "total_trials": 200, "regime_allocation_in_contract_order": [67, 67, 66],
    "sampling_contract_amendment": {
        "supersedes": "coverage.minimum_trajectories_per_regime",
        "original_minimum_per_regime": 400,
        "replacement": "200_total_allocated_67_67_66",
        "authority": "user_2026-11-03_200_total_cap",
        "other_acceptance_thresholds_unchanged": True,
    },
    "replicates_per_case_min": 3, "replicates_per_case_max": 4, "time_strata": 20,
    "coverage_query_rule": "balanced_twenty_strata_rotated_by_replicate_before_candidate",
    "candidate_timeout_s": 30, "execution_workers": 2,
    "disk_budget_bytes": 4*1024**3, "free_space_reserve_bytes": 2*1024**3,
    "failed_or_unavailable_coverage_success": False, "rerun_failed_trials": False,
    "physical_work": False, "runtime_selection": False, "control_authority": False,
}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def host():
    return {"platform": platform.platform(), "python": platform.python_version(),
            "compiler": subprocess.check_output(["c++", "--version"], text=True).splitlines()[0]}


def validate_scope(contract, profile="height_velocity_v3"):
    # Exact prospective amendment: never edit/reinterpret the frozen base or v2 result.
    expected = profile_info(profile)[3]
    if canonical_hash(contract) != canonical_hash(expected) or sha(ROOT/CONTRACT) != expected["base_contract_sha256"]:
        raise ValueError("height/velocity scope contract drift")
    if profile == TILT_ONLY_PROFILE:
        pins = ((expected["reused_height_velocity_certificate"], "reused_height_velocity_certificate_sha256"),
                ("hexapod-server/tools/support/practical_probabilistic_filter.hpp", "required_unchanged_filter_sha256"),
                (CANDIDATE, "required_equivalence_tested_candidate_sha256"),
                ("hexapod-server/tools/replay_practical_probabilistic_filter.cpp", "required_replay_source_sha256"))
        if any(sha(ROOT/path) != expected[key] for path,key in pins):
            raise ValueError("modular reuse requires unchanged certified model and equivalence-tested candidate")
        certificate = read_json(ROOT/expected["reused_height_velocity_certificate"])
        if certificate["height_velocity_component_pass"] is not True or certificate["evaluation_complete"] is not True:
            raise ValueError("reused height/velocity certificate did not pass")
    return contract


def specifications(launch_id, contract, profile="height_velocity_v3"):
    profile_info(profile)
    if type(launch_id) is not str or not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,95}", launch_id):
        raise ValueError("safe nonempty launch ID required")
    specs = []
    if len(contract["regimes"]) != 3 or len(CASES) != 20:
        raise ValueError("200-trial design requires the frozen three regimes / twenty cases")
    for index in range(POLICY["total_trials"]):
        regime = contract["regimes"][index % 3]
        variant, scenario = CASES[(index//3) % 20]
        replicate = index//60
        stratum = (index+5*replicate) % POLICY["time_strata"]
        prefix = {TILT_PROFILE: "independent-tilt99-v4-200", TILT_ONLY_PROFILE: "independent-tilt-only-v5-200"}.get(profile,"independent-height-velocity-v3-200")
        domain = f"{prefix}/{launch_id}/{regime}/{variant}/{scenario}/{replicate}"
        seed = int.from_bytes(hashlib.sha256(domain.encode()).digest()[:8], "big") & ((1 << 63)-1)
        offset = contract["startup"]["allowance_us"]+(2*stratum+1)*(contract["startup"]["trial_duration_us"]-contract["startup"]["allowance_us"])//40
        offset -= offset % contract["timing"]["query_period_us"]
        specs.append({"trial_key": hashlib.sha256(domain.encode()).hexdigest()[:24], "scenario": scenario,
                      "motion_variant": variant, "regime": regime, "replicate": replicate, "seed": seed,
                      "time_stratum": stratum, "coverage_query_us": START_US+offset})
    # Mix host-time order without using outcome/status or changing acquisition.
    specs.sort(key=lambda s: hashlib.sha256((launch_id+"/order/"+s["trial_key"]).encode()).digest())
    if len({s["seed"] for s in specs}) != len(specs) or len({s["trial_key"] for s in specs}) != len(specs):
        raise ValueError("independent trial identity collision")
    return specs


def make_manifest(launch_id, artifact_directory, profile="height_velocity_v3"):
    schema, scope, scope_contract, _, _, _ = profile_info(profile)
    contract = read_json(ROOT/CONTRACT)
    validate_scope(read_json(ROOT/scope_contract), profile)
    artifact_directory = Path(artifact_directory).resolve()
    if artifact_directory.exists() or not artifact_directory.parent.is_dir() or artifact_directory.is_relative_to(ROOT):
        raise ValueError("new external artifact directory with existing parent required")
    manifest = {"schema": schema, "launch_id": launch_id, "scope": scope,
                "artifact_directory": str(artifact_directory),
                "contract_sha256": sha(ROOT/CONTRACT), "scope_contract_sha256": sha(ROOT/scope_contract),
                "host": host(), "policy": copy.deepcopy(POLICY),
                "source_sha256": {p: sha(ROOT/p) for p in SOURCES},
                "candidate": {"path": CANDIDATE, "sha256": sha(ROOT/CANDIDATE)},
                "trials": specifications(launch_id, contract, profile),
                "software_qualified": False, "uncertainty_qualified": False, "hardware_qualified": False, "control_authority": False}
    if profile in (TILT_PROFILE,TILT_ONLY_PROFILE):manifest["candidate_arguments"] = ["--tilt-region-99"]
    manifest["manifest_sha256"] = canonical_hash(manifest)
    return manifest


def validate_manifest(manifest, current=True):
    if type(manifest) is not dict:raise ValueError("qualification manifest object required")
    profile = manifest_profile(manifest)
    schema, scope, scope_contract, _, _, _ = profile_info(profile)
    expected_fields = {"schema", "launch_id", "scope", "artifact_directory", "contract_sha256", "scope_contract_sha256", "host", "policy", "source_sha256", "candidate", "trials",
                       "software_qualified", "uncertainty_qualified", "hardware_qualified", "control_authority", "manifest_sha256"}
    if profile in (TILT_PROFILE,TILT_ONLY_PROFILE):expected_fields.add("candidate_arguments")
    if set(manifest) != expected_fields:
        raise ValueError("qualification manifest fields")
    unsigned = {k: v for k, v in manifest.items() if k != "manifest_sha256"}
    if canonical_hash(unsigned) != manifest["manifest_sha256"]:
        raise ValueError("qualification manifest checksum")
    if manifest["schema"] != schema or manifest["scope"] != scope:
        raise ValueError("unsupported qualification scope")
    if profile in (TILT_PROFILE,TILT_ONLY_PROFILE) and manifest["candidate_arguments"] != ["--tilt-region-99"]:
        raise ValueError("tilt profile requires explicit candidate confidence argument")
    artifact_directory = Path(manifest["artifact_directory"])
    if not artifact_directory.is_absolute() or str(artifact_directory.resolve()) != str(artifact_directory) or artifact_directory.is_relative_to(ROOT):
        raise ValueError("qualification artifact path is not canonical/external")
    if any(manifest[k] is not False for k in ("software_qualified", "uncertainty_qualified", "hardware_qualified", "control_authority")):
        raise ValueError("manifest grants authority")
    contract = read_json(ROOT/CONTRACT)
    validate_scope(read_json(ROOT/scope_contract), profile)
    if (manifest["contract_sha256"] != sha(ROOT/CONTRACT) or
            manifest["scope_contract_sha256"] != sha(ROOT/scope_contract) or
            canonical_hash(manifest["policy"]) != canonical_hash(POLICY)):
        raise ValueError("contract/policy drift")
    if canonical_hash(manifest["trials"]) != canonical_hash(specifications(manifest["launch_id"], contract, profile)):
        raise ValueError("trial/seed/coverage-time manifest changed")
    if set(manifest["source_sha256"]) != set(SOURCES) or set(manifest["candidate"]) != {"path", "sha256"} or manifest["candidate"]["path"] != CANDIDATE:
        raise ValueError("incomplete frozen dependency ledger")
    if current:
        if manifest["host"] != host() or manifest["candidate"]["sha256"] != sha(ROOT/CANDIDATE):
            raise ValueError("candidate/build host changed")
        for p, digest in manifest["source_sha256"].items():
            if sha(ROOT/p) != digest:
                raise ValueError("source/build drift: "+p)
    return manifest


def prepare_bundle(spec):
    bundle = make_trial(spec["scenario"], spec["regime"], spec["seed"], variant=spec["motion_variant"])
    inputs, refs, aux, manifest = bundle
    # Frozen selection happens BEFORE child execution, on the scorer side only.
    for row in refs:
        row["coverage_query"] = row["query_us"] == spec["coverage_query_us"]
    manifest["coverage_query_us"] = spec["coverage_query_us"]
    manifest["artifact_sha256"]["references.json"] = canonical_hash(refs)
    check_bundle(*bundle, read_json(ROOT/CONTRACT))
    return bundle


def metrics(inputs, refs, auxiliary, bundle_manifest, rows, profile="height_velocity_v3"):
    probability = profile_info(profile)[5]
    chi2 = -2*math.log1p(-probability)
    report = score_rows(inputs, refs, auxiliary, bundle_manifest, rows, tilt_probability=probability)
    contract = read_json(ROOT/CONTRACT)
    group, aux, targets = report["groups"][0], report["development_auxiliary_accuracy"], contract["targets"]
    h, v = group["height"], group["velocity"]
    scheduled = sum(r["query_us"]-inputs["trial_start_us"] >= contract["startup"]["allowance_us"] for r in refs)
    bad_tilt = 0
    for row in rows:
        est, tilt = row["estimate"], row["auxiliary"]
        if any(type(tilt[k]) is not int for k in ("epoch", "query_us")):
            raise ValueError("auxiliary integer identity required")
        if tilt["tilt_status"] == "valid":
            p = tilt["tilt_covariance_rp"]
            if p is None:
                raise ValueError("valid tilt without covariance")
            major = .5*p[0][0]+.5*p[1][1]+math.hypot(.5*(p[0][0]-p[1][1]), p[0][1])
            q, done, acquired = est["query_us"], est["completed_us"], est["last_fast_us"]
            valid = (0 < acquired <= q <= done and done-acquired <= 50000 and done-q <= 50000 and
                     math.sqrt(chi2*major) <= math.radians(contract["useful_uncertainty"]["tilt_region_radius_max_deg"]))
            bad_tilt += not valid
    coverage = {"height": h["coverage_successes"] == 1, "velocity": v["coverage_successes"] == 1,
                "tilt": aux["tilt_coverage_successes"] == 1}
    checks = {
        "complete_finite_current_height_velocity": h["finite_current_estimates"] == scheduled and v["finite_current_estimates"] == scheduled,
        "height_accuracy": h["rmse"] is not None and h["rmse"] <= targets["height_rmse_m"] and h["p95_nearest_rank"] <= targets["height_abs_error_p95_m"],
        "velocity_accuracy": v["rmse"] is not None and v["rmse"] <= targets["planar_vector_rmse_mps"] and v["p95_nearest_rank"] <= targets["planar_error_norm_p95_mps"],
        "height_velocity_availability": min(h["availability"], v["availability"]) >= targets["minimum_nominal_availability"],
        "all_displacement_windows": aux["missing_displacement_windows"] == 0 and len(aux["displacement_windows"]) == 401 and all(w["meets_error_target"] for w in aux["displacement_windows"]),
        "no_integrity_failure": group["invalid_valid_publications"] == 0 and bad_tilt == 0 and report["replay_diagnostics"]["rejected_events"] == 0,
        "one_preselected_query_per_output": h["independent_coverage_trials"] == v["independent_coverage_trials"] == 1,
    }
    # Tilt still participates in all state/covariance calculations and structural
    # integrity checks above. Its own accuracy/coverage is not a v3 admission output.
    auxiliary_checks = {
        "tilt_accuracy_and_completeness": aux["tilt_finite_post_startup_queries"] == scheduled and aux["tilt_error_p95_deg"] is not None and aux["tilt_error_p95_deg"] <= targets["tilt_error_p95_deg"],
        "tilt_availability": aux["tilt_published_post_startup_queries"]/scheduled >= targets["minimum_nominal_availability"],
        "one_preselected_tilt_query": aux["tilt_independent_coverage_trials"] == 1,
    }
    if profile in (TILT_PROFILE,TILT_ONLY_PROFILE):
        checks.update(auxiliary_checks)
        auxiliary_checks = {}
    return {"checks": checks, "checks_pass": all(checks.values()), "coverage": coverage,
            "auxiliary_checks": auxiliary_checks, "tilt_qualified": False,
            "height_rmse_m": h["rmse"], "velocity_rmse_mps": v["rmse"], "tilt_p95_deg": aux["tilt_error_p95_deg"],
            "availability": {"height": h["availability"], "velocity": v["availability"], "tilt": aux["tilt_published_post_startup_queries"]/scheduled},
            "scheduled_queries": len(refs), "post_startup_queries": scheduled,
            "invalid_tilt_publications": bad_tilt, "control_authority": False}


def inventory(directory):
    return {str(p.relative_to(directory)): sha(p) for p in sorted(directory.rglob("*")) if p.is_file() and p.name != "receipt.json"}


def execute_trial(manifest, spec, directory):
    validate_manifest(manifest)
    if spec not in manifest["trials"]:
        raise ValueError("unmanifested execution request")
    if directory.resolve() != Path(manifest["artifact_directory"])/"trials"/spec["trial_key"]:
        raise ValueError("trial output differs from frozen one-shot destination")
    directory.mkdir(parents=True, exist_ok=False)
    receipt = {"manifest_sha256": manifest["manifest_sha256"], "specification": spec, "status": "failed",
               "failure_reason": None, "metrics": None, "control_authority": False}
    try:
        bundle = prepare_bundle(spec)
        write_trial(directory/"inputs", bundle)
        run(directory/"inputs", ROOT/CANDIDATE, directory/"replay", timeout=POLICY["candidate_timeout_s"], candidate_arguments=manifest.get("candidate_arguments", ()))
        rows = [candidate_json(line) for line in (directory/"replay/candidate.jsonl").read_text().splitlines()]
        receipt["metrics"] = metrics(*bundle, rows, profile=manifest_profile(manifest))
        receipt["status"] = "scored"
    except (ValueError, OSError, KeyError, subprocess.TimeoutExpired) as error:
        receipt["failure_reason"] = str(error)
    receipt["artifact_sha256"] = inventory(directory)
    receipt["artifact_bytes"] = sum(p.stat().st_size for p in directory.rglob("*") if p.is_file())
    write(directory/"receipt.json", receipt)
    return receipt


def aggregate(manifest, results, sealed):
    validate_manifest(manifest)
    profile = manifest_profile(manifest)
    _, scope, _, expected_scope, required, probability = profile_info(profile)
    by_key = {}
    for result in results:
        key = result["specification"]["trial_key"]
        if key in by_key:
            raise ValueError("duplicate trajectory result")
        by_key[key] = result
    expected = {s["trial_key"]: s for s in manifest["trials"]}
    if set(by_key)-set(expected):
        raise ValueError("unmanifested result")
    for key, result in by_key.items():
        if canonical_hash(result["specification"]) != canonical_hash(expected[key]) or result["manifest_sha256"] != manifest["manifest_sha256"]:
            raise ValueError("result specification/launch changed")
    regimes = []
    for regime in read_json(ROOT/CONTRACT)["regimes"]:
        specs = [s for s in manifest["trials"] if s["regime"] == regime]
        successes = {k: 0 for k in ("height", "velocity", "tilt")}
        failures, completed, auxiliary_failures = [], 0, []
        for spec in specs:
            r = by_key.get(spec["trial_key"])
            if r is None or r["status"] != "scored" or r["metrics"] is None:
                failures.append(spec["trial_key"])
                continue
            completed += 1
            if not r["metrics"]["checks_pass"]:
                failures.append(spec["trial_key"])
            failed_aux = [name for name, passed in r["metrics"].get("auxiliary_checks", {}).items() if not passed]
            if failed_aux:
                auxiliary_failures.append({"trial_key": spec["trial_key"], "checks": failed_aux})
            for name in successes:
                successes[name] += bool(r["metrics"]["coverage"][name])
        regions = {name: {"successes": n, "scheduled_independent_trials": len(specs), "fraction": n/len(specs),
                          "wilson_lower": wilson_lower(n, len(specs))} for name, n in successes.items()}
        regimes.append({"regime": regime, "scheduled_trials": len(specs), "scored_trials": completed,
                        "failed_or_missing_trials": failures,
                        "coverage": {name: regions[name] for name in required},
                        "auxiliary_coverage": {name: regions[name] for name in regions if name not in required},
                        "auxiliary_failed_checks": auxiliary_failures,
                        "gates_pass": completed == len(specs) and not failures and all(regions[name]["wilson_lower"] >= .90 for name in required)})
    complete = sealed and len(by_key) == len(expected)
    component_pass = complete and all(r["gates_pass"] for r in regimes)
    return {"scope": scope, "required_outputs": list(required),
            "auxiliary_outputs": expected_scope["auxiliary_outputs"],
            "tilt_region_probability": probability, "certified_99_coverage_claim": False,
            "scope_contract_sha256": manifest["scope_contract_sha256"],
            "sampling_contract_amendment": copy.deepcopy(manifest["policy"]["sampling_contract_amendment"]),
            "manifest_sha256": manifest["manifest_sha256"], "scheduled_trials": len(expected), "receipts": len(by_key),
            "evaluation_complete": complete, "regimes": regimes,
            "statistical_component_pass": component_pass, "height_velocity_component_pass": component_pass and "height" in required,
            "tilt_component_pass": component_pass and "tilt" in required,
            "reused_height_velocity_certificate": expected_scope.get("reused_height_velocity_certificate"),
            "joint_package_admission": False,
            "full_profile_qualified": False, "tilt_qualified": False,
            "unscored": ["full_worker_sim_load_and_soak_campaign", "runtime_integration", "physical_profile", "displacement_temporal_uncertainty"],
            "software_qualified": False, "uncertainty_qualified": False, "hardware_qualified": False, "control_authority": False}


def verify_receipt(manifest, spec, directory, expected_digest=None):
    path = directory/"receipt.json"
    if expected_digest is not None and sha(path) != expected_digest:
        raise ValueError("sealed receipt checksum mismatch")
    receipt = read_json(path)
    if receipt["manifest_sha256"] != manifest["manifest_sha256"] or canonical_hash(receipt["specification"]) != canonical_hash(spec) or receipt["control_authority"] is not False:
        raise ValueError("receipt identity/authority")
    if receipt["artifact_sha256"] != inventory(directory):
        raise ValueError("raw artifact checksum mismatch")
    if receipt["status"] == "scored":
        bundle = load_bundle(directory/"inputs", read_json(ROOT/CONTRACT))
        bm = bundle[3]
        if (bm["scenario"], bm["regime"], bm["seed"], bm.get("motion_variant", "nominal"), bm["coverage_query_us"]) != (spec["scenario"], spec["regime"], spec["seed"], spec["motion_variant"], spec["coverage_query_us"]):
            raise ValueError("generated trial differs from frozen specification")
        rows = [candidate_json(line) for line in (directory/"replay/candidate.jsonl").read_text().splitlines()]
        recomputed = metrics(*bundle, rows, profile=manifest_profile(manifest))
        if canonical_hash(recomputed) != canonical_hash(receipt["metrics"]):
            raise ValueError("stored summary differs from independent raw rescore")
        run_record = read_json(directory/"replay/run.json")
        if (run_record["candidate_sha256"] != manifest["candidate"]["sha256"] or run_record["returncode"] != 0 or
                run_record.get("candidate_arguments", []) != manifest.get("candidate_arguments", [])):
            raise ValueError("child binary/exit differs from frozen launch")
    elif receipt["status"] != "failed" or receipt["metrics"] is not None:
        raise ValueError("unsupported receipt status")
    return receipt


def score_campaign(manifest, directory):
    validate_manifest(manifest)
    if directory.resolve() != Path(manifest["artifact_directory"]):
        raise ValueError("campaign output differs from frozen destination")
    marker = read_json(directory/"run.json")
    if marker["manifest_sha256"] != manifest["manifest_sha256"] or marker["control_authority"] is not False:
        raise ValueError("run marker differs from frozen launch")
    complete_path = directory/"complete.json"
    seal = read_json(complete_path) if complete_path.exists() else None
    expected = {s["trial_key"] for s in manifest["trials"]}
    if seal is not None and (seal["manifest_sha256"] != manifest["manifest_sha256"] or set(seal["receipt_sha256"]) != expected or seal["control_authority"] is not False):
        raise ValueError("incomplete/wrong completion seal")
    actual = {p.name for p in (directory/"trials").iterdir() if p.is_dir()}
    if actual-expected:
        raise ValueError("unmanifested trial directory")
    results = []
    for spec in manifest["trials"]:
        trial = directory/"trials"/spec["trial_key"]
        if (trial/"receipt.json").exists():
            results.append(verify_receipt(manifest, spec, trial, seal["receipt_sha256"][spec["trial_key"]] if seal else None))
        elif seal:
            raise ValueError("sealed trajectory missing")
    return aggregate(manifest, results, seal is not None)


def run_campaign(manifest, directory):
    validate_manifest(manifest)
    if directory.resolve() != Path(manifest["artifact_directory"]):
        raise ValueError("campaign output differs from frozen one-shot destination")
    if shutil.disk_usage(directory.parent).free < POLICY["disk_budget_bytes"]+POLICY["free_space_reserve_bytes"]:
        raise ValueError("insufficient space for retained raw campaign artifacts")
    directory.mkdir(parents=True, exist_ok=False)
    (directory/"trials").mkdir()
    write(directory/"run.json", {"manifest_sha256": manifest["manifest_sha256"], "execution_workers": 2, "control_authority": False})
    receipts = {};total_bytes=0
    try:
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = {pool.submit(execute_trial, manifest, spec, directory/"trials"/spec["trial_key"]): spec for spec in manifest["trials"]}
            try:
                for future in as_completed(futures):
                    spec=futures[future];receipt=future.result();key=spec["trial_key"]
                    receipts[key]=sha(directory/"trials"/key/"receipt.json");total_bytes+=receipt["artifact_bytes"]
                    write(directory/f"progress-{len(receipts):04d}.json", {"completed": len(receipts), "scheduled": len(manifest["trials"]), "last_trial": key,
                          "last_status": receipt["status"], "retained_artifact_bytes": total_bytes, "control_authority": False})
                    if len(receipts)%20==0:print(json.dumps({"completed":len(receipts),"scheduled":len(manifest["trials"])}),flush=True)
                    if total_bytes>POLICY["disk_budget_bytes"] or shutil.disk_usage(directory).free<POLICY["free_space_reserve_bytes"]:
                        raise ValueError("campaign disk budget exceeded; no admission")
            except BaseException:
                for future in futures:future.cancel()
                raise
    except BaseException as error:
        write(directory/"incomplete.json", {"reason": str(error), "completed_receipts": len(receipts), "control_authority": False})
        raise
    validate_manifest(manifest)
    write(directory/"complete.json", {"manifest_sha256": manifest["manifest_sha256"], "receipt_sha256": receipts, "control_authority": False})
    result = score_campaign(manifest, directory)
    write(directory/"score.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    freeze = sub.add_parser("freeze");freeze.add_argument("--launch-id", required=True);freeze.add_argument("--output", type=Path, required=True);freeze.add_argument("--directory", type=Path, required=True)
    freeze.add_argument("--profile", choices=("height_velocity_v3", TILT_PROFILE,TILT_ONLY_PROFILE), default="height_velocity_v3")
    for name in ("validate", "run", "score"):
        command = sub.add_parser(name);command.add_argument("--manifest", type=Path, required=True)
        if name != "validate":command.add_argument("--directory", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == "freeze":
            manifest=make_manifest(args.launch_id,args.directory,args.profile);validate_manifest(manifest);write(args.output,manifest)
            print(json.dumps({"manifest_sha256":manifest["manifest_sha256"],"trials":len(manifest["trials"]),"control_authority":False}))
        else:
            manifest=validate_manifest(read_json(args.manifest))
            if args.command == "run":print(json.dumps(run_campaign(manifest,args.directory),indent=2))
            elif args.command == "score":print(json.dumps(score_campaign(manifest,args.directory),indent=2))
            else:print(json.dumps({"valid":True,"trials":len(manifest["trials"]),"control_authority":False}))
    except (ValueError,OSError,KeyError,subprocess.SubprocessError) as error:
        parser.exit(2,f"qualification setup/evaluation rejected: {error}\n")


if __name__ == "__main__":
    main()

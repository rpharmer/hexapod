#!/usr/bin/env python3
"""Read-only integrity audit of a finished frozen software-set evaluation.

Does not launch trials, grant physical authority or change any production
selection. Optional recomputation uses the already-frozen scorer, never new
seeds. A correctly recorded failed/incomplete campaign remains unqualified.
"""
import argparse
import hashlib
import json
import pathlib
import io
import tarfile

import run_native_continuous_qualification as frozen
from audit_native_vertical_readiness import regular_bytes, unique_pairs
from score_native_continuous_development import integer, score_evaluation


def read_json(path):
    return json.loads(regular_bytes(str(path), 8_388_608), object_pairs_hook=unique_pairs)


def verify_archive(manifest, archive_path, recompute):
    """Historical source integrity without replacing the current worktree.

    Inspect bounded regular members only; never extract or execute the archive.
    Re-scoring additionally requires the current scorer/helper sources to be
    byte-identical to their frozen versions. New estimator sources may differ.
    """
    data = regular_bytes(str(archive_path), 8_388_608)
    expected = dict(manifest["source_sha256"])
    for path_key, hash_key in (("binary", "binary_sha256"), ("worker_binary", "worker_sha256")):
        relative = pathlib.Path(manifest[path_key]).relative_to(manifest["repository"])
        expected[str(relative)] = manifest[hash_key]
    boundary = pathlib.Path(manifest["binary"]).with_name("bench_native_qualification_boundaries")
    if str(boundary) in manifest.get("evidence_sha256", {}):
        expected[str(boundary.relative_to(manifest["repository"]))] = manifest["evidence_sha256"][str(boundary)]
    seen, found_manifest, total = set(), False, 0
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
        for member in archive:
            name = member.name; path = pathlib.PurePosixPath(name); total += member.size
            if not member.isfile() or path.is_absolute() or ".." in path.parts or name in seen or len(seen) >= 512 or not 0 <= member.size <= 8_388_608 or total > 67_108_864:
                raise ValueError("unsafe, duplicate or oversized source archive member")
            seen.add(name)
            payload = archive.extractfile(member).read(8_388_609)
            if name in expected:
                if hashlib.sha256(payload).hexdigest() != expected[name]:
                    raise ValueError("archived frozen source/binary checksum mismatch")
            elif name.endswith(".json") and not found_manifest:
                if json.loads(payload, object_pairs_hook=unique_pairs) != manifest:
                    raise ValueError("archived manifest mismatch")
                found_manifest = True
            else:
                raise ValueError("unexpected source archive member")
    if set(expected)-seen or not found_manifest:
        raise ValueError("incomplete source/binary archive")
    if recompute:
        for name in ("score_native_continuous_development.py", "audit_native_vertical_readiness.py"):
            path = "hexapod-server/tools/"+name
            if frozen.digest(frozen.ROOT/path) != manifest["source_sha256"][path]:
                raise ValueError("current scorer/helper differs from historical freeze")
    return hashlib.sha256(data).hexdigest()


def from_score(report, regime, trial, seed):
    if (not isinstance(report, dict) or report.get("schema_version") != 2
            or report.get("scope") != "independent_generator_evaluation_score"
            or type(report.get("seed")) is not int or report["seed"] != seed
            or type(report.get("regime")) is not int or report["regime"] != regime
            or type(report.get("cycles")) is not int or report["cycles"] != 600
            or report.get("expanded") is not True or report.get("input_trace_verified") is not True
            or type(report.get("qualification_trials")) is not int or report["qualification_trials"] != 1):
        raise ValueError("trial score identity/scope mismatch")
    for flag in ("conditional_software_set_qualified", "native_qualified", "uncertainty_qualified", "control_authority"):
        if report.get(flag) is not False:
            raise ValueError("individual trial cannot grant qualification/authority")
    ready, outside, gates = report.get("ready"), report.get("truth_outside"), report.get("gates")
    if not isinstance(ready, dict) or set(ready) != {"height", "vertical", "flow"} or not isinstance(outside, dict) or set(outside) != set(ready):
        raise ValueError("complete per-output denominators required")
    for key, maximum in (("height", 600), ("vertical", 600), ("flow", 300)):
        integer(ready[key], 0, maximum); integer(outside[key], 0, ready[key])
    names = {"containment", "availability", "height_usefulness", "planar_usefulness", "processing_p99"}
    if not isinstance(gates, dict) or set(gates) != names or any(type(v) is not bool for v in gates.values()):
        raise ValueError("exact trial gate set required")
    if gates["containment"] is not all(n == 0 for n in outside.values()):
        raise ValueError("containment decision contradicts violation counts")
    if gates["availability"] is not (ready["height"] >= 570 and ready["vertical"] >= 570 and ready["flow"] >= 285):
        raise ValueError("availability decision contradicts denominators")
    if type(report.get("development_pass")) is not bool or report["development_pass"] is not all(gates.values()):
        raise ValueError("trial decision contradicts gates")
    statistics = report.get("sufficient_statistics")
    if not isinstance(statistics, dict) or set(statistics) != {"height_observation", "current_height", "planar_velocity"}:
        raise ValueError("all pooled statistics required")
    for metric, count in (("height_observation", ready["height"]), ("current_height", ready["vertical"]), ("planar_velocity", ready["flow"])):
        row = statistics[metric]
        if not isinstance(row, dict) or set(row) != {"n", "sum_squared", "above_p95_gate"} or type(row["n"]) is not int or row["n"] != count:
            raise ValueError("pooled denominator mismatch")
        integer(row["above_p95_gate"], 0, count)
        value = row["sum_squared"]
        if type(value) not in (int, float) or not 0 <= value < float("inf"):
            raise ValueError("non-finite pooled statistic")
    digest = report.get("input_sha256")
    if not isinstance(digest, str) or len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
        raise ValueError("raw trace checksum required")
    return {"regime": regime, "trial": trial, "seed": seed, "pass": report["development_pass"],
            "containment": gates["containment"] and ready == {"height": 600, "vertical": 600, "flow": 300},
            "zero_violations": gates["containment"], "ready": ready,
            "sufficient_statistics": statistics, "input_sha256": digest}


def verify_trial(record, manifest, directory, recompute=False):
    if not isinstance(record, dict):
        raise ValueError("invalid trial record")
    regime = integer(record.get("regime"), 0, 3)
    trial = integer(record.get("trial"), 0, 999)
    seed = manifest["seed_base"] + regime*100000 + trial
    if type(record.get("seed")) is not int or record["seed"] != seed or type(record.get("pass")) is not bool:
        raise ValueError("trial seed/decision mismatch")
    stem = f"evaluation-{regime}-{trial:04d}"
    if "harness_error" in record:
        if set(record) != {"regime", "trial", "seed", "pass", "harness_error"} or record["pass"] is not False or not isinstance(record["harness_error"], str):
            raise ValueError("invalid recorded harness failure")
        return None
    report = read_json(directory/(stem+"-score.json"))
    expected = from_score(report, regime, trial, seed)
    if record != expected:
        raise ValueError("result log contradicts original trial score")
    raw = regular_bytes(str(directory/(stem+".jsonl")), 8_388_608)
    raw_digest = hashlib.sha256(raw).hexdigest()
    if raw_digest != report["input_sha256"]:
        raise ValueError("original raw trace checksum mismatch")
    # Empty stderr is still an artifact, not a reason to skip its integrity.
    stderr = regular_bytes(str(directory/(stem+".stderr")), 8_388_608)
    if recompute:
        records = [json.loads(line, object_pairs_hook=unique_pairs) for line in raw.decode("utf8").splitlines()]
        repeated = score_evaluation(records, seed, regime)
        repeated["input_sha256"] = raw_digest
        if repeated != report:
            raise ValueError("frozen scorer recomputation disagrees with captured score")
    return frozen.checksum({"raw": raw_digest, "score": frozen.checksum(report), "stderr": hashlib.sha256(stderr).hexdigest()})


def audit(manifest_path, directory, recompute=False, source_archive=None):
    manifest = frozen.validate_manifest(read_json(manifest_path))
    archive_sha = verify_archive(manifest, source_archive, recompute) if source_archive else None
    if not source_archive:
        frozen.verify_sources(manifest)
    if read_json(directory/"manifest.json") != manifest:
        raise ValueError("evaluation manifest differs from canonical freeze")
    claim = read_json(frozen.ROOT/"docs/testing-baselines/hardware/native-set-qualification-launches"/(str(manifest["seed_base"])+".claim.json"))
    if claim != {"seed_base": manifest["seed_base"], "manifest_sha256": manifest["manifest_sha256"], "scope": "evaluation_started_not_passed"}:
        raise ValueError("one-launch claim mismatch")
    data = regular_bytes(str(directory/"results.jsonl"), 8_388_608)
    rows = [json.loads(line, object_pairs_hook=unique_pairs) for line in data.decode("utf8").splitlines()]
    if not rows or len(rows) > 4000:
        raise ValueError("invalid campaign trial count")
    seen, artifacts = set(), []
    for row in rows:
        artifact = verify_trial(row, manifest, directory, recompute)
        key = (row["regime"], row["trial"])
        if key in seen:
            raise ValueError("duplicate trajectory in final result log")
        seen.add(key)
        if artifact is not None:
            artifacts.append((key, artifact))
    expected = frozen.summarize(rows)
    expected["manifest_sha256"] = manifest["manifest_sha256"]
    expected["stopped_early"] = len(rows) < 4000
    saved = read_json(directory/"summary.json")
    if expected != saved:
        raise ValueError("saved campaign decision contradicts complete trial log")
    if source_archive:
        if verify_archive(manifest, source_archive, recompute) != archive_sha:
            raise ValueError("source archive changed during audit")
    else:
        frozen.verify_sources(manifest)
    return {"schema_version": 1, "scope": "native_set_qualification_integrity_audit", "integrity_pass": True,
            "manifest_sha256": manifest["manifest_sha256"], "result_log_sha256": hashlib.sha256(data).hexdigest(),
            "artifact_chain_sha256": frozen.checksum(sorted(artifacts)), "verified_scored_trials": len(artifacts),
            "scoring_recomputed": recompute, "source_archive_sha256": archive_sha, "complete": expected["complete"],
            "conditional_software_set_qualified": expected["conditional_software_set_qualified"],
            "native_qualified": False, "uncertainty_qualified": False, "control_authority": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=pathlib.Path, required=True)
    parser.add_argument("--evaluation-dir", type=pathlib.Path, required=True)
    parser.add_argument("--recompute-scores", action="store_true")
    parser.add_argument("--source-archive", type=pathlib.Path, help="audit historical archived sources without modifying current tree")
    parser.add_argument("--output", type=pathlib.Path)
    args = parser.parse_args()
    result = audit(args.manifest, args.evaluation_dir, args.recompute_scores, args.source_archive)
    if args.output:
        frozen.write_new(args.output, result)
    print(json.dumps(result, allow_nan=False, indent=2))
    return 0 if result["integrity_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Prepare/execute a single frozen SOFTWARE set-observer evaluation. No hardware."""
import argparse
import concurrent.futures
import datetime
import fcntl
import hashlib
import json
import math
import os
import pathlib
import platform
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from audit_native_vertical_readiness import regular_bytes, unique_pairs
from run_native_continuous_development import digest, write_new
from score_native_continuous_development import score_evaluation

ROOT = pathlib.Path(__file__).resolve().parents[2]
REQUIRED_TESTS = {"native_qualification_forward", "native_qualification_arrivals", "native_continuous_scorer", "native_worker_delivery", "native_qualification_manifest", "native_qualification_audit", "practical_native_vertical", "practical_native_pipeline"}


def load(path):
    return json.loads(regular_bytes(str(path), 8_388_608), object_pairs_hook=unique_pairs)


def checksum(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()


def closure(binary, worker):
    files = {pathlib.Path(__file__).resolve(), ROOT/"hexapod-server/tools/score_native_continuous_development.py", ROOT/"hexapod-server/tools/run_native_continuous_development.py", ROOT/"hexapod-server/tools/audit_native_vertical_readiness.py", ROOT/"hexapod-server/CMakeLists.txt", ROOT/"docs/PRACTICAL_NATIVE_CONTINUOUS_QUALIFICATION.md"}
    for name in ("bench_native_continuous_qualification", "bench_native_worker_delivery", "bench_native_qualification_boundaries"):
        output = subprocess.check_output(["c++", "-std=c++20", "-Ihexapod-server/include", "-Ihexapod-server/tests", "-Ihexapod-common/include", "-MM", "hexapod-server/tools/"+name+".cpp"], cwd=ROOT, text=True).replace("\\\n", " ")
        files.update(ROOT/p for p in output.split(":", 1)[1].split())
        build = worker.parent if name == "bench_native_worker_delivery" else binary.parent
        files.update({build/"CMakeFiles"/(name+".dir")/"flags.make", build/"CMakeFiles"/(name+".dir")/"link.txt"})
    files.update(ROOT/"hexapod-server/tests"/p for p in ("test_native_qualification_forward.cpp", "test_native_qualification_arrivals.cpp", "test_native_continuous_scorer.py", "test_native_qualification_manifest.py", "test_native_qualification_audit.py", "test_practical_native_vertical.cpp"))
    files.add(ROOT/"hexapod-server/tools/audit_native_set_qualification.py")
    return {str(p.resolve(strict=True).relative_to(ROOT)): digest(p) for p in sorted(files)}


def validate_manifest(m):
    fields = {"schema_version", "scope", "manifest_path", "repository", "head", "dirty", "created_utc", "binary", "worker_binary", "binary_sha256", "worker_sha256", "source_sha256", "evidence_sha256", "compiler", "python_version", "host", "trials_per_regime", "cycles", "regimes", "seed_base", "seed_rule", "parallel_workers", "trial_timeout_s", "stop_on_failure", "qualification_trials", "control_authority", "manifest_sha256"}
    if not isinstance(m, dict) or set(m) != fields or type(m["schema_version"]) is not int or m["schema_version"] != 1 or m["scope"] != "conditional_native_set_software_freeze_v2":
        raise ValueError("exact frozen manifest required")
    if type(m["trials_per_regime"]) is not int or m["trials_per_regime"] != 1000 or type(m["cycles"]) is not int or m["cycles"] != 600 or m["regimes"] != [0, 1, 2, 3] or any(type(x) is not int for x in m["regimes"]):
        raise ValueError("unchanged four-regime/1000-trial/six-second protocol required")
    if type(m["seed_base"]) is not int or not 10**12 <= m["seed_base"] <= 2**63 or m["seed_rule"] != "base + regime*100000 + trial":
        raise ValueError("new independent evaluation seeds required")
    if type(m["parallel_workers"]) is not int or not 1 <= m["parallel_workers"] <= 2 or type(m["trial_timeout_s"]) is not int or m["trial_timeout_s"] != 60:
        raise ValueError("bounded explicit execution settings required")
    if m["stop_on_failure"] is not True:
        raise ValueError("failed evaluations must stop, not seek a favourable suffix")
    if type(m["qualification_trials"]) is not int or m["qualification_trials"] != 0 or m["control_authority"] is not False:
        raise ValueError("freeze is not qualification or control authority")
    for key in ("source_sha256", "evidence_sha256"):
        if not isinstance(m[key], dict) or not m[key]:
            raise ValueError("complete source/evidence checksums required")
    for p, h in m["source_sha256"].items():
        if pathlib.PurePosixPath(p).is_absolute() or ".." in pathlib.PurePosixPath(p).parts or not isinstance(h, str) or len(h) != 64:
            raise ValueError("invalid source path/checksum")
    unsigned = {k: v for k, v in m.items() if k != "manifest_sha256"}
    if checksum(unsigned) != m["manifest_sha256"]:
        raise ValueError("frozen manifest checksum mismatch")
    return m


def validate_boundaries(report):
    expected = {(seed, regime, r, a) for seed in (202, 1001, 1023) for regime in (1, 3) for r in (-.002, .002) for a in (-.006, .006)}
    if (not isinstance(report, dict) or report.get("scope") != "native_boundary_development"
            or type(report.get("case_count")) is not int or report["case_count"] != 24
            or type(report.get("qualification_trials")) is not int or report["qualification_trials"] != 0
            or report.get("pass") is not True or not isinstance(report.get("cases"), list) or len(report["cases"]) != 24):
        raise ValueError("complete passing fixed boundary development required")
    for flag in ("conditional_software_set_qualified", "native_qualified", "uncertainty_qualified", "control_authority"):
        if report.get(flag) is not False:
            raise ValueError("boundary probes cannot grant qualification/authority")
    seen = set()
    for row in report["cases"]:
        if not isinstance(row, dict) or type(row.get("seed")) is not int or type(row.get("regime")) is not int:
            raise ValueError("boundary identity missing")
        key = (row["seed"], row["regime"], row.get("range_error_m"), row.get("attitude_error_rad"))
        if key not in expected or key in seen or row.get("pass") is not True or type(row.get("truth_outside")) is not int or row["truth_outside"] != 0:
            raise ValueError("boundary set/decision mismatch")
        seen.add(key)
        for field, maximum in (("height_ready", 600), ("vertical_ready", 600), ("flow_ready", 300)):
            if type(row.get(field)) is not int or not math.ceil(.95*maximum) <= row[field] <= maximum:
                raise ValueError("boundary availability miss")
        for field, maximum in (("height_error_upper_rms_m", .01), ("height_error_upper_p95_m", .02), ("flow_error_upper_rms_mps", .03), ("flow_error_upper_p95_mps", .06)):
            value = row.get(field)
            if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= maximum:
                raise ValueError("boundary usefulness miss")
    return True


def prepare(args):
    binary, worker = args.binary.resolve(strict=True), args.worker_binary.resolve(strict=True)
    development = load(args.development)
    if development.get("development_pass") is not True or development.get("complete") is not True or development.get("sources_unchanged") is not True:
        raise ValueError("passing complete development required before freezing")
    dev_manifest = load(args.development.parent/"manifest.json")
    if dev_manifest.get("expanded") is not True or dev_manifest.get("cycles") != 600 or dev_manifest.get("binary_sha256") != digest(binary) or set(r["regime"] for r in development["results"]) != {0, 1, 2, 3}:
        raise ValueError("development must cover current expanded binary, all regimes and full startup")
    for p, h in dev_manifest["source_sha256"].items():
        if digest(ROOT/p) != h:
            raise ValueError("development sources changed before freeze")
    tests = ET.fromstring(regular_bytes(str(args.junit), 8_388_608))
    if tests.findall(".//failure") or tests.findall(".//error") or tests.findall(".//skipped") or not REQUIRED_TESTS <= {c.get("name") for c in tests.iter("testcase")}:
        raise ValueError("complete passing native/worker regression evidence required")
    validate_boundaries(load(args.boundary_report))
    boundary_binary = binary.with_name("bench_native_qualification_boundaries").resolve(strict=True)
    paced = [load(p) for p in args.worker_report]
    if len(paced) != 4 or {p.get("regime") for p in paced} != {0, 1, 2, 3} or any(p.get("scope") != "native_paced_worker_development" or p.get("pass") is not True or p.get("cycles") != 600 or p.get("deadline_misses") != 0 or p.get("truth_outside") != 0 or p.get("qualification_trials") != 0 or p.get("control_authority") is not False or p.get("worker_binary_sha256") != digest(worker) for p in paced):
        raise ValueError("four passing full paced worker regimes required")
    evidence = [args.development, args.development.parent/"manifest.json", args.junit, args.boundary_report, boundary_binary, *args.worker_report]
    m = {"schema_version": 1, "scope": "conditional_native_set_software_freeze_v2", "manifest_path": str(args.manifest.absolute()), "repository": str(ROOT),
         "head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(), "dirty": True,
         "created_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(), "binary": str(binary), "worker_binary": str(worker), "binary_sha256": digest(binary), "worker_sha256": digest(worker),
         "source_sha256": closure(binary, worker), "evidence_sha256": {str(p.resolve()): digest(p) for p in evidence}, "compiler": subprocess.check_output(["c++", "--version"], text=True).splitlines()[0], "python_version": sys.version, "host": platform.platform(),
         "trials_per_regime": 1000, "cycles": 600, "regimes": [0, 1, 2, 3], "seed_base": args.seed_base, "seed_rule": "base + regime*100000 + trial", "parallel_workers": args.workers,
         "trial_timeout_s": 60, "stop_on_failure": True, "qualification_trials": 0, "control_authority": False}
    m["manifest_sha256"] = checksum(m); validate_manifest(m)
    write_new(args.manifest, m)
    print(json.dumps({"prepared": True, "manifest": str(args.manifest), "manifest_sha256": m["manifest_sha256"], "qualification_trials": 0, "control_authority": False}))


def verify_sources(m):
    if str(ROOT) != m["repository"] or digest(pathlib.Path(m["binary"])) != m["binary_sha256"] or digest(pathlib.Path(m["worker_binary"])) != m["worker_sha256"]:
        raise ValueError("frozen repository/executable changed")
    if m["python_version"] != sys.version or m["host"] != platform.platform():
        raise ValueError("frozen execution environment changed")
    for p, h in m["source_sha256"].items():
        if digest(ROOT/p) != h:
            raise ValueError("frozen source changed: "+p)
    for p, h in m["evidence_sha256"].items():
        if digest(pathlib.Path(p)) != h:
            raise ValueError("frozen preflight evidence changed")


def claim_once(m, registry):
    registry.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (registry/".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for path in registry.glob("*.claim.json"):
            old = load(path)
            if abs(old["seed_base"]-m["seed_base"]) <= 301000:
                raise ValueError("evaluation seed range already consumed; do not resume or restart")
        write_new(registry/(str(m["seed_base"])+".claim.json"), {"seed_base": m["seed_base"], "manifest_sha256": m["manifest_sha256"], "scope": "evaluation_started_not_passed"})


def trial(m, output, regime, index):
    seed = m["seed_base"]+regime*100000+index
    stem = f"evaluation-{regime}-{index:04d}"
    record = {"regime": regime, "trial": index, "seed": seed}
    try:
        verify_sources(m)
        raw = output/(stem+".jsonl")
        with raw.open("x") as stdout, (output/(stem+".stderr")).open("x") as stderr:
            process = subprocess.run([m["binary"], "--frozen-evaluation", "--expanded", "--seed", str(seed), "--regime", str(regime), "--cycles", "600"], stdin=subprocess.DEVNULL, stdout=stdout, stderr=stderr, timeout=m["trial_timeout_s"])
        if process.returncode:
            raise ValueError(f"process exit {process.returncode}")
        data = regular_bytes(str(raw), 8_388_608)
        report = score_evaluation([json.loads(line, object_pairs_hook=unique_pairs) for line in data.decode().splitlines()], seed, regime)
        report["input_sha256"] = hashlib.sha256(data).hexdigest()
        write_new(output/(stem+"-score.json"), report)
        full_containment=report["gates"]["containment"] and report["ready"]=={"height":600,"vertical":600,"flow":300}
        record.update({"pass": report["development_pass"], "containment": full_containment, "zero_violations": report["gates"]["containment"], "ready": report["ready"], "sufficient_statistics": report["sufficient_statistics"], "input_sha256": report["input_sha256"]})
    except (ValueError, OSError, subprocess.TimeoutExpired) as failure:
        record.update({"pass": False, "harness_error": str(failure)})
    return record


def summarize(records):
    groups = []
    for regime in range(4):
        rows = [r for r in records if r["regime"] == regime]
        unique = len({r["trial"] for r in rows}) == len(rows) and all(type(r["trial"]) is int and 0 <= r["trial"] < 1000 for r in rows)
        covered = sum(r.get("containment") is True for r in rows); z = 1.6448536269514722
        n = len(rows); p = covered/n if n else 0
        lower = (p+z*z/(2*n)-z*math.sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n) if n else None
        pooled = {}
        for metric, rms_gate in (("current_height", .01), ("planar_velocity", .03)):
            samples = [r["sufficient_statistics"][metric] for r in rows if "sufficient_statistics" in r]
            count = sum(s["n"] for s in samples); ss = math.fsum(s["sum_squared"] for s in samples); above = sum(s["above_p95_gate"] for s in samples)
            pooled[metric] = {"samples": count, "rms": math.sqrt(ss/count) if count else None, "p95_threshold_pass": count > 0 and above <= count-math.ceil(.95*count)}
            pooled[metric]["pass"] = count > 0 and pooled[metric]["rms"] <= rms_gate and pooled[metric]["p95_threshold_pass"]
        groups.append({"regime": regime, "completed": n, "unique_trials": unique, "simultaneous_containment_trials": covered, "one_sided_95_wilson_lower": lower, "pooled": pooled,
                       "pass": n == 1000 and unique and all(r.get("pass") is True and r.get("zero_violations") is True for r in rows) and all(p["pass"] for p in pooled.values())})
    admitted = len(records) == 4000 and all(g["pass"] for g in groups)
    return {"schema_version": 1, "scope": "conditional_native_set_software_evaluation", "regimes": groups, "qualification_trials": len(records),
            "complete": len(records) == 4000 and all(g["completed"] == 1000 and g["unique_trials"] for g in groups) and not any("harness_error" in r for r in records), "conditional_software_set_qualified": admitted,
            "native_qualified": False, "uncertainty_qualified": False, "control_authority": False}


def execute(args):
    m = validate_manifest(load(args.manifest))
    if str(args.manifest.absolute()) != m["manifest_path"]:
        raise ValueError("frozen manifest moved/copied")
    verify_sources(m)
    if set(m["source_sha256"]) != set(closure(pathlib.Path(m["binary"]), pathlib.Path(m["worker_binary"]))):
        raise ValueError("incomplete transitive source closure")
    if shutil.disk_usage(args.output_dir.parent).free < 10_000_000_000:
        raise ValueError("10 GB free evidence capacity required; do not drop failed traces")
    args.output_dir.mkdir(mode=0o700, exist_ok=False)
    claim_once(m, ROOT/"docs/testing-baselines/hardware/native-set-qualification-launches")
    write_new(args.output_dir/"manifest.json", m)
    records = []
    with (args.output_dir/"results.jsonl").open("x") as log, concurrent.futures.ThreadPoolExecutor(max_workers=m["parallel_workers"]) as pool:
        # Interleave the four prespecified regimes; do not spend an entire
        # nominal prefix before discovering an early wider/reversal failure.
        # The seed rule, complete positive denominator and stop rule do not
        # change. Execution order is part of this frozen source.
        futures = [pool.submit(trial, m, args.output_dir, regime, index) for index in range(1000) for regime in range(4)]
        for future in concurrent.futures.as_completed(futures):
            if future.cancelled():
                continue
            record = future.result(); records.append(record); log.write(json.dumps(record, allow_nan=False)+"\n"); log.flush()
            if not record["pass"]:
                for pending in futures:
                    pending.cancel()
            if len(records) % 20 == 0:
                print(json.dumps({"completed": len(records), "failed": sum(not r["pass"] for r in records)}), flush=True)
    report = summarize(records)
    try:
        verify_sources(m)
    except (OSError, ValueError) as failure:
        report.update({"conditional_software_set_qualified": False, "source_integrity_failure": str(failure)})
    report["manifest_sha256"] = m["manifest_sha256"]
    report["stopped_early"] = len(records) < 4000
    write_new(args.output_dir/"summary.json", report)
    print(json.dumps(report, allow_nan=False))
    return 0 if report["conditional_software_set_qualified"] else 1


def worker_screen(args):
    binary=args.worker_binary.resolve(strict=True); initial=digest(binary)
    args.output_dir.mkdir(mode=0o700, exist_ok=False)
    results=[]
    for regime in range(4):
        raw=args.output_dir/(f"worker-{regime}.stdout")
        with raw.open("x") as stdout, (args.output_dir/(f"worker-{regime}.stderr")).open("x") as stderr:
            process=subprocess.run([str(binary), "--paced", "101", str(regime), "600"], stdin=subprocess.DEVNULL, stdout=stdout, stderr=stderr, timeout=20)
        report=load(raw)
        if digest(binary)!=initial:
            raise ValueError("worker binary changed during screen")
        report["worker_binary_sha256"]=initial;report["process_exit"]=process.returncode
        write_new(args.output_dir/(f"worker-{regime}.json"),report)
        results.append(process.returncode==0 and report.get("pass") is True)
    print(json.dumps({"scope":"worker_preflight_not_qualification","pass":all(results),"regimes":results,"qualification_trials":0,"control_authority":False}))
    return 0 if all(results) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__); sub = parser.add_subparsers(dest="mode", required=True)
    prepare_parser = sub.add_parser("prepare")
    for name in ("binary", "worker-binary", "development", "junit", "boundary-report", "manifest"):
        prepare_parser.add_argument("--"+name, type=pathlib.Path, required=True)
    prepare_parser.add_argument("--worker-report", type=pathlib.Path, action="append", required=True)
    prepare_parser.add_argument("--seed-base", type=int, required=True); prepare_parser.add_argument("--workers", type=int, default=2)
    run_parser = sub.add_parser("execute"); run_parser.add_argument("--manifest", type=pathlib.Path, required=True); run_parser.add_argument("--output-dir", type=pathlib.Path, required=True)
    worker_parser=sub.add_parser("worker-screen");worker_parser.add_argument("--worker-binary",type=pathlib.Path,required=True);worker_parser.add_argument("--output-dir",type=pathlib.Path,required=True)
    args = parser.parse_args()
    return prepare(args) if args.mode == "prepare" else (worker_screen(args) if args.mode=="worker-screen" else execute(args))


if __name__ == "__main__":
    raise SystemExit(main())

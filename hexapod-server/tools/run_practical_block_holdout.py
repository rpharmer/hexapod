#!/usr/bin/env python3
"""Exclusive powered block-region SOFTWARE comparison, never hardware activation."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def lower(covered, n):
    z = 1.6448536269514722
    p = covered / n
    return (p + z*z/(2*n) - z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))) / (1 + z*z/n)


def preflight(manifest, root, binary):
    if (manifest.get("role") != "frozen_software_holdout_not_production_admission"
            or manifest.get("maximum_launches") != 1 or manifest.get("timeout_s") != 360
            or manifest.get("independent_trials_per_regime") != 1000
            or manifest.get("calibration_runs_per_profile") != 2048
            or manifest.get("calibration_rank") != 1947 or manifest.get("alpha") != .05
            or manifest.get("runtime_profile_selection") is not False):
        raise ValueError("unexpected frozen powered-evaluation contract")
    if binary.resolve() != root / "hexapod-server/build-tests/bench_practical_block_outputs":
        raise ValueError("unexpected scorer path")
    for relative, expected in manifest["source_sha256"].items():
        path = (root / relative).resolve()
        if root not in path.parents or checksum(path) != expected:
            raise ValueError(f"frozen source mismatch: {relative}")
    if checksum(binary) != manifest["binary_sha256"]:
        raise ValueError("frozen binary mismatch")


def validate_rows(rows, manifest):
    if len(rows) != 8 or not all(isinstance(row, dict) for row in rows):
        raise ValueError("incomplete eight-row result")
    calibration, envelope, evaluations, summary = rows[:3], rows[3], rows[4:7], rows[7]
    for index, row in enumerate(calibration):
        if (row.get("role") != "block_calibration" or row.get("group") != index
                or row.get("runs") != 2048 or row.get("rank") != 1947
                or row.get("control_authority") is not False or row.get("prepared_quantiles") is not True):
            raise ValueError("invalid calibration group")
        thresholds = row.get("thresholds", [])
        if len(thresholds) != 3 or any(not isinstance(x, (int, float)) or isinstance(x, bool)
                                      or not math.isfinite(x) or x < 0 for x in thresholds):
            raise ValueError("invalid calibration threshold")
        if thresholds != manifest["calibration_thresholds_by_group"][index]:
            raise ValueError("calibration replay changed")
    expected = [max(row["thresholds"][q] for row in calibration) for q in range(3)]
    if (envelope.get("role") != "block_fixed_envelope" or envelope.get("groups") != 3
            or envelope.get("records_per_group") != 2048 or envelope.get("thresholds") != expected
            or envelope.get("model_signature") != manifest["reference_signature"]
            or envelope.get("runtime_profile_selection") is not False
            or envelope.get("control_authority") is not False):
        raise ValueError("incomplete or selectively chosen calibration envelope")
    gates = []
    for index, row in enumerate(evaluations):
        if (row.get("role") != "all_output_block_evaluation" or row.get("regime") != index
                or row.get("trials") != 1000 or row.get("queries") != 5601000
                or row.get("point_covariance_and_hard_limits_unchanged") is not True
                or row.get("native_or_conditional_or_path_coverage_claimed") is not False
                or any(row.get(flag) is not False for flag in
                       ("software_admission_passed", "uncertainty_qualified", "control_authority"))):
            raise ValueError("invalid evaluation scope or denominator")
        covered, bounds = row.get("covered", []), row.get("coverage_lower", [])
        if (len(covered) != 3 or len(bounds) != 3
                or any(type(k) is not int or not 0 <= k <= 1000 for k in covered)
                or any(not math.isfinite(v) or abs(v-lower(k,1000)) > 1e-12
                       for k,v in zip(covered,bounds))):
            raise ValueError("coverage count/bound mismatch")
        limits = {"height_rmse_m": .01, "height_p95_m": .02,
                  "velocity_rmse_mps": .03, "velocity_p95_mps": .06}
        for key in (*limits, "point_availability", "region_availability"):
            value = row.get(key)
            if not isinstance(value, (int,float)) or isinstance(value,bool) or not math.isfinite(value) or value < 0:
                raise ValueError("invalid accuracy/availability metric")
        if row["point_availability"] > 1 or row["region_availability"] > row["point_availability"]:
            raise ValueError("availability exceeds denominator")
        extents = row.get("max_half_widths", [])
        if len(extents) != 6 or any(not isinstance(x,(int,float)) or isinstance(x,bool) or not math.isfinite(x) or x < 0 for x in extents):
            raise ValueError("invalid region extent")
        rejected = row.get("extent_rejections")
        caps = [1.959963984540054*.02, math.sqrt(5.991464547107979)*.06,
                math.sqrt(5.991464547107979)*.06, math.sqrt(7.814727903251179)*.02,
                math.sqrt(7.814727903251179)*.06, math.sqrt(7.814727903251179)*.06]
        if (type(rejected) is not int or not 0 <= rejected <= row["queries"]
                or (rejected == 0 and any(x > cap for x,cap in zip(extents,caps)))):
            raise ValueError("oversized region silently accepted")
        bins = row.get("time_bins", [])
        if (len(bins) != 6 or any(not isinstance(bin_,dict) or type(bin_.get("count")) is not int
                or not 0 <= bin_["count"] <= 1000 or len(bin_.get("covered",[])) != 3
                or any(type(k) is not int or not 0 <= k <= bin_["count"] for k in bin_["covered"]) for bin_ in bins)
                or sum(bin_["count"] for bin_ in bins) != 1000):
            raise ValueError("invalid random-time strata")
        for q in range(3):
            if sum(bin_.get("covered",[])[q] for bin_ in bins) != covered[q]:
                raise ValueError("time-stratum counts differ from coverage")
        pass_ = (all(row[key] <= value for key,value in limits.items())
                 and row["point_availability"] >= .95 and row["region_availability"] >= .95
                 and all(value >= .90 for value in bounds))
        if row.get("metric_gates_passed") is not pass_:
            raise ValueError("executable gate declaration differs from independent calculation")
        gates.append(pass_)
    if (any(summary.get(flag) is not False for flag in ("software_admission_passed", "control_authority"))
            or summary.get("all_metric_gates_passed") is not all(gates)):
        raise ValueError("summary changes authority or hides a failed regime")
    return all(gates)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    raw = args.manifest.read_bytes()
    manifest = json.loads(raw)
    preflight(manifest, root, args.binary)
    args.output_dir.mkdir()
    sha = hashlib.sha256(raw).hexdigest()
    claims = root / "hexapod-server/build-tests/practical-block-holdout-claims"
    claims.mkdir(exist_ok=True)
    with (claims / (sha + ".json")).open("x") as claim:
        json.dump({"manifest_sha256":sha,"output_dir":str(args.output_dir.resolve())},claim)
    (args.output_dir / "frozen-manifest.json").write_bytes(raw)
    started = time.monotonic()
    stdout, stderr, code, timed_out = "", "", None, False
    try:
        result = subprocess.run([str(args.binary.resolve()),"--score-frozen"], capture_output=True,
                                text=True,timeout=360,check=False)
        stdout, stderr, code = result.stdout,result.stderr,result.returncode
    except subprocess.TimeoutExpired as error:
        stdout,stderr,timed_out = error.stdout or "",error.stderr or "",True
        if isinstance(stdout,bytes): stdout=stdout.decode(errors="replace")
        if isinstance(stderr,bytes): stderr=stderr.decode(errors="replace")
    except OSError as error:
        stderr=str(error)
    (args.output_dir/"stdout.jsonl").write_text(stdout)
    (args.output_dir/"stderr.txt").write_text(stderr)
    unchanged=True
    try: preflight(manifest,root,args.binary)
    except (ValueError,OSError): unchanged=False
    rows, complete, metric_pass, error = [],False,False,None
    try:
        def invalid_constant(value):
            raise ValueError(f"non-finite JSON constant {value}")
        rows=[json.loads(line,parse_constant=invalid_constant) for line in stdout.splitlines() if line.strip()]
        metric_pass=validate_rows(rows,manifest)
        complete=True
    except (ValueError,TypeError,IndexError,KeyError) as exception:
        error=str(exception)
    passed=bool(complete and metric_pass and unchanged and not timed_out and code==0)
    report={"role":manifest["role"],"manifest_sha256":sha,"launches":1,"elapsed_s":time.monotonic()-started,
            "source_unchanged":unchanged,"complete":complete,"timed_out":timed_out,"returncode":code,
            "validation_error":error,"results":rows,"metric_gates_passed":passed,
            "software_admission_passed":False,"uncertainty_qualified":False,"control_authority":False,
            "research_F_opened":False,"physical_access":False}
    (args.output_dir/"report.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if passed else 1


if __name__=="__main__":
    raise SystemExit(main())

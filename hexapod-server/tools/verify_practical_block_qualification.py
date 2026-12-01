#!/usr/bin/env python3
"""Read-only verification of scoped software evidence. Never runs the scorer."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from run_practical_block_holdout import checksum, preflight, validate_rows


def strict_json(text):
    def reject(value):
        raise ValueError(f"non-finite JSON constant {value}")
    return json.loads(text,parse_constant=reject)


def check_junit(path,minimum,required=()):
    root=ET.fromstring(path.read_text())
    cases=list(root.iter("testcase"))
    names={case.get("name") for case in cases}
    if (len(cases)<minimum or not set(required)<=names
            or any(case.find("failure") is not None or case.find("error") is not None
                   or case.find("skipped") is not None or case.get("status")=="notrun" for case in cases)):
        raise ValueError("missing, failed or skipped regression evidence")
    for suite in root.iter("testsuite"):
        if any(int(suite.get(key,"0")) for key in ("failures","errors","disabled","skipped")):
            raise ValueError("JUnit suite reports failures or skips")
    return len(cases)


def check_profile(row,threads):
    availability=row.get("region_availability")
    if (not isinstance(availability,(int,float)) or isinstance(availability,bool)
            or not math.isfinite(availability) or not .95<=availability<=1):
        raise ValueError("invalid profile availability")
    if (row.get("role")!="block_region_actual_server_host_profile"
            or row.get("background_load_threads")!=threads
            or any(row.get(key)!=962 for key in ("source_events","processed","timed_events"))
            or row.get("region_availability",0)<.95 or row.get("region_availability",2)>1
            or row.get("input_lost")!=0 or row.get("stale_completions")!=0
            or any(row.get(key) is not False for key in ("active_estimate_polluted","cached_read_scoring_or_fit",
                    "physical_or_pinocchio_access","software_admission_passed","uncertainty_qualified","control_authority"))
            or row.get("profile_gates_passed") is not True or row.get("prepared_real_calibration_quantiles") is not True):
        raise ValueError("invalid or failed reference-host profile")
    for key in ("compute_p99_us","queue_p99_us","combined_p99_us","cached_description_p99_us","max_processing_us"):
        value=row.get(key)
        if type(value) is not int or not 0<=value<=50000:
            raise ValueError("deadline/cost screen failed")
    return True


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("manifest","binary","results-dir","clean-profile","contended-profile","server-junit","runtime-junit","visualiser-junit","output"):
        parser.add_argument("--"+name,type=Path,required=True)
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[2]
    manifest=strict_json(args.manifest.read_text())
    preflight(manifest,root,args.binary)
    report=strict_json((args.results_dir/"report.json").read_text())
    rows=[strict_json(line) for line in (args.results_dir/"stdout.jsonl").read_text().splitlines() if line.strip()]
    if ((args.results_dir/"frozen-manifest.json").read_bytes()!=args.manifest.read_bytes()
            or report.get("manifest_sha256")!=checksum(args.manifest) or report.get("launches")!=1
            or report.get("complete") is not True or report.get("source_unchanged") is not True
            or report.get("timed_out") is not False or report.get("returncode")!=0
            or report.get("metric_gates_passed") is not True or report.get("results")!=rows
            or not validate_rows(rows,manifest)
            or any(report.get(flag) is not False for flag in ("software_admission_passed","uncertainty_qualified","control_authority","physical_access"))):
        raise ValueError("frozen comparison is not a complete unchanged once-only pass")
    clean=strict_json(args.clean_profile.read_text())
    contended=strict_json(args.contended_profile.read_text())
    check_profile(clean,0)
    check_profile(contended,2)
    server_count=check_junit(args.server_junit,41,("practical_block_recovery","practical_block_bias_limit",
          "practical_block_regions","practical_block_holdout_runner","practical_block_qualification_check","practical_calibrated_output_adapter"))
    runtime_count=check_junit(args.runtime_junit,10,("robot_runtime_freshness_gate_matrix","safety_supervisor_transitions"))
    visualiser_count=check_junit(args.visualiser_junit,20,("test_practical_observation",))
    result={"schema":1,"date":manifest["date"],"role":"scoped_synthetic_software_contract_qualification_not_authority",
            "status":"qualified_within_declared_synthetic_envelope",
            "synthetic_contract_metric_qualified":True,"reference_host_observation_lifecycle_cost_qualified":True,
            "independent_trials_per_profile":1000,"prepared_calibration_runs_per_profile":2048,
            "frozen_manifest_sha256":checksum(args.manifest),"comparison_launches":1,
            "minimum_coverage_lower":min(min(row["coverage_lower"]) for row in rows[4:7]),
            "regressions":{"server":server_count,"runtime":runtime_count,"visualiser":visualiser_count},
            "profiles":{"clean":clean,"contended":contended},
            "scoring_invocations_by_verifier":0,"normal_runtime_producer_selected":False,
            "native_noise_timing_mount_or_arbitrary_bias_qualified":False,"conditional_or_simultaneous_path_coverage_claimed":False,
            "overall_P1_P6_delivery_complete":False,"physical_validation_deferred":True,
            "software_admission_passed":False,"uncertainty_qualified":False,"control_authority":False,
            "evidence_sha256":{str(path):checksum(path) for path in (args.manifest,args.binary,args.results_dir/"report.json",
                 args.results_dir/"stdout.jsonl",args.clean_profile,args.contended_profile,args.server_junit,args.runtime_junit,args.visualiser_junit)}}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open("x") as output:
        json.dump(result,output,indent=2,allow_nan=False)
        output.write("\n")
    print(json.dumps(result,indent=2,allow_nan=False))
    return 0


if __name__=="__main__":
    raise SystemExit(main())

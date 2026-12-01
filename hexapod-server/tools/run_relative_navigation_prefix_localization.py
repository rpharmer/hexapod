#!/usr/bin/env python3
"""Offline old-history filtered-prefix localization; fixed budgets, no retries."""
import argparse
import concurrent.futures
import hashlib
from pathlib import Path
import shutil
import subprocess
import time

import run_relative_navigation_coverage_pilot as C
import run_relative_navigation_holdout as H
import run_relative_navigation_tail_pilot as P
import run_relative_navigation_temperature_bridge as T

DOMAIN = "hexapod-fusion-prefix-localization-v1"
FRAMES = (4, 8, 16)
UPDATES = ("single-linearization", "adaptive-fractions")
TIMEOUT = 120
CANARY = "h0-drift-f16"


def plan(original, base=20261019):
    if type(base) is not int or not 0 <= base <= C.MASK64 or len(original) != 4:
        raise ValueError("four original histories and uint64 domain base required")
    result = []
    for h, r in enumerate(original):
        profile = "drift" if h < 2 else "missing"
        if r.get("id") != f"h{h}-{profile}" or r.get("history") != h or r.get("profile") != profile or r.get("steps") != 64:
            raise ValueError("original four-history order/profile/horizon differs")
        if type(r.get("seed")) is not int or not 0 <= r["seed"] <= C.MASK64:
            raise ValueError("original data seed invalid")
        for frames in FRAMES:
            root = int.from_bytes(hashlib.sha256(f"{DOMAIN}:{base}:{h}:{frames}:0".encode("ascii")).digest()[:8], "little")
            result.append(dict(id=f"{r['id']}-f{frames}", history=h, original_id=r["id"], profile=profile,
                seed=r["seed"], steps=frames, chain_seed=str(root), exchanges=True, scheme="marginal-slice", repeat=0))
    if len({r["seed"] for r in original}) != 4 or len({r["chain_seed"] for r in result}) != 12:
        raise ValueError("duplicate data or sampling roles")
    return result


def role_audit(requests, historical):
    roles = {f"{r['id']}:{name}": value for r in requests
             for name, value in T.role_seeds(int(r["chain_seed"]), 4, 16).items()}
    return roles, H.audit_new_against_history(roles, historical)


def validate_identity(raw, original):
    wanted = dict(schema_version=1, case="stochastic_prefix_bitwise_identity", seed=original["seed"],
                  profile=original["profile"], original_steps=64, all_fields_including_noise_mount_signed_zero=True,
                  sampling_performed=False, fingerprint_is_authentication=False)
    if any(raw.get(k) != v for k, v in wanted.items()) or len(raw.get("prefixes", [])) != 3:
        raise ValueError("prefix identity metadata mismatch")
    for frame, p in zip(FRAMES, raw["prefixes"]):
        if p.get("steps") != frame or p.get("bitwise_equal") is not True or type(p.get("identity_words")) is not int or p["identity_words"] <= 0:
            raise ValueError("incomplete bitwise prefix identity")
        for key in ("all_field_fnv1a64", "stimulus_fnv1a64"):
            if not isinstance(p.get(key), str) or not p[key].isdigit() or int(p[key]) > C.MASK64:
                raise ValueError("invalid identity fingerprint")
    return raw


def aggregate(requests, outcomes, comparisons):
    if len(requests) != 12 or {r["id"] for r in requests} != {r["id"] for r in outcomes} or len(outcomes) != 12:
        raise ValueError("every planned reference slot required")
    if len(comparisons) != 24 or {(r["reference_id"], r["update"]) for r in comparisons} != {(r["id"], u) for r in requests for u in UPDATES}:
        raise ValueError("every planned candidate slot required")
    return dict(schema_version=1, requested=12, computed=sum(r["computed"] for r in outcomes),
        outcomes=sorted(outcomes, key=lambda r:r["id"]), candidate_requested=24,
        candidate_completed=sum(r["completed"] for r in comparisons), candidate_available=sum(r.get("available", False) for r in comparisons),
        comparisons=sorted(comparisons, key=lambda r:r["id"]), independent_original_truths=4, new_truth_histories=0,
        prefixes_are_not_independent_trials=True, mixing_qualified=False, confidence_qualified=False, control_qualified=False)


def candidate(request, update, binary, directory):
    name=request["id"]+"-"+update
    args=[str(binary),"--source",str(directory/(request["id"]+".json")),"--update",update]
    out=dict(id=name,reference_id=request["id"],update=update,completed=False,available=False,args=args)
    start=time.monotonic()
    with (directory/(name+".json")).open("x") as stdout,(directory/(name+".stderr")).open("x") as stderr:
        try:out["returncode"]=subprocess.run(args,stdout=stdout,stderr=stderr,timeout=60,check=False).returncode
        except subprocess.TimeoutExpired:out["timeout"]=True
    out["wall_s"]=time.monotonic()-start
    try:
        if out.get("returncode") != 0:raise ValueError("candidate failed/timeout")
        raw=C.read_json(directory/(name+".json"))
        if raw.get("case")!="matched_law_candidate_screen" or any(raw.get(k)!=request[k] for k in ("seed","steps","profile")):
            raise ValueError("candidate fixture mismatch")
        original=C.read_json(directory/(request["id"]+".json"))
        if any(raw[k]!=original[k] for k in ("stimulus_fnv1a64","packet_ids")):raise ValueError("candidate raw identity mismatch")
        if any(raw.get(k) is not False for k in ("confidence_qualified","control_qualified","deadline_qualified")):
            raise ValueError("candidate authority flag changed")
        out.update(available=raw["candidate"]["computed"],failure=raw["candidate"]["failure"])
        if out["available"]:
            axes=raw["candidate"]["comparison"]["axes"]
            if len(axes)!=15:raise ValueError("candidate state dimension differs")
            means=[abs(a["mean_difference_over_reference_SD"]) for a in axes if a["mean_difference_over_reference_SD"] is not None]
            quantiles=[abs(q["difference_over_reference_SD"]) for a in axes for q in a["quantiles"] if q["difference_over_reference_SD"] is not None]
            out["effects"]=dict(max_mean_reference_SD=max(means,default=None),scorable_mean_axes=len(means),
                unscorable_mean_axes=[a["name"] for a in axes if a["mean_difference_over_reference_SD"] is None],
                max_truth_CDF=max(abs(a["candidate_cdf_at_truth"]-a["reference_cdf_at_truth"]) for a in axes),
                max_quantile_reference_SD=max(quantiles,default=None),scorable_quantiles=len(quantiles))
        out["completed"]=True
    except (ValueError,KeyError,TypeError,OSError) as error:out.update(completed=False,available=False,validation_error=str(error))
    C.write_json(directory/(name+".outcome.json"),out)
    return out


def run_stage(requests, settings, binary, directory, jobs):
    canary=next(r for r in requests if r["id"]==CANARY)
    first=T.execute(canary,settings,binary,directory,TIMEOUT)
    C.write_json(directory/(CANARY+".outcome.json"),first)
    if not first["computed"]:
        return [first]+[dict(id=r["id"],computed=False,not_started=True,reason="whole_request_canary_failed") for r in requests if r["id"]!=CANARY]
    rest=[r for r in requests if r["id"]!=CANARY]
    def execute(r):
        out=T.execute(r,settings,binary,directory,TIMEOUT);C.write_json(directory/(r["id"]+".outcome.json"),out);return out
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:return [first]+list(pool.map(execute,rest))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir",type=Path,required=True)
    parser.add_argument("--candidate-binary",type=Path,required=True)
    parser.add_argument("--identity-binary",type=Path,required=True)
    parser.add_argument("--output-dir",type=Path,required=True)
    parser.add_argument("--jobs",type=int,choices=(1,2),default=2)
    args=parser.parse_args()
    directory=None;requested=None
    try:
        repo=Path(__file__).resolve().parents[2];reference=args.reference_dir.resolve(strict=True)
        old=C.read_json(reference/"manifest.json");outcomes=C.read_json(reference/"outcomes.json")
        if old.get("phase")!="implementation-cost-only-whole-replay" or outcomes.get("computed")!=4 or old.get("settings")!=H.settings("full"):
            raise ValueError("completed original cost screen required")
        binary=reference/"screen-binary"
        if C.sha256(binary)!=old["binary_sha256"]:raise ValueError("immutable reference binary mismatch")
        # New diagnostics may be added, but the original mathematical sources
        # used by this immutable sampler must remain byte-identical.
        for name,digest in old["source_sha256"].items():
            if name.startswith("hexapod-server/tests/support/") or name=="hexapod-server/tests/test_relative_navigation_conditional_blocks.cpp":
                if C.sha256(repo/name)!=digest:raise ValueError("original mathematical source changed: "+name)
        requested=plan(old["requests"]);configuration=H.settings("full")
        historical,ledger=H.historical_inventory([Path("/var/tmp"),Path("/tmp")],20261019)
        roles,audit=role_audit(requested,historical)
        directory=args.output_dir.resolve();directory.mkdir(parents=True,exist_ok=False)
        manifest=dict(schema_version=1,campaign_domain=DOMAIN+":20261019",requests=requested,settings=configuration,
            reference_manifest_sha256=C.sha256(reference/"manifest.json"),reference_outcomes_sha256=C.sha256(reference/"outcomes.json"),
            jobs=args.jobs,timeout_s=TIMEOUT,canary_id=CANARY,automatic_retries=0,requested_denominator=12,
            new_truth_histories=0,new_sampling_draws_planned=True,data_roles_intentionally_reused=True,
            prefix_sampling_roles_distinct=True,stream_audit=audit,
            candidate_binary_sha256=C.sha256(args.candidate_binary),identity_binary_sha256=C.sha256(args.identity_binary))
        P.freeze(binary,directory,manifest,extra_sources=["hexapod-server/tools/run_relative_navigation_prefix_localization.py",
            "hexapod-server/tests/test_relative_navigation_prefix_localization.py","hexapod-server/tests/test_relative_navigation_prefix_identity.cpp",
            "hexapod-server/tests/test_relative_navigation_matched_candidate.cpp","hexapod-server/tools/run_relative_navigation_holdout.py"])
        for path,name in ((args.candidate_binary,"candidate-binary"),(args.identity_binary,"identity-binary")):
            shutil.copy2(path,directory/name)
            if C.sha256(path)!=C.sha256(directory/name):raise ValueError("diagnostic binary changed during freeze")
        C.write_json(directory/"historical-roles.json",historical);C.write_json(directory/"historical-ledger.json",ledger);C.write_json(directory/"new-roles.json",roles)
        identities={}
        for r in old["requests"]:
            raw=subprocess.check_output([str(directory/"identity-binary"),"--seed",str(r["seed"]),"--profile",r["profile"]],timeout=30,text=True)
            path=directory/(r["id"]+".identity.json");path.write_text(raw,encoding="utf-8")
            identities[r["id"]]=validate_identity(C.read_json(path),r)
        for r in requested:
            raw=subprocess.check_output([str(directory/"screen-binary"),"--describe-fixture","1","--seed",str(r["seed"]),"--steps",str(r["steps"]),"--profile",r["profile"]],timeout=30,text=True)
            path=directory/(r["id"]+".fixture.json");path.write_text(raw,encoding="utf-8");value=H.validate_fixture(C.read_json(path),r)
            expected=next(p for p in identities[r["original_id"]]["prefixes"] if p["steps"]==r["steps"])
            if value["stimulus_fnv1a64"]!=expected["stimulus_fnv1a64"]:raise ValueError("immutable sampler and bitwise prefix audit differ")
        reference_outcomes=run_stage(requested,configuration,directory/"screen-binary",directory,args.jobs)
        available={r["id"] for r in reference_outcomes if r["computed"]};comparisons=[]
        def compare(slot):return candidate(slot[0],slot[1],directory/"candidate-binary",directory)
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            comparisons.extend(pool.map(compare,[(r,u) for r in requested for u in UPDATES if r["id"] in available]))
        comparisons.extend(dict(id=r["id"]+"-"+u,reference_id=r["id"],update=u,completed=False,available=False,not_started=True,
            reason="reference_unavailable") for r in requested for u in UPDATES if r["id"] not in available)
        result=aggregate(requested,reference_outcomes,comparisons);C.write_json(directory/"outcomes.json",result)
        return 0 if result["computed"]==12 and result["candidate_completed"]==24 else 1
    except (ValueError,KeyError,OSError,subprocess.SubprocessError) as error:
        if directory is not None and requested is not None and (directory/"manifest.json").is_file() and not (directory/"outcomes.json").exists():
            references=[];comparisons=[]
            for r in requested:
                path=directory/(r["id"]+".outcome.json")
                references.append(C.read_json(path) if path.exists() else dict(id=r["id"],computed=False,not_started=True,reason="study_preflight_or_execution_failed"))
                for u in UPDATES:
                    name=r["id"]+"-"+u;path=directory/(name+".outcome.json")
                    comparisons.append(C.read_json(path) if path.exists() else dict(id=name,reference_id=r["id"],update=u,completed=False,available=False,not_started=True,reason="study_preflight_or_execution_failed"))
            result=aggregate(requested,references,comparisons);result["study_error"]=str(error);C.write_json(directory/"outcomes.json",result)
        parser.error(str(error))


if __name__=="__main__":raise SystemExit(main())

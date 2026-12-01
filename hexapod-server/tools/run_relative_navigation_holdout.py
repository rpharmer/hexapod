#!/usr/bin/env python3
"""Four-history offline holdout pilot. No sampler tuning, retries or promotion."""
import argparse
import bisect
import concurrent.futures
import hashlib
from pathlib import Path
import shutil
import subprocess

import run_relative_navigation_coverage_pilot as C
import run_relative_navigation_temperature_bridge as T
import run_relative_navigation_tail_pilot as P

DOMAIN = "hexapod-fusion-heldout-v1"


def seed_for(base, role, history):
    if type(base) is not int or not 0 <= base <= C.MASK64 or history not in range(4):
        raise ValueError("invalid held-out base/history")
    return int.from_bytes(hashlib.sha256(f"{DOMAIN}:{base}:{role}:{history}".encode("ascii")).digest()[:8], "little")


def plan(base, phase):
    if phase not in ("smoke", "prefix", "full"):
        raise ValueError("unknown held-out phase")
    return [dict(id=f"h{h}-{'drift' if h<2 else 'missing'}", history=h, profile="drift" if h<2 else "missing",
                 seed=seed_for(base, "data:smoke" if phase=="smoke" else "data:heldout", h),
                 chain_seed=str(seed_for(base, "sampling:"+phase, h)), steps=16 if phase=="smoke" else 64,
                 exchanges=True, scheme="marginal-slice", repeat=0) for h in range(4)]


def settings(phase):
    if phase not in ("smoke","prefix","full"):raise ValueError("unknown held-out phase")
    smoke=phase=="smoke"
    return dict(bridge="collapsed", fault_width=4, context_move="marginal-slice", smoke=smoke,
                chains=2 if smoke else 4, warmup=16 if smoke else 0 if phase=="prefix" else 512,
                draws=64 if phase!="full" else 1024,
                beta=[1.,.5,.125,0.] if smoke else [2**(-.5*r) for r in range(15)]+[0.])


def study_roles(base):
    roles={}
    for phase in ("smoke","prefix","full"):
        for r in plan(base,phase):
            roles.update({f"{phase}:h{r['history']}:{k}":v for k,v in T.role_seeds(int(r["chain_seed"]),4,16).items()})
    for phase in ("smoke","full"):
        for r in plan(base,phase):
            roles.update({f"{phase}:h{r['history']}:data:{k}":v for k,v in T.data_roles(r["seed"]).items()})
    return roles


def audit_new_against_history(new, historical):
    report=T.cycle_audit(new) # New/new independence cannot inherit old overlap.
    if not historical:
        raise ValueError("historical reservation ledger required")
    inverse=pow(C.SPLITMIX_INCREMENT,-1,2**64)
    old=sorted(set((value*inverse)&C.MASK64 for value in historical.values()))
    minimum=2**64
    for name,value in new.items():
        position=(value*inverse)&C.MASK64;i=bisect.bisect_left(old,position)
        gap=min((old[i%len(old)]-position)&C.MASK64,(position-old[(i-1)%len(old)])&C.MASK64)
        if gap<C.RESERVED_BITS:
            raise ValueError("new/historical RNG overlap: "+name)
        minimum=min(minimum,gap)
    report.update(historical_reservations=len(historical),historical_distinct_positions=len(old),
                  minimum_new_historical_cycle_gap=str(minimum),historical_old_old_independence_not_claimed=True)
    return report


def historical_inventory(roots, base):
    old={};sources=[];captured_roots=set();data=set(range(990901,991029))
    # Include both the documented invalid legacy repeat plan and its corrected
    # captured manifests. Reserving it does NOT repair old/old overlap claims.
    legacy={881901,881902,894019,2447269386608700533}
    legacy.update(881911+1009*h+offset for h in range(128) for offset in (0,31263))
    captured_roots.update(legacy)
    def unsigned(value):
        if type(value) is int and 0<=value<=C.MASK64:return value
        if isinstance(value,str) and value.isdigit() and int(value)<=C.MASK64:return int(value)
        return None
    def collect(value):
        if isinstance(value,dict):
            for key,item in value.items():
                number=unsigned(item)
                if key in ("chain_seed","chain_seed_override") and number is not None:captured_roots.add(number)
                if key in ("seed","data_seed") and number is not None:data.add(number)
                collect(item)
        elif isinstance(value,list):
            for item in value:collect(item)
    words=("cohort","coverage","conditional","temperature","context","combined","block","tail","rejuvenation","heldout","prefix")
    for root in roots:
        for directory in sorted(root.glob("hexapod-*")):
            if not directory.is_dir() or not any(word in directory.name for word in words):continue
            for path in sorted(directory.glob("*manifest*.json")):
                value=C.read_json(path)
                same_study=value.get("campaign_domain")==f"{DOMAIN}:{base}"
                sources.append(dict(path=str(path.resolve()),sha256=C.sha256(path),intentional_current_study_reuse=same_study))
                if not same_study:collect(value)
    if not sources:
        raise ValueError("no historical mathematical campaign manifests found")
    for root in sorted(captured_roots):
        old.update({f"root:{root}:temperature:{k}":v for k,v in T.role_seeds(root,8,32).items()})
        for role,values in C.expanded_rng_seeds(root).items():
            old.update({f"root:{root}:conditional:{role}:{c}":int(v) for c,v in enumerate(values)})
    for seed in sorted(data):old.update({f"data:{seed}:{k}":v for k,v in T.data_roles(seed).items()})
    for family,values in (("blocks",T.completed_fault_block_roles()),("tail",T.completed_tail_roles()),("context",T.completed_context_roles())):
        old.update({family+":"+k:v for k,v in values.items()})
    for bridge,width,mode in (("mixture",1,"none"),("collapsed",1,"none"),("collapsed",4,"none"),("collapsed",4,"fixed"),("collapsed",4,"fixed-slice")):
        for r in T.request_plan(20261018,bridge=bridge,fault_width=width,context_move=mode)[::2]:
            old.update({f"public:{bridge}:{width}:{mode}:h{r['history']}:{k}":v for k,v in T.role_seeds(int(r["chain_seed"]),4,16).items()})
    ledger=dict(schema_version=1,manifests=sources,old_data_seeds=[str(v) for v in sorted(data)],
                conservative_old_sampling_roots=[str(v) for v in sorted(captured_roots)],
                scope="captured mathematical manifests, documented legacy sweeps, completed bridge and public smoke roles; old/old overlap remains unqualified")
    return old,ledger


def validate_fixture(value,request):
    for key,wanted in dict(schema_version=1,case="original_stochastic_fixture_description",steps=request["steps"],
                           seed=request["seed"],profile=request["profile"],sampling_performed=False,truth_used_to_select_kernel=False).items():
        if value.get(key)!=wanted:raise ValueError("fixture description mismatch: "+key)
    if value["packet_ids"]!=T.expected_packet_ids(request["profile"],request["steps"]):raise ValueError("fixture retained ID mismatch")
    missing=[i for i in range(1,request["steps"]+1) if i not in value["packet_ids"]]
    if value["exogenous_missing_ids"]!=missing or len(value["declared_arrivals"])!=request["steps"]:raise ValueError("fixture missing/arrival mismatch")
    for key in ("stimulus_fnv1a64","truth_fnv1a64"):
        if not isinstance(value[key],str) or not value[key].isdigit() or int(value[key])>C.MASK64:raise ValueError("invalid fixture fingerprint")
    if len(value["state_names"])!=15 or len(set(value["state_names"]))!=15 or len(value["final_truth"])!=15 or not all(C.finite(x) for x in value["final_truth"]):raise ValueError("invalid fixture state")
    for i,arrival in enumerate(value["declared_arrivals"],1):
        end=i+(i%2) if request["profile"]=="missing" else i
        expected=dict(packet_id=i,start_us=1000000+max(i-2,0)*20000,end_us=1000000+i*20000,arrival_us=1000000+end*20000,raw_retained=i not in missing)
        if arrival!=expected:raise ValueError("invalid original fixture arrival")
    return value


def validate_prefix(directory,base,binary):
    prefix=C.read_json(directory/"outcomes.json");manifest=C.read_json(directory/"manifest.json")
    requested=plan(base,"prefix");outcomes=prefix["outcomes"]
    if manifest["campaign_domain"]!=f"{DOMAIN}:{base}" or manifest["phase"]!="prefix" or manifest["requests"]!=requested or manifest["settings"]!=settings("prefix"):
        raise ValueError("full stage prefix/cohort/settings mismatch")
    if manifest["binary_sha256"]!=C.sha256(binary) or C.sha256(directory/"screen-binary")!=manifest["binary_sha256"]:raise ValueError("full stage prefix binary mismatch")
    if prefix["computed"]!=4 or len(outcomes)!=4 or {o["id"] for o in outcomes}!={r["id"] for r in requested} or not all(o["computed"] is True for o in outcomes):raise ValueError("full stage requires every prefix slot")
    if not all(C.finite(o["wall_s"]) and o["wall_s"]>0 for o in outcomes) or max(o["wall_s"] for o in outcomes)*24>=600:raise ValueError("full cost gate failed; do not enlarge or drop a slot")
    return dict(manifest_sha256=C.sha256(directory/"manifest.json"),outcomes_sha256=C.sha256(directory/"outcomes.json"),maximum_prefix_wall_s=max(o["wall_s"] for o in outcomes),cost_multiplier=24)


def validate_cost_screen(directory,binary,configuration,requested):
    """Empirical whole-request gate, never a guaranteed future runtime bound."""
    manifest=C.read_json(directory/"manifest.json");screen=C.read_json(directory/"outcomes.json")
    reference=manifest["requests"];outcomes=screen["outcomes"]
    if manifest["phase"]!="implementation-cost-only-whole-replay" or manifest["settings"]!=configuration or manifest.get("timeout_s")!=600 or manifest.get("automatic_retries")!=0:raise ValueError("whole-request cost screen settings/purpose differ")
    if manifest["binary_sha256"]!=C.sha256(binary) or C.sha256(directory/"screen-binary")!=manifest["binary_sha256"]:raise ValueError("whole-request cost screen binary differs")
    if len(reference)!=4 or len({r["id"] for r in reference})!=4 or len({r["seed"] for r in reference})!=4 or len({r["chain_seed"] for r in reference})!=4 or sorted(r["profile"] for r in reference)!=["drift","drift","missing","missing"] or any(r["steps"]!=64 for r in reference):raise ValueError("whole-request screen must retain both complete profiles and all four distinct histories")
    if {r["seed"] for r in reference}&{r["seed"] for r in requested}:raise ValueError("cost screen data must be separate from new held-out data")
    if screen["requested"]!=4 or screen["computed"]!=4 or len(outcomes)!=4 or {o["id"] for o in outcomes}!={r["id"] for r in reference} or not all(o["computed"] is True for o in outcomes):raise ValueError("whole-request cost screen has missing/failed slots")
    if not all(C.finite(o["wall_s"]) and 0<o["wall_s"]<600 for o in outcomes):raise ValueError("whole-request cost screen exceeded fixed budget")
    for r in reference:
        fixture=validate_fixture(C.read_json(directory/(r["id"]+".fixture.json")),r)
        validate_result(C.read_json(directory/(r["id"]+".json")),r,configuration,fixture)
    return dict(manifest_sha256=C.sha256(directory/"manifest.json"),outcomes_sha256=C.sha256(directory/"outcomes.json"),
                requested=4,computed=4,maximum_whole_request_wall_s=max(o["wall_s"] for o in outcomes),future_runtime_not_guaranteed=True)


def validate_result(raw,request,configuration,fixture):
    result=T.validate(raw,request,configuration);C.validate_coverage(raw)
    if raw["stimulus_fnv1a64"]!=fixture["stimulus_fnv1a64"] or raw["state_names"]!=fixture["state_names"] or [a["truth"] for a in raw["coverage_diagnostic"]["axes"]]!=fixture["final_truth"]:
        raise ValueError("sampled fixture/truth differs from frozen description")
    return result


def aggregate(requested,outcomes,directory):
    if len(outcomes)!=len(requested) or len({o["id"] for o in outcomes})!=len(requested) or {o["id"] for o in outcomes}!={r["id"] for r in requested}:raise ValueError("missing/duplicate held-out outcome")
    records=[]
    for outcome in outcomes:
        request=next(r for r in requested if r["id"]==outcome["id"])
        record=dict(request=request,status="computed" if outcome["computed"] else "unavailable")
        if outcome["computed"]:record["data"]=C.read_json(directory/(request["id"]+".json"))
        records.append(record)
    profiles={}
    for profile in ("drift","missing"):
        selected=[r for r in requested if r["profile"]==profile]
        profiles[profile]=C.aggregate(selected,[o for o in records if o["request"]["profile"]==profile])
    return dict(schema_version=1,requested=4,computed=sum(o["computed"] for o in outcomes),outcomes=outcomes,
                distinct_generated_histories=4,profiles=profiles,calibration_qualified=False,mixing_qualified=False,
                approximate_candidate_comparison=dict(available=False,reason="bounded_known_geometry_candidate_is_not_yet_the_same_full_uncertain_input_law"))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary",type=Path,required=True);parser.add_argument("--output-dir",type=Path,required=True)
    parser.add_argument("--phase",choices=("smoke","prefix","full"),required=True)
    parser.add_argument("--base-seed",type=int,default=20261018);parser.add_argument("--jobs",type=int,choices=(1,2),default=2)
    parser.add_argument("--prefix-dir",type=Path);parser.add_argument("--history-root",type=Path,action="append")
    parser.add_argument("--cost-screen-dir",type=Path,help="full stage also requires a same-binary four-request whole-cost screen on separate data")
    args=parser.parse_args()
    directory=None;requested=[];sampler_launched=False
    try:
        requested=plan(args.base_seed,args.phase);configuration=settings(args.phase)
        binary=args.binary.resolve(strict=True);prefix_provenance=None;cost_provenance=None
        if args.phase=="full":
            if args.prefix_dir is None:raise ValueError("full stage requires its frozen prefix ledger")
            if args.cost_screen_dir is None:raise ValueError("full stage requires a separate whole-request cost screen; prefix extrapolation is insufficient")
            prefix_provenance=validate_prefix(args.prefix_dir,args.base_seed,binary)
            cost_provenance=validate_cost_screen(args.cost_screen_dir,binary,configuration,requested)
        old,ledger=historical_inventory(args.history_root or [Path("/tmp"),Path("/var/tmp")],args.base_seed)
        audit=audit_new_against_history(study_roles(args.base_seed),old)
        target=args.output_dir.resolve();target.mkdir(parents=True,exist_ok=False);directory=target
        timeout=60 if args.phase=="smoke" else 180 if args.phase=="prefix" else 600
        P.freeze(binary,directory,dict(schema_version=1,campaign_domain=f"{DOMAIN}:{args.base_seed}",phase=args.phase,
            requests=requested,settings=configuration,stream_audit=audit,requested_denominator=4,jobs=args.jobs,
            timeout_s=timeout,automatic_retries=0,all_authority_qualifications=False,
            heldout_from_kernel_tuning=True,prefix_uses_heldout_data_for_declared_cost_only=True,prefix_provenance=prefix_provenance,whole_request_cost_screen_provenance=cost_provenance),
            extra_sources=("hexapod-server/tools/run_relative_navigation_holdout.py","hexapod-server/tests/test_relative_navigation_holdout.py"))
        C.write_json(directory/"historical-ledger.json",ledger)
        for i,source in enumerate(ledger["manifests"]):
            target=directory/"historical-manifests"/f"{i:03d}.json";target.parent.mkdir(exist_ok=True)
            shutil.copy2(source["path"],target)
            if C.sha256(target)!=source["sha256"]:raise ValueError("historical manifest changed while freezing")
        fixtures={}
        for r in requested:
            with (directory/(r["id"]+".fixture.json")).open("x") as out,(directory/(r["id"]+".fixture.stderr")).open("x") as err:
                child=subprocess.run([str(directory/"screen-binary"),"--describe-fixture","1","--profile",r["profile"],"--steps",str(r["steps"]),"--seed",str(r["seed"])],stdout=out,stderr=err,timeout=10)
            if child.returncode:raise ValueError("fixture preflight failed; no sampler launched")
            fixtures[r["id"]]=validate_fixture(C.read_json(directory/(r["id"]+".fixture.json")),r)
        def execute(request):
            try:result=T.execute(request,configuration,directory/"screen-binary",directory,timeout)
            except (ValueError,KeyError,TypeError,OSError,subprocess.TimeoutExpired) as error:return dict(id=request["id"],computed=False,worker_error=str(error))
            if result["computed"]:
                try:validate_result(C.read_json(directory/(request["id"]+".json")),request,configuration,fixtures[request["id"]])
                except (ValueError,KeyError,TypeError) as error:result.update(computed=False,validation_error=str(error))
            return result
        outcomes=[]
        sampler_launched=True
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            for future in concurrent.futures.as_completed([pool.submit(execute,r) for r in requested]):
                result=future.result();outcomes.append(result);C.write_json(directory/(result["id"]+".outcome.json"),result);print(result,flush=True)
        C.write_json(directory/"outcomes.json",aggregate(requested,sorted(outcomes,key=lambda o:o["id"]),directory))
        return 0 if all(o["computed"] for o in outcomes) else 1
    except (ValueError,KeyError,TypeError,OSError,subprocess.TimeoutExpired) as error:
        if directory is not None and not (directory/"outcomes.json").exists():
            outcomes=[dict(id=r["id"],computed=False,stage_error=str(error),sampler_not_launched=not sampler_launched) for r in requested]
            C.write_json(directory/"outcomes.json",aggregate(requested,outcomes,directory))
        parser.error(str(error))


if __name__=="__main__":
    raise SystemExit(main())

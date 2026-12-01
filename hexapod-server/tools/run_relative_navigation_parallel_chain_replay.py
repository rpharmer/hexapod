#!/usr/bin/env python3
"""Mechanical serial/parallel replay, not new accuracy or coverage evidence."""
import argparse
import copy
import json
import os
from pathlib import Path
import resource
import shutil
import subprocess
import time
import run_relative_navigation_wide_history_pg as wide


def payload(raw):
    # These are scheduling/timing metadata ONLY. Every target, state, diagnostic,
    # input/label/model decision and original counter must remain exactly equal.
    return {k:v for k,v in raw.items() if k not in ("elapsed_s","parallel_chains","maximum_chain_workers")}


def identical(before,after):
    # Canonical serialization also detects numeric-type/signed-zero changes
    # which Python container equality alone would silently identify.
    assert json.dumps(payload(before),sort_keys=True,separators=(',',':'),allow_nan=False)==json.dumps(payload(after),sort_keys=True,separators=(',',':'),allow_nan=False), "serial/parallel original posterior payload changed"
    assert after["parallel_chains"] is True and after["maximum_chain_workers"]==4


def self_test():
    old=dict(root="123",traces=[dict(input=[0.,1.],labels=[False,True])],mean=[1.],elapsed_s=3.)
    new=copy.deepcopy(old);new.update(parallel_chains=True,maximum_chain_workers=4,elapsed_s=1.)
    identical(old,new)
    for change in (lambda r:r["traces"][0]["input"].__setitem__(1,2.),lambda r:r["traces"][0]["labels"].__setitem__(1,False),
                   lambda r:r.__setitem__("root","124"),lambda r:r.__setitem__("maximum_chain_workers",1),lambda r:r["mean"].__setitem__(0,2.),
                   lambda r:r['traces'][0]['input'].__setitem__(0,-0.),lambda r:r['mean'].__setitem__(0,1)):
        bad=copy.deepcopy(new);change(bad)
        try:identical(old,bad)
        except AssertionError:continue
        raise AssertionError("corrupt parallel replay accepted")
    print(json.dumps(dict(passed=True,controls=8,sampling_performed=False)))


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--self-test",action="store_true")
    p.add_argument("--build-dir",type=Path);p.add_argument("--baseline-dir",type=Path);p.add_argument("--output-dir",type=Path)
    p.add_argument("--serial-control",action="store_true");args=p.parse_args()
    if args.self_test:
        assert not any((args.build_dir,args.baseline_dir,args.output_dir,args.serial_control));self_test();return
    assert args.build_dir and args.baseline_dir and args.output_dir
    build,base,out=args.build_dir.resolve(),args.baseline_dir.resolve(),args.output_dir.resolve()
    record=json.loads((build/"build-record.json").read_text());assert record["all_passed"]
    assert {r["mode"] for r in record["results"]} >= {"release","asan-ubsan","tsan"}
    binary=build/"release/wide-history-pg";assert wide.sha(binary)==next(r["binary_sha256"] for r in record["results"] if r["mode"]=="release")
    manifest=json.loads((base/"manifest.json").read_text());report=json.loads((base/"report.json").read_text())
    assert report["all_completed"] and not manifest.get("parallel_chains",False)
    assert manifest["long_context"] or report["all_short_point_gates_pass"]
    requests=[]
    for r in manifest["requests"]:
        original=base/(r["key"]+".stdout");command=[str(binary),*r["command"][1:]]
        assert "--parallel-chains" not in command and wide.sha(Path(r["source"]))==r["source_sha256"]
        requests.append(dict(key=r["key"],command=command,parallel_command=command+["--parallel-chains"],
            original=str(original),original_sha256=wide.sha(original),source=r["source"],source_sha256=r["source_sha256"]))
    out.mkdir(exist_ok=False)
    for path in (Path(__file__),Path(wide.__file__)):shutil.copyfile(path,out/path.name)
    wide.write(out/"manifest.json",dict(frozen_before_execution=True,requests=requests,denominator=len(requests),serial_control=args.serial_control,
        baseline_manifest_sha256=wide.sha(base/"manifest.json"),binary_sha256=wide.sha(binary),build_record_sha256=wide.sha(build/"build-record.json"),
        runner_sha256=wide.sha(Path(__file__)),validator_sha256=wide.sha(Path(wide.__file__)),same_stream_replay=True,
        logical_CPUs=os.cpu_count(),load_average_before=os.getloadavg(),requests_run_sequentially=True,
        scientific_accuracy_trial=False,independent_coverage_trial=False,retries=0,seed_search=False,production_changed=False))
    outcomes=[]
    for r in requests:
        try:
            source=json.loads(Path(r["source"]).read_text());old=json.loads(Path(r["original"]).read_text())
            workload_metrics={}
            for kind,command in ([('serial',r['command'])] if args.serial_control else [])+[('parallel',r['parallel_command'])]:
                started=time.monotonic();before=resource.getrusage(resource.RUSAGE_CHILDREN);load=os.getloadavg()
                with (out/(r["key"]+'.'+kind+'.stdout')).open('xb') as stdout,(out/(r["key"]+'.'+kind+'.stderr')).open('xb') as stderr:
                    process=subprocess.run(command,stdout=stdout,stderr=stderr,timeout=900)
                assert process.returncode==0,(kind,process.returncode)
                after=resource.getrusage(resource.RUSAGE_CHILDREN)
                workload_metrics[kind]=dict(subprocess_wall_s=time.monotonic()-started,
                    child_CPU_s=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime,
                    cumulative_child_peak_RSS_KiB_after=after.ru_maxrss,peak_RSS_is_cumulative_not_per_request=True,
                    load_average_before=load,load_average_after=os.getloadavg())
                raw=json.loads((out/(r["key"]+'.'+kind+'.stdout')).read_text())
                assert raw['parallel_chains'] is (kind=='parallel') and raw['maximum_chain_workers']==(4 if kind=='parallel' else 1)
                validation=wide.validate_wide(raw,source,manifest['long_context'],old.get('mh_ancestor',False),old.get('innovation_bridge',False),old.get('bridge_sweep',False),old.get('joint_root',False))
                assert payload(old)==payload(raw),"refactored driver changed frozen original payload"
                if kind=='parallel':
                    identical(old,raw)
                    if args.serial_control:identical(json.loads((out/(r['key']+'.serial.stdout')).read_text()),raw)
            assert wide.sha(Path(r['source']))==r['source_sha256'] and wide.sha(Path(r['original']))==r['original_sha256']
            outcome=dict(key=r['key'],completed=True,bitwise_original_payload_identical=True,validation=validation,
                workload_metrics=workload_metrics,
                previous_serial_elapsed_s=old['elapsed_s'],parallel_elapsed_s=raw['elapsed_s'],
                current_serial_elapsed_s=json.loads((out/(r['key']+'.serial.stdout')).read_text())['elapsed_s'] if args.serial_control else None)
        except Exception as error:outcome=dict(key=r['key'],completed=False,error=str(error))
        outcomes.append(outcome);wide.write(out/(r['key']+'.outcome.json'),outcome)
    wide.write(out/'report.json',dict(denominator=len(requests),outcomes=outcomes,all_completed=all(r['completed'] for r in outcomes),
        scientific_accuracy_trial=False,independent_coverage_trial=False,retries=0,production_changed=False,deadline_qualified=False))
    print(json.dumps(dict(output_dir=str(out),completed=sum(r['completed'] for r in outcomes),denominator=len(requests))))


if __name__=='__main__':main()

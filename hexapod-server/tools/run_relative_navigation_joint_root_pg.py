#!/usr/bin/env python3
"""Fixed offline joint-root/history experiment; never an online fusion switch."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import resource
import shutil
import subprocess
import time
import run_relative_navigation_wide_history_pg as wide
import run_relative_navigation_parallel_chain_replay as mechanical


def method_root(key, long_context=False):
    domain="hexapod-wide-joint-root-sweep-long-cost-pilot-v1" if long_context else "hexapod-wide-joint-root-sweep-short-v1"
    return int.from_bytes(hashlib.sha256(f"{domain}:20261021:{key}".encode()).digest()[:8],"little")


def self_test():
    row=dict(model=2,joint_root_audit=dict(reference_model=0,proposed_root_models=[0,2,3,5],
        selected_path_model_before_bridge_and_terminal_Gibbs=3,cross_model_future_evaluations=2,
        cross_model_ancestor_changes=1,future_evaluations_by_model=[1,0,1,1,0,0]))
    raw=dict(joint_root=True,particles=4,steps=4,traces=[dict(rows=[row])],
        chain_audit=[dict(initial_model=0,full_future_ancestor_evaluations=3,reference_ancestor_changes=1)])
    wide.validate_joint_root_rows(raw)
    controls=[lambda r:r.__setitem__('joint_root',False),
        lambda r:r['traces'][0]['rows'][0]['joint_root_audit'].__setitem__('reference_model',1),
        lambda r:r['traces'][0]['rows'][0]['joint_root_audit']['proposed_root_models'].__setitem__(1,6),
        lambda r:r['traces'][0]['rows'][0]['joint_root_audit'].__setitem__('selected_path_model_before_bridge_and_terminal_Gibbs',1),
        lambda r:r['traces'][0]['rows'][0]['joint_root_audit'].__setitem__('cross_model_ancestor_changes',3),
        lambda r:r['traces'][0]['rows'][0]['joint_root_audit']['future_evaluations_by_model'].__setitem__(1,1),
        lambda r:r['chain_audit'][0].__setitem__('full_future_ancestor_evaluations',4)]
    for change in controls:
        bad=copy.deepcopy(raw);change(bad)
        try:wide.validate_joint_root_rows(bad)
        except AssertionError:continue
        raise AssertionError('corrupt joint-root diagnostic accepted')
    seeds={f'sample:{key}:c{c}':wide.streams.role(method_root(key),c)
           for key in ['pilot']+[k for k,_,_ in wide.streams.keys()] for c in range(4)}
    for profile in ('stochastic_drift','stochastic_drift_gaps'):
        for c in range(4):seeds[f'long:{profile}:c{c}']=wide.streams.role(method_root(profile,True),c)
    gaps=wide.streams.separation(seeds)
    assert gaps['sampler_sampler']['gap']>1<<32
    print(json.dumps(dict(passed=True,controls=8,sampling_performed=False)))


def verify_controls(directories,binary,full):
    methods=set();files={}
    for directory in directories:
        manifest=json.loads((directory/'manifest.json').read_text());report=json.loads((directory/'report.json').read_text())
        assert manifest['same_stream_replay'] and manifest['binary_sha256']==wide.sha(binary) and report['all_completed']
        assert manifest['denominator']==(32 if full else 1)
        files[str(directory/'manifest.json')]=wide.sha(directory/'manifest.json')
        files[str(directory/'report.json')]=wide.sha(directory/'report.json')
        for request in manifest['requests']:
            old_path=Path(request['original']);new_path=directory/(request['key']+'.parallel.stdout')
            assert wide.sha(old_path)==request['original_sha256']
            old=json.loads(old_path.read_text());new=json.loads(new_path.read_text())
            mechanical.identical(old,new)
            assert not new.get('joint_root',False) and new['unchanged_short_point_screen_pass'] is True
            methods.add((new.get('mh_ancestor',False),new.get('innovation_bridge',False),new.get('bridge_sweep',False)))
            files[str(old_path)]=wide.sha(old_path);files[str(new_path)]=wide.sha(new_path)
    assert methods==({(True,True,True)} if full else {(False,False,False),(True,False,False),(True,True,False),(True,True,True)})
    return files


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--self-test',action='store_true')
    for name in ('build-dir','baseline-dir','history-context','pilot-dir','short-screen-dir','output-dir'):
        parser.add_argument('--'+name,type=Path)
    parser.add_argument('--control-dir',type=Path,action='append',default=[]);args=parser.parse_args()
    if args.self_test:
        assert not any((args.build_dir,args.baseline_dir,args.history_context,args.pilot_dir,args.short_screen_dir,args.output_dir,args.control_dir));self_test();return
    assert args.build_dir and args.output_dir and bool(args.baseline_dir)!=bool(args.history_context)
    build=args.build_dir.resolve();binary=build/'release/wide-history-pg';out=args.output_dir.resolve()
    record=json.loads((build/'build-record.json').read_text())
    assert record['all_passed'] and record['original_model_source_matches']
    assert {r['mode'] for r in record['results']} >= {'release','asan-ubsan','tsan'}
    assert wide.sha(binary)==next(r['binary_sha256'] for r in record['results'] if r['mode']=='release')
    assert all(r['contracts']['joint_root_dense_oracles_verified'] and r['contracts']['joint_root_original_long_scan_pairs']==8 for r in record['results'])
    long_context=args.history_context is not None
    if long_context:
        assert args.short_screen_dir and not args.pilot_dir
        admission=args.short_screen_dir
        screen=json.loads((admission/'report.json').read_text());sm=json.loads((admission/'manifest.json').read_text())
        assert screen['denominator']==32 and screen['all_completed'] and screen['all_short_point_gates_pass']
        assert sm['joint_root'] and sm['binary_sha256']==wide.sha(binary)
        source=args.history_context.resolve();context=json.loads(source.read_text())
        assert context['frames']==512 and context['truth_seed']==771263 and context['profile'] in ('stochastic_drift','stochastic_drift_gaps')
        requests=[dict(key='long-cost-pilot',group='long_cost_diagnostic',source=str(source),source_sha256=wide.sha(source))]
    else:
        assert not args.short_screen_dir
        base=args.baseline_dir.resolve();prior=json.loads((base/'manifest.json').read_text())
        if 'requests' in prior:
            requests=[dict(r) for r in prior['requests']];assert len(requests)==32 and args.pilot_dir
            admission=args.pilot_dir;pilot=json.loads((admission/'report.json').read_text());pm=json.loads((admission/'manifest.json').read_text())
            assert pilot['denominator']==1 and pilot['all_completed'] and pilot['all_short_point_gates_pass']
            assert pm['joint_root'] and pm['binary_sha256']==wide.sha(binary)
        else:
            assert not args.pilot_dir;admission=None
            requests=[dict(key='pilot',group='pilot',source=prior['command'][2],source_sha256=prior['source_sha256'],command=prior['command'])]
    controls=verify_controls(args.control_dir,binary,long_context or len(requests)==32)
    reservations={};data_seeds=set()
    for request in requests:
        source=Path(request['source']);assert wide.sha(source)==request['source_sha256'];context=json.loads(source.read_text())
        root=method_root(context['profile'] if long_context else request['key'],long_context)
        # Inherit every original short particle/warmup/draw budget. Fixed long
        # cost probes have N4, four chains, 16 warmup and 64 retained draws.
        command=[str(binary),'--history' if long_context else '--source',str(source)]
        old=request.get('command',[])
        for flag,value in (('--particles','4'),('--draws','64'),('--warmup','16')):
            command += [flag,value if long_context else old[old.index(flag)+1]]
        command += ['--root',str(root),'--ancestor-sampling','--mh-ancestor','--innovation-bridge','--bridge-sweep','--joint-root','--parallel-chains']
        request.update(command=command,root=str(root),preflight_command=[str(binary),command[1],str(source),'--validate-context'])
        for c in range(4):reservations[f'sample:{request["key"]}:c{c}']=wide.streams.role(root,c)
        data_seeds.add(context['truth_seed' if long_context else 'seed'])
    for seed in data_seeds:
        for mask in (0,0x189235783A672C11,0x47A25F1951296721,0x733A02F99C1421):reservations[f'data:{seed}:{mask}']=seed^mask
    gaps=wide.streams.separation(reservations)
    assert all(gaps[k]['gap']>1<<32 for k in ('sampler_sampler','sampler_data')),('role collision; do not seed-search',gaps)
    out.mkdir(exist_ok=False)
    for path in (Path(__file__),Path(wide.__file__),Path(mechanical.__file__),Path(wide.core.__file__),Path(wide.compare.__file__),Path(wide.streams.__file__)):
        shutil.copyfile(path,out/path.name)
    wide.write(out/'manifest.json',dict(schema_version=1,frozen_before_execution=True,requests=requests,denominator=len(requests),
        binary_sha256=wide.sha(binary),build_record_sha256=wide.sha(build/'build-record.json'),runner_sha256=wide.sha(Path(__file__)),
        validator_sha256=wide.sha(Path(wide.__file__)),control_files_sha256=controls,
        admission_manifest_sha256=wide.sha(admission/'manifest.json') if admission else None,
        long_context=long_context,mh_ancestor=True,innovation_bridge=True,bridge_sweep=True,joint_root=True,parallel_chains=True,
        root_domain='hexapod-wide-joint-root-sweep-'+('long-cost-pilot' if long_context else 'short')+'-v1:20261021',
        role_reservation_gap=gaps,requests_run_sequentially=True,model_quotas_forced=False,
        retries=0,seed_search=False,production_changed=False,held_out_opened=False,deadline_qualified=False))
    outcomes=[]
    for request in requests:
        try:
            for suffix,command in [('preflight',request['preflight_command']),('sample',request['command'])]:
                began=time.monotonic();before=resource.getrusage(resource.RUSAGE_CHILDREN)
                path=out/(request['key']+('.preflight' if suffix=='preflight' else ''))
                with Path(str(path)+'.stdout').open('xb') as stdout,Path(str(path)+'.stderr').open('xb') as stderr:
                    process=subprocess.run(command,stdout=stdout,stderr=stderr,timeout=900)
                assert process.returncode==0,(suffix,process.returncode)
                if suffix=='preflight':
                    pre=json.loads(Path(str(path)+'.stdout').read_text());assert pre['context_valid'] and not pre['sampling_performed']
            after=resource.getrusage(resource.RUSAGE_CHILDREN)
            wall=time.monotonic()-began;cpu=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime
            raw=json.loads((out/(request['key']+'.stdout')).read_text());context=json.loads(Path(request['source']).read_text())
            assert raw['root']==request['root'] and raw['parallel_chains'] and raw['maximum_chain_workers']==4
            for flag,key in (('--particles','particles'),('--draws','draws_per_chain'),('--warmup','warmup_per_chain')):
                assert raw[key]==int(request['command'][request['command'].index(flag)+1])
            validation=wide.validate_wide(raw,context,long_context,True,True,True,True)
            assert wide.sha(Path(request['source']))==request['source_sha256']
            outcome=dict(key=request['key'],group=request['group'],completed=True,validation=validation,
                point_pass=raw['unchanged_short_point_screen_pass'],elapsed_s=raw['elapsed_s'],subprocess_wall_s=wall,child_CPU_s=cpu,
                cumulative_child_peak_RSS_KiB_after=after.ru_maxrss,peak_RSS_is_cumulative_not_per_request=True,
                maximum_mean_error=raw['maximum_mean_difference_over_frozen_reference_SD'],maximum_CDF_error=raw['maximum_truth_CDF_difference'])
        except Exception as error:outcome=dict(key=request['key'],group=request['group'],completed=False,error=str(error))
        outcomes.append(outcome);wide.write(out/(request['key']+'.outcome.json'),outcome)
        print(json.dumps(dict(key=request['key'],completed=outcome['completed'],point_pass=outcome.get('point_pass'))),flush=True)
    for name,digest in controls.items():assert wide.sha(Path(name))==digest
    wide.write(out/'report.json',dict(denominator=len(requests),outcomes=outcomes,all_completed=all(r['completed'] for r in outcomes),
        all_short_point_gates_pass=None if long_context else all(r.get('point_pass',False) for r in outcomes),
        long_context=long_context,mixing_qualified=False,reference_qualified=False,confidence_qualified=False,
        production_changed=False,held_out_opened=False,deadline_qualified=False,retries=0,seed_search=False))


if __name__=='__main__':main()

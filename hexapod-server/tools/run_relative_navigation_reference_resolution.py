#!/usr/bin/env python3
"""One frozen four-request long-reference budget-calibration rung, not promotion."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import resource
import shutil
import subprocess
import time
import run_relative_navigation_wide_history_pg as wide
import run_relative_navigation_joint_root_pg as joint
import audit_relative_navigation_reference_precision as precision


def root(method,profile):
    return int.from_bytes(hashlib.sha256(f'hexapod-wide-reference-resolution-rung-v1:20261021:{method}:{profile}'.encode()).digest()[:8],'little')


def commands(binary,contexts):
    result=[]
    for method in ('sweep','joint-root'):
        for profile in ('drift','missing'):
            path=contexts[profile];command=[str(binary),'--history',str(path),'--particles','4','--warmup','64','--draws','256',
                '--root',str(root(method,profile)),'--ancestor-sampling','--mh-ancestor','--innovation-bridge','--bridge-sweep','--parallel-chains']
            if method=='joint-root':command.append('--joint-root')
            result.append(dict(key=method+'-'+profile,method=method,profile=profile,source=str(path),command=command,
                root=str(root(method,profile)),timeout_s=900))
    return result


def self_test():
    requests=commands(Path('/frozen/binary'),dict(drift=Path('/frozen/drift'),missing=Path('/frozen/missing')))
    assert len(requests)==4 and len({r['root'] for r in requests})==4
    roles={f'{r["key"]}:c{c}':wide.streams.role(int(r['root']),c) for r in requests for c in range(4)}
    assert wide.streams.separation(roles)['sampler_sampler']['gap']>1<<32
    for r in requests:
        c=r['command'];assert c.count('--root')==1 and c.count('--parallel-chains')==1
        assert c[c.index('--draws')+1]=='256' and c[c.index('--warmup')+1]=='64'
        assert ('--joint-root' in c)==(r['method']=='joint-root') and r['timeout_s']==900
    print(json.dumps(dict(passed=True,checks=15,sampling_performed=False)))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--self-test',action='store_true')
    for name in ('build-dir','admission-dir','output-dir'):parser.add_argument('--'+name,type=Path)
    args=parser.parse_args()
    if args.self_test:
        assert not any((args.build_dir,args.admission_dir,args.output_dir));self_test();return
    assert args.build_dir and args.admission_dir and args.output_dir
    build=args.build_dir.resolve();admission=args.admission_dir.resolve();out=args.output_dir.resolve();binary=build/'release/wide-history-pg'
    record=json.loads((build/'build-record.json').read_text());assert record['all_passed'] and record['original_model_source_matches']
    assert {r['mode'] for r in record['results']} >= {'release','asan-ubsan','tsan'}
    assert wide.sha(binary)==next(r['binary_sha256'] for r in record['results'] if r['mode']=='release')
    assert json.loads((admission/'outcome.json').read_text())['all_completed']
    am=json.loads((admission/'manifest.json').read_text());paths={}
    for name in ('screen','long-drift','long-missing'):
        c=am['commands'][name];d=Path(c[c.index('--output-dir')+1]);manifest=json.loads((d/'manifest.json').read_text());report=json.loads((d/'report.json').read_text())
        assert manifest['joint_root'] and manifest['binary_sha256']==wide.sha(binary) and report['all_completed']
        if name=='screen':
            assert report['denominator']==32 and report['all_short_point_gates_pass']
            control_index=joint.verify_controls([Path(c[c.index('--control-dir')+1])],binary,True)
        else:
            profile=name[5:];r=manifest['requests'][0];paths[profile]=Path(r['source']);assert wide.sha(paths[profile])==r['source_sha256']
    requests=commands(binary,paths);reservations={}
    for r in requests:
        context=json.loads(Path(r['source']).read_text())
        assert context['frames']==512 and context['truth_seed']==771263 and context['case']=='rbpf_long_history_computational_repeats_v1'
        assert context['profile']==('stochastic_drift' if r['profile']=='drift' else 'stochastic_drift_gaps')
        r['source_sha256']=wide.sha(Path(r['source']))
        for c in range(4):reservations[r['key']+':c'+str(c)]=wide.streams.role(int(r['root']),c)
    for mask in (0,0x189235783A672C11,0x47A25F1951296721,0x733A02F99C1421):reservations['data:'+str(mask)]=771263^mask
    gaps=wide.streams.separation(reservations)
    assert all(gaps[k]['gap']>1<<32 for k in ('sampler_sampler','sampler_data')),('role collision; do not seed-search',gaps)
    tools=[Path(__file__),Path(wide.__file__),Path(joint.__file__),Path(joint.mechanical.__file__),Path(precision.__file__),
        Path(wide.core.__file__),Path(wide.compare.__file__),Path(wide.streams.__file__)]
    out.mkdir(exist_ok=False)
    for tool in tools:shutil.copyfile(tool,out/tool.name)
    wide.write(out/'manifest.json',dict(schema_version=1,frozen_before_execution=True,requests=requests,denominator=4,
        purpose='fixed_budget_calibration_not_a_precision_reference_or_independent_inference_check',
        admission_manifest_sha256=wide.sha(admission/'manifest.json'),admission_outcome_sha256=wide.sha(admission/'outcome.json'),
        control_files_sha256=control_index,binary_sha256=wide.sha(binary),build_record_sha256=wide.sha(build/'build-record.json'),
        tools_sha256={str(p):wide.sha(p) for p in tools},role_reservation_gap=gaps,
        warmup_per_chain=64,draws_per_chain=256,chains=4,particles=4,per_request_timeout_s=900,
        requests_run_sequentially=True,logical_CPUs=os.cpu_count(),maximum_chain_workers=4,
        CDF_precision_target=.005,original_short_mean_and_CDF_gates_unchanged=True,
        no_automatic_extension_after_failure=True,retries=0,seed_search=False,held_out_opened=False,production_changed=False))
    outcomes=[]
    for r in requests:
        try:
            for tool in tools:assert wide.sha(tool)==json.loads((out/'manifest.json').read_text())['tools_sha256'][str(tool)]
            began=time.monotonic();before=resource.getrusage(resource.RUSAGE_CHILDREN);load=os.getloadavg()
            with (out/(r['key']+'.stdout')).open('xb') as stdout,(out/(r['key']+'.stderr')).open('xb') as stderr:
                process=subprocess.run(r['command'],stdout=stdout,stderr=stderr,timeout=r['timeout_s'])
            after=resource.getrusage(resource.RUSAGE_CHILDREN);wall=time.monotonic()-began
            assert process.returncode==0,('sample process',process.returncode)
            raw=json.loads((out/(r['key']+'.stdout')).read_text());context=json.loads(Path(r['source']).read_text())
            assert raw['root']==r['root'] and raw['draws_per_chain']==256 and raw['warmup_per_chain']==64 and raw['particles']==4
            assert raw['parallel_chains'] and raw['maximum_chain_workers']==4
            validation=wide.validate_wide(raw,context,True,True,True,True,r['method']=='joint-root')
            diagnostics=precision.audit(raw);wide.write(out/(r['key']+'.precision.json'),dict(result_sha256=wide.sha(out/(r['key']+'.stdout')),**diagnostics))
            assert wide.sha(Path(r['source']))==r['source_sha256']
            cdf=[p for p in diagnostics['probes'] if p['kind'] in ('CDF_left','CDF_inclusive')]
            worst=max((p['mean_functional_MCSE'] for p in cdf if p['mean_functional_MCSE'] is not None),default=None)
            outcome=dict(key=r['key'],completed=True,validation=validation,subprocess_wall_s=wall,
                child_CPU_s=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime,
                cumulative_child_peak_RSS_KiB_after=after.ru_maxrss,peak_RSS_is_cumulative_not_per_request=True,
                load_average_before=load,load_average_after=os.getloadavg(),worst_functional_CDF_MCSE=worst,
                worst_original_batch_CDF_MCSE=max(a[k]['batch_MCSE_diagnostic'] for a in raw['axes'] for k in ('cdf_left_diagnostic','cdf_diagnostic')),
                reference_qualified=False,independent_inference_check=False)
        except Exception as error:outcome=dict(key=r['key'],completed=False,error=str(error))
        outcomes.append(outcome);wide.write(out/(r['key']+'.outcome.json'),outcome)
        print(json.dumps(dict(key=r['key'],completed=outcome['completed'])),flush=True)
    wide.write(out/'report.json',dict(denominator=4,outcomes=outcomes,all_completed=all(r['completed'] for r in outcomes),
        reference_qualified=False,independent_inference_check=False,confidence_qualified=False,deadline_qualified=False,
        held_out_opened=False,production_changed=False,retries=0,seed_search=False))


if __name__=='__main__':main()

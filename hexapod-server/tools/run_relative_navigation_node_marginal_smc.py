#!/usr/bin/env python3
"""Offline SMC with exact summation of all six original prior nodes."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

import run_relative_navigation_joint_annealing as J
from run_relative_navigation_shape_screen import HISTORIES,sha,write

DOMAIN='hexapod-fusion-original-law-node-marginal-SMC-v1:20261019'

def roles(slots,input_step=.25):
    if input_step not in (.25,.8):raise ValueError('undeclared node-marginal pCN step')
    domain=DOMAIN if input_step==.25 else DOMAIN+':pcn-0.8'
    return {s['id']+':population':int.from_bytes(hashlib.sha256((domain+':'+s['id']).encode('ascii')).digest()[:8],'little') for s in slots}

def classify(raw,slot,source,seed,input_step=.25):
    expected=dict(case='bounded_exact_node_marginal_SMC',steps=slot['frame'],particles=32,temperatures=32,input_pcn_step=input_step,resample_rule='ess-half',
        population_seed=seed,exact_all_six_node_marginalization=True,resampling=True,hypotheses_pruned=0,fault_law_unchanged=True,fitted_input_proposal=False,
        new_truth_histories=0,confidence_qualified=False,control_qualified=False,deadline_qualified=False,numerical_error_bound_available=False)
    if any(raw.get(k)!=v for k,v in expected.items()) or any(raw.get(k)!=source[k] for k in ('seed','profile','stimulus_fnv1a64')):return 'invalid_output'
    if raw.get('status')!='completed' or raw.get('computed') is not True:return 'numerically_unresolved'
    if len(raw.get('mean',[]))!=15 or len(raw.get('covariance',[]))!=15 or any(len(r)!=15 for r in raw['covariance']):return 'invalid_output'
    if not all(type(v) in (int,float) and math.isfinite(v) for v in [*raw['mean'],*[x for r in raw['covariance'] for x in r],raw.get('log_evidence_estimate')]):return 'invalid_output'
    d=2+2*slot['frame'];m=raw.get('raw_count',-1);bits=32*(2*d+m)+32*(1+32*(2*d+1+m))
    if type(m) is not int or not 0<=m<=slot['frame'] or raw.get('input_dimension')!=d:return 'invalid_output'
    if raw.get('bit_draws')!=bits or raw.get('maximum_bit_draws')!=bits or raw.get('model_points')!=6336 or raw.get('maximum_model_points')!=6336:return 'invalid_output'
    if raw.get('input_proposals')!=1024 or not 0<=raw.get('input_accepts',-1)<=1024 or raw.get('label_proposals')!=1024*m or not 0<=raw.get('label_accepts',-1)<=1024*m:return 'invalid_output'
    if not 6<=raw.get('final_components',0)<=192:return 'invalid_output'
    nodes=raw.get('nodes',[])
    if len(nodes)!=6 or {n.get('node') for n in nodes}!=set(range(6)):return 'invalid_output'
    for n in nodes:
        if not all(type(n.get(k)) in (int,float) and math.isfinite(n[k]) for k in ('original_prior_mass','posterior_mass')):return 'invalid_output'
        if not n['original_prior_mass']>0 or not 0<n['posterior_mass']<=1:return 'invalid_output'
    if abs(sum(n['original_prior_mass'] for n in nodes)-1)>1e-10 or abs(sum(n['posterior_mass'] for n in nodes)-1)>1e-10:return 'invalid_output'
    stages=raw.get('stages',[]);ancestors=32
    if len(stages)!=32:return 'invalid_output'
    for i,s in enumerate(stages):
        if s.get('beta')!=2**(-12*(1-(i+1)/32)) or not 1<=s.get('initial_ancestors',0)<=ancestors or not 1<=s.get('selected_parents',0)<=32:return 'invalid_output'
        if not 1-1e-12<=s.get('pre_resampling_ESS',0)<=32+1e-12 or not 1/32-1e-12<=s.get('maximum_weight',0)<=1:return 'invalid_output'
        event=s['pre_resampling_ESS']<16 or (i==0 and raw.get('initial_domain_zero_not_redrawn',0)>0)
        if s.get('resampled') is not event or (not event and s['selected_parents']!=32):return 'invalid_output'
        if not 0<=s.get('input_accepts',-1)<=32 or not 0<=s.get('label_accepts',-1)<=32*m:return 'invalid_output'
        ancestors=s['initial_ancestors']
    if sum(s['input_accepts'] for s in stages)!=raw['input_accepts'] or sum(s['label_accepts'] for s in stages)!=raw['label_accepts']:return 'invalid_output'
    probes=raw.get('CDF_probes',[])
    if len(probes)!=60:return 'invalid_output'
    for a in probes:
        p=a.get('candidate_cdf_raw')
        if type(p) not in (int,float) or not math.isfinite(p) or not 0<=p<=1:return 'probability_invalid'
        for b in probes:
            order=a['value']<b['value'] or (a['value']==b['value'] and not a['inclusive'] and b['inclusive'])
            if a['axis']==b['axis'] and order and p>b['candidate_cdf_raw']:return 'probability_invalid'
    return 'completed' if raw.get('CDF_probes_valid') is True else 'probability_invalid'

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('reference-dir','long-reference-dir','binary','output-dir'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--input-pcn-step',type=float,choices=(.25,.8),default=.25)
    args=parser.parse_args();root=Path(__file__).resolve().parents[1];slots=J.requests();streams=roles(slots,args.input_pcn_step)
    historical,ledger=J.H.historical_inventory([Path('/var/tmp'),Path('/tmp')],20261019)
    for base in (Path('/var/tmp'),Path('/tmp'),root.parent/'docs/testing-baselines/hardware'):
        pattern='fusion-*.roles.json' if base.name=='hardware' else 'hexapod-*/new-roles.json'
        for path in sorted(base.glob(pattern)):
            for k,v in json.loads(path.read_text()).items():historical[str(path)+':'+k]=int(v)
    historical['unit-node-marginal-780021']=780021
    audit=J.H.audit_new_against_history(streams,historical)
    out=args.output_dir.resolve();out.mkdir(parents=False,exist_ok=False);binary=out/'node-marginal-SMC-binary';shutil.copy2(args.binary.resolve(strict=True),binary)
    sources=[Path(__file__).resolve(),root/'tests/test_relative_navigation_node_marginal_smc.cpp',root/'tests/test_relative_navigation_node_marginal_smc.py',
             root/'tools/run_relative_navigation_joint_annealing.py',root/'tools/run_relative_navigation_holdout.py',root/'tools/run_relative_navigation_temperature_bridge.py',
             root/'tools/run_relative_navigation_coverage_pilot.py',root/'tools/run_relative_navigation_tail_pilot.py',root/'tools/run_relative_navigation_shape_screen.py',
             root/'tests/support/relative_navigation_exposure.cpp',root/'tests/support/relative_navigation_filter.cpp',root/'src/kinematics/types.cpp',
             *sorted((root/'tests/support').glob('relative_navigation_*.hpp'))]
    hashes={}
    for source in sources:
        name=source.relative_to(root);hashes[str(name)]=sha(source);target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,target)
    refs={}
    for h in HISTORIES:
        for frame in (4,8,16,64):
            key=f'{h}-f{frame}';source=args.long_reference_dir/(h+'.json') if frame==64 else args.reference_dir/(key+'.source.json')
            refs[key]=dict(path=str(source.resolve()),sha256=sha(source));shutil.copy2(source,out/(key+'.source.json'))
    manifest=dict(schema_version=1,campaign_domain=DOMAIN,requests=slots,denominator=32,particles=32,temperatures=32,resample_rule='ess-half',input_pcn_step=args.input_pcn_step,
        random_role_audit=audit,source_hashes=hashes,reference_sources=refs,binary_sha256=sha(binary),timeout_seconds=120,jobs=1,retries=0,
        maximum_model_points=6336,maximum_bit_draws=343200,new_truth_histories=0,exact_all_six_node_marginalization=True,confidence_qualified=False,control_qualified=False)
    write(out/'manifest.json',manifest);write(out/'new-roles.json',streams);write(out/'historical-roles.json',historical);write(out/'historical-ledger.json',ledger)
    results=[]
    for slot in slots:
        seed=streams[slot['id']+':population'];stream=out/(slot['id']+'.streams.json');write(stream,dict(schema_version=2,population_seed=seed))
        result=dict(**slot,status='not_started')
        if any(r['status']!='completed' for r in results if r['frame']<slot['frame']):result['status']='blocked_by_prior_numerical_failure'
        else:
            command=[str(binary),'--source',str(out/f"{slot['history']}-f{slot['frame']}.source.json"),'--streams',str(stream),'--input-pcn-step',str(args.input_pcn_step)];result['command']=command;start=time.monotonic()
            try:
                with (out/(slot['id']+'.stdout')).open('xb') as stdout,(out/(slot['id']+'.stderr')).open('xb') as stderr:process=subprocess.run(command,stdout=stdout,stderr=stderr,timeout=120,check=False)
                result.update(returncode=process.returncode,status='process_failed')
                if process.returncode==0:
                    raw=json.loads((out/(slot['id']+'.stdout')).read_text());write(out/(slot['id']+'.json'),raw)
                    source=json.loads((out/f"{slot['history']}-f{slot['frame']}.source.json").read_text());result['status']=classify(raw,slot,source,seed,args.input_pcn_step)
                    if result['status']=='completed':result.update(maximum_CDF_difference=raw['maximum_raw_CDF_difference'],maximum_mean_reference_SD=raw['maximum_mean_difference_over_reference_SD'],kernel_seconds=raw['integration_seconds'])
            except subprocess.TimeoutExpired:result['status']='timeout'
            except (ValueError,OSError,KeyError,TypeError,OverflowError) as error:result.update(status='invalid_output',error=str(error))
            result['wall_seconds']=time.monotonic()-start
        write(out/(slot['id']+'.outcome.json'),result);results.append(result);print(json.dumps({k:result[k] for k in ('id','status','maximum_CDF_difference') if k in result}),flush=True)
    summary=dict(schema_version=1,denominator=32,completed=sum(r['status']=='completed' for r in results),requests=results,
        sources_unchanged=all(sha(root/n)==v for n,v in hashes.items()),binary_unchanged=sha(binary)==manifest['binary_sha256'],qualification_inferred=False)
    write(out/'outcomes.json',summary);return 0 if summary['completed']==32 and summary['sources_unchanged'] and summary['binary_unchanged'] else 1

if __name__=='__main__':raise SystemExit(main())

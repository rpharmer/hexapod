#!/usr/bin/env python3
"""Offline original-prior AIS or explicitly authorized SMC; never retries."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

import run_relative_navigation_holdout as H
from run_relative_navigation_shape_screen import HISTORIES,sha,write

DOMAIN='hexapod-fusion-original-prior-joint-AIS-v1:20261019'


def requests():
    return [dict(id=f'{h}-f{f}-r{r}',history=h,frame=f,repeat=r) for f in (4,8,16,64) for h in HISTORIES for r in (0,1)]


def roles(slots,input_move='pcn',method='ais',resample_rule='always'):
    if input_move not in ('pcn','marginal-slice'):raise ValueError('unknown AIS input move')
    if method not in ('ais','smc'):raise ValueError('undeclared joint method')
    if resample_rule not in ('always','ess-half') or (method=='ais' and resample_rule!='always'):raise ValueError('undeclared resampling rule')
    domain=DOMAIN if input_move=='pcn' else DOMAIN+':marginal-slice'
    if method=='smc':domain+=':sample-SMC'
    if resample_rule!='always':domain+=':'+resample_rule
    return {f"{s['id']}:node{n}":int.from_bytes(hashlib.sha256(f"{domain}:{s['id']}:node{n}".encode('ascii')).digest()[:8],'little')
            for s in slots for n in range(6)}


def classify(raw,slot,source,seeds,input_move='pcn',method='ais',resample_rule='always'):
    context=input_move=='marginal-slice';smc=method=='smc'
    expected=dict(case='bounded_joint_input_fault_SMC' if smc else 'bounded_joint_input_fault_annealing',steps=slot['frame'],paths_per_node=32,temperatures=32,input_pcn_step=None if context else .25,
                  hypotheses_pruned=0,resampling=smc,fitted_input_proposal=False,confidence_qualified=False,control_qualified=False,deadline_qualified=False)
    if any(raw.get(k)!=v for k,v in expected.items()) or any(raw.get(k)!=source[k] for k in ('seed','profile','stimulus_fnv1a64')):
        return 'invalid_output'
    if raw.get('input_move','pcn')!=input_move:return 'invalid_output'
    if raw.get('method','ais')!=method:return 'invalid_output'
    if raw.get('resample_rule','always')!=resample_rule:return 'invalid_output'
    if smc and (raw.get('all_prior_nodes_preserved') is not True or raw.get('resampling_only_computational_samples') is not True or raw.get('path_weight_concentration_ESS') is not None):return 'invalid_output'
    if raw.get('status')!='completed' or raw.get('computed') is not True:return 'numerically_unresolved'
    if raw.get('weights_accumulated_before_each_invariant_move') is not True or raw.get('unseen_histories_not_zero_probability') is not True:return 'invalid_output'
    if len(raw.get('mean',[]))!=15 or len(raw.get('covariance',[]))!=15 or any(len(row)!=15 for row in raw['covariance']):return 'invalid_output'
    if not all(type(x) in (int,float) and math.isfinite(x) for x in [*raw['mean'],*[v for row in raw['covariance'] for v in row],raw.get('log_evidence_estimate')]):return 'invalid_output'
    beta=raw.get('beta',[])
    if len(beta)!=33 or beta[0]!=0 or beta[-1]!=1 or not all(a<b for a,b in zip(beta,beta[1:])):return 'invalid_output'
    nodes=raw.get('nodes',[])
    if len(nodes)!=6 or {n.get('node') for n in nodes}!=set(range(6)):return 'invalid_output'
    if smc:
        for n in nodes:
            if not all(type(n.get(k)) in (int,float) and math.isfinite(n[k]) for k in ('original_node_prior_mass','island_log_evidence_estimate','posterior_node_mass')):return 'invalid_output'
            if not n['original_node_prior_mass']>0 or not 0<=n['posterior_node_mass']<=1:return 'invalid_output'
            expected_mass=math.exp(math.log(n['original_node_prior_mass'])+n['island_log_evidence_estimate']-raw['log_evidence_estimate'])
            if abs(expected_mass-n['posterior_node_mass'])>1e-10:return 'invalid_output'
        if abs(sum(n['original_node_prior_mass'] for n in nodes)-1)>1e-10 or abs(sum(n['posterior_node_mass'] for n in nodes)-1)>1e-10:return 'invalid_output'
    d=2+2*slot['frame'];m=raw['raw_count'];total_points=0
    for node in nodes:
        zero=node['domain_zero_paths_not_redrawn'];active=32-zero
        trials=node.get('input_proposals',-1)
        bits=32*2*d+active*(m+32*(2*d+2+m))+trials if context else 32*2*d+active*(m+32*(2*d+1+m))
        maximum=32*(2*d+m+32*(2*d+(34 if context else 1)+m));points=32+trials
        if smc:
            bits=32*(2*d+m+32*(2*d+2+m))+trials+32 if context else maximum+32
            maximum+=32;points=32+trials
        if type(zero) is not int or not 0<=zero<=32 or node.get('computed') is not True or node.get('attempted_paths')!=32 or node.get('stream_seed')!=seeds[node['node']]:return 'invalid_output'
        if node.get('bit_draws')!=bits or node.get('maximum_bit_draws')!=maximum or node.get('model_points')!=points:return 'invalid_output'
        if smc:
            if context:
                if not 1024<=trials<=32768 or node.get('input_accepts')!=1024 or node.get('label_updates')!=1024*(m+min(4,m)):return 'invalid_output'
            elif trials!=1024 or not 0<=node.get('input_accepts',-1)<=1024 or node.get('label_updates')!=1024*m:return 'invalid_output'
            stages=node.get('SMC_stages',[])
            if len(stages)!=32 or node.get('path_weight_concentration_ESS') is not None:return 'invalid_output'
            previous=32
            for i,s in enumerate(stages):
                if s.get('beta')!=beta[i+1] or not 1<=s.get('initial_ancestors',0)<=previous or not 1<=s.get('selected_parents',0)<=32:return 'invalid_output'
                if not 1-1e-12<=s.get('pre_resampling_ESS',0)<=32+1e-12 or not 1/32-1e-12<=s.get('maximum_weight',0)<=1:return 'invalid_output'
                expected_event=resample_rule=='always' or s['pre_resampling_ESS']<16 or (i==0 and zero>0)
                if s.get('resampled',True) is not expected_event or (not expected_event and s['selected_parents']!=32):return 'invalid_output'
                previous=s['initial_ancestors']
        elif context:
            if not active*32<=trials<=active*32*32 or node.get('input_accepts')!=active*32 or node.get('label_updates')!=active*32*(m+min(4,m)):return 'invalid_output'
        elif trials!=active*32 or not 0<=node.get('input_accepts',-1)<=active*32 or node.get('label_updates')!=active*32*m:return 'invalid_output'
        total_points+=points
    if raw.get('model_points')!=total_points or raw.get('maximum_model_points')!=(196800 if context else 6336) or raw.get('attempted_paths')!=192:return 'invalid_output'
    probes=raw.get('CDF_probes',[])
    if len(probes)!=60:return 'invalid_output'
    for a in probes:
        p=a.get('candidate_cdf_raw')
        if type(p) not in (int,float) or not math.isfinite(p) or not 0<=p<=1:return 'probability_invalid'
        for b in probes:
            ordered=a['value']<b['value'] or (a['value']==b['value'] and not a['inclusive'] and b['inclusive'])
            if a['axis']==b['axis'] and ordered and p>b['candidate_cdf_raw']:return 'probability_invalid'
    return 'completed' if raw.get('CDF_probes_valid') is True else 'probability_invalid'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-dir',type=Path,required=True)
    parser.add_argument('--long-reference-dir',type=Path,required=True)
    parser.add_argument('--binary',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--input-move',choices=('pcn','marginal-slice'),default='pcn')
    parser.add_argument('--method',choices=('ais','smc'),default='ais')
    parser.add_argument('--resample-rule',choices=('always','ess-half'),default='always')
    args=parser.parse_args();root=Path(__file__).resolve().parents[1];slots=requests();streams=roles(slots,args.input_move,args.method,args.resample_rule)
    historical,ledger=H.historical_inventory([Path('/var/tmp'),Path('/tmp')],20261019)
    for base in (Path('/var/tmp'),Path('/tmp')):
        for path in sorted(base.glob('hexapod-*/new-roles.json')):
            for key,value in json.loads(path.read_text()).items():historical[f'explicit:{path}:{key}']=int(value)
    for path in sorted((root.parent/'docs/testing-baselines/hardware').glob('fusion-*.roles.json')):
        for key,value in json.loads(path.read_text()).items():historical[f'persistent:{path}:{key}']=int(value)
    historical['unit-joint-AIS-927401']=927401
    audit=H.audit_new_against_history(streams,historical)
    smc=args.method=='smc'
    out=args.output_dir.resolve();out.mkdir(parents=False,exist_ok=False);binary=out/('joint-SMC-binary' if smc else 'joint-AIS-binary');shutil.copy2(args.binary.resolve(strict=True),binary)
    sources=[Path(__file__).resolve(),root/'tests/test_relative_navigation_joint_annealing.cpp',root/'tests/test_relative_navigation_joint_annealing.py',
             root/'tools/run_relative_navigation_holdout.py',root/'tools/run_relative_navigation_temperature_bridge.py',root/'tools/run_relative_navigation_coverage_pilot.py',
             root/'tools/run_relative_navigation_tail_pilot.py',root/'tools/run_relative_navigation_shape_screen.py',root/'tests/support/relative_navigation_exposure.cpp',
             root/'tests/support/relative_navigation_filter.cpp',root/'src/kinematics/types.cpp',*sorted((root/'tests/support').glob('relative_navigation_*.hpp'))]
    hashes={}
    for path in sources:
        name=path.relative_to(root);hashes[str(name)]=sha(path);target=out/'source'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,target)
    refs={}
    for h in HISTORIES:
        for frame in (4,8,16,64):
            key=f'{h}-f{frame}';source=args.long_reference_dir/(h+'.json') if frame==64 else args.reference_dir/(key+'.source.json')
            refs[key]=dict(path=str(source.resolve()),sha256=sha(source));shutil.copy2(source,out/(key+'.source.json'))
    context=args.input_move=='marginal-slice'
    manifest=dict(schema_version=1,campaign_domain=DOMAIN,method=args.method,input_move=args.input_move,resample_rule=args.resample_rule,requests=slots,denominator=32,paths_per_node=32,temperatures=32,input_pcn_step=None if context else .25,
        random_role_audit=audit,source_hashes=hashes,reference_sources=refs,binary_sha256=sha(binary),timeout_seconds=120,jobs=1,retries=0,
        maximum_model_points_per_request=196800 if context else 6336,maximum_bit_draws_per_node=(376960 if context else 343168)+(32 if smc else 0),new_truth_histories=0,
        resampling=smc,fitted_input_proposal=False,confidence_qualified=False,control_qualified=False)
    write(out/'manifest.json',manifest);write(out/'new-roles.json',streams);write(out/'historical-roles.json',historical);write(out/'historical-ledger.json',ledger)
    results=[]
    for slot in slots:
        seeds=[streams[f"{slot['id']}:node{n}"] for n in range(6)];stream=out/(slot['id']+'.streams.json');write(stream,dict(schema_version=1,node_seeds=seeds))
        outcome=dict(**slot,status='not_started')
        if any(s['status']!='completed' for s in results if s['frame']<slot['frame']):outcome['status']='blocked_by_prior_numerical_failure'
        else:
            command=[str(binary),'--source',str(out/f"{slot['history']}-f{slot['frame']}.source.json"),'--streams',str(stream),'--input-move',args.input_move,'--method',args.method,'--resample-rule',args.resample_rule];outcome['command']=command;start=time.monotonic()
            try:
                with (out/(slot['id']+'.stdout')).open('xb') as stdout,(out/(slot['id']+'.stderr')).open('xb') as stderr:
                    process=subprocess.run(command,stdout=stdout,stderr=stderr,timeout=120,check=False)
                outcome.update(returncode=process.returncode,status='process_failed')
                if process.returncode==0:
                    raw=json.loads((out/(slot['id']+'.stdout')).read_text());write(out/(slot['id']+'.json'),raw)
                    source=json.loads((out/f"{slot['history']}-f{slot['frame']}.source.json").read_text());outcome['status']=classify(raw,slot,source,seeds,args.input_move,args.method,args.resample_rule)
                    if outcome['status']=='completed':outcome.update(maximum_CDF_difference=raw['maximum_raw_CDF_difference'],maximum_mean_reference_SD=raw['maximum_mean_difference_over_reference_SD'],kernel_seconds=raw['integration_seconds'],path_weight_ESS=raw['path_weight_concentration_ESS'])
            except subprocess.TimeoutExpired:outcome['status']='timeout'
            except (ValueError,OSError,KeyError,TypeError) as error:outcome.update(status='invalid_output',error=str(error))
            outcome['wall_seconds']=time.monotonic()-start
        write(out/(slot['id']+'.outcome.json'),outcome);results.append(outcome)
        print(json.dumps({k:outcome[k] for k in ('id','status','maximum_CDF_difference') if k in outcome}),flush=True)
    summary=dict(schema_version=1,denominator=32,completed=sum(r['status']=='completed' for r in results),requests=results,
                 sources_unchanged=all(sha(root/name)==value for name,value in hashes.items()),binary_unchanged=sha(binary)==manifest['binary_sha256'],qualification_inferred=False)
    write(out/'outcomes.json',summary)
    return 0 if summary['completed']==32 and summary['sources_unchanged'] and summary['binary_unchanged'] else 1


if __name__=='__main__':raise SystemExit(main())

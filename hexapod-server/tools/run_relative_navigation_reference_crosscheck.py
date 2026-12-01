#!/usr/bin/env python3
"""Fixed two-run offline MCMC cross-check; never a reference qualification."""
import argparse,concurrent.futures,hashlib,json,math,subprocess,time
from pathlib import Path
MASK=(1<<64)-1;INCREMENT=0x9E3779B97F4A7C15
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def write(path,value):
    with path.open('x') as stream:json.dump(value,stream,indent=2,allow_nan=False);stream.write('\n')
def role(root,chain,r):
    x=(root+(chain*128+r)*0xD1342543DE82EF95+INCREMENT)&MASK
    x=((x^(x>>30))*0xBF58476D1CE4E5B9)&MASK;x=((x^(x>>27))*0x94D049BB133111EB)&MASK
    return x^(x>>31)
def reservation_audit(roles):
    inverse=pow(INCREMENT,-1,1<<64)
    positions=sorted(((seed*inverse)&MASK,name) for name,seed in roles.items())
    gaps={}
    for i,(a,an) in enumerate(positions):
        for b,bn in positions[i+1:]:
            gap=min((a-b)&MASK,(b-a)&MASK)
            ar=an.startswith('r');br=bn.startswith('r')
            category='reference_internal' if ar and br else 'reference_pool_cross' if ar or br else 'pool_same_run' if an.split(':')[1]==bn.split(':')[1] else 'pool_cross_run'
            if category not in gaps or gap<gaps[category]['gap']:
                gaps[category]=dict(gap=gap,roles=[an,bn])
    return gaps
def reservations_separated(gaps):
    return all(item['gap']>1<<32 for category,item in gaps.items() if category!='pool_same_run')
def self_test():
    known={'evidence:0:model1:r0':0,'evidence:0:model2:r0':2*INCREMENT&MASK,
           'evidence:1:model1:r0':(1<<40)*INCREMENT&MASK,'r0:c0:role0':(1<<50)*INCREMENT&MASK}
    gaps=reservation_audit(known)
    assert gaps['pool_same_run']['gap']==2 and reservations_separated(gaps)
    assert not reservations_separated(reservation_audit({**known,'evidence:2:model1:r0':INCREMENT}))
    assert not reservations_separated(reservation_audit({**known,'r1:c0:role0':0}))
    assert role(7393469359134901934,0,32)==3103902741461978202
    print(json.dumps(dict(passed=True,checks=4,finite_role_separation_not_independence_proof=True)))
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--self-test',action='store_true')
parser.add_argument('--prepare-only',action='store_true',help='Freeze and audit the two-run manifest without sampling')
parser.add_argument('--build-dir',type=Path,help='Frozen cross-check build with both release and sanitizer results')
parser.add_argument('--source',type=Path,help='Original complete f16 reference trace')
parser.add_argument('--pool-report',type=Path)
parser.add_argument('--candidate',type=Path)
parser.add_argument('--output-dir',type=Path)
args=parser.parse_args()
if args.self_test:
    assert not args.prepare_only and all(getattr(args,k) is None for k in ('build_dir','source','pool_report','candidate','output_dir'))
    self_test();raise SystemExit(0)
if any(getattr(args,k) is None for k in ('build_dir','source','pool_report','candidate','output_dir')):
    parser.error('--build-dir, --source, --pool-report, --candidate and --output-dir are required')
ROOT=args.build_dir.resolve();OUT=args.output_dir.resolve()
SOURCE=args.source.resolve();POOL=args.pool_report.resolve();CANDIDATE=args.candidate.resolve()
build=json.loads((ROOT/'build-record.json').read_text())
assert build['all_passed'] and sha(ROOT/'source.tar.xz')==build['source_archive_sha256']
release=next(r for r in build['results'] if r['mode']=='release')
assert release['binary_sha256']==sha(ROOT/'release/conditional-blocks')
assert release['validator_sha256']==sha(ROOT/'release/reference-validator')
source=json.loads(SOURCE.read_text());pool=json.loads(POOL.read_text());candidate=json.loads(CANDIDATE.read_text())
assert source['steps']==16 and source['computed'] and not source['mixing_qualified']
assert not pool['reference_qualified']
assert json.loads((POOL.parent/'manifest.json').read_text())['fixture_sha256']==sha(SOURCE)
capture=json.loads((CANDIDATE.parent/'manifest.json').read_text())
request=next(r for r in capture['requests'] if r['key']==CANDIDATE.stem)
assert request['source_sha256']==sha(SOURCE)
binary=ROOT/'release/conditional-blocks';validator=ROOT/'release/reference-validator'
for name in ('reference-contracts','collapsed-temperature-contracts','context-slice-contracts','validator'):
    assert (ROOT/'release'/(name+'.test.log')).exists()
assert role(int(source['chain_seed_override']),0,32)==int(source['audit'][0]['replicas'][0]['initial_rng_seed'])
roots=[int.from_bytes(hashlib.sha256(f'hexapod-evidence-independent-reference-crosscheck-v1:20261020:{i}'.encode()).digest()[:8],'little') for i in range(2)]
roles={f'r{i}:c{c}:role{r}':role(root,c,r) for i,root in enumerate(roots) for c in range(4) for r in [*range(16),*range(32,48),64,65]}
# Evidence-pool streams must also be disjoint computational reservations;
# the data stream is intentionally shared, never counted as a fresh truth.
evidence=json.loads((POOL.parent/'manifest.json').read_text())
for i,seed in enumerate(evidence['stream_seeds']):
    for model in range(1,7):
        for replica in range(2):roles[f'evidence:{i}:model{model}:r{replica}']=seed^((INCREMENT*model)&MASK)^(0xD1B54A32D192ED03 if replica else 0)
gaps=reservation_audit(roles);minimum=min(item['gap'] for item in gaps.values())
# Keep the original roots. The first preflight incorrectly demanded independent
# model nodes inside the already captured pool. The MCSE unit is a complete
# independently seeded run, not a model node. Preserve that discovered overlap;
# require separation between runs, and for every new MCMC role and pool role.
for category in ('reference_internal','reference_pool_cross','pool_cross_run'):
    assert gaps[category]['gap']>1<<32,(category,gaps[category])
OUT.mkdir(exist_ok=False);commands=[]
for root in roots:
    commands.append([str(binary),'--sampler','collapsed-temperature','--steps','16','--profile',source['profile'],'--seed',str(source['seed']),
        '--chain-seed',str(root),'--chains','4','--draws','4096','--warmup','1024','--node-period','8',
        '--collapsed-fault-width','4','--collapsed-context','marginal-slice','--coverage-diagnostic','1','--temperature-swaps','1',
        '--temperature-ladder',','.join(repr(v) for v in source['temperature_ladder'])])
manifest=dict(schema_version=1,date='2026-10-20',case='independent_method_reference_crosscheck_h1_f16_v1',frozen_before_execution=True,
    source_sha256=sha(SOURCE),source_path=str(SOURCE),evidence_pool_report_path=str(POOL),candidate_path=str(CANDIDATE),evidence_pool_report_sha256=sha(POOL),candidate_sha256=sha(CANDIDATE),
    build_record_sha256=sha(ROOT/'build-record.json'),source_model_manifest_sha256=sha(ROOT/'source-manifest.json'),source_archive_sha256=sha(ROOT/'source.tar.xz'),
    binary_sha256=sha(binary),validator_sha256=sha(validator),runner_sha256=sha(Path(__file__)),commands=commands,
    chain_roots=roots,computational_roles=roles,minimum_computational_cycle_gap=str(minimum),reservation_categories=gaps,reserved_bits_per_role=str(1<<32),
    original_preflight_failure='Pool run 15 model1/model3 start two generator increments apart; diagnostic retained. Pool MCSE clusters all models within a run. No roots changed; no seed search.',
    finite_role_separation_not_independence_proof=True,denominator=2,chains_per_run=4,draws_per_chain=4096,warmup_per_chain=1024,
    execution_requested=not args.prepare_only,
    ladder=source['temperature_ladder'],automatic_retries=False,new_truth_histories=0,old_gate_decisions_modified=False,
    reference_qualified=False,confidence_qualified=False,control_qualified=False,held_out_opened=False,production_changed=False)
write(OUT/'manifest.json',manifest)
if args.prepare_only:
    print(json.dumps(dict(prepared=True,sampling_performed=False,manifest_sha256=sha(OUT/'manifest.json'))));raise SystemExit(0)
def run(index):
    started=time.monotonic();status='not_started';code=None;raw=None
    try:
        with (OUT/f'run-{index}.stdout').open('xb') as stdout,(OUT/f'run-{index}.stderr').open('xb') as stderr:
            result=subprocess.run(commands[index],stdout=stdout,stderr=stderr,timeout=900,check=False);code=result.returncode
        status='process_failure'
        if code==0:
            raw=json.loads((OUT/f'run-{index}.stdout').read_text())
            for field in ('target','seed','steps','profile','stimulus_fnv1a64','packet_ids','temperature_ladder','temperature_target'):
                assert raw[field]==source[field],('original target/input mismatch',field)
            assert raw['computed'] and not raw['failures'] and raw['draws_per_chain']==4096 and raw['warmup_per_chain']==1024
            for c in range(4):
                for r in range(16):
                    record=raw['audit'][c]['replicas'][r]
                    assert int(record['initial_rng_seed'])==role(roots[index],c,32+r)
                    assert int(record['sampling_rng_seed'])==role(roots[index],c,r)
            with (OUT/f'run-{index}.validation.stdout').open('xb') as stdout,(OUT/f'run-{index}.validation.stderr').open('xb') as stderr:
                subprocess.run([str(validator),str(OUT/f'run-{index}.stdout')],stdout=stdout,stderr=stderr,timeout=60,check=True)
            status='validated_complete_trace'
    except subprocess.TimeoutExpired:status='timeout_no_retry'
    except (ValueError,KeyError,AssertionError,subprocess.CalledProcessError) as error:status='invalid_trace_or_target';write(OUT/f'run-{index}.error.json',dict(error=str(error)))
    outcome=dict(index=index,status=status,exit_code=code,seconds=time.monotonic()-started,raw_sha256=sha(OUT/f'run-{index}.stdout'))
    write(OUT/f'run-{index}.outcome.json',outcome);print(json.dumps(outcome),flush=True);return outcome,raw
with concurrent.futures.ThreadPoolExecutor(max_workers=2) as executor:results=list(executor.map(run,range(2)))
completed=all(o['status']=='validated_complete_trace' for o,_ in results);comparisons=[]
if completed:
    a,b=[raw for _,raw in results]
    for i,name in enumerate(source['state_names']):
        left=.5*(a['cdf_left_at_truth'][i]+b['cdf_left_at_truth'][i]);right=.5*(a['cdf_at_truth'][i]+b['cdf_at_truth'][i])
        p=pool['pooled']['axes'][i];assert p['axis']==candidate['axes'][i]['axis']==name
        metrics=[raw[field][i]['batch_mean_mc_se_diagnostic'] for raw in (a,b) for field in ('cdf_left_diagnostics','cdf_diagnostics')]
        finite=[v for v in metrics if isinstance(v,(int,float)) and math.isfinite(v)]
        comparisons.append(dict(axis=name,new_MCMC_cdf_left=left,new_MCMC_cdf_right=right,
            MCMC_run_CDF_difference=max(abs(a[k][i]-b[k][i]) for k in ('cdf_at_truth','cdf_left_at_truth')),
            MCMC_CDF_reported_MCSE_max=max(finite) if len(finite)==4 else None,
            pool_CDF_difference=max(abs(left-p['cdf_left']),abs(right-p['cdf_right'])),
            old_reference_CDF_difference=max(abs(left-source['cdf_left_at_truth'][i]),abs(right-source['cdf_at_truth'][i])),
            indexed_candidate_CDF_difference=max(abs(left-candidate['axes'][i]['candidate_cdf_left_at_truth']),abs(right-candidate['axes'][i]['candidate_cdf_at_truth']))))
assert sha(binary)==manifest['binary_sha256'] and sha(validator)==manifest['validator_sha256']
assert sha(SOURCE)==manifest['source_sha256'] and sha(POOL)==manifest['evidence_pool_report_sha256'] and sha(CANDIDATE)==manifest['candidate_sha256']
write(OUT/'report.json',dict(schema_version=1,case=manifest['case'],completed=completed,outcomes=[o for o,_ in results],comparisons=comparisons,
    reference_qualified=False,confidence_qualified=False,control_qualified=False,held_out_opened=False,old_gate_decisions_modified=False,
    interpretation='Two independently seeded MCMC calculations cross-check the evidence pool; agreement does not establish global convergence or long-history qualification'))


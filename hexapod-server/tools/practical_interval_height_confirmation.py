"""One prospectively frozen height-only confirmation; no estimator changes.

Reuses the original generator and complete per-trial scorer, not its three-regime
sampling or aggregation. Only height coverage in heavier range noise is scored
for new component evidence. Old results and control authority remain unchanged.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess

import practical_interval_qualification as q

SCOPE = 'docs/testing-baselines/gates/practical-interval-height-confirmation-v1.json'
SCOPE_SHA = 'c3d43e1ba6d6677079db7501edc114a3b7c111a3e15b2af72417adb6da95ffb5'
CANDIDATE_SHA = '39b6beb84fea532a03c11a9814f52fbda556875c682e616a8d922580fc0744bc'
ORIGINAL_MANIFEST = 'd14d867a9b2f31b1c6d7cd3814267239d6a17f41efd5cc7e3a60c54f846c2110'
SOURCES = q.SOURCES + (SCOPE, 'hexapod-server/tools/practical_interval_height_confirmation.py',
                      'hexapod-server/tests/test_practical_interval_height_confirmation.py')


def specifications(launch):
    if not isinstance(launch, str) or not re.fullmatch('[a-z0-9][a-z0-9-]{0,95}', launch):
        raise ValueError('safe launch ID required')
    specs = []
    for k in range(200):
        case = k % 20; replicate = k // 20
        variant, scenario = q.CASES[case]; stratum = (case + 7*replicate) % 20
        domain = f'interval-height-heavy-confirmation-v1/{launch}/{variant}/{scenario}/{replicate}'
        key = hashlib.sha256(domain.encode()).hexdigest()
        specs.append({'trial_key': key[:24], 'seed': int(key[:16],16) & ((1<<63)-1),
                      'scenario': scenario, 'motion_variant': variant, 'regime': 'twice_variance_range',
                      'replicate': replicate, 'time_stratum': stratum,
                      'coverage_query_us': 3000000+(2*stratum+1)*250000})
    specs.sort(key=lambda s: hashlib.sha256((launch+'/order/'+s['trial_key']).encode()).digest())
    if len({s['seed'] for s in specs}) != 200 or len({s['trial_key'] for s in specs}) != 200:
        raise ValueError('independent seed/key collision')
    return specs


def contracts():
    if q.sha(q.ROOT/SCOPE) != SCOPE_SHA or q.sha(q.ROOT/q.BASE) != q.BASE_SHA or q.sha(q.ROOT/q.SCOPE) != q.SCOPE_SHA:
        raise ValueError('prospective contract drift')


def freeze(launch, directory):
    contracts(); directory = Path(directory).resolve()
    if directory.exists() or not directory.parent.is_dir() or directory.is_relative_to(q.ROOT):
        raise ValueError('unused external artifact directory required')
    if q.sha(q.ROOT/q.CANDIDATE) != CANDIDATE_SHA:
        raise ValueError('only the unchanged original candidate may be confirmed')
    status = subprocess.check_output(['git','status','--porcelain'], cwd=q.ROOT)
    m = {'schema': 'practical-interval-height-confirmation-launch-v1', 'launch_id': launch,
         'artifact_directory': str(directory), 'scope_sha256': SCOPE_SHA, 'original_manifest_sha256': ORIGINAL_MANIFEST,
         'candidate_sha256': CANDIDATE_SHA, 'candidate_argument': q.ARGUMENT, 'host': q.host(),
         'source_sha256': {name: q.sha(q.ROOT/name) for name in SOURCES},
         'tree': {'head': subprocess.check_output(['git','rev-parse','HEAD'],cwd=q.ROOT,text=True).strip(),
                  'dirty': bool(status), 'status_sha256': hashlib.sha256(status).hexdigest()},
         'model': q.candidate_model(), 'trials': specifications(launch), **q.FLAGS}
    m['manifest_sha256'] = q.digest(m)
    return m


def validate(m, current=True):
    fields = {'schema','launch_id','artifact_directory','scope_sha256','original_manifest_sha256',
              'candidate_sha256','candidate_argument','host','source_sha256','tree','model','trials','manifest_sha256',*q.FLAGS}
    if not isinstance(m, dict) or set(m) != fields:
        raise ValueError('manifest fields')
    if m['manifest_sha256'] != q.digest({k:v for k,v in m.items() if k != 'manifest_sha256'}):
        raise ValueError('manifest checksum')
    if (m['schema'] != 'practical-interval-height-confirmation-launch-v1' or m['scope_sha256'] != SCOPE_SHA or
            m['original_manifest_sha256'] != ORIGINAL_MANIFEST or m['candidate_sha256'] != CANDIDATE_SHA):
        raise ValueError('wrong scope or changed candidate')
    if any(m[k] is not False for k in q.FLAGS):
        raise ValueError('manifest grants authority')
    if m['trials'] != specifications(m['launch_id']) or m['model'] != q.candidate_model() or m['candidate_argument'] != q.ARGUMENT:
        raise ValueError('trial/model/policy drift')
    if set(m['source_sha256']) != set(SOURCES):
        raise ValueError('incomplete source ledger')
    root = Path(m['artifact_directory'])
    if not root.is_absolute() or str(root.resolve()) != str(root) or root.is_relative_to(q.ROOT):
        raise ValueError('external artifact directory required')
    contracts()
    if current:
        if m['host'] != q.host() or q.sha(q.ROOT/q.CANDIDATE) != CANDIDATE_SHA:
            raise ValueError('build host or candidate drift')
        for name, expected in m['source_sha256'].items():
            if q.sha(q.ROOT/name) != expected:
                raise ValueError('source drift: '+name)
    return root


def aggregate(m, results):
    expected = {s['trial_key'] for s in m['trials']}
    if len(results) != 200 or len(expected) != 200 or {r['trial_key'] for r in results} != expected:
        raise ValueError('one result per frozen trajectory required')
    if any(r['regime'] != 'twice_variance_range' or any(r[k] is not False for k in q.FLAGS) for r in results):
        raise ValueError('wrong regime or authority')
    successes = sum(r['coverage_success']['height'] is True for r in results)
    # Retain companion accuracy/integrity guards, but grant no new V/T evidence.
    guards = all(all(r['accuracy_and_integrity_pass'][o] is True for o in ('height','velocity','tilt')) for r in results)
    lower = q.wilson_lower(successes, 200)
    return {'schema': 'practical-interval-height-confirmation-result-v1',
            'manifest_sha256': m['manifest_sha256'], 'scope_sha256': SCOPE_SHA,
            'scope': 'synthetic_completed_endpoint_height_marginal_under_twice_variance_range_noise_only',
            'completed_trials': 200, 'height_covered': successes, 'height_wilson_lower': lower,
            'all_trial_accuracy_integrity': guards, 'height_confirmation_pass': guards and lower >= .90,
            'failed_trial_count': sum('failure' in r for r in results),
            'original_result_unchanged': True, 'new_velocity_or_tilt_qualification': False,
            'multi_regime_joint_or_familywise_confidence_claim': False,
            'native_contact_impulse_reconstruction_qualified': False,
            'variable_lag_runtime_observer_qualified': False, **q.FLAGS}


def run(m):
    root = validate(m)
    if root.exists():
        raise ValueError('artifact directory already exists; retries forbidden')
    if shutil.disk_usage(root.parent).free < 6*1024**3:
        raise ValueError('need 6 GiB free including reserve')
    root.mkdir(); q.write(root/'frozen-manifest.json',m)
    binary = root/'frozen/candidate'; binary.parent.mkdir(); shutil.copy2(q.ROOT/q.CANDIDATE,binary)
    for name in SOURCES:
        dest = root/'frozen'/name; dest.parent.mkdir(parents=True,exist_ok=True); shutil.copy2(q.ROOT/name,dest)
    results = []
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = [pool.submit(q.execute_one,root,s,binary) for s in m['trials']]
        for job in as_completed(jobs):
            results.append(job.result())
            if len(results) % 10 == 0:
                print(q.encoded({'completed':len(results),'total':200}).decode().strip(),flush=True)
    validate(m); result = aggregate(m,results); q.write(root/'qualification-result.json',result)
    print(q.encoded(result).decode().strip(),flush=True)
    return result


def rescore(m):
    root = validate(m,current=False)
    if q.read_json(root/'frozen-manifest.json') != m or q.sha(root/'frozen/candidate') != CANDIDATE_SHA:
        raise ValueError('frozen package mismatch')
    for name, expected in m['source_sha256'].items():
        if q.sha(root/'frozen'/name) != expected:
            raise ValueError('frozen source drift')
    results = []
    for spec in m['trials']:
        directory = root/spec['trial_key']; saved = q.read_json(directory/'result.json')
        for name, expected in saved['artifact_sha256'].items():
            if q.sha(directory/name) != expected:
                raise ValueError('raw artifact drift')
        if 'failure' not in saved:
            # Reopen the raw output; never execute a candidate during scoring.
            rows = [json.loads(line) for line in (directory/'candidate.jsonl').read_text().splitlines()]
            actual = q.score_trial(spec,q.read_json(directory/'references.json'),rows)
            if actual != {k:v for k,v in saved.items() if k != 'artifact_sha256'}:
                raise ValueError('raw score differs')
        results.append(saved)
    result = aggregate(m,results)
    if result != q.read_json(root/'qualification-result.json'):
        raise ValueError('aggregate score differs')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__); sub = parser.add_subparsers(dest='mode',required=True)
    f = sub.add_parser('freeze'); f.add_argument('--launch-id',required=True)
    f.add_argument('--artifact-dir',type=Path,required=True); f.add_argument('--manifest',type=Path,required=True)
    for mode in ('run','score'):
        sub.add_parser(mode).add_argument('--manifest',type=Path,required=True)
    args = parser.parse_args()
    try:
        if args.mode == 'freeze':
            m = freeze(args.launch_id,args.artifact_dir); q.write(args.manifest,m)
            print(q.encoded({'frozen':str(args.manifest),'trials':200,'manifest_sha256':m['manifest_sha256']}).decode().strip())
        else:
            result = run(q.read_json(args.manifest)) if args.mode == 'run' else rescore(q.read_json(args.manifest))
            if args.mode == 'score': print(q.encoded(result).decode().strip())
    except (ValueError,OSError,KeyError,TypeError,subprocess.SubprocessError) as error:
        parser.exit(2,f'height confirmation rejected: {error}\n')


if __name__ == '__main__': main()

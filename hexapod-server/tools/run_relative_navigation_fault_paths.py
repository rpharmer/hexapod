#!/usr/bin/env python3
"""Offline bounded conditional fault integration; frozen budgets and no retries."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

import run_relative_navigation_holdout as H
from run_relative_navigation_shape_screen import HISTORIES, sha, write

DOMAIN = 'hexapod-fusion-conditional-fault-paths-v1:20261019'


def requests(stage='standard'):
    if stage not in ('standard', 'input-resolution', 'long-history'):
        raise ValueError('unknown declared integration stage')
    if stage=='long-history':
        return [dict(id=f'long-{h}-f{f}-p128-k8-r{r}',history=h,frame=f,points=128,paths=8,repeat=r)
                for f in (16,64) for h in HISTORIES for r in (0,1)]
    budgets = [(p,k) for p in (128,512) for k in (8,32)] if stage=='standard' else [(2048,8)]
    return [dict(id=f'{h}-f{f}-p{p}-k{k}-r{r}', history=h, frame=f, points=p, paths=k, repeat=r)
            for f in (4, 8, 16) for h in HISTORIES for p,k in budgets for r in (0, 1)]


def roles(slots, fault_rule='iid'):
    if fault_rule not in ('iid', 'shifted-net', 'all-observation'):
        raise ValueError('unknown fault integration rule')
    domain = DOMAIN if fault_rule == 'iid' else DOMAIN+':'+fault_rule
    return {f"{slot['id']}:node{node}": int.from_bytes(hashlib.sha256(
        f"{domain}:{slot['id']}:node{node}".encode('ascii')).digest()[:8], 'little')
        for slot in slots for node in range(6)}


def finite_tree(value):
    if isinstance(value, (list, tuple)):
        return all(finite_tree(x) for x in value)
    return type(value) in (int, float) and math.isfinite(value)


def classify(result, slot, source, seeds, fault_rule='iid'):
    expected = dict(case='bounded_conditional_fault_paths', steps=slot['frame'], points_per_node=slot['points'], paths_per_point=slot['paths'])
    if any(result.get(k) != v for k, v in expected.items()) or any(result.get(k) != source[k] for k in ('seed', 'profile', 'stimulus_fnv1a64')):
        return 'invalid_output'
    if result.get('fault_rule', 'iid') != fault_rule:
        return 'invalid_output'
    if any(result.get(k) is not False for k in ('confidence_qualified', 'control_qualified', 'deadline_qualified', 'resampling')):
        return 'invalid_output'
    if result.get('hypotheses_pruned') != 0 or result.get('unseen_histories_not_zero_probability') is not True:
        return 'invalid_output'
    if result.get('status') != 'completed' or result.get('computed') is not True:
        return 'numerically_unresolved'
    if len(result.get('mean', [])) != 15 or len(result.get('covariance', [])) != 15 or any(len(row) != 15 for row in result['covariance']):
        return 'invalid_output'
    if not finite_tree([result['mean'], result['covariance'], result.get('log_evidence')]):
        return 'invalid_output'
    nodes = result.get('nodes', [])
    if len(nodes) != 6 or {x.get('node') for x in nodes} != set(range(6)):
        return 'invalid_output'
    expected_paths = 0
    for node in nodes:
        n = node['node']
        if node.get('computed') is not True or node.get('stream_seed') != seeds[n]:
            return 'invalid_output'
        if node.get('valid_input_points', -1) + node.get('domain_zero_points', -1) != slot['points']:
            return 'invalid_output'
        paths = node['valid_input_points'] * slot['paths']
        per_point = result['raw_count'] if fault_rule == 'shifted-net' else slot['paths']*(result['raw_count']+(fault_rule=='all-observation'))
        if node.get('bit_draws') != node['valid_input_points']*per_point or node.get('maximum_bit_draws') != slot['points']*per_point:
            return 'invalid_output'
        if fault_rule == 'all-observation' and node.get('point_local_history_cache_hits', -1)+node.get('full_mixture_density_evaluations', -1) != paths:
            return 'invalid_output'
        expected_paths += paths
    if result.get('planned_conditional_output_states') != 6*slot['points']*slot['paths'] or result.get('actual_conditional_output_states') != expected_paths:
        return 'invalid_output'
    probes = result.get('CDF_probes', [])
    if len(probes) != 60 or not finite_tree([p.get('candidate_cdf_raw') for p in probes]):
        return 'invalid_output'
    sane = all(0 <= p['candidate_cdf_raw'] <= 1 for p in probes)
    for a in probes:
        for b in probes:
            ordered = a['value'] < b['value'] or (a['value'] == b['value'] and not a['inclusive'] and b['inclusive'])
            if a['axis'] == b['axis'] and ordered and a['candidate_cdf_raw'] > b['candidate_cdf_raw']:
                sane = False
    return 'completed' if sane and result.get('CDF_probes_valid') is True else 'probability_invalid'


def paired_errors(result, exact):
    if not exact.get('computed'):
        return dict(available=False, reason='same-net exhaustive comparator capacity refusal')
    if result['points_per_node'] != exact['points_per_node'] or result['stimulus_fnv1a64'] != exact['stimulus_fnv1a64']:
        raise ValueError('fault-only comparison must use identical input net and observations')
    keys = ('axis', 'kind', 'value', 'inclusive')
    if any(any(a[k] != b[k] for k in keys) for a, b in zip(result['CDF_probes'], exact['CDF_probes'])):
        raise ValueError('fault-only CDF queries differ')
    means = [abs(a-b)/math.sqrt(v[i]) for i, (a, b, v) in enumerate(zip(result['mean'], exact['mean'], exact['reference_covariance'])) if v[i] > 0]
    return dict(available=True, maximum_CDF_difference=max(abs(a['candidate_cdf_raw']-b['candidate_cdf_raw']) for a, b in zip(result['CDF_probes'], exact['CDF_probes'])),
                maximum_mean_difference_over_reference_SD=max(means), log_evidence_difference=result['log_evidence']-exact['log_evidence'],
                exact_net_reference_CDF_difference=exact['maximum_raw_CDF_difference'],
                fault_error_and_input_quadrature_error_not_conflated=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-dir', type=Path, required=True, help='completed frozen shape screen directory')
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--fault-rule', choices=('iid', 'shifted-net', 'all-observation'), default='iid')
    parser.add_argument('--stage', choices=('standard', 'input-resolution', 'long-history'), default='standard')
    parser.add_argument('--grid', type=Path, help='optional schema-2/130-dimensional grid for full histories')
    parser.add_argument('--long-reference-dir', type=Path, help='completed original full-64 reference directory')
    args = parser.parse_args()
    reference = args.reference_dir.resolve(strict=True)
    root = Path(__file__).resolve().parents[1]
    if args.stage=='long-history' and (args.grid is None or args.long_reference_dir is None):
        parser.error('long-history requires full grid and original long-reference directory')
    slots = requests(args.stage)
    stream_roles = roles(slots, args.fault_rule)
    historical, ledger = H.historical_inventory([Path('/var/tmp'), Path('/tmp')], 20261019)
    # Also reserve every explicitly archived role, including this new family
    # on later invocations. Merely checking different seed integers is unsafe.
    for base in (Path('/var/tmp'), Path('/tmp')):
        for path in sorted(base.glob('hexapod-*/new-roles.json')):
            prior = json.loads(path.read_text())
            for key, value in prior.items():
                historical[f'explicit:{path}:{key}'] = int(value)
    for path in sorted((root.parent/'docs/testing-baselines/hardware').glob('fusion-*.roles.json')):
        for key, value in json.loads(path.read_text()).items():
            historical[f'persistent:{path}:{key}'] = int(value)
    historical['unit-test-fault-path-bits:927401'] = 927401
    audit = H.audit_new_against_history(stream_roles, historical)  # BEFORE any scientific draws.
    output = args.output_dir.resolve()
    output.mkdir(parents=False, exist_ok=False)
    binary, grid = output/'fault-path-binary', output/'grid.json'
    shutil.copy2(args.binary.resolve(strict=True), binary)
    shutil.copy2(args.grid.resolve(strict=True) if args.grid else reference/'grid.json', grid)
    hashes = {}
    sources = [Path(__file__).resolve(), root/'tests/test_relative_navigation_fault_paths.cpp', root/'tests/test_relative_navigation_fault_paths.py',
               root/'tools/run_relative_navigation_holdout.py', root/'tools/run_relative_navigation_temperature_bridge.py', root/'tools/run_relative_navigation_shape_screen.py',
               root/'tools/run_relative_navigation_coverage_pilot.py', root/'tools/run_relative_navigation_tail_pilot.py',root/'tools/make_relative_navigation_sobol_grid.py',
               root/'tests/support/relative_navigation_exposure.cpp', root/'tests/support/relative_navigation_filter.cpp', root/'src/kinematics/types.cpp',
               *sorted((root/'tests/support').glob('relative_navigation_*.hpp'))]
    for path in sources:
        name = path.relative_to(root); hashes[str(name)] = sha(path)
        target = output/'source'/name; target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(path, target)
    refs = {}
    for h in HISTORIES:
        for frame in sorted({s['frame'] for s in slots}):
            name = f'{h}-f{frame}'
            path = args.long_reference_dir.resolve(strict=True)/(h+'.json') if frame==64 else reference/(name+'.source.json')
            refs[name] = dict(path=str(path), sha256=sha(path)); shutil.copy2(path, output/(name+'.source.json'))
    manifest = dict(schema_version=1, campaign_domain=DOMAIN, fault_rule=args.fault_rule, stage=args.stage, denominator=len(slots), requests=slots,
                    random_role_audit=audit, source_hashes=hashes, reference_sources=refs,
                    reference_manifest_sha256=sha(reference/'manifest.json'), binary_sha256=sha(binary), grid_sha256=sha(grid),
                    new_truth_histories=0, jobs=1, retries=0, timeout_seconds=120,
                    maximum_conditional_output_states=300000,
                    maximum_bit_draws_per_stream=max(s['points']*(s['frame'] if args.fault_rule=='shifted-net' else s['paths']*(s['frame']+(args.fault_rule=='all-observation'))) for s in slots),
                    short_prefixes_run_before_frame16=True, probability_sanity_not_accuracy_gate=True,
                    fixed_input_net_not_randomized=True, two_fault_repeats_not_a_tail_error_certificate=True,
                    confidence_qualified=False, control_qualified=False)
    write(output/'manifest.json', manifest); write(output/'new-roles.json', stream_roles)
    write(output/'historical-roles.json', historical); write(output/'historical-ledger.json', ledger)
    outcomes = []
    for slot in slots:
        seeds = [stream_roles[f"{slot['id']}:node{n}"] for n in range(6)]
        stream_file = output/(slot['id']+'.streams.json')
        write(stream_file, dict(schema_version=1, node_seeds=seeds, campaign_domain=DOMAIN))
        outcome = dict(**slot, status='not_started')
        last_frame=max(s['frame'] for s in slots)
        if slot['frame'] == last_frame and any(x['status'] != 'completed' for x in outcomes if x['frame'] < last_frame):
            outcome.update(status='blocked_by_short_prefix_numerical_failure')
        else:
            command = [str(binary), '--source', str(output/f"{slot['history']}-f{slot['frame']}.source.json"), '--grid', str(grid),
                       '--points', str(slot['points']), '--paths', str(slot['paths']), '--streams', str(stream_file), '--fault-rule', args.fault_rule]
            outcome['command'] = command; start = time.monotonic()
            try:
                with (output/(slot['id']+'.stdout')).open('xb') as out, (output/(slot['id']+'.stderr')).open('xb') as err:
                    process = subprocess.run(command, stdout=out, stderr=err, timeout=120, check=False)
                outcome.update(returncode=process.returncode, status='process_failed')
                if process.returncode == 0:
                    result = json.loads((output/(slot['id']+'.stdout')).read_text())
                    write(output/(slot['id']+'.json'), result)
                    source = json.loads((output/f"{slot['history']}-f{slot['frame']}.source.json").read_text())
                    outcome['status'] = classify(result, slot, source, seeds, args.fault_rule)
                    if outcome['status'] == 'completed':
                        outcome.update(maximum_CDF_difference=result['maximum_raw_CDF_difference'],
                                       maximum_mean_reference_SD=result['maximum_mean_difference_over_reference_SD'], kernel_seconds=result['integration_seconds'])
                        exact_path = reference/f"{slot['history']}-f{slot['frame']}-sobol{slot['points']}.json"
                        if exact_path.is_file():outcome['fault_only_error_vs_same_net'] = paired_errors(result,json.loads(exact_path.read_text()))
                        elif slot['frame']==64:outcome['fault_only_error_vs_same_net'] = dict(available=False,reason='full-history exhaustive comparator unavailable')
                        else:raise ValueError('missing declared short-prefix exhaustive comparator')
            except subprocess.TimeoutExpired:
                outcome['status'] = 'timeout'
            except (ValueError, OSError, KeyError, TypeError) as error:
                outcome.update(status='invalid_output', error=str(error))
            outcome['wall_seconds'] = time.monotonic()-start
        outcomes.append(outcome); write(output/(slot['id']+'.outcome.json'), outcome)
        print(json.dumps({k: outcome[k] for k in ('id', 'status', 'maximum_CDF_difference') if k in outcome}), flush=True)
    summary = dict(schema_version=1, denominator=len(slots), completed=sum(x['status']=='completed' for x in outcomes), requests=outcomes,
                   sources_unchanged=all(sha(root/name)==value for name, value in hashes.items()),
                   binary_unchanged=sha(binary)==manifest['binary_sha256'], grid_unchanged=sha(grid)==manifest['grid_sha256'], qualification_inferred=False)
    write(output/'outcomes.json', summary)
    return 0 if summary['completed']==len(slots) and summary['sources_unchanged'] and summary['binary_unchanged'] and summary['grid_unchanged'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Frozen software-only original-coordinate quadrature comparison."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import time

HISTORIES = ('h0-drift', 'h1-drift', 'h2-missing', 'h3-missing')
RULES = ('spherical', 'sparse1', 'sparse2', 'sobol128', 'sobol512', 'sobol2048')


def requests():
    plan = [{'id': f'{h}-f{f}-{r}', 'history': h, 'frame': f, 'rule': r}
            for h in HISTORIES for f in (4, 8, 16) for r in RULES]
    canary = next(x for x in plan if x['id'] == 'h2-missing-f4-sparse2')
    return [canary] + [x for x in plan if x is not canary]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')


def classify(result, slot):
    if result.get('case') != 'bounded_original_innovation_shape_candidate' or result.get('steps') != slot['frame'] or result.get('rule') != slot['rule']:
        return 'invalid_output'
    if result.get('status') == 'capacity_refused':
        justified = result.get('raw_count', 0) > 8 or result.get('planned_conditional_output_states', 0) > 300000
        return 'capacity_refused' if result.get('computed') is False and justified else 'invalid_output'
    if not result.get('computed'):
        return 'numerically_unresolved'
    m = result['raw_count']
    groups = result.get('branches', [])
    if len(groups) != 6*(1 << m) or {(x['node'], x['original_raw_fault_mask']) for x in groups} != {(n, mask) for n in range(6) for mask in range(1 << m)}:
        return 'invalid_output'
    if not all(x.get('computed') for x in groups) or len(result.get('CDF_probes', [])) != 60:
        return 'invalid_output'
    if len(result.get('mean', [])) != 15 or len(result.get('covariance', [])) != 15:
        return 'invalid_output'
    numbers = [result.get('log_evidence'), *result['mean']]
    for row in result['covariance']:
        if len(row) != 15:
            return 'invalid_output'
        numbers.extend(row)
    if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in numbers):
        return 'invalid_output'
    # Numerical completion does NOT qualify the CDF, covariance or runtime.
    return 'completed'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference-dir', type=Path, required=True)
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--grid', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    output = args.output_dir.resolve()
    output.mkdir(parents=False, exist_ok=False)
    slots = requests()
    binary, grid = output / 'shape-binary', output / 'grid.json'
    shutil.copy2(args.binary.resolve(), binary)
    shutil.copy2(args.grid.resolve(), grid)
    sources = [Path(__file__).resolve(), root / 'tools/make_relative_navigation_sobol_grid.py', root / 'tests/test_relative_navigation_shape_candidate.cpp',
               root / 'tests/support/relative_navigation_exposure.cpp', root / 'tests/support/relative_navigation_filter.cpp', root / 'src/kinematics/types.cpp',
               *sorted((root / 'tests/support').glob('relative_navigation_*.hpp'))]
    hashes = {}
    for p in sources:
        relative = p.relative_to(root)
        hashes[str(relative)] = sha(p)
        target = output / 'source' / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(p, target)
    references = {}
    for h in HISTORIES:
        for frame in (4, 8, 16):
            source = args.reference_dir.resolve() / f'{h}-f{frame}.json'
            key = f'{h}-f{frame}'
            raw = json.loads(source.read_text())
            if raw['steps'] != frame or raw['profile'] != ('missing' if 'missing' in h else 'drift'):
                raise ValueError('wrong original reference prefix')
            shutil.copy2(source, output / (key + '.source.json'))
            references[key] = {'path': str(source), 'sha256': sha(source)}
    manifest = {'schema_version': 1, 'date': '2026-10-19', 'requests': slots, 'denominator': 72,
                'canary': slots[0]['id'], 'canary_is_equation_completion_not_accuracy_gate': True,
                'reference_sources': references, 'binary_sha256': sha(binary), 'grid_sha256': sha(grid),
                'source_hashes': hashes, 'timeout_seconds': 120, 'jobs': 1, 'retries': 0,
                'maximum_raw_labels': 8, 'maximum_conditional_output_states': 300000,
                'new_truth_histories': 0, 'new_random_streams': 0, 'fixed_net_is_not_randomized_replication': True,
                'CDF_invalid_requests_remain_recorded': True, 'confidence_qualified': False, 'control_qualified': False}
    write(output / 'manifest.json', manifest)
    outcomes = []
    for slot in slots:
        outcome = {**slot, 'status': 'not_started'}
        if outcomes and outcomes[0]['status'] != 'completed':
            outcome['status'] = 'blocked_by_canary'
        else:
            command = [str(binary), '--source', str(output / f'{slot["history"]}-f{slot["frame"]}.source.json'), '--rule', slot['rule'], '--grid', str(grid)]
            outcome['command'] = command
            start = time.monotonic()
            try:
                with (output / (slot['id'] + '.stdout')).open('xb') as out, (output / (slot['id'] + '.stderr')).open('xb') as err:
                    process = subprocess.run(command, stdout=out, stderr=err, timeout=120, check=False)
                outcome['returncode'] = process.returncode
                outcome['status'] = 'process_failed'
                if process.returncode == 0:
                    result = json.loads((output / (slot['id'] + '.stdout')).read_text())
                    write(output / (slot['id'] + '.json'), result)
                    outcome['status'] = classify(result, slot)
                    outcome['CDF_probes_valid'] = result.get('CDF_probes_valid', False)
            except subprocess.TimeoutExpired:
                outcome['status'] = 'timeout'
            except (OSError, ValueError, KeyError, TypeError) as error:
                outcome['status'] = 'invalid_output'
                outcome['error'] = str(error)
            outcome['wall_seconds'] = time.monotonic()-start
        write(output / (slot['id'] + '.outcome.json'), outcome)
        outcomes.append(outcome)
        print(json.dumps({'id': slot['id'], 'status': outcome['status'], 'CDF_probes_valid': outcome.get('CDF_probes_valid')}), flush=True)
    summary = {'schema_version': 1, 'denominator': 72, 'requests': outcomes,
               'completed': sum(x['status'] == 'completed' for x in outcomes),
               'capacity_refused': sum(x['status'] == 'capacity_refused' for x in outcomes),
               'CDF_probe_valid_completions': sum(x['status'] == 'completed' and x.get('CDF_probes_valid') for x in outcomes),
               'mathematical_sources_unchanged': all(sha(root / p) == h for p, h in hashes.items()),
               'binary_unchanged': sha(binary) == manifest['binary_sha256'], 'grid_unchanged': sha(grid) == manifest['grid_sha256'],
               'qualification_inferred': False}
    write(output / 'outcomes.json', summary)
    return 0 if summary['completed'] + summary['capacity_refused'] == 72 and summary['mathematical_sources_unchanged'] and summary['binary_unchanged'] and summary['grid_unchanged'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

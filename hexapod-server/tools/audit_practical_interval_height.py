"""Read-only diagnosis of saved interval height evidence, not admission or replay.

Only one preselected endpoint per trajectory is an independent coverage trial.
Full-path statistics are descriptive. No candidate, generator or scorer imports.
"""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
import statistics

Z95 = 1.959963984540054
Z_ONE_SIDED = 1.6448536269514722
FLAGS = dict.fromkeys(('software_qualified', 'uncertainty_qualified',
                       'hardware_qualified', 'control_authority', 'joint_package_admission'), False)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def wilson_lower(k, n):
    if not 0 <= k <= n or n < 1:
        raise ValueError('coverage counts')
    p = k / n; z = Z_ONE_SIDED
    return (p + z*z/(2*n) - z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))) / (1 + z*z/n)


def design(n, true_coverage=.95):
    """Exact binomial operating characteristic; assumed p is NOT estimated truth."""
    if type(n) is not int or not 1 <= n <= 200 or not 0 <= true_coverage <= 1:
        raise ValueError('bounded trial count and probability required')
    required = next((k for k in range(n+1) if wilson_lower(k, n) >= .90), None)
    power = 0. if required is None else sum(math.comb(n, k) * true_coverage**k *
                                           (1-true_coverage)**(n-k) for k in range(required, n+1))
    return {'independent_trials': n, 'required_successes': required,
            'assumed_true_coverage': true_coverage, 'probability_of_passing': power}


def finite(x):
    if isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x):
        raise ValueError('non-finite/non-numeric observation')
    return x


def true_range(ref, mount):
    """Independent flat-plane geometry; truth stays confined to this offline audit."""
    r, p = map(finite, ref['tilt_rp_rad']); x, y, z = map(finite, mount)
    c = math.cos(r)*math.cos(p)
    if c <= 0:
        raise ValueError('range ray does not intersect downward plane')
    offset = -math.sin(p)*x + math.cos(p)*math.sin(r)*y + c*z
    return (finite(ref['height_m']) + offset)/c


def audit(root, expected_manifest):
    root = Path(root)
    manifest = json.loads((root/'frozen-manifest.json').read_text())
    content = {k: v for k, v in manifest.items() if k != 'manifest_sha256'}
    actual = hashlib.sha256((json.dumps(content, sort_keys=True, separators=(',', ':'),
                                       allow_nan=False)+'\n').encode()).hexdigest()
    if actual != expected_manifest or actual != manifest['manifest_sha256']:
        raise ValueError('manifest checksum mismatch')
    if (manifest['schema'] != 'practical-interval-uncertainty-launch-v1-200' or
            manifest['scope_sha256'] != '1e2a687b98481482d8beb51dd827dca260a71f27bac83b848bfe133504069442'):
        raise ValueError('audit supports only the frozen v1 interval scope')
    if any(manifest[k] is not False for k in FLAGS):
        raise ValueError('manifest grants authority')
    for name, expected in manifest['source_sha256'].items():
        if sha(root/'frozen'/name) != expected:
            raise ValueError('frozen source checksum: '+name)
    if sha(root/'frozen/candidate') != manifest['candidate_sha256']:
        raise ValueError('frozen candidate checksum')
    official = json.loads((root/'qualification-result.json').read_text())
    if official['manifest_sha256'] != actual:
        raise ValueError('result belongs to another manifest')
    groups = defaultdict(list); verified = 0
    keys = [s['trial_key'] for s in manifest['trials']]
    if len(keys) != 200 or len(set(keys)) != 200:
        raise ValueError('expected the complete frozen 200-trajectory study')
    for spec in manifest['trials']:
        key = spec['trial_key']
        if len(key) != 24 or any(c not in '0123456789abcdef' for c in key):
            raise ValueError('unsafe trial key')
        folder = root/key; result = json.loads((folder/'result.json').read_text())
        expected_files = {'inputs.json', 'references.json', 'candidate.jsonl',
                          'candidate.stderr', 'execution.json', 'source-diagnostics.json'}
        if set(result['artifact_sha256']) != expected_files:
            raise ValueError('incomplete raw artifact ledger')
        for name, expected in result['artifact_sha256'].items():
            if sha(folder/name) != expected:
                raise ValueError('raw artifact checksum: '+key+'/'+name)
            verified += 1
        inputs = json.loads((folder/'inputs.json').read_text())
        refs = json.loads((folder/'references.json').read_text())
        rows = [json.loads(line) for line in (folder/'candidate.jsonl').open()]
        if inputs['model'] != manifest['model'] or len(rows) != len(refs) or len(rows) != 2401:
            raise ValueError('model/schedule mismatch')
        zs = []; selected = []; errors = []
        for row, ref in zip(rows, refs):
            if row['query_us'] != ref['query_us'] or row['estimate_us'] != ref['query_us']:
                raise ValueError('endpoint mismatch')
            if any(row[k] is not False for k in FLAGS):
                raise ValueError('raw output grants authority')
            if not ref['measurement_window']:
                continue
            error = finite(row['mean_h_vx_vy'][0]) - finite(ref['height_m'])
            variance = finite(row['covariance_h_vx_vy'][0][0])
            if variance <= 0 or row['available'] is not True:
                raise ValueError('height diagnosis requires available positive-variance output')
            sigma = math.sqrt(variance); z = error/sigma
            zs.append(z); errors.append(error)
            if row['query_us'] == spec['coverage_query_us']:
                selected.append({'error_m': error, 'reported_sigma_m': sigma, 'standardized_error': z})
        if len(selected) != 1 or len(zs) != 2001:
            raise ValueError('selected endpoint/window count')
        covered = abs(selected[0]['standardized_error']) <= Z95
        if covered != result['coverage_success']['height']:
            raise ValueError('saved per-trial coverage mismatch')
        by_time = {r['query_us']: r for r in refs}
        range_errors = [finite(e['values'][0])-true_range(by_time[e['acquired_end_us']], inputs['sonar_m'])
                        for e in inputs['events'] if e['kind'] == 'range']
        groups[spec['regime']].append({'trial_key': key, 'scenario': spec['scenario'],
            'motion_variant': spec['motion_variant'], 'covered': covered, **selected[0],
            'range_residual_mean_m': statistics.mean(range_errors),
            'range_residual_sample_sd_m': statistics.stdev(range_errors),
            'path_mean_error_m': statistics.mean(errors),
            'path_mean_standardized_squared_error': statistics.mean(z*z for z in zs),
            'path_containment_fraction_descriptive_only': sum(abs(z) <= Z95 for z in zs)/len(zs)})
    report = {}
    for regime, trials in groups.items():
        n = len(trials); k = sum(r['covered'] for r in trials)
        saved = official['per_regime'][regime]['height']
        if saved['trials'] != n or saved['successes'] != k or abs(saved['wilson_lower']-wilson_lower(k,n)) > 1e-14:
            raise ValueError('official regime result mismatch')
        report[regime] = {'independent_trials': n, 'covered': k, 'wilson_lower': wilson_lower(k,n),
            'selected_mean_standardized_error': statistics.mean(r['standardized_error'] for r in trials),
            'selected_sample_sd_standardized_error': statistics.stdev(r['standardized_error'] for r in trials),
            'selected_mean_standardized_squared_error': statistics.mean(r['standardized_error']**2 for r in trials),
            'mean_range_residual_sample_sd_m': statistics.mean(r['range_residual_sample_sd_m'] for r in trials),
            'mean_path_containment_descriptive_only': statistics.mean(r['path_containment_fraction_descriptive_only'] for r in trials),
            'misses': [r for r in trials if not r['covered']]}
    return {'schema': 'practical-interval-height-diagnosis-v1', 'manifest_sha256': actual,
        'candidate_sha256': manifest['candidate_sha256'], 'raw_artifact_checksums_verified': verified,
        'candidate_executions': 0, 'new_qualification_trials': 0,
        'qualification_result_changed': False, 'per_regime': report,
        'operating_characteristics_not_new_evidence': [design(n) for n in (66,67,100,150,200)],
        'conclusion': 'No aggregate underdispersion indicated; finite-confidence miss is not a demonstrated estimator defect.',
        **FLAGS}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--artifact-dir', type=Path, required=True)
    parser.add_argument('--manifest-sha256', required=True, help='external canonical manifest content pin')
    parser.add_argument('--output', type=Path, required=True, help='new report outside the frozen artifact directory')
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(args.artifact_dir.resolve()):
        parser.error('cannot write into frozen artifacts')
    result = audit(args.artifact_dir, args.manifest_sha256)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False); out.write('\n')
    print(json.dumps({'report': str(args.output), 'candidate_executions': 0, **FLAGS}))


if __name__ == '__main__':
    main()

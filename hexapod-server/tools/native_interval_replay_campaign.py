#!/usr/bin/env python3
"""Native sensor recordings, frozen offline audit and bounded conditional qualification.

References are scorer-only. Candidate receives the existing sensor-only schema.
No certificate/default/control change is performed by this tool.
"""
import argparse
import concurrent.futures
import hashlib
import json
import math
import pathlib
import random
import subprocess
import sys

from practical_interval_qualification import covariance, mahalanobis, vector
from audit_practical_probabilistic_contract import wilson_lower

ROOT = pathlib.Path(__file__).resolve().parents[2]
PROFILE = 'world_mean_imu_endpoint_body_reconstruction_v1'
FLAGS = ('control_authority', 'uncertainty_qualified', 'software_qualified',
         'physical_qualified', 'hardware_qualified', 'joint_package_admission')


def sha(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def pairs(items):
    out = {}
    for key, value in items:
        if key in out:
            raise ValueError('duplicate JSON member')
        out[key] = value
    return out


def loads(text):
    return json.loads(text, object_pairs_hook=pairs,
                      parse_constant=lambda x: (_ for _ in ()).throw(ValueError('nonfinite JSON')))


def read(path):
    path = pathlib.Path(path)
    if path.stat().st_size > 16 * 1024 * 1024:
        raise ValueError('native file size')
    return loads(path.read_text())


def write(path, value):
    with pathlib.Path(path).open('x') as out:
        json.dump(value, out, sort_keys=True, allow_nan=False)
        out.write('\n')


def keys(value, names):
    if not isinstance(value, dict) or set(value) != set(names.split()):
        raise ValueError('unknown/missing native fields')


def capture(path):
    path = pathlib.Path(path)
    inputs, refs, meta = (read(path / f) for f in ('inputs.json', 'references.json', 'capture.json'))
    keys(inputs, 'schema profile_id frame epoch trial start_us gravity_mps2 camera_m sonar_m model events queries_us')
    if inputs['schema'] != 'practical-interval-development-v1' or inputs['profile_id'] != PROFILE or inputs['gravity_mps2'] != 9.81:
        raise ValueError('native source model/profile')
    if inputs['frame'] != 'local_gravity_aligned_initial_heading' or inputs['epoch'] != 1:
        raise ValueError('native frame/epoch')
    keys(inputs['model'], 'range_sd range_bias_sd flow_sd accel_process_density persistent_sd white')
    if meta['schema'] != 'native-acquisition-capture-v1' or meta['native_packets'] != 2401 or meta['clock_domain'] != 7 or meta['dt_us'] != 5000:
        raise ValueError('native capture identity/cadence')
    if not meta['native_generation'] or len(meta['native_boot']) != 16 or not any(meta['native_boot']):
        raise ValueError('native generation/boot')
    if any(meta[k] is not v for k, v in {'corrections_enabled': False, 'actual_flow_exposures': True,
                                       'sensor_inputs_ideal': True, 'accuracy_screen_pass': True,
                                       'control_authority': False}.items()) or meta['source_losses']:
        raise ValueError('invalid source capture')
    start = inputs['start_us']
    if type(start) is not int or start <= 0 or inputs['queries_us'] != [start + k * 5000 for k in range(2401)]:
        raise ValueError('native query schedule')
    seen, counts, last_delivery = set(), dict(imu=0, range=0, flow=0), 0
    for e in inputs['events']:
        keys(e, 'kind sequence epoch acquired_start_us acquired_end_us delivered_us values')
        kind = e['kind']
        if kind not in counts or e['epoch'] != 1:
            raise ValueError('native event kind/epoch')
        for name in ('sequence', 'acquired_start_us', 'acquired_end_us', 'delivered_us'):
            if type(e[name]) is not int or e[name] < 0:
                raise ValueError('native event integer')
        begin, end, delivered = (e[k] for k in ('acquired_start_us', 'acquired_end_us', 'delivered_us'))
        period = {'imu': 5000, 'range': 100000, 'flow': 20000}[kind]
        seed = kind == 'imu' and begin == end == start
        width = 0 if kind == 'range' or seed else period
        if end < start or (end-start) % period or end-begin != width or not end <= delivered <= end+20000 or delivered < last_delivery:
            raise ValueError('native acquisition/operator/delivery')
        if e['sequence'] != (end-start)//period + (kind != 'flow') or (kind == 'flow' and end < start+20000):
            raise ValueError('native sequence')
        identity = kind, e['sequence']
        if identity in seen:
            raise ValueError('duplicate native acquisition')
        seen.add(identity)
        vector(e['values'], {'imu': 9, 'range': 1, 'flow': 2}[kind])
        counts[kind] += 1
        last_delivery = delivered
    if counts != dict(imu=2401, range=121, flow=600):
        raise ValueError('missing native acquisition')
    keys(refs, 'schema rows')
    if refs['schema'] != 'native-acquisition-references-v1' or len(refs['rows']) != 2401:
        raise ValueError('native scoring reference schema')
    for k, row in enumerate(refs['rows']):
        keys(row, 'query_us height_m position_xy_m vertical_velocity_mps velocity_mps tilt_rp_rad scoring_window')
        if row['query_us'] != start+k*5000 or row['scoring_window'] is not (k >= 400):
            raise ValueError('native reference schedule')
        vector([row['height_m'], row['vertical_velocity_mps']], 2)
        for name in ('position_xy_m', 'velocity_mps', 'tilt_rp_rad'):
            vector(row[name], 2)
    return inputs, refs['rows'], meta


def candidate(binary, inputs, output):
    result = subprocess.run([str(binary), str(inputs), '--completed-endpoint-qualification'],
                            capture_output=True, text=True, timeout=60)
    pathlib.Path(output).write_text(result.stdout)
    pathlib.Path(str(output)+'.stderr').write_text(result.stderr)
    if result.returncode:
        raise ValueError('candidate rejected: '+result.stderr[-400:])
    return [loads(line) for line in result.stdout.splitlines()]


def score(inputs, refs, rows, selected):
    if len(rows) != 2401:
        raise ValueError('incomplete candidate output')
    errors = {k: [] for k in ('height', 'velocity', 'tilt')}
    usable = dict.fromkeys(errors, 0)
    covered = dict.fromkeys(errors, False)
    positions, selected_count, max_age = [], 0, 0
    for r, ref in zip(rows, refs):
        q = ref['query_us']
        if r['query_us'] != q or r['epoch'] != 1 or r['trial'] != inputs['trial'] or r['profile_id'] != PROFILE:
            raise ValueError('candidate identity mismatch')
        if any(r.get(k) is not False for k in FLAGS):
            raise ValueError('candidate grants authority')
        if r['candidate_operator'] != 'completed_interval_reconstruction' or r['tilt_region_probability'] != .99:
            raise ValueError('candidate operator/region')
        if r['collection_allowance_us'] != 20000 or r['data_ready_us'] != q+20000 or r['completed_us'] != q+20000+r['compute_us'] or r['max_assimilated_end_us'] > q:
            raise ValueError('future input or delivery-policy mismatch')
        if r['pending_events'] > 64 or r['retained'] > 256 or r['last_replay_applications'] > 256:
            raise ValueError('resource bound')
        if r.get('estimate_us') != q:
            raise ValueError('missing/misdated completed state')
        mean, p = vector(r['mean_h_vx_vy'], 3), covariance(r['covariance_h_vx_vy'])
        tilt, tc = vector(r['tilt_rp_rad'], 2), r['tilt_covariance_rp']
        angle_error = [math.remainder(tilt[i]-ref['tilt_rp_rad'][i], 2*math.pi) for i in range(2)]
        vm = mahalanobis([mean[i+1]-ref['velocity_mps'][i] for i in range(2)], [p[1][1:], p[2][1:]])
        tm = mahalanobis(angle_error, tc)
        major = lambda a, b, c: .5*(a+c)+math.hypot(.5*(a-c), b)
        valid = {'height': .05 <= mean[0] <= .35 and math.hypot(*mean[1:]) <= .25 and 1.959963984540054*math.sqrt(p[0][0]) <= .04,
                 'velocity': math.sqrt(5.99146454710798*major(p[1][1], p[1][2], p[2][2])) <= .12,
                 'tilt': math.sqrt(-2*math.log(.01)*major(tc[0][0], tc[0][1], tc[1][1])) <= math.radians(5)}
        fresh = lambda name, age: 0 < r[name] <= q and r['completed_us']-r[name] <= age
        ready = r['available'] is True and r['completed_us']-q <= 50000 and fresh('last_fast_us', 50000) and fresh('last_range_us', 150000) and fresh('last_flow_us', 50000)
        if r['available'] and (not ready or not all(valid.values())):
            raise ValueError('invalid available output')
        positions.append(vector(r['position_xy_m'], 2))
        max_age = max(max_age, r['completed_us']-q)
        if not ref['scoring_window']:
            continue
        error = {'height': abs(mean[0]-ref['height_m']), 'velocity': math.hypot(*(mean[i+1]-ref['velocity_mps'][i] for i in range(2))),
                 'tilt': math.degrees(math.hypot(*angle_error))}
        for k in errors:
            errors[k].append(error[k])
            usable[k] += ready and valid[k]
        if q == selected:
            selected_count += 1
            covered = {'height': ready and valid['height'] and error['height'] <= 1.959963984540054*math.sqrt(p[0][0]),
                       'velocity': ready and valid['velocity'] and vm <= 5.99146454710798,
                       'tilt': ready and valid['tilt'] and tm <= -2*math.log(.01)}
    path = [0.]
    for a, b in zip(refs, refs[1:]):
        path.append(path[-1]+math.dist(a['position_xy_m'], b['position_xy_m']))
    displacement_error = []
    displacement = True
    for k in range(401):
        e = math.hypot(*[(positions[k+2000][j]-positions[k][j])-(refs[k+2000]['position_xy_m'][j]-refs[k]['position_xy_m'][j]) for j in range(2)])
        displacement_error.append(e)
        displacement &= e <= .05+.1*(path[k+2000]-path[k])
    metrics, passed = {}, {}
    for k, values in errors.items():
        rms = math.sqrt(sum(v*v for v in values)/len(values))
        p95 = sorted(values)[math.ceil(.95*len(values))-1]
        metrics[k] = {'rmse': rms, 'p95': p95, 'availability': usable[k]/2001}
        lo, hi = {'height': (.01, .02), 'velocity': (.03, .06), 'tilt': (math.inf, 2.)}[k]
        passed[k] = selected_count == 1 and displacement and len(values) == 2001 and usable[k]/2001 >= .95 and rms <= lo and p95 <= hi
    return {'metrics': metrics, 'accuracy_integrity': passed, 'coverage': covered, 'peak_age_us': max_age,
            'displacement_pass': displacement, 'worst_10s_displacement_error_m': max(displacement_error)}


def audit(bundle, binary, out):
    inputs, refs, meta = capture(bundle)
    out.mkdir()
    rows = candidate(binary, bundle/'inputs.json', out/'candidate.jsonl')
    by_query = {r['query_us']: r for r in rows}
    runtime = read(bundle/'runtime-observations.json')
    for r in runtime:
        expected = by_query[r['query_us']]
        for actual, target in ((r['mean'], expected['mean_h_vx_vy']),
                               (r['covariance'], sum(expected['covariance_h_vx_vy'], [])),
                               (r['tilt_rp'], expected['tilt_rp_rad']),
                               (r['tilt_covariance'], sum(expected['tilt_covariance_rp'], []))):
            if actual != target:
                raise ValueError('runtime/frozen replay numerical difference')
    if len(runtime) < 1901:
        raise ValueError('insufficient runtime observations')
    moments, scoring_moments = [], []
    for a, b in zip(refs, refs[1:]):
        error = b['height_m']-a['height_m']-.0025*(a['vertical_velocity_mps']+b['vertical_velocity_mps'])
        moments.append(error)
        if b['scoring_window']:
            scoring_moments.append(error)
    result = {'schema_version': 1, 'case': meta['case'], 'runtime_exact_endpoints': len(runtime),
              'height_first_moment_peak_m': max(map(abs, moments)),
              'height_first_moment_rms_m': math.sqrt(sum(x*x for x in moments)/len(moments)),
              'scoring_height_first_moment_peak_m': max(map(abs, scoring_moments)),
              'scoring_height_first_moment_rms_m': math.sqrt(sum(x*x for x in scoring_moments)/len(scoring_moments)),
              'process_height_sigma_per_5ms_m': inputs['model']['accel_process_density']*math.sqrt(.005**3/3),
              'moment_statistic_is_error_bound': False,
              'score': score(inputs, refs, rows, inputs['start_us']+7000000),
              'input_sha256': sha(bundle/'inputs.json'), 'reference_sha256': sha(bundle/'references.json'),
              'control_authority': False, 'uncertainty_qualified': False}
    write(out/'audit.json', result)
    return result


def freeze(bundles, binary, noise, out):
    out.mkdir()
    paths = []
    for bundle in bundles:
        inputs, _, meta = capture(bundle)
        paths.append({'case': meta['case'], 'path': str(bundle.resolve()),
                      'files': {name: sha(bundle/name) for name in ('inputs.json', 'references.json', 'capture.json', 'runtime-observations.json')},
                      'start_us': inputs['start_us']})
    if sorted(p['case'] for p in paths) != ['transitions', 'turn', 'wave']:
        raise ValueError('three distinct native paths required')
    manifest = {'schema_version': 1, 'scope': 'conditional_native_combined_noise_three_fixed_paths_marginal_components_only',
                'count': 200, 'noise_regime': 'combined', 'jobs': 2,
                'note': 'No independent claims per path or other noise regime; no physical, joint-package or control admission.',
                'gates': {'height_rmse_m': .01, 'height_p95_m': .02, 'velocity_rmse_mps': .03, 'velocity_p95_mps': .06,
                          'tilt_p95_deg': 2., 'availability': .95, 'wilson_lower': .9,
                          'one_sided_probability': .95, 'height_velocity_region_probability': .95, 'tilt_region_probability': .99,
                          'displacement_window_us': 10000000, 'displacement_m': .05, 'displacement_path_fraction': .1},
                'captures': paths, 'binary': str(binary.resolve()), 'binary_sha256': sha(binary),
                'noise_binary': str(noise.resolve()), 'noise_binary_sha256': sha(noise),
                'runner_sha256': sha(__file__), 'trials': []}
    # Independently randomized context/time selection, frozen before candidate
    # execution. One selected endpoint per noise trajectory, not 2001 trials.
    contexts = random.Random('native-recorded-combined-contexts-20261105-v1')
    for k in range(200):
        which, stratum = contexts.randrange(3), contexts.randrange(20)
        base = paths[which]
        manifest['trials'].append({'index': k, 'capture': which, 'seed': 202611050001+k,
                                   'coverage_query_us': base['start_us']+2000000+(2*stratum+1)*250000})
    write(out/'manifest.json', manifest)
    return {'manifest': str(out/'manifest.json'), 'sha256': sha(out/'manifest.json'), 'trials': 200}


def run(root, checksum):
    path = root/'manifest.json'
    if sha(path) != checksum:
        raise ValueError('manifest checksum')
    m = read(path)
    if m['count'] != 200 or len(m['trials']) != 200 or m['runner_sha256'] != sha(__file__):
        raise ValueError('campaign size/runner mismatch')
    for name in ('binary', 'noise_binary'):
        if sha(m[name]) != m[name+'_sha256']:
            raise ValueError('frozen binary changed')
    for item in m['captures']:
        for name, digest in item['files'].items():
            if sha(pathlib.Path(item['path'])/name) != digest:
                raise ValueError('frozen recording changed')
    write(root/'started.json', {'manifest_sha256': checksum})  # exclusive; never retry a failed trial/campaign

    def one(spec):
        directory = root/f"trial-{spec['index']:03d}"
        directory.mkdir()
        bundle = pathlib.Path(m['captures'][spec['capture']]['path'])
        try:
            generated = subprocess.run([m['noise_binary'], str(bundle/'inputs.json'), m['noise_regime'], str(spec['seed'])],
                                       capture_output=True, text=True, timeout=20)
            (directory/'generator.stderr').write_text(generated.stderr)
            if generated.returncode:
                raise ValueError('noise generator rejected')
            inputs = loads(generated.stdout)
            write(directory/'inputs.json', inputs)
            rows = candidate(m['binary'], directory/'inputs.json', directory/'candidate.jsonl')
            result = score(inputs, read(bundle/'references.json')['rows'], rows, spec['coverage_query_us'])
        except Exception as error:
            result = {'failure': str(error), 'accuracy_integrity': dict.fromkeys(('height', 'velocity', 'tilt'), False),
                      'coverage': dict.fromkeys(('height', 'velocity', 'tilt'), False)}
        result.update(spec)
        write(directory/'score.json', result)
        return result

    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        for result in pool.map(one, m['trials']):
            results.append(result)
            if len(results) % 20 == 0:
                print(f"completed {len(results)}/200", file=sys.stderr, flush=True)
    components = {}
    for name in ('height', 'velocity', 'tilt'):
        k = sum(r['coverage'][name] for r in results)
        accuracy = all(r['accuracy_integrity'][name] for r in results)
        lower = wilson_lower(k, 200)
        components[name] = {'successes': k, 'independent_noise_trials': 200, 'wilson_lower': lower,
                            'all_accuracy_integrity_pass': accuracy, 'pass': accuracy and lower >= .9}
    summary = {'schema_version': 1, 'scope': m['scope'], 'manifest_sha256': checksum, 'components': components,
               'failed_trials': sum('failure' in r for r in results),
               'all_components_pass': all(r['pass'] for r in components.values()),
               'control_authority': False, 'global_software_qualified': False, 'physical_qualified': False}
    write(root/'result.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    a = sub.add_parser('audit');a.add_argument('--capture', type=pathlib.Path, required=True)
    a.add_argument('--candidate', type=pathlib.Path, required=True);a.add_argument('--out', type=pathlib.Path, required=True)
    f = sub.add_parser('freeze');f.add_argument('--captures', type=pathlib.Path, nargs=3, required=True)
    f.add_argument('--candidate', type=pathlib.Path, required=True);f.add_argument('--noise-generator', type=pathlib.Path, required=True)
    f.add_argument('--out', type=pathlib.Path, required=True)
    r = sub.add_parser('run');r.add_argument('--campaign', type=pathlib.Path, required=True);r.add_argument('--sha256', required=True)
    args = parser.parse_args()
    if args.command == 'audit':result = audit(args.capture, args.candidate, args.out)
    elif args.command == 'freeze':result = freeze(args.captures, args.candidate, args.noise_generator, args.out)
    else:result = run(args.campaign, args.sha256)
    print(json.dumps(result, sort_keys=True, allow_nan=False))


if __name__ == '__main__':
    try:main()
    except Exception as error:
        print('native replay rejected: '+str(error), file=sys.stderr)
        raise SystemExit(2)

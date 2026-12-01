#!/usr/bin/env python3
"""Frozen, bounded closed-loop simulation evidence; never grants control authority.

Development uses 24 declared case/seed pairs. Qualification is one prospective
200-total run, not 200 per case or a retry-until-pass procedure. Scoring truth is
read only from the harness result, never supplied to an estimator or controller.
"""
import argparse
import hashlib
import json
import math
import os
import pathlib
import random
import statistics
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[2]
CASES = ('turn', 'turn_reverse', 'wave', 'curve', 'transitions', 'transitions_yaw_reverse')
ENV = dict(HEXAPOD_NATIVE_MOTION_PI_SCREEN='1', HEXAPOD_NATIVE_FOOT_TRACKING_SCREEN='1',
           HEXAPOD_NATIVE_PI_COMPONENT_RESET_SCREEN='1',
           HEXAPOD_NATIVE_HEIGHT_RESPONSE_SCREEN='0',
           HEXAPOD_NATIVE_HEIGHT_REFERENCE_SCREEN='0',
           HEXAPOD_NATIVE_LATERAL_FEEDFORWARD_SCREEN='0',
           HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN='0',
           HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN='0',
           HEXAPOD_NATIVE_YAW_NORMALIZATION_SCREEN='1', HEXAPOD_NATIVE_VELOCITY_ERROR_SCREEN='0',
           HEXAPOD_EXACT_STANCE_END_SCREEN='1', HEXAPOD_WALK_TEST_SOLVER_MODE='pinocchio-proximal')
BASELINE = 'baseline_v1'
COHERENT_INTEGRAL = 'coherent_lateral_integral_v1'
COHERENT_GAIT_DEMAND = 'coherent_gait_demand_v1'
COHERENT_CANDIDATES = (COHERENT_INTEGRAL, COHERENT_GAIT_DEMAND)
CANDIDATES = (BASELINE, *COHERENT_CANDIDATES)
EXPERIMENT_FLAGS = dict(native_height_response_selected='HEXAPOD_NATIVE_HEIGHT_RESPONSE_SCREEN',
                        native_height_reference_selected='HEXAPOD_NATIVE_HEIGHT_REFERENCE_SCREEN',
                        native_lateral_feedforward_selected='HEXAPOD_NATIVE_LATERAL_FEEDFORWARD_SCREEN',
                        native_lateral_integral_selected='HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN')


def candidate_environment(candidate, lag):
    time_policy(lag)
    if candidate not in CANDIDATES or (candidate in COHERENT_CANDIDATES and lag != 1):
        raise ValueError('unsupported candidate/time policy')
    env = dict(ENV)
    if candidate in COHERENT_CANDIDATES:
        env.update({key: '1' for key in EXPERIMENT_FLAGS.values()})
    if candidate == COHERENT_GAIT_DEMAND:
        env['HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN'] = '1'
    return env


SOURCES = (
    'hexapod-server/tests/test_physics_interval_source.cpp',
    'hexapod-server/tests/support/native_interval_control_probe.hpp',
    'hexapod-server/tests/support/native_acquisition_noise_probe.hpp',
    'hexapod-server/include/control/native_motion_tracking_screen.hpp',
    'hexapod-server/include/control/native_height_response_screen.hpp',
    'hexapod-server/include/control/probabilistic_control_settings.hpp',
    'hexapod-server/include/control/native_foot_tracking_screen.hpp',
    'hexapod-server/src/control/gait_params.cpp', 'hexapod-server/src/control/gait_scheduler.cpp',
    'hexapod-server/src/control/control_pipeline.cpp',
    'hexapod-server/config.physics-sim-wsl.txt',
    'hexapod-server/src/control/foot_planners.cpp',
    'hexapod-server/src/control/body_controller.cpp', 'hexapod-server/include/control/body_controller.hpp',
    'hexapod-server/src/control/contact_foot_response.cpp', 'hexapod-server/include/control/contact_foot_response.hpp',
    'hexapod-server/src/control/robot_runtime.cpp', 'hexapod-server/include/control/locomotion_debug.hpp',
    'hexapod-server/tools/support/practical_interval_imu.hpp',
    'hexapod-server/tools/support/practical_probabilistic_filter.hpp',
    'hexapod-server/tools/support/practical_probabilistic_tilt.hpp')


def sha(path):
    return hashlib.sha256(pathlib.Path(path).read_bytes()).hexdigest()


def write(path, value):
    with pathlib.Path(path).open('x', encoding='utf-8') as out:
        json.dump(value, out, sort_keys=True, indent=2, allow_nan=False)
        out.write('\n')


def pairs(items):
    result = {}
    for key, value in items:
        if key in result:
            raise ValueError('duplicate JSON field')
        result[key] = value
    return result


def loads(text):
    return json.loads(text, object_pairs_hook=pairs,
                      parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite JSON')))


def wilson_lower(covered, total):
    z = statistics.NormalDist().inv_cdf(.95)
    p = covered / total
    return (p + z*z/(2*total) - z*math.sqrt(p*(1-p)/total + z*z/(4*total*total))) / (1+z*z/total)


def mahalanobis(error, matrix):
    a, b, c, d = matrix
    if not all(math.isfinite(x) for x in (*error, *matrix)) or b != c or a <= 0 or a*d-b*c <= 0:
        raise ValueError('nonpositive or asymmetric covariance')
    x, y = error
    return (d*x*x - (b+c)*x*y + a*y*y)/(a*d-b*c)


def time_policy(lag):
    if type(lag) is not int or lag not in (0, 1, 2):
        raise ValueError('unsupported completed-state lag')
    return ('atomic_current_completed', 'one_bus_tick_completed', 'two_bus_tick_completed')[lag]


def score(summary, trial):
    if trial['case'] not in CASES:
        raise ValueError('case outside frozen promotion scope')
    lag = trial.get('completed_lag_steps', 0)
    candidate = trial.get('candidate', BASELINE)
    selected = candidate_environment(candidate, lag)
    if (any(summary.get(flag, False) is not (selected[env] == '1') for flag, env in EXPERIMENT_FLAGS.items())
            or summary.get('coherent_base_selected', False) is not (candidate in COHERENT_CANDIDATES)):
        raise ValueError('source/profile/authority changed')
    if summary['noise_seed'] != trial['seed'] or summary['case'] != trial['case']:
        raise ValueError('wrong trial identity')
    if (summary['noise_regime'] != 'combined' or summary['feedback_time_policy'] != time_policy(lag)
            or summary.get('completed_lag_steps', 0) != lag
            or summary['max_control_lag_us'] != lag*5000
            or summary['command_convention'] != 'single_planar_request_v2'
            or summary.get('selected_components_mask') != 7
            or summary.get('native_touchdown_handoff_selected', False) is not False
            or summary.get('native_gait_demand_selected', False) is not (candidate == COHERENT_GAIT_DEMAND)
            or summary['physical_control_authority'] is not False or summary['uncertainty_qualified'] is not False):
        raise ValueError('source/profile/authority changed')
    for name in ('native_pi_selected', 'native_foot_tracking_selected', 'native_yaw_normalization_selected',
                 'native_pi_component_reset_selected',
                 'exact_stance_endpoint_selected', 'active_completed_feedback_probe'):
        if summary[name] is not True:
            raise ValueError('candidate selection missing')
    sample = summary['coverage_sample']
    if sample is None or sample['index'] != trial['coverage_index'] or sample['query_us'] != sample['expected_query_us']:
        raise ValueError('missing or misdated selected coverage endpoint')
    if sample['query_us'] != 1005000 + 5000*(trial['coverage_index']-lag):
        raise ValueError('coverage endpoint does not match preselected acquisition time')
    mean, cov = sample['mean'], sample['covariance']
    tilt, tc = sample['tilt_rp_rad'], sample['tilt_covariance']
    if len(mean) != 3 or len(cov) != 9 or len(tilt) != 2 or len(tc) != 4:
        raise ValueError('coverage dimensions')
    if not all(math.isfinite(x) for x in (*mean, *cov, *tilt, *tc)) or cov[0] <= 0:
        raise ValueError('nonfinite or nonpositive coverage evidence')
    h_error = mean[0] - sample['truth_height_m']
    v_error = [mean[i+1] - sample['truth_velocity_mps'][i] for i in range(2)]
    t_error = [math.remainder(tilt[i] - sample['truth_tilt_rp_rad'][i], 2*math.pi) for i in range(2)]
    v_nis = mahalanobis(v_error, [cov[4], cov[5], cov[7], cov[8]])
    t_nis = mahalanobis(t_error, tc)
    ready = sample['available'] is True and sample['finite'] is True
    coverage = dict(height=ready and h_error*h_error/cov[0] <= 3.841458820694124,
                    velocity=ready and v_nis <= 5.99146454710798,
                    tilt=ready and t_nis <= 9.210340371976184)
    accuracy = (summary['accuracy_screen_pass'] is True and summary['tilt_p95_deg'] <= 2
                and summary['height_rmse_m'] <= .010 and summary['height_p95_m'] <= .020
                and summary['velocity_rmse_mps'] <= .030 and summary['velocity_p95_mps'] <= .060
                and summary['steps'] == 2401 and summary['applied_frames'] == 2001
                and summary['available'] == 2001 and summary['walk_frames'] == 2001
                and all(summary[n] == 0 for n in ('bus_failures', 'runtime_faults', 'source_losses')))
    behavior = summary['collection_70_percent_gate'] is True and summary['yaw_collection_70_percent_gate'] is True
    if trial['case'].startswith('turn'):
        behavior &= summary['turn_translation_50mm_gate'] is True
    if trial['case'].startswith('transitions'):
        behavior &= summary['translation_segments_70_percent_gate'] is True and summary['yaw_segment_70_percent_gate'] is True
    return dict(accuracy_integrity_pass=bool(accuracy), behaviour_pass=bool(behavior), coverage=coverage,
                selected_squared_errors=dict(height=h_error*h_error/cov[0], velocity=v_nis, tilt=t_nis))


def validate_development(result, manifest, manifest_checksum, pins, completed_lag_steps=0, candidate=BASELINE):
    if (result['stage'] != 'development' or manifest['stage'] != 'development'
            or result['manifest_sha256'] != manifest_checksum or manifest['pins'] != pins
            or manifest['count'] != 24 or len(result['results']) != 24
            or manifest.get('completed_lag_steps', 0) != completed_lag_steps
            or manifest.get('candidate', BASELINE) != candidate or result.get('candidate', BASELINE) != candidate
            or result['all_behaviour_accuracy_integrity_pass'] is not True
            or not all(r['pass'] is True and r['score']['accuracy_integrity_pass'] is True
                       and r['score']['behaviour_pass'] is True for r in result['results'])):
        raise ValueError('qualification requires a passing development screen of this identical candidate')


def freeze(stage, binary, simulator, out, development_result=None, completed_lag_steps=0, candidate=BASELINE):
    policy = time_policy(completed_lag_steps)
    environment = candidate_environment(candidate, completed_lag_steps)
    binary, simulator = binary.resolve(), simulator.resolve()
    pins = {str(ROOT/p): sha(ROOT/p) for p in SOURCES}
    pins.update({str(binary): sha(binary), str(simulator): sha(simulator), str(pathlib.Path(__file__).resolve()): sha(__file__)})
    prerequisite = None
    if stage == 'qualification':
        if development_result is None:
            raise ValueError('qualification requires --development-result; no campaign created')
        dev_manifest = development_result.parent/'manifest.json'
        validate_development(loads(development_result.read_text()), loads(dev_manifest.read_text()), sha(dev_manifest), pins, completed_lag_steps, candidate)
        prerequisite = dict(path=str(development_result.resolve()), sha256=sha(development_result))
    if stage == 'development':
        trials = [dict(case=case, seed=seed, coverage_index=index)
                  for seed, index in ((1, 650), (2, 1050), (17, 1450), (73, 2250)) for case in CASES]
    else:
        namespace,seed_base = {
            BASELINE: ('native-closed-loop-promotion-20261105-v1',202611051000),
            COHERENT_INTEGRAL: ('native-coherent-lateral-integral-20261106-v1',202611061000),
            COHERENT_GAIT_DEMAND: ('native-coherent-gait-demand-20261106-v1',202611062000),
        }[candidate]
        rng = random.Random(namespace)
        trials = [dict(case=CASES[rng.randrange(len(CASES))], seed=seed_base+k,
                       coverage_index=450+100*rng.randrange(20)) for k in range(200)]
    out.mkdir()
    for trial in trials:
        trial['completed_lag_steps'] = completed_lag_steps
        trial['candidate'] = candidate
    manifest = dict(schema_version={BASELINE:1,COHERENT_INTEGRAL:2,COHERENT_GAIT_DEMAND:3}[candidate], candidate=candidate,
                    stage=stage, count=len(trials), binary=str(binary), simulator=str(simulator),
                    pins=pins, environment=environment, trials=trials, head=subprocess.check_output(
                        ['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(), dirty=True,
                    scope='declared_combined_noise_six_closed_loop_profiles_marginal_components_simulation_only',
                    hardware_authority=False, gates_relaxed=False,
                    coverage_rule='one preselected endpoint per independently seeded closed-loop trajectory; one-sided 95% Wilson lower bound >= 0.90',
                    qualification_maximum_trials=200)
    manifest['development_prerequisite'] = prerequisite
    manifest['completed_lag_steps'] = completed_lag_steps
    manifest['feedback_time_policy'] = policy
    write(out/'manifest.json', manifest)
    return dict(manifest=str(out/'manifest.json'), sha256=sha(out/'manifest.json'), count=len(trials))


def run(out, checksum):
    path = out/'manifest.json'
    if sha(path) != checksum:
        raise ValueError('manifest checksum mismatch')
    manifest = loads(path.read_text())
    lag = manifest['completed_lag_steps']
    candidate = manifest.get('candidate', BASELINE)
    environment = candidate_environment(candidate, lag)
    if manifest.get('schema_version') != {BASELINE:1,COHERENT_INTEGRAL:2,COHERENT_GAIT_DEMAND:3}[candidate]:
        raise ValueError('candidate requires matching versioned manifest')
    if manifest['feedback_time_policy'] != time_policy(lag) or any(t['completed_lag_steps'] != lag for t in manifest['trials']):
        raise ValueError('campaign time policy mismatch')
    if any(t.get('candidate', BASELINE) != candidate for t in manifest['trials']):
        raise ValueError('campaign candidate mismatch')
    if manifest['count'] != len(manifest['trials']) or manifest['count'] not in (24, 200) or manifest['environment'] != environment:
        raise ValueError('campaign shape')
    for name, expected in manifest['pins'].items():
        if sha(name) != expected:
            raise ValueError('candidate changed: '+name)
    raw = out/'raw'
    raw.mkdir()  # Refuse to resume/rerun a scored campaign in place.
    env = os.environ.copy()
    env.pop('HEXAPOD_NATIVE_MOTION_TRACE', None)
    env.update(environment)
    results = []
    for index, trial in enumerate(manifest['trials']):
        for name, expected in manifest['pins'].items():
            if sha(name) != expected:
                raise ValueError('candidate changed during campaign: '+name)
        result = dict(index=index, **trial)
        mode = '--physics-coherent-lag-screen' if candidate in COHERENT_CANDIDATES else (
            '--physics-promotion-lag-screen' if lag else '--physics-promotion-screen')
        cmd = [manifest['binary'], mode, manifest['simulator'], trial['case'],
               str(trial['seed']), str(trial['coverage_index'])]
        if lag:
            cmd.append(str(lag))
        try:
            completed = subprocess.run(cmd, env=env, cwd=ROOT/'hexapod-server', capture_output=True, text=True, timeout=60)
            (raw/f'{index:03d}.stdout').write_text(completed.stdout)
            (raw/f'{index:03d}.stderr').write_text(completed.stderr)
            summaries = [loads(line) for line in completed.stdout.splitlines() if line.startswith('{')]
            if len(summaries) != 1:
                raise ValueError('missing/duplicate trial summary')
            result.update(summary=summaries[0], score=score(summaries[0], trial), returncode=completed.returncode)
            result['pass'] = completed.returncode == 0 and result['score']['accuracy_integrity_pass'] and result['score']['behaviour_pass']
        except (ValueError, subprocess.TimeoutExpired, KeyError) as error:
            result.update(error=str(error), **{'pass': False})
        write(raw/f'{index:03d}.json', result)
        results.append(result)
        print(json.dumps(dict(index=index, case=trial['case'], seed=trial['seed'], passed=result['pass'],
                              ratios=result.get('summary', {}).get('translation_segment_collection_ratios'))), flush=True)
    components = {}
    for component in ('height', 'velocity', 'tilt'):
        covered = sum(r.get('score', {}).get('coverage', {}).get(component, False) for r in results)
        components[component] = dict(covered=covered, total=len(results), wilson_lower=wilson_lower(covered, len(results)))
    statistical = manifest['stage'] == 'qualification' and all(c['wilson_lower'] >= .90 for c in components.values())
    report = dict(schema_version=manifest['schema_version'], candidate=candidate,
                  stage=manifest['stage'], manifest_sha256=checksum, results=results, components=components,
                  completed_lag_steps=lag, feedback_time_policy=manifest['feedback_time_policy'],
                  all_behaviour_accuracy_integrity_pass=all(r['pass'] for r in results),
                  statistical_component_gates_pass=statistical,
                  simulation_promotion_eligible=statistical and all(r['pass'] for r in results),
                  production_default_changed=False, physical_control_authority=False,
                  uncertainty_qualified=False, global_control_admission=False)
    write(out/'result.json', report)
    return {k: v for k, v in report.items() if k != 'results'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    p = commands.add_parser('freeze')
    p.add_argument('--stage', choices=('development', 'qualification'), required=True)
    p.add_argument('--binary', type=pathlib.Path, required=True)
    p.add_argument('--simulator', type=pathlib.Path, required=True)
    p.add_argument('--out', type=pathlib.Path, required=True)
    p.add_argument('--development-result', type=pathlib.Path)
    p.add_argument('--completed-lag-steps', type=int, choices=(0, 1, 2), default=0)
    p.add_argument('--candidate', choices=CANDIDATES, default=BASELINE)
    p = commands.add_parser('run')
    p.add_argument('--out', type=pathlib.Path, required=True)
    p.add_argument('--manifest-sha256', required=True)
    args = parser.parse_args()
    result = freeze(args.stage, args.binary, args.simulator, args.out, args.development_result,
                    args.completed_lag_steps, args.candidate) if args.command == 'freeze' else run(args.out, args.manifest_sha256)
    print(json.dumps(result, sort_keys=True), flush=True)


if __name__ == '__main__':
    main()

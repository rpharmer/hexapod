#!/usr/bin/env python3
"""Read-only evidence-integrity audit and failure census; never grants admission.

The runner intentionally counts an absent selected endpoint as a failure. This
audit additionally reads its saved stdout, so an early runtime fault is not
mistaken for a JSON/coverage problem. It never rescores a different endpoint.
"""
import argparse
import collections
import json
import pathlib

import run_native_promotion_screen as campaign


def failure_classes(summary):
    result = []
    if summary.get('bus_failures', 0):
        result.append('bus_failure')
    if summary.get('source_losses', 0):
        result.append('source_loss')
    if summary.get('runtime_faults', 0):
        result.append('runtime_fault:' + summary.get('aid_reason_at_fault', 'unknown'))
    if not summary.get('accuracy_screen_pass', False):
        result.append('accuracy_or_incomplete_trajectory')
    if summary.get('steps') == 2401:
        for name, ratio in zip(('forward', 'reverse', 'strafe'),
                               summary.get('translation_segment_collection_ratios') or []):
            if ratio < .70:
                result.append(name + '_collection')
        if not summary.get('yaw_collection_70_percent_gate', False):
            result.append('whole_profile_yaw_collection')
        if summary['case'].startswith('transitions') and not summary.get('yaw_segment_70_percent_gate', False):
            result.append('active_yaw_segment_collection')
        if summary['case'].startswith('turn') and not summary.get('turn_translation_50mm_gate', False):
            result.append('turn_translation')
        if not summary.get('collection_70_percent_gate', False):
            result.append('aggregate_translation_collection')
    if summary.get('coverage_sample') is None:
        result.append('preselected_endpoint_unavailable')
    return result


def audit(directory, manifest_checksum):
    directory = pathlib.Path(directory)
    manifest_path = directory / 'manifest.json'
    if campaign.sha(manifest_path) != manifest_checksum:
        raise ValueError('manifest checksum mismatch')
    manifest = campaign.loads(manifest_path.read_text())
    report = campaign.loads((directory / 'result.json').read_text())
    count = manifest['count']
    candidate = manifest.get('candidate', campaign.BASELINE)
    if report.get('candidate', campaign.BASELINE) != candidate:
        raise ValueError('report candidate mismatch')
    if candidate not in campaign.CANDIDATES:
        raise ValueError('unsupported audit candidate')
    for flag in ('production_default_changed', 'physical_control_authority', 'global_control_admission',
                 'uncertainty_qualified'):
        if report.get(flag, False) is not False:
            raise ValueError('report grants unreviewed authority')
    if candidate == campaign.COHERENT_INTEGRAL:
        if (manifest.get('schema_version') != 2 or report.get('schema_version') != 2
                or manifest.get('completed_lag_steps') != 1 or report.get('completed_lag_steps') != 1
                or manifest.get('feedback_time_policy') != campaign.time_policy(1)
                or report.get('feedback_time_policy') != campaign.time_policy(1)
                or manifest.get('environment') != campaign.candidate_environment(candidate, 1)
                or report.get('stage') != manifest['stage']
                or manifest['stage'] not in ('development', 'qualification')
                or count != (24 if manifest['stage'] == 'development' else 200)
                or any(t.get('candidate') != candidate or t.get('completed_lag_steps') != 1
                       for t in manifest['trials'])):
            raise ValueError('coherent audit profile mismatch')
    if count != len(manifest['trials']) or count != len(report['results']):
        raise ValueError('incomplete campaign')
    if report['manifest_sha256'] != manifest_checksum:
        raise ValueError('report manifest mismatch')
    if sorted(p.name for p in (directory / 'raw').glob('*.json')) != [f'{i:03d}.json' for i in range(count)]:
        raise ValueError('missing or unexpected raw trial records')
    coverage = collections.Counter()
    profiles = collections.defaultdict(lambda: dict(total=0, passed=0))
    failures = []
    for index, trial in enumerate(manifest['trials']):
        raw = directory / 'raw' / f'{index:03d}'
        record = campaign.loads(raw.with_suffix('.json').read_text())
        if record != report['results'][index] or record['index'] != index:
            raise ValueError('raw record/report mismatch')
        if any(record[key] != value for key, value in trial.items()):
            raise ValueError('raw trial identity mismatch')
        lines = [line for line in raw.with_suffix('.stdout').read_text().splitlines() if line.startswith('{')]
        if len(lines) != 1:
            raise ValueError('missing or duplicate raw summary')
        summary = campaign.loads(lines[0])
        if summary['noise_seed'] != trial['seed'] or summary['case'] != trial['case']:
            raise ValueError('stdout trial identity mismatch')
        try:
            scored = campaign.score(summary, trial)
        except ValueError as error:
            if record['pass'] is not False or record.get('error') != str(error):
                raise ValueError('unrecorded scoring rejection') from error
        else:
            passed = record.get('returncode') == 0 and scored['accuracy_integrity_pass'] and scored['behaviour_pass']
            if record.get('summary') != summary or record.get('score') != scored or record['pass'] != passed:
                raise ValueError('saved summary/score/pass mismatch')
            coverage.update(key for key, covered in scored['coverage'].items() if covered)
        profiles[trial['case']]['total'] += 1
        profiles[trial['case']]['passed'] += record['pass']
        if not record['pass']:
            failures.append(dict(index=index, case=trial['case'], seed=trial['seed'],
                                 classes=failure_classes(summary), steps=summary['steps'],
                                 peak_planar_speed_mps=summary['peak_planar_speed_mps'],
                                 translation_ratios=summary.get('translation_segment_collection_ratios')))
    expected = {key: dict(covered=coverage[key], total=count,
                         wilson_lower=campaign.wilson_lower(coverage[key], count))
                for key in ('height', 'velocity', 'tilt')}
    if expected != report['components'] or report['all_behaviour_accuracy_integrity_pass'] != (not failures):
        raise ValueError('aggregate score mismatch')
    statistical = manifest['stage'] == 'qualification' and all(v['wilson_lower'] >= .90 for v in expected.values())
    if report['statistical_component_gates_pass'] != statistical or report['simulation_promotion_eligible'] != (statistical and not failures):
        raise ValueError('eligibility score mismatch')
    return dict(schema_version=1, candidate=candidate, manifest_sha256=manifest_checksum,
                result_sha256=campaign.sha(directory / 'result.json'), trials=count,
                raw_records_verified=True, profiles=dict(profiles), components=expected,
                failure_count=len(failures), failures=failures,
                current_pin_matches={name: campaign.sha(name) == expected for name, expected in manifest['pins'].items()},
                production_default_changed=False, physical_control_authority=False,
                global_control_admission=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, type=pathlib.Path)
    parser.add_argument('--manifest-sha256', required=True)
    args = parser.parse_args()
    print(json.dumps(audit(args.directory, args.manifest_sha256), indent=2, sort_keys=True, allow_nan=False))

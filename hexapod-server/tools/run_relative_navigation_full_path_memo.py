#!/usr/bin/env python3
"""Fixed same-stream exact-memo replay. This is not a new inference trial."""
import argparse
import copy
import json
import os
from pathlib import Path
import resource
import shutil
import subprocess
import time
import run_relative_navigation_wide_history_pg as wide
import run_relative_navigation_parallel_chain_replay as mechanical


FIELDS = {'hits', 'misses', 'executed_future_frames', 'requested_future_frames', 'requested_evaluations'}


def stripped(raw):
    """Validate execution-only additions before removing precisely those fields."""
    result = copy.deepcopy(raw)
    assert result.pop('full_path_memo') is True
    assert result['mh_ancestor'] is True
    assert len(result['traces']) == len(result['chain_audit']) == 4
    totals = dict.fromkeys(FIELDS, 0)
    for trace, chain in zip(result['traces'], result['chain_audit']):
        subtotal = dict.fromkeys(FIELDS, 0)
        for row in trace['rows']:
            audit = row.pop('full_path_memo_audit')
            assert set(audit) == FIELDS
            assert all(type(v) is int and v >= 0 for v in audit.values())
            assert audit['hits'] > 0 and audit['hits'] + audit['misses'] == audit['requested_evaluations']
            assert 0 <= audit['executed_future_frames'] < audit['requested_future_frames']
            for key in FIELDS:
                subtotal[key] += audit[key]
        audit = chain.pop('full_path_memo_audit')
        assert set(audit) == FIELDS and all(type(v) is int and v >= 0 for v in audit.values())
        assert audit == subtotal
        assert audit['requested_evaluations'] == chain['full_future_ancestor_evaluations']
        assert audit['requested_future_frames'] == chain['requested_future_frames']
        for key in FIELDS:
            totals[key] += audit[key]
    return result, totals


def identical(old, new):
    original, totals = stripped(new)
    # Every posterior value, typed number/signed zero, RNG-derived label/model
    # decision and ORIGINAL logical-work counter is compared, not selected axes.
    mechanical.identical(old, original)
    return totals


def self_test():
    audit = dict(hits=2, misses=2, executed_future_frames=8,
                 requested_future_frames=16, requested_evaluations=4)
    old = dict(mh_ancestor=True, parallel_chains=True, maximum_chain_workers=4,
               traces=[dict(rows=[dict(input=[0., 1.], labels=[False, True])]) for _ in range(4)],
               chain_audit=[dict(full_future_ancestor_evaluations=4, requested_future_frames=16) for _ in range(4)],
               mean=[1.], root='123', elapsed_s=3.)
    new = copy.deepcopy(old)
    new.update(full_path_memo=True, elapsed_s=1.)
    for trace, chain in zip(new['traces'], new['chain_audit']):
        trace['rows'][0]['full_path_memo_audit'] = dict(audit)
        chain['full_path_memo_audit'] = dict(audit)
    assert identical(old, new)['hits'] == 8
    controls = [lambda r: r.__setitem__('full_path_memo', False),
                lambda r: r['traces'][0]['rows'][0]['input'].__setitem__(0, -0.),
                lambda r: r['mean'].__setitem__(0, 1),
                lambda r: r.__setitem__('root', '124'),
                lambda r: r['traces'][0]['rows'][0]['labels'].__setitem__(0, True),
                lambda r: r['chain_audit'][0].__setitem__('full_future_ancestor_evaluations', 5),
                lambda r: r['traces'][0]['rows'][0]['full_path_memo_audit'].__setitem__('hits', 3),
                lambda r: r['traces'][0]['rows'][0]['full_path_memo_audit'].__setitem__('misses', True),
                lambda r: r['chain_audit'][0]['full_path_memo_audit'].__setitem__('executed_future_frames', 7),
                lambda r: r['traces'][0]['rows'][0]['full_path_memo_audit'].__setitem__('unapproved_field', 1),
                lambda r: r.__setitem__('new_unapproved_science_field', 1),
                lambda r: r.__setitem__('maximum_chain_workers', 1)]
    for change in controls:
        bad = copy.deepcopy(new)
        change(bad)
        try:
            identical(old, bad)
        except AssertionError:
            continue
        raise AssertionError('corrupt exact memo replay accepted')
    print(json.dumps(dict(passed=True, controls=1+len(controls), sampling_performed=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test', action='store_true')
    for name in ('build-dir', 'baseline-dir', 'output-dir'):
        parser.add_argument('--'+name, type=Path)
    args = parser.parse_args()
    if args.self_test:
        assert not any((args.build_dir, args.baseline_dir, args.output_dir))
        self_test()
        return
    assert args.build_dir and args.baseline_dir and args.output_dir
    build, base, out = args.build_dir.resolve(), args.baseline_dir.resolve(), args.output_dir.resolve()
    record = json.loads((build/'build-record.json').read_text())
    assert record['all_passed'] and record['original_model_source_matches']
    assert {r['mode'] for r in record['results']} >= {'release', 'asan-ubsan', 'tsan'}
    assert all(r['contracts']['full_path_memo_original_long_pairs'] == 16 for r in record['results'])
    binary = build/'release/wide-history-pg'
    assert wide.sha(binary) == next(r['binary_sha256'] for r in record['results'] if r['mode'] == 'release')
    manifest = json.loads((base/'manifest.json').read_text())
    report = json.loads((base/'report.json').read_text())
    assert report['all_completed']
    requests = []
    for request in manifest['requests']:
        original = base/(request['key']+'.stdout')
        source = Path(request['source'])
        old = json.loads(original.read_text())
        assert not old.get('full_path_memo', False)
        assert wide.sha(source) == request.get('source_sha256', wide.sha(source))
        assert old['steps'] == 512 or old['unchanged_short_point_screen_pass'] is True
        command = [str(binary), *request['command'][1:]]
        assert '--full-path-memo' not in command
        if '--parallel-chains' not in command:
            command += ['--parallel-chains']
        requests.append(dict(key=request['key'], source=str(source), source_sha256=wide.sha(source),
                             original=str(original), original_sha256=wide.sha(original),
                             command=command, memo_applicable=old['mh_ancestor']))
    out.mkdir(exist_ok=False)
    sources = (Path(__file__), Path(wide.__file__), Path(mechanical.__file__),
               Path(wide.core.__file__), Path(wide.compare.__file__), Path(wide.streams.__file__))
    for path in sources:
        shutil.copyfile(path, out/path.name)
    hashes = {str(path): wide.sha(path) for path in sources}
    wide.write(out/'manifest.json', dict(schema_version=1, frozen_before_execution=True, requests=requests,
        denominator=len(requests), baseline_manifest_sha256=wide.sha(base/'manifest.json'),
        baseline_report_sha256=wide.sha(base/'report.json'), binary_sha256=wide.sha(binary),
        build_record_sha256=wide.sha(build/'build-record.json'), tool_sha256=hashes,
        same_stream_replay=True, independent_accuracy_or_coverage_trial=False, requests_run_sequentially=True,
        per_invocation_deadline_s=900, retries=0, seed_search=False, logical_CPUs=os.cpu_count(),
        load_average_before=os.getloadavg(), production_changed=False,
        execution_counter_semantics='misses are exact executed future calls; executed_future_frames is the full frame budget of those calls, an upper bound when OutsideDomain returns early; oracle restart overhead excluded'))
    outcomes = []
    for request in requests:
        try:
            old = json.loads(Path(request['original']).read_text())
            source = json.loads(Path(request['source']).read_text())
            measurements = {}
            raw_outputs = {}
            for kind in (('uncached', 'memo') if request['memo_applicable'] else ('uncached',)):
                command = request['command'] + (['--full-path-memo'] if kind == 'memo' else [])
                started = time.monotonic()
                before = resource.getrusage(resource.RUSAGE_CHILDREN)
                load = os.getloadavg()
                with (out/(request['key']+'.'+kind+'.stdout')).open('xb') as stdout, (out/(request['key']+'.'+kind+'.stderr')).open('xb') as stderr:
                    process = subprocess.run(command, stdout=stdout, stderr=stderr, timeout=900)
                assert process.returncode == 0, (kind, process.returncode)
                after = resource.getrusage(resource.RUSAGE_CHILDREN)
                raw = json.loads((out/(request['key']+'.'+kind+'.stdout')).read_text())
                compared = stripped(raw)[0] if kind == 'memo' else raw
                validation = wide.validate_wide(compared, source, old['steps'] == 512,
                    old['mh_ancestor'], old['innovation_bridge'], old['bridge_sweep'], old.get('joint_root', False))
                mechanical.identical(old, compared)
                raw_outputs[kind] = raw
                measurements[kind] = dict(subprocess_wall_s=time.monotonic()-started,
                    child_CPU_s=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime,
                    load_average_before=load, load_average_after=os.getloadavg(), driver_elapsed_s=raw['elapsed_s'],
                    stdout_sha256=wide.sha(out/(request['key']+'.'+kind+'.stdout')), validation=validation)
            totals = identical(raw_outputs['uncached'], raw_outputs['memo']) if request['memo_applicable'] else None
            for name, digest in ((request['source'], request['source_sha256']), (request['original'], request['original_sha256'])):
                assert wide.sha(Path(name)) == digest
            outcome = dict(key=request['key'], completed=True, full_typed_payload_identical=True,
                memo_applicable=request['memo_applicable'], execution_totals=totals, workload_metrics=measurements,
                independent_accuracy_or_coverage_trial=False)
        except Exception as error:
            outcome = dict(key=request['key'], completed=False, error=str(error))
        outcomes.append(outcome)
        wide.write(out/(request['key']+'.outcome.json'), outcome)
        print(json.dumps(dict(key=request['key'], completed=outcome['completed'])), flush=True)
    assert all(wide.sha(Path(path)) == digest for path, digest in hashes.items())
    assert wide.sha(binary) == next(r['binary_sha256'] for r in record['results'] if r['mode'] == 'release')
    wide.write(out/'report.json', dict(denominator=len(requests), outcomes=outcomes,
        all_completed=all(r['completed'] for r in outcomes), same_stream_replay=True,
        independent_accuracy_or_coverage_trial=False, reference_qualified=False, deadline_qualified=False,
        production_changed=False, retries=0))


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Fixed offline six-conditional reference admission. Never a fusion switch."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import resource
import shutil
import subprocess
import time
import run_relative_navigation_wide_history_pg as wide
from run_relative_navigation_temperature_bridge import role_seed


def load(path):
    def pairs(values):
        out = {}
        for k, v in values:
            assert k not in out, ('duplicate JSON key', k)
            out[k] = v
        return out
    return json.loads(path.read_text(), object_pairs_hook=pairs,
                      parse_constant=lambda x: (_ for _ in ()).throw(AssertionError(x)))


def integer(x, lower=0):
    assert type(x) is int and x >= lower
    return x


def finite(x):
    assert type(x) in (int, float) and math.isfinite(x)
    return x


def decimal(x):
    assert type(x) is str and x.isascii() and x.isdecimal() and str(int(x)) == x and int(x) < 1 << 64
    return int(x)


def close(a, b, tolerance=1e-10):
    assert abs(finite(a)-finite(b)) <= tolerance*(1+abs(b)), (a, b)


def vector(v, length):
    assert type(v) is list and len(v) == length
    for x in v:
        finite(x)


def validate_row(row, model, iteration, warmup, dimension, labels):
    assert set(row) == {'iteration', 'retained', 'conditioned_model', 'unused_ancillary_terminal_model',
                        'input_innovations', 'all_raw_fault_labels', 'cross_density'}
    assert integer(row['iteration']) == iteration and type(row['retained']) is bool and row['retained'] == (iteration >= warmup)
    assert integer(row['conditioned_model']) == model and integer(row['unused_ancillary_terminal_model']) < 6
    vector(row['input_innovations'], dimension)
    assert len(row['all_raw_fault_labels']) == labels and all(type(x) is bool for x in row['all_raw_fault_labels'])
    assert len(row['cross_density']) == 6
    for n, d in enumerate(row['cross_density']):
        assert set(d) == {'model', 'status', 'log_kernel', 'log_label_prior', 'log_likelihood', 'mean', 'motion_covariance'}
        assert integer(d['model']) == n and d['status'] in ('valid', 'prior_zero', 'outside_domain')
        if d['status'] != 'valid':
            assert n != model and all(d[k] is None for k in ('log_kernel', 'log_label_prior', 'log_likelihood', 'mean', 'motion_covariance'))
            continue
        close(d['log_kernel'], finite(d['log_label_prior'])+finite(d['log_likelihood']), 1e-14)
        vector(d['mean'], 15)
        assert len(d['motion_covariance']) == 6
        for i, v in enumerate(d['motion_covariance']):
            vector(v, 6)
            assert v[i] >= 0
            for j in range(6):
                close(v[j], d['motion_covariance'][j][i], 1e-12)


def reconstruct_functionals(raw, context):
    fit = raw['summary'];eta = fit['log_normalizer_ratios'];counts = fit['origin_counts'];prior = raw['original_model_priors']
    truth = context['checkpoints'][-1]['truth'] if 'frames' in context else [x['truth'] for x in context['coverage_diagnostic']['axes']]
    peak = max(math.log(p)+e for p, e in zip(prior, eta))
    log_z = peak+math.log(math.fsum(math.exp(math.log(p)+e-peak) for p, e in zip(prior, eta)))
    functions = [0.]*171;total = 0.
    for trace in raw['traces']:
        for row in trace['rows'][raw['warmup_per_chain']:]:
            d = row['cross_density'];logits = [math.log(counts[n])+v['log_kernel']-eta[n] if v['status'] == 'valid' else -math.inf for n, v in enumerate(d)]
            top = max(logits);den = top+math.log(math.fsum(math.exp(x-top) for x in logits))
            for n, value in enumerate(d):
                if value['status'] != 'valid':
                    continue
                w = math.exp(math.log(prior[n])+value['log_kernel']-den-log_z);total += w
                mean, cov = value['mean'], value['motion_covariance']
                for i in range(15):
                    functions[i] += w*mean[i]
                at = 15
                for i in range(15):
                    for j in range(i, 15):
                        functions[at] += w*(mean[i]*mean[j]+(cov[i][j] if i < 6 and j < 6 else 0.));at += 1
                    variance = cov[i][i] if i < 6 else 0.
                    if variance > 0:
                        left = right = .5*math.erfc((mean[i]-truth[i])/math.sqrt(2*variance))
                    else:
                        left, right = float(mean[i] < truth[i]), float(mean[i] <= truth[i])
                    functions[135+i] += w*left;functions[150+i] += w*right
                functions[165+n] += w
    close(total, 1., 1e-8)
    for x, y in zip(functions, fit['all_functional_estimates']):
        close(x, y, 1e-8)


TOP = {'schema_version', 'case', 'steps', 'seed', 'profile', 'source_path', 'root', 'context', 'packet_ids',
       'input_dimension', 'particles', 'models', 'chains_per_model', 'draws_per_chain', 'warmup_per_chain',
       'batch_length', 'minimum_reserved_cycle_gap', 'maximum_chain_workers', 'original_model_priors',
       'chain_audit', 'traces', 'normalizer_status', 'summary', 'axes', 'maximum_mean_difference_over_frozen_reference_SD',
       'maximum_truth_CDF_difference', 'unchanged_short_point_screen_pass', 'target', 'kernel', 'uncertainty_method',
       'conditional_allocation_is_posterior_quota', 'historical_PF_normalizers_reused', 'reference_qualified',
       'mixing_qualified', 'confidence_qualified', 'deadline_qualified', 'production_connected', 'held_out_opened', 'elapsed_s'}


def validate(raw, context):
    assert set(raw) == TOP and integer(raw['schema_version']) == 1 and raw['case'] == 'six_conditional_original_law_reference_v1'
    assert raw['target'] == 'six_original_model_conditionals_with_original_Gaussian_measure_raw_labels_and_domain'
    assert raw['kernel'] == 'MH1_ancestor_bridge_sweep_exact_memo_conditional_target'
    assert raw['uncertainty_method'] == 'same_sample_joint_score_ratio_influence_independent_chain_batch_means'
    for k in ('conditional_allocation_is_posterior_quota', 'historical_PF_normalizers_reused', 'reference_qualified',
              'mixing_qualified', 'confidence_qualified', 'deadline_qualified', 'production_connected', 'held_out_opened'):
        assert raw[k] is False
    long_context = 'frames' in context
    frames, seed = context['frames' if long_context else 'steps'], context['truth_seed' if long_context else 'seed']
    assert integer(raw['steps']) == frames and integer(raw['seed']) == seed
    assert raw['profile'] == ('missing' if context['profile'] in ('missing', 'stochastic_drift_gaps') else 'drift')
    assert integer(raw['input_dimension']) == 2+2*frames and integer(raw['models']) == 6 and integer(raw['chains_per_model']) == 4
    assert integer(raw['maximum_chain_workers']) == 4 and 2 <= integer(raw['particles']) <= 256
    draws, warmup, batch = integer(raw['draws_per_chain']), integer(raw['warmup_per_chain']), integer(raw['batch_length'])
    assert 128 <= draws <= 8192 and warmup <= 8192 and batch >= 2 and draws % batch == 0 and draws//batch >= 8
    root = decimal(raw['root']);assert decimal(raw['minimum_reserved_cycle_gap']) >= 1 << 32
    vector(raw['original_model_priors'], 6)
    assert all(x > 0 for x in raw['original_model_priors']);close(sum(raw['original_model_priors']), 1, 1e-12)
    ids = raw['packet_ids'];assert ids and all(type(x) is int and x > 0 for x in ids) and ids == sorted(set(ids))
    assert raw['context']['context_valid'] is True and raw['context']['sampling_performed'] is False
    assert raw['context']['steps'] == frames and raw['context']['input_dimension'] == raw['input_dimension'] and raw['context']['complete_labels'] == len(ids)
    assert raw['context']['production_connected'] is False and raw['context']['held_out_opened'] is False
    assert set(raw['context']) == {'context_valid', 'sampling_performed', 'steps', 'input_dimension', 'stimulus_fnv1a64',
                                  'canonical_stimulus_fnv1a64', 'context_fingerprint_basis', 'complete_labels', 'production_connected', 'held_out_opened'}
    fingerprint = context['fixture_fnv64'] if long_context else int(context['stimulus_fnv1a64'])
    assert decimal(raw['context']['stimulus_fnv1a64']) == fingerprint
    assert decimal(raw['context']['context_fingerprint_basis']) == (1469598103934665603 if long_context else 14695981039346656037)
    decimal(raw['context']['canonical_stimulus_fnv1a64'])
    assert len(raw['chain_audit']) == len(raw['traces']) == 24
    for c, (a, trace) in enumerate(zip(raw['chain_audit'], raw['traces'])):
        model = c//4
        assert set(a) == {'chain', 'model', 'role', 'sampling_seed', 'initial_input', 'initial_labels', 'input_changes', 'label_changes',
                          'initial_input_changes', 'discarded_ancillary_model_changes', 'full_path_memo_hits', 'full_path_memo_misses'}
        assert integer(a['chain']) == integer(trace['chain']) == c and integer(a['model']) == integer(trace['model']) == model
        assert decimal(a['role']) == model*128+c%4 and decimal(a['sampling_seed']) == role_seed(root, model, c%4)
        expected = [(-.5, -.5), (-.5, .5), (.5, -.5), (.5, .5)][c%4]
        vector(a['initial_input'], raw['input_dimension']);assert a['initial_input'] == [*expected]+[0.]*(raw['input_dimension']-2)
        assert a['initial_labels'] == [bool(c%2)]*len(ids) and all(type(x) is bool for x in a['initial_labels'])
        for k in ('input_changes', 'label_changes', 'initial_input_changes', 'discarded_ancillary_model_changes'):
            assert integer(a[k]) <= warmup+draws
        integer(a['full_path_memo_hits']);integer(a['full_path_memo_misses'])
        assert set(trace) == {'chain', 'model', 'rows'} and len(trace['rows']) == warmup+draws
        for i, row in enumerate(trace['rows']):
            validate_row(row, model, i, warmup, raw['input_dimension'], len(ids))
    assert raw['normalizer_status'] in ('valid', 'invalid', 'unresolved')
    if raw['normalizer_status'] != 'valid':
        assert raw['summary'] is None and raw['axes'] == []
        assert all(raw[k] is None for k in ('maximum_mean_difference_over_frozen_reference_SD', 'maximum_truth_CDF_difference', 'unchanged_short_point_screen_pass'))
        return dict(rows=draws*24, normalizer_status=raw['normalizer_status'], reference_qualified=False)
    summary = raw['summary'];f = summary['all_functional_estimates'];vector(f, 171)
    assert set(summary) == {'log_normalizer_ratios', 'origin_counts', 'model_probability', 'normalizer_iterations', 'score_residual',
                            'newton_step_residual', 'cholesky_pivot_ratio', 'all_functional_estimates', 'joint_batch_covariance', 'mean', 'covariance'}
    vector(summary['log_normalizer_ratios'], 6);assert summary['log_normalizer_ratios'][0] == 0
    assert summary['origin_counts'] == [4*draws]*6 and all(type(x) is int for x in summary['origin_counts'])
    integer(summary['normalizer_iterations']);assert 0 <= finite(summary['score_residual']) <= 1e-11
    assert 0 <= finite(summary['newton_step_residual']) <= 1e-9 and finite(summary['cholesky_pivot_ratio']) >= 1
    cov = summary['joint_batch_covariance'];assert len(cov) == 176
    for i, row in enumerate(cov):
        vector(row, 176);assert row[i] >= 0
        for j in range(i):
            close(row[j], cov[j][i], 1e-12)
    vector(summary['model_probability'], 6);close(sum(summary['model_probability']), 1)
    peak = max(math.log(p)+eta for p, eta in zip(raw['original_model_priors'], summary['log_normalizer_ratios']))
    weights = [math.exp(math.log(p)+eta-peak) for p, eta in zip(raw['original_model_priors'], summary['log_normalizer_ratios'])]
    for n, x in enumerate(summary['model_probability']):
        close(x, weights[n]/sum(weights));close(f[165+n], x)
    assert summary['mean'] == f[:15] and len(raw['axes']) == len(summary['covariance']) == 15
    at = 15
    for i in range(15):
        vector(summary['covariance'][i], 15)
        for j in range(i, 15):
            close(summary['covariance'][i][j], f[at]-f[i]*f[j]);at += 1
        axis = raw['axes'][i]
        assert axis['axis'] == wide.NAMES[i]
        close(axis['mean'], f[i]);close(axis['variance'], summary['covariance'][i][i])
        close(axis['cdf_left_at_truth'], f[135+i]);close(axis['cdf_at_truth'], f[150+i]);assert 0 <= f[135+i] <= f[150+i]+1e-12 <= 1+2e-12
        for name, k in (('mean_batch_SE', i), ('cdf_left_batch_SE', 135+i), ('cdf_batch_SE', 150+i)):
            close(axis[name], math.sqrt(cov[5+k][5+k]), 1e-12)
        if long_context:
            assert axis['mean_difference_over_frozen_reference_SD'] is None and axis['CDF_difference'] is None
        else:
            scale = math.sqrt(context['covariance'][i][i]);delta = abs(f[i]-context['mean'][i]);assert scale > 0 or delta == 0
            close(axis['mean_difference_over_frozen_reference_SD'], delta/scale if scale else 0.)
            close(axis['CDF_difference'], max(abs(f[135+i]-context['cdf_left_at_truth'][i]), abs(f[150+i]-context['cdf_at_truth'][i])))
    if long_context:
        assert all(raw[k] is None for k in ('maximum_mean_difference_over_frozen_reference_SD', 'maximum_truth_CDF_difference', 'unchanged_short_point_screen_pass'))
    else:
        means = [finite(x['mean_difference_over_frozen_reference_SD']) for x in raw['axes']]
        cdfs = [finite(x['CDF_difference']) for x in raw['axes']]
        close(raw['maximum_mean_difference_over_frozen_reference_SD'], max(means));close(raw['maximum_truth_CDF_difference'], max(cdfs))
        assert type(raw['unchanged_short_point_screen_pass']) is bool and raw['unchanged_short_point_screen_pass'] == (max(means) <= .25 and max(cdfs) <= .05)
    assert finite(raw['elapsed_s']) > 0
    reconstruct_functionals(raw, context)
    return dict(rows=draws*24, normalizer_status='valid', maximum_CDF_batch_SE=max(max(x['cdf_left_batch_SE'], x['cdf_batch_SE']) for x in raw['axes']), reference_qualified=False)


def method_root(key):
    return int.from_bytes(hashlib.sha256(f'hexapod-six-conditional-reference-v1:20261021:{key}'.encode()).digest()[:8], 'little')


def self_test():
    density = dict(model=0, status='valid', log_kernel=-3., log_label_prior=-1., log_likelihood=-2., mean=[0.]*15,
                   motion_covariance=[[float(i == j) for j in range(6)] for i in range(6)])
    row = dict(iteration=0, retained=True, conditioned_model=0, unused_ancillary_terminal_model=5, input_innovations=[0.]*10,
               all_raw_fault_labels=[False, True], cross_density=[dict(copy.deepcopy(density), model=n) for n in range(6)])
    validate_row(row, 0, 0, 0, 10, 2)
    mutations = [lambda x: x.__setitem__('conditioned_model', 1), lambda x: x.__setitem__('unused_ancillary_terminal_model', 6),
                 lambda x: x.__setitem__('retained', 1), lambda x: x['input_innovations'].append(0.),
                 lambda x: x['all_raw_fault_labels'].__setitem__(0, 0), lambda x: x['cross_density'].pop(),
                 lambda x: x['cross_density'][1].__setitem__('log_kernel', -4.),
                 lambda x: x['cross_density'][0].__setitem__('status', 'outside_domain'),
                 lambda x: x['cross_density'][1].__setitem__('log_kernel', float('nan')),
                 lambda x: x['cross_density'][1]['motion_covariance'][0].__setitem__(0, -1.),
                 lambda x: x['cross_density'][1]['motion_covariance'][0].__setitem__(1, 1.),
                 lambda x: x.__setitem__('unknown', True)]
    for change in mutations:
        bad = copy.deepcopy(row);change(bad)
        try:
            validate_row(bad, 0, 0, 0, 10, 2)
        except (AssertionError, KeyError):
            continue
        raise AssertionError('corrupt conditional export accepted')
    # Allocation roles are distinct computational streams, never forced output
    # model counts or replacements for the original posterior node priors.
    reservations = {f'sample:{key}:m{m}:c{c}': role_seed(method_root(key), m, c)
                    for key in ['pilot']+[k for k, _, _ in wide.streams.keys()]+['long-drift', 'long-missing'] for m in range(6) for c in range(4)}
    assert wide.streams.separation(reservations)['sampler_sampler']['gap'] > 1 << 32
    print(json.dumps(dict(passed=True, controls=14, sampling_performed=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__);parser.add_argument('--self-test', action='store_true')
    for name in ('build-dir', 'source-dir', 'pilot-dir', 'short-screen-dir', 'history-context', 'output-dir', 'validate-export', 'context'):
        parser.add_argument('--'+name, type=Path)
    args = parser.parse_args()
    if args.self_test:
        assert not any(v for k, v in vars(args).items() if k != 'self_test');self_test();return
    if args.validate_export:
        assert args.context and not any((args.build_dir, args.source_dir, args.pilot_dir, args.short_screen_dir, args.history_context, args.output_dir))
        print(json.dumps(validate(load(args.validate_export), load(args.context))));return
    assert args.build_dir and args.output_dir and bool(args.source_dir) != bool(args.history_context) and not args.context
    build, out = args.build_dir.resolve(), args.output_dir.resolve();record = load(build/'build-record.json')
    assert record['all_passed'] and {r['mode'] for r in record['results']} == {'release', 'asan-ubsan', 'tsan'}
    binary = build/'release/fixed-node-reference';assert wide.sha(binary) == next(r['driver_sha256'] for r in record['results'] if r['mode'] == 'release')
    parent = None
    if args.history_context:
        assert args.short_screen_dir and not args.pilot_dir
        parent = args.short_screen_dir.resolve();report = load(parent/'report.json')
        assert report['denominator'] == 32 and report['all_short_point_gates_pass'] and report['all_completed']
        context = load(args.history_context);assert context['frames'] == 512 and context['truth_seed'] == 771263
        key = 'long-missing' if context['profile'] == 'stochastic_drift_gaps' else 'long-drift'
        requests = [(key, args.history_context.resolve(), 'long_cost_diagnostic')];particles, draws, warmup = 4, 128, 32
    elif args.pilot_dir:
        assert not args.short_screen_dir
        parent = args.pilot_dir.resolve();report = load(parent/'report.json')
        assert report['denominator'] == 1 and report['all_short_point_gates_pass'] and report['all_completed']
        requests = [(k, args.source_dir.resolve()/name, group) for k, name, group in wide.streams.keys()];particles, draws, warmup = 4, 256, 64
    else:
        assert not args.short_screen_dir
        requests = [('pilot', args.source_dir.resolve()/'h1-drift-f16.source.json', 'pilot')];particles, draws, warmup = 4, 256, 64
    if parent:
        assert load(parent/'manifest.json')['binary_sha256'] == wide.sha(binary)
    frozen = [];reservations = {};data = set()
    for key, source, group in requests:
        context = load(source);long_context = 'frames' in context;root = method_root(key);data.add(context['truth_seed' if long_context else 'seed'])
        command = [str(binary), '--history' if long_context else '--source', str(source), '--particles', str(particles), '--draws', str(draws),
                   '--warmup', str(warmup), '--root', str(root), '--batch-length', '16']
        frozen.append(dict(key=key, source=str(source), source_sha256=wide.sha(source), group=group, command=command, root=str(root)))
        for m in range(6):
            for c in range(4):
                reservations[f'sample:{key}:m{m}:c{c}'] = role_seed(root, m, c)
    for seed in data:
        for mask in (0, 0x189235783A672C11, 0x47A25F1951296721, 0x733A02F99C1421):
            reservations[f'data:{seed}:{mask}'] = seed ^ mask
    gaps = wide.streams.separation(reservations)
    assert all(gaps[k]['gap'] > 1 << 32 for k in ('sampler_sampler', 'sampler_data')), 'role collision; do not seed-search'
    out.mkdir(exist_ok=False)
    # Freeze the actually imported local Python closure, not just this runner.
    import sys
    directory = Path(__file__).resolve().parent
    paths = sorted({Path(__file__).resolve()} | {Path(m.__file__).resolve() for m in sys.modules.values()
                    if getattr(m, '__file__', None) and Path(m.__file__).resolve().parent == directory})
    for path in paths:
        shutil.copyfile(path, out/path.name)
    wide.write(out/'manifest.json', dict(schema_version=1, frozen_before_execution=True, denominator=len(frozen), requests=frozen,
        binary_sha256=wide.sha(binary), build_record_sha256=wide.sha(build/'build-record.json'), tools_sha256={str(p): wide.sha(p) for p in paths},
        parent_manifest_sha256=wide.sha(parent/'manifest.json') if parent else None, role_reservations=reservations, reservation_gaps=gaps,
        per_invocation_deadline_s=900, chains_per_original_model=4, conditional_targets=6, maximum_workers=4,
        batch_length=16, minimum_batches=8, retries=0, seed_search=False, reference_qualified=False, production_changed=False, held_out_opened=False))
    outcomes = []
    for request in frozen:
        outcome = dict(key=request['key'], group=request['group'], completed=False)
        try:
            command = request['command'];source = Path(request['source']);assert wide.sha(source) == request['source_sha256']
            for suffix, cmd in [('preflight', command[:3]+['--validate-context']), ('sample', command)]:
                before = resource.getrusage(resource.RUSAGE_CHILDREN);start = time.monotonic()
                with (out/(request['key']+'.'+suffix+'.stdout')).open('xb') as stdout, (out/(request['key']+'.'+suffix+'.stderr')).open('xb') as stderr:
                    result = subprocess.run(cmd, stdout=stdout, stderr=stderr, timeout=900)
                assert result.returncode == 0, (suffix, result.returncode)
                after = resource.getrusage(resource.RUSAGE_CHILDREN)
                if suffix == 'sample':
                    outcome.update(sample_subprocess_wall_s=time.monotonic()-start, sample_child_CPU_s=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime)
            export = out/(request['key']+'.sample.stdout');raw = load(export)
            assert raw['root'] == request['root'] and (raw['particles'], raw['draws_per_chain'], raw['warmup_per_chain'], raw['batch_length']) == (particles, draws, warmup, 16)
            validation = validate(raw, load(source))
            with (out/(request['key']+'.restart.stdout')).open('xb') as stdout, (out/(request['key']+'.restart.stderr')).open('xb') as stderr:
                check = subprocess.run(command[:3]+['--verify-export', str(export)], stdout=stdout, stderr=stderr, timeout=900)
            assert check.returncode == 0 and load(out/(request['key']+'.restart.stdout'))['export_valid'] is True
            outcome.update(completed=True, validation=validation, point_pass=raw['unchanged_short_point_screen_pass'],
                           driver_elapsed_s=raw['elapsed_s'], maximum_mean_error=raw['maximum_mean_difference_over_frozen_reference_SD'],
                           maximum_CDF_error=raw['maximum_truth_CDF_difference'])
        except Exception as error:
            outcome['error'] = str(error)
        outcomes.append(outcome);wide.write(out/(request['key']+'.outcome.json'), outcome);print(json.dumps(outcome), flush=True)
    wide.write(out/'report.json', dict(denominator=len(outcomes), outcomes=outcomes, all_completed=all(x['completed'] for x in outcomes),
        all_short_point_gates_pass=None if args.history_context else all(x.get('point_pass') is True for x in outcomes),
        reference_qualified=False, mixing_qualified=False, confidence_qualified=False, deadline_qualified=False, production_changed=False, held_out_opened=False))


if __name__ == '__main__':
    main()

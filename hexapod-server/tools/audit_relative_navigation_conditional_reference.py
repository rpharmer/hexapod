#!/usr/bin/env python3
"""Read-only conditional-chain and joint-influence audit; never promotion."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import statistics
import time
import audit_relative_navigation_reference_precision as precision
import run_relative_navigation_conditional_reference as campaign


def inverse_hessian(h):
    lower = [[0.]*5 for _ in range(5)]
    for i in range(5):
        for j in range(i+1):
            value = h[i][j]-math.fsum(lower[i][k]*lower[j][k] for k in range(j))
            if i == j:
                assert value > 0 and math.isfinite(value)
                lower[i][j] = math.sqrt(value)
            else:
                lower[i][j] = value/lower[j][j]
    inverse = [[0.]*5 for _ in range(5)]
    for column in range(5):
        y = [0.]*5;x = [0.]*5
        for i in range(5):
            y[i] = (float(i == column)-math.fsum(lower[i][j]*y[j] for j in range(i)))/lower[i][i]
        for i in reversed(range(5)):
            x[i] = (y[i]-math.fsum(lower[j][i]*x[j] for j in range(i+1, 5)))/lower[i][i]
        for i in range(5):
            inverse[i][column] = x[i]
    return inverse


def batch_variance(chains, length):
    assert all(len(c) % length == 0 and len(c)//length >= 8 for c in chains)
    total = sum(map(len, chains));variance = 0.
    for c in chains:
        means = [statistics.fmean(c[i:i+length]) for i in range(0, len(c), length)]
        variance += len(c)*length*statistics.variance(means)/(total*total)
    return variance


def functions(densities, truth):
    values = []
    for d in densities:
        if d['status'] != 'valid':
            values.append(None);continue
        v = list(d['mean']);left = [];right = []
        for i in range(15):
            variance = d['motion_covariance'][i][i] if i < 6 else 0.
            if variance > 0:
                l = r = .5*math.erfc((d['mean'][i]-truth[i])/math.sqrt(2*variance))
            else:
                l, r = float(d['mean'][i] < truth[i]), float(d['mean'][i] <= truth[i])
            left.append(l);right.append(r)
        values.append(v+left+right+[float(n == d['model']) for n in range(6)])
    return values


def joint_influence(raw, truth):
    """Independent Python joint score/ratio derivative, 51 key functionals."""
    summary = raw['summary'];eta = summary['log_normalizer_ratios'];counts = summary['origin_counts'];prior = raw['original_model_priors']
    selected = list(range(15))+list(range(135, 171));target = [summary['all_functional_estimates'][k] for k in selected]
    rows = [r for trace in raw['traces'] for r in trace['rows'][raw['warmup_per_chain']:]];size = len(rows)
    points = [];peak = -math.inf
    for row in rows:
        d = row['cross_density'];logits = [math.log(counts[n])+v['log_kernel']-eta[n] if v['status'] == 'valid' else -math.inf for n, v in enumerate(d)]
        pmax = max(logits);total = math.fsum(math.exp(x-pmax) for x in logits);p = [math.exp(x-pmax)/total for x in logits]
        upper = [math.log(prior[n])+v['log_kernel'] if v['status'] == 'valid' else -math.inf for n, v in enumerate(d)]
        umax = max(upper);u = math.fsum(math.exp(x-umax) for x in upper);q = [math.exp(x-umax)/u for x in upper]
        log_r = umax+math.log(u)-pmax-math.log(total);peak = max(peak, log_r)
        f = functions(d, truth);value = [math.fsum(q[n]*f[n][k] for n in range(6) if f[n] is not None) for k in range(51)]
        points.append((row['conditioned_model'], p, log_r, value))
    weights = [math.exp(point[2]-peak) for point in points];scale = size/math.fsum(weights)
    h = [[math.fsum((p[i+1]*math.fsum(p[k] for k in range(6) if k != i+1) if i == j else -p[i+1]*p[j+1])
                    for _, p, _, _ in points)/size for j in range(5)] for i in range(5)]
    inv = inverse_hessian(h)
    derivative = [[math.fsum(w*scale*(v[k]-target[k])*p[j+1] for (_, p, _, v), w in zip(points, weights))/size for j in range(5)] for k in range(51)]
    influence = []
    for (origin, p, _, value), w in zip(points, weights):
        score = [math.fsum(p[n] for n in range(6) if n != j+1) if origin == j+1 else -p[j+1] for j in range(5)]
        ei = [-math.fsum(inv[i][j]*score[j] for j in range(5)) for i in range(5)]
        influence.append(ei+[w*scale*(value[k]-target[k])+math.fsum(derivative[k][j]*ei[j] for j in range(5)) for k in range(51)])
    draws = raw['draws_per_chain'];result = []
    names = ['log_Z'+str(n)+'_over_Z0' for n in range(1, 6)]+['mean_'+n for n in campaign.wide.NAMES]+['cdf_left_'+n for n in campaign.wide.NAMES]+['cdf_'+n for n in campaign.wide.NAMES]+['model_mass_'+str(n) for n in range(6)]
    for k, name in enumerate(names):
        chains = [[influence[c*draws+s][k] for s in range(draws)] for c in range(24)]
        variance = batch_variance(chains, raw['batch_length']);cpp_index = k if k < 5 else 5+selected[k-5]
        campaign.close(variance, summary['joint_batch_covariance'][cpp_index][cpp_index], 1e-10)
        larger = math.sqrt(batch_variance(chains, 2*raw['batch_length'])) if draws//(2*raw['batch_length']) >= 8 else None
        by_model = [precision.diagnose(chains[n*4:(n+1)*4]) for n in range(6)]
        # The groups have distinct conditional targets: never pool all 24 as
        # if they sampled one distribution. Combine independent strata only.
        ips = [d['mean_functional_MCSE'] for d in by_model]
        ips_se = math.sqrt(math.fsum(x*x/36 for x in ips)) if all(x is not None for x in ips) else None
        result.append(dict(name=name,original_functional_index=None if k < 5 else selected[k-5],batch_SE=math.sqrt(variance),
            doubled_batch_SE=larger,stratified_functional_IPS_SE=ips_se,within_model=by_model,
            longer_batch_unavailable_is_not_pass=larger is None,reference_qualified=False))
    return result


def audit(raw, context, all_coordinates=True):
    assert raw['normalizer_status'] == 'valid'
    truth = context['checkpoints'][-1]['truth'] if 'frames' in context else [x['truth'] for x in context['coverage_diagnostic']['axes']]
    models = []
    for n in range(6):
        rows = [t['rows'][raw['warmup_per_chain']:] for t in raw['traces'][n*4:(n+1)*4]]
        entries = []
        def add(name, read):
            entries.append(dict(name=name,diagnostic=precision.diagnose([[read(row) for row in c] for c in rows])))
        dimension = raw['input_dimension'] if all_coordinates else 2
        for i in range(dimension):
            add('original_input_'+str(i), lambda r, i=i: r['input_innovations'][i])
        for i, packet in enumerate(raw['packet_ids']):
            add('raw_fault_'+str(packet), lambda r, i=i: float(r['all_raw_fault_labels'][i]))
        add('own_log_likelihood', lambda r: r['cross_density'][n]['log_likelihood'])
        for i, name in enumerate(campaign.wide.NAMES):
            add('own_mean_'+name, lambda r, i=i: r['cross_density'][n]['mean'][i])
        finite = [(x['diagnostic']['maximum_rank_folded_rhat'], x['name']) for x in entries if x['diagnostic']['maximum_rank_folded_rhat'] is not None]
        worst = max(finite) if finite else None
        models.append(dict(model=n,probes=entries,maximum_defined_rank_folded_rhat=worst,
            undefined_rhat_probes=sum(x['diagnostic']['maximum_rank_folded_rhat'] is None for x in entries),
            all_original_input_coordinates_checked=all_coordinates,constant_or_undefined_is_not_convergence=True))
    influence = joint_influence(raw, truth)
    cdfs = [x for x in influence if x['name'].startswith('cdf')]
    return dict(schema_version=1,case='six_conditional_original_law_precision_audit_v1',models=models,joint_influence=influence,
        maximum_CDF_batch_SE=max(x['batch_SE'] for x in cdfs),
        maximum_CDF_doubled_batch_SE=max(x['doubled_batch_SE'] for x in cdfs) if all(x['doubled_batch_SE'] is not None for x in cdfs) else None,
        maximum_CDF_stratified_IPS_SE=max(x['stratified_functional_IPS_SE'] for x in cdfs if x['stratified_functional_IPS_SE'] is not None) if any(x['stratified_functional_IPS_SE'] is not None for x in cdfs) else None,
        undefined_CDF_stratified_IPS_probes=sum(x['stratified_functional_IPS_SE'] is None for x in cdfs),
        unvisited_modes_certified=False,mixing_qualified=False,reference_qualified=False,confidence_qualified=False,
        production_connected=False,sampling_performed=False)


def self_test():
    inverse = inverse_hessian([[2. if i == j else .1 for j in range(5)] for i in range(5)])
    for i in range(5):
        for j in range(5):
            campaign.close(math.fsum((2. if i == k else .1)*inverse[k][j] for k in range(5)), float(i == j), 1e-12)
    chains = [[float((s//8+c)%3) for s in range(256)] for c in range(24)]
    v = batch_variance(chains, 16);assert v > 0
    reversed_blocks = list(reversed(chains));campaign.close(batch_variance(reversed_blocks, 16), v, 1e-14)
    constant = precision.diagnose([[1.]*128 for _ in range(4)])
    assert constant['maximum_rank_folded_rhat'] is None and constant['convergence_certified'] is False
    print(json.dumps(dict(passed=True,controls=28,sampling_performed=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__);parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--input', type=Path);parser.add_argument('--context', type=Path);parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.self_test:
        assert not any((args.input, args.context, args.output));self_test();return
    assert args.input and args.context and args.output and not args.output.exists();began = time.monotonic()
    raw, context = campaign.load(args.input), campaign.load(args.context);campaign.validate(raw, context)
    result = audit(raw, context);result.update(input_sha256=campaign.wide.sha(args.input),context_sha256=campaign.wide.sha(args.context),
        auditor_sha256=campaign.wide.sha(Path(__file__)),precision_helper_sha256=campaign.wide.sha(Path(precision.__file__)),elapsed_s=time.monotonic()-began)
    campaign.wide.write(args.output, result)
    print(json.dumps({k: result[k] for k in ('maximum_CDF_batch_SE', 'maximum_CDF_doubled_batch_SE', 'maximum_CDF_stratified_IPS_SE',
        'undefined_CDF_stratified_IPS_probes', 'reference_qualified', 'elapsed_s')}))


if __name__ == '__main__':
    main()

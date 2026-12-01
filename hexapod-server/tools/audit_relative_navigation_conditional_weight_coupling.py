#!/usr/bin/env python3
"""Read-only covariance identity / weight-coupling audit, not a causal claim."""
import argparse
import json
from pathlib import Path
import math
import audit_relative_navigation_conditional_reference as reference
import run_relative_navigation_conditional_reference as campaign


def audit(raw):
    assert raw['normalizer_status'] == 'valid'
    s = raw['summary'];cov = s['joint_batch_covariance'];mass = s['model_probability']
    assert len(cov) == 176 and len(mass) == 6
    # At a solved reverse-logistic root, the pooled model-indicator estimate
    # equals softmax(original prior + eta) identically. Its covariance AND its
    # cross covariance with every functional must obey this delta identity.
    jacobian = [[mass[n]*(float(n == j+1)-mass[j+1]) for j in range(5)] for n in range(6)]
    largest = 0.
    for n in range(6):
        index = 170+n
        for k in range(176):
            predicted = math.fsum(jacobian[n][j]*cov[j][k] for j in range(5))
            largest = max(largest, abs(predicted-cov[index][k]))
            campaign.close(predicted, cov[index][k], 1e-10)
    normalizer = [row[:5] for row in cov[:5]]
    try:
        inverse = reference.inverse_hessian(normalizer)
    except AssertionError:
        return dict(model_probability_covariance_identity=True,maximum_identity_error=largest,
                    projection_status='unresolved_singular_normalizer_covariance',reference_qualified=False)
    probes = []
    for begin, kind in ((0, 'mean'), (135, 'cdf_left'), (150, 'cdf')):
        for i, name in enumerate(campaign.wide.NAMES):
            k = 5+begin+i;cross = cov[k][:5];total = cov[k][k]
            projected = math.fsum(cross[a]*inverse[a][b]*cross[b] for a in range(5) for b in range(5))
            assert projected >= -1e-10 and projected <= total+1e-10
            probes.append(dict(name=kind+'_'+name,total_variance=total,linear_normalizer_projection_variance=projected,
                projected_fraction=projected/total if total > 0 else None,
                projection_is_covariance_not_causal_decomposition=True))
    cdfs = [x for x in probes if x['name'].startswith('cdf')]
    worst = max(cdfs, key=lambda x: x['total_variance'])
    return dict(schema_version=1,case='six_conditional_normalizer_weight_coupling_v1',
        model_probability_covariance_identity=True,maximum_identity_error=largest,projection_status='resolved',
        worst_CDF_probe=worst,probes=probes,reference_qualified=False,mixing_qualified=False,
        projection_does_not_prove_slow_coordinate_or_causality=True,sampling_performed=False,production_connected=False)


def self_test():
    mass = [.05, .1, .15, .2, .25, .25];eta = [[.2 if i == j else .01 for j in range(5)] for i in range(5)]
    # Construct a coherent linear covariance: first five are eta, remaining
    # functionals are fixed linear maps, last six are the softmax derivative.
    maps = [[float(i == j) for j in range(5)] for i in range(5)]
    maps += [[.03*(1+(i+j)%5) for j in range(5)] for i in range(165)]
    maps += [[mass[n]*(float(n == j+1)-mass[j+1]) for j in range(5)] for n in range(6)]
    cov = [[math.fsum(a[i]*eta[i][j]*b[j] for i in range(5) for j in range(5)) for b in maps] for a in maps]
    raw = dict(normalizer_status='valid',summary=dict(joint_batch_covariance=cov,model_probability=mass))
    result = audit(raw)
    assert result['model_probability_covariance_identity'] and abs(result['worst_CDF_probe']['projected_fraction']-1) < 1e-10
    cov[170][20] += .001
    rejected = False
    try:
        audit(raw)
    except AssertionError:
        rejected = True
    assert rejected
    print(json.dumps(dict(passed=True,controls=3,sampling_performed=False)))


def main():
    parser = argparse.ArgumentParser(description=__doc__);parser.add_argument('--self-test', action='store_true')
    parser.add_argument('--input', type=Path);parser.add_argument('--output', type=Path);args = parser.parse_args()
    if args.self_test:
        assert not args.input and not args.output;self_test();return
    assert args.input and args.output and not args.output.exists()
    result = audit(campaign.load(args.input));result.update(input_sha256=campaign.wide.sha(args.input),auditor_sha256=campaign.wide.sha(Path(__file__)))
    campaign.wide.write(args.output, result)
    print(json.dumps(dict(model_probability_covariance_identity=result['model_probability_covariance_identity'],
        maximum_identity_error=result['maximum_identity_error'],projection_status=result['projection_status'],worst_CDF_probe=result.get('worst_CDF_probe'))))


if __name__ == '__main__':
    main()

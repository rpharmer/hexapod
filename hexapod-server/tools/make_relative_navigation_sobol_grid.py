#!/usr/bin/env python3
"""Make a deterministic offline quadrature fixture; optional SciPy dependency."""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--dimensions', type=int, choices=(34, 130), default=34)
    args = parser.parse_args()
    import scipy
    from scipy.stats import qmc
    bits, dimensions, count = 30, args.dimensions, 1024
    engine = qmc.Sobol(d=dimensions, scramble=False, bits=bits)
    unshifted = (engine.random_base2(10) * (1 << bits)).astype('uint32')
    mask = (1 << bits) - 1
    words = [[int(row[j]) ^ (((j+1)*2654435769) & mask) for j in range(dimensions)] for row in unshifted]
    result = {'schema_version': 1 if dimensions==34 else 2, 'kind': 'fixed_digital_shift_Sobol_words',
              'dimensions': dimensions, 'base_points': count, 'bits': bits,
              'shift_multiplier': 2654435769, 'random_scramble': False,
              'scipy_version': scipy.__version__, 'generator': 'scipy.stats.qmc.Sobol',
              'words': words, 'new_random_streams': 0,
              'Gaussian_transform': '(word+0.5)/2^30 then inverse_normal_CDF',
              'candidate_rule': 'prefix N/2 points plus exact Gaussian antithetics',
              'statistical_error_estimate_available': False,
              'fixed_shift_is_not_randomized_scrambling': True}
    with args.output.open('x') as stream:
        json.dump(result, stream, separators=(',', ':'), allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Offline artifact generation only; SciPy is not a production dependency."""
import argparse
import hashlib
import json
from pathlib import Path
import scipy
from scipy.stats import qmc

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--output", type=Path, required=True)
args = parser.parse_args()
sampler = qmc.Sobol(d=103, scramble=False, bits=30)
points = sampler.random_base2(6)
words = (points * (1 << 30)).astype("uint32").tolist()
artifact = dict(schema_version=1, grid_id="joint-Sobol-103x64-v1", dimensions=103,
                base_points=64, bits=30, random_scramble=False,
                generator="scipy.stats.qmc.Sobol", scipy_version=scipy.__version__,
                direction_numbers="Joe-Kuo search criterion 6 (SciPy bundled table)",
                words=words, production_dependency=False)
with args.output.open("x") as stream:
    json.dump(artifact, stream, separators=(",", ":"), allow_nan=False)
    stream.write("\n")
print(hashlib.sha256(args.output.read_bytes()).hexdigest())

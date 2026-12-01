#!/usr/bin/env python3
"""Optional full-PSD oracle on exactly the frozen finite-pilot moment blocks.

No runtime integration. Numerical cone duals become rational Gram proposals;
independent exact finite-box certificates, not solver status, bound velocity.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import audit_native_shared_moments as driver
from support import native_shared_moment_conic as conic


def main():
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument("--frozen-moment-bundle",required=True,type=Path)
    p.add_argument("--frozen-moment-bundle-sha256",required=True)
    args,rest = p.parse_known_args()
    data = args.frozen_moment_bundle.read_bytes()
    conic.l.require(hashlib.sha256(data).hexdigest() == args.frozen_moment_bundle_sha256,"frozen moment bundle checksum")
    frozen = json.loads(data)
    conic.l.require(frozen["kind"] == "guarded_relaxed_extrema_and_shared_moments_not_physical_witness" and
                    frozen["control_admission"] is False,"wrong frozen block context")
    for name,digest in frozen["source_and_input_sha256"].items():
        conic.l.require(hashlib.sha256(Path(name).read_bytes()).hexdigest() == digest,"frozen pilot source/input changed")
    for flag in ("--history","--parent","--graph","--packets","--force-report","--motion-report","--force-norm-report","--source-closure"):
        conic.l.require(flag in rest,"missing frozen oracle input")
        path = Path(rest[rest.index(flag)+1]).resolve()
        conic.l.require(frozen["source_and_input_sha256"].get(str(path)) == hashlib.sha256(path.read_bytes()).hexdigest(),
                        "oracle input is not bound to frozen pilot")
    conic.l.require("--sequence" in rest and int(rest[rest.index("--sequence")+1]) == frozen["sequence"],"frozen query sequence changed")
    conic.l.require(("--calibrated-history" in rest) == (frozen["attitude_error_factor"] == "1/4"),"frozen accuracy context changed")
    if "--moment-rounds" in rest:
        at = rest.index("--moment-rounds");conic.l.require(rest[at+1] == "0","oracle separation rounds must be zero")
    else:rest += ["--moment-rounds","0"]
    instances = []
    class Bound(conic.Kernel):
        def __init__(self,blocks,rounds):super().__init__(blocks,rounds,frozen);instances.append(self)
        def bundle(self):
            bundle = super().bundle()
            # The parent writer adds its result guard after this hook. Keep
            # the extra input separately bound as well as in the result.
            bundle["frozen_moment_bundle"] = {"path":str(args.frozen_moment_bundle.resolve()),"sha256":args.frozen_moment_bundle_sha256}
            return bundle
    original,argv = driver.Kernel,sys.argv
    try:
        driver.Kernel = Bound;sys.argv = [argv[0],*rest];result = driver.main()
    finally:driver.Kernel = original;sys.argv = argv
    conic.l.require(args.frozen_moment_bundle.read_bytes() == data,"frozen bundle changed during oracle")
    result["kind"] = "shared_moment_full_psd_oracle_not_qualification"
    result["status"] = {"certified_partial_psd_outer_bounds_only":"certified_Gram_outer_bounds_only",
                        "unresolved_retain_prior_outer_bound":"unresolved_retain_prior_outer_bound"}[result["status"]]
    result["base_dependency_families"] = result.pop("product_families")
    result["instrumented_kernel_containers"] = result.pop("point_products_recorded")
    result["recorded_point_product_bindings"] = len(instances[0].records["products"])
    result["conic_solver_steps"] = instances[0].steps
    result["method_scope"] = "Full PSD constraints requested; independent exact rational Gram certificate, not nonlinear feasibility"
    result["frozen_moment_bundle"] = {"path":str(args.frozen_moment_bundle.resolve()),"sha256":args.frozen_moment_bundle_sha256}
    # Source/input guard is embedded in the already-written bundle: the
    # explicit frozen artifact is bound by the additional field above, not
    # silently inserted into only one of the two matching guard maps.
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))

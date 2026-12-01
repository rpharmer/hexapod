#!/usr/bin/env python3
"""Same gyro/rate norm pilot using the immutable common dependency workflow.

Uses the same CLI, source joins, exact baseline replay and fallback behavior
as audit_native_projected_products, with an explicit different kernel/kind.
The scoped module adapter is restored even when the shared workflow fails.
"""
import json

import audit_native_projected_products as workflow
from support import native_gyro_norm_constraints as kernel


def main():
    original = workflow.cuts
    old_doc = workflow.__doc__
    try:
        workflow.cuts = kernel
        workflow.__doc__ = __doc__
        result = workflow.main()
    finally:
        workflow.cuts = original
        workflow.__doc__ = old_doc
    result["kind"] = "same_gyro_acceleration_norm_pilot_not_qualification"
    result["vector_relations"] = result.pop("product_families")
    result["captured_exposure_states"] = result.pop("point_products_recorded")
    result["status"] = {"certified_projected_product_outer_bounds_only":"certified_same_gyro_norm_outer_bounds_only",
                        "unresolved_retain_prior_outer_bound":"unresolved_retain_prior_outer_bound"}[result["status"]]
    result["explicit_kernel"] = "same gyro/rate norm balls; no point-product hulls added"
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))

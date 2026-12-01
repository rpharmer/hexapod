#!/usr/bin/env python3
"""Explicit one-pilot conjunction, using the same guarded dependency workflow."""
import json
import audit_native_projected_products as workflow
from support import native_combined_dependency_cuts as kernel


def main():
    original,doc = workflow.cuts,workflow.__doc__
    try:
        workflow.cuts = kernel;workflow.__doc__ = __doc__
        result = workflow.main()
    finally:
        workflow.cuts = original;workflow.__doc__ = doc
    result["kind"] = "combined_same_contract_dependencies_pilot_not_qualification"
    result["angle_product_and_gyro_vector_families"] = result.pop("product_families")
    result["instrumented_kernel_records"] = result.pop("point_products_recorded")
    result["status"] = {"certified_projected_product_outer_bounds_only":"certified_combined_dependency_outer_bounds_only",
                        "unresolved_retain_prior_outer_bound":"unresolved_retain_prior_outer_bound"}[result["status"]]
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))

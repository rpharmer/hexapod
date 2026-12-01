"""Exact binomial tilt qualification design audit, not estimator qualification.

No candidate/data/seed input: these are hypothetical operating characteristics,
not an estimate of the implemented filter's true coverage. Existing gates stay
unchanged. Region probabilities must be labelled explicitly, never relabelled
as covariance calibration or inferred from a qualification miss.
"""
import json
import math

from audit_practical_probabilistic_contract import wilson_lower


def pass_probability(n, coverage):
    if type(n) is not int or not 1 <= n <= 200:
        raise ValueError("independent trial count must be 1..200")
    if type(coverage) not in (float, int) or not math.isfinite(coverage) or not 0 <= coverage <= 1:
        raise ValueError("finite coverage probability required")
    accepted = [k for k in range(n+1) if wilson_lower(k, n) >= .90]
    probability = sum(math.comb(n, k)*coverage**k*(1-coverage)**(n-k) for k in accepted)
    return {"independent_trials": n, "hypothetical_true_coverage": coverage,
            "minimum_successes": min(accepted) if accepted else None,
            "maximum_misses": n-min(accepted) if accepted else None,
            "probability_of_passing_unchanged_gate": probability}


def report():
    comparisons = []
    for probability in (.90, .95, .975, .99):
        counts = [pass_probability(n, probability) for n in (67, 67, 66)]
        comparisons.append({"hypothetical_true_coverage": probability,
                            "regimes": counts,
                            "all_three_pass_probability_if_independent": math.prod(r["probability_of_passing_unchanged_gate"] for r in counts)})
    return {"scope": "prospective_design_math_not_qualification_or_calibration",
            "sampling_budget": 200, "allocation": [67, 67, 66],
            "coverage_gate": {"one_sided_confidence": .95, "wilson_lower_minimum": .90},
            "comparisons": comparisons,
            "gaussian_two_dimensional_region_radius_ratio_99_vs_95": math.sqrt(math.log(.01)/math.log(.05)),
            "limits": ["hypothetical_iid_binomial_trials_only",
                       "true_estimator_coverage_not_inferred",
                       "99_percent_gaussian_region_is_not_a_95_percent_region",
                       "finite_sample_gate_does_not_certify_99_percent_coverage",
                       "no_selection_or_retuning_from_exposed_qualification_outcomes"],
            "software_qualified": False, "uncertainty_qualified": False,
            "hardware_qualified": False, "control_authority": False}


if __name__ == "__main__":
    print(json.dumps(report(), indent=2, allow_nan=False))

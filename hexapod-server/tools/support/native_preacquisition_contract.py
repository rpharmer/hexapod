"""Versioned scope/domain binding for the richer offline witness family."""
import math
from pathlib import Path

from support import native_angular_witness_contract as original

COUNT = 54
DOMAINS = [.02]*9+[4.,20.,20.,.2,.2]+[.001]*8+[20.]*16+[.01]*16
KIND = "original_history_preacquisition_error_search_not_admission"
NAMES = ("witness", "graph", "parent", "motion", "closure", "policy", "packets", "trace", "position")


def parameter_domain(x):
    original.ac.need(isinstance(x, list) and len(x) == COUNT and
        all(type(v) in (int, float) and math.isfinite(v) and abs(v) <= cap for v, cap in zip(x, DOMAINS)),
        "invalid preacquisition parameter domain")
    # Extend the already-existing acquisition rate over the SAME 2 ms tail.
    # No extra angular-rate or translational tail excitation is searched.
    original.ac.need(x[8] == x[7]+.002*x[21] and x[9] == x[21] and x[10] == x[11] == 0,
                     "endpoint-focused family has added tail excitation")


def validate_report(report):
    original.ac.need(report["kind"] == KIND and report["schema_version"] == 1 and
        report["native_profile_admitted"] is False and report["control_admission"] is False and
        report["physical_operations"] is False and report["original_history_downsampled"] is False and
        report["original_error_or_motion_bounds_changed"] is False and
        report["candidate_family_replaces_all_explanations"] is False and
        report["calibration_and_bias_nominal_only_in_family"] is True and
        report["objective"] == "latest_acquisition_horizontal_velocity_separation",
        "unsupported preacquisition scope/authority")
    original.ac.need(set(report["input_paths"]) == set(NAMES), "missing/unknown original input")
    paths = {name: Path(report["input_paths"][name]) for name in NAMES}
    original.guards(report)
    for path in paths.values():
        original.ac.need(report["source_and_input_sha256"].get(str(path.resolve())) == original.sha(path.read_bytes()),
                         "unpinned original input")
    expected = original.expected_configuration(paths, report["sequence"], report["axis"])
    original.require_same_configuration(report["configuration"], expected)
    parameter_domain(report["best_numerical"]["parameters"])
    original.ac.need(len(report["attempts"]) == report["budget"] and 64 <= report["budget"] <= 512,
                     "unbounded/incomplete preacquisition search")
    for trial in report["attempts"]:
        if not trial.get("domain_refused", False): parameter_domain(trial["parameters"])
    return paths

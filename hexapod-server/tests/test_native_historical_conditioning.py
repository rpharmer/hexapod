#!/usr/bin/env python3
"""Timing/identity controls independent of the optional LP backend."""
import argparse
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import audit_native_attitude_norm as norm
import audit_native_shared_angular_graph as source
import audit_native_temporal_angular_graph as temporal_source
from support import native_historical_conditioning as history
from support import native_small_angle_lift as lift
from support import native_temporal_angular_graph as original


def fixture(nonzero=False, count=6):
    frames, attitudes, forces, sources = [], {}, {}, {}
    for k in range(count):
        context, frame, samples, model, force, at, primitive, iw = source.fixture(nonzero, 1000000+20000*k, k+1)
        endpoint, current = at(frame["latest_end_us"])[2], at(frame["evaluated_us"])[2]
        frame["after"] = [list(lift.rounded_box(current[j]-endpoint[j], current[j]-endpoint[j])) for j in range(2)]
        frames.append(frame)
        for identity, value in samples.items():
            if identity in attitudes:
                assert attitudes[identity] == value
            attitudes[identity] = value
        forces[frame["sequence"]] = {"raw": force, "projected": []}
        sources[frame["sequence"]] = at, primitive, iw
    indexed = {}
    for frame in frames:
        for s in frame["support"]:
            key = s["role"], s["sequence"]
            indexed[key] = {"type": "packet", "role": history.ROLE[s["role"]],
                            "sequence": s["sequence"], "earliest_end_us": s["earliest_end_us"],
                            "latest_end_us": s["latest_end_us"], "arrival_us": s["latest_end_us"]+2000}
    return context, frames, attitudes, model, forces, sources, [{}, *indexed.values()]


class HistoricalConditioningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = fixture()

    def test_old_factors_not_fresh_observations(self):
        context, frames, *unused = self.data
        self.assertEqual(history.canonical(context, list(reversed(frames))), frames)
        self.assertIsNotNone(original.a.h.window_available(frames))
        with self.assertRaises(ValueError):
            original.canonical(context, frames)
        self.assertEqual(frames[0]["evaluated_us"], 1022000)
        self.assertGreater(frames[-1]["evaluated_us"]-frames[0]["nodes"][0]["time_us"], 50000)

    def test_unchanged_source_and_valid_receipts(self):
        _, frames, *_, packets = self.data
        before = json.dumps([frames, packets], sort_keys=True)
        result = history.packet_admissions(frames, packets)
        self.assertGreater(result["original_admission_checks"], 50)
        self.assertEqual(json.dumps([frames, packets], sort_keys=True), before)

    def test_old_factor_cannot_renew_latest_freshness(self):
        context, frames, *_ = self.data
        bad = copy.deepcopy(frames)
        bad[-1]["evaluated_us"] += 50001
        with self.assertRaises(ValueError): history.canonical(context, bad)

    def test_stale_at_original_admission_rejected(self):
        context, frames, *_ = self.data
        bad = copy.deepcopy(frames)
        bad[0]["evaluated_us"] += 50001
        with self.assertRaises(ValueError): history.canonical(context, bad)

    def test_changed_epoch_or_identity_or_gap_rejected(self):
        context, frames, *_ = self.data
        for mode in range(5):
            bad = copy.deepcopy(frames)
            if mode == 0: bad[1]["epoch"] += 1
            elif mode == 1: bad[1]["geometry_sha256"][0] ^= 1
            elif mode == 2: bad[1]["nodes"][0]["time_us"] += 1
            elif mode == 3: bad.append(copy.deepcopy(bad[-1]))
            else: bad[1]["support"][0]["earliest_end_us"] += 1
            with self.assertRaises(ValueError): history.canonical(context, bad)

    def test_late_receipt_and_duplicate_and_fault_rejected(self):
        _, frames, *_, packets = self.data
        for mode in range(4):
            bad = copy.deepcopy(packets)
            if mode == 0: bad[1]["arrival_us"] = frames[-1]["evaluated_us"]+1
            elif mode == 1: bad.append(copy.deepcopy(bad[1]))
            elif mode == 2: bad[1]["type"] = "source_fault"
            else: bad[1]["latest_end_us"] += 1
            with self.assertRaises(ValueError): history.packet_admissions(frames, bad)

    def test_absolute_not_relative_velocity_identity(self):
        first = {"body": [[0, 1]], "endpoint": [2, 3]}
        second = {"body": [[4, 5]], "endpoint": [6, 7]}
        one = original.expression(first, "body", 0, 0)
        two = original.expression(second, "body", 0, 0)
        values = {0: F(-1, 10), 2: F(2, 10), 4: F(-2, 10), 6: F(3, 10)}
        self.assertEqual(sum(c*values[k] for k, c in one.items()),
                         sum(c*values[k] for k, c in two.items()))
        self.assertNotEqual(values[0], values[4])


def solver_challenge():
    results = []
    for nonzero in (False, True):
        for count in (3, 6):
            context, frames, attitudes, model, forces, sources, packets = fixture(nonzero, count)
            history.packet_admissions(history.canonical(context, frames), packets)
            actual = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero else (F(0),)*3
            angle_box = lift.rounded_box(-lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"])),
                                         lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"])))
            fixed = temporal_source.consistency_witness(sources)
            seen = set()
            def witness(program, state, frame):
                fixed(program, state, frame)
                for variable, bounds in enumerate(program.bounds):
                    if bounds == angle_box and variable not in seen:
                        value = actual[len(seen) % 3]
                        seen.add(variable)
                        program.row({variable: 1}, lift.rounded_box(value, value))
            started = time.perf_counter()
            program, current, diagnostics = history.build(context, frames, attitudes, model, forces,
                                                          30, norm.NormProgram, witness=witness)
            program.solve({current[0]: 1})
            if len(seen) != 3*(4*count+1): raise ValueError("unexpected physical acquisition sharing")
            if diagnostics["shared_node_count"] != count-1: raise ValueError("missing physical boundary identity")
            results.append({"exposures": count, "nonzero_acquisition_error": nonzero,
                            "closed_form_nodes_moments_and_current_consistent": True,
                            "elapsed_s": time.perf_counter()-started})
    return {"kind": "historical_conditioning_analytic_consistency_not_qualification", "results": results,
            "nonlinear_model_complete": False, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv:
        print(json.dumps(solver_challenge(), allow_nan=False))
    else:
        unittest.main()

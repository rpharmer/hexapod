#!/usr/bin/env python3
"""Independent controls for reusing endpoint-gyro relations over longer spans."""
import copy
from fractions import Fraction as F
import json
from pathlib import Path
import sys
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
import test_native_historical_conditioning as challenge
from support import native_gyro_span_closure as spans


def fake():
    context, frames, attitudes, model, *_ = challenge.fixture(False, 1)
    frame = frames[0]
    beta = challenge.lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
    class Program:
        def __init__(self): self.angle_groups, self.rows = {}, []
        def row(self, row, bounds): self.rows.append((row, bounds))
    program = Program()
    for index, node in enumerate(frame["nodes"]):
        s = node["attitude_source"]
        key = tuple(context["clock_domain"]), tuple(s["stream"]), context["epoch"], context["profile_revision"], s["sequence"]
        program.angle_groups[(1, (key, "shared"))] = {"variables": [3*index+j for j in range(3)], "radius": beta}
    state = {"gyro_mean": [[100+3*k+j for j in range(3)] for k in range(4)]}
    return program, state, frame, context, attitudes, model


class GyroSpanTests(unittest.TestCase):
    def test_six_nonadjacent_spans_no_new_variables(self):
        args = fake(); original = copy.deepcopy(args[0].angle_groups)
        report = spans.constrain(*args)
        self.assertEqual(len(report["nonadjacent_spans"]), 6)
        self.assertEqual(len(args[0].rows), 18)
        self.assertEqual(args[0].angle_groups, original)
        self.assertEqual(report["new_independent_observations"], 0)
        for row in report["nonadjacent_spans"]:
            self.assertGreaterEqual(row["end_us"]-row["start_us"], 10000)

    def test_same_original_gyro_means_and_endpoint_errors(self):
        args = fake(); spans.constrain(*args)
        first = args[0].rows[0][0]
        self.assertEqual(first[100], F(1, 200))
        self.assertEqual(first[103], F(1, 200))
        self.assertNotIn(106, first)
        self.assertTrue(set(first).intersection(range(3)))
        self.assertTrue(set(first).intersection(range(6, 9)))

    def test_missing_or_cloned_acquisition_rejected(self):
        for cloned in (False, True):
            args = fake(); groups = args[0].angle_groups
            key, value = groups.popitem()
            if cloned: groups[(key[0], (key[1][0], "camera"))] = value
            with self.assertRaises(ValueError): spans.constrain(*args)

    def test_analysis_nodes_not_retimed_into_sensor_acquisitions(self):
        args = fake()
        nodes = args[2]["nodes"]
        finer = []
        for k in range(21):
            node = copy.deepcopy(nodes[min(4, (k+2)//5)])
            node["time_us"] = nodes[0]["time_us"]+1000*k
            finer.append(node)
        args[2]["nodes"] = finer
        args[1]["gyro_mean"] = [[100+3*k+j for j in range(3)] for k in range(20)]
        report = spans.constrain(*args)
        self.assertEqual(len(report["nonadjacent_spans"]), 6)
        self.assertEqual(len(args[0].rows), 18)
        self.assertTrue(all(row["start_us"] % 5000 == row["end_us"] % 5000 == 0
                            for row in report["nonadjacent_spans"]))
        self.assertEqual(args[0].rows[0][0][100], F(1, 1000))

    def test_retimed_or_wrong_clock_or_limit_refused(self):
        for mode in range(3):
            args = fake()
            if mode == 0: args[2]["nodes"][0]["attitude_source"]["latest_end_us"] += 1
            elif mode == 1: args[2]["nodes"][0]["attitude_source"]["clock_domain"] = [9]*16
            else: next(iter(args[0].angle_groups.values()))["radius"] /= 2
            with self.assertRaises(ValueError): spans.constrain(*args)


def solver_challenge():
    results = []
    for nonzero in (False, True):
        context, frames, attitudes, model, forces, sources, _ = challenge.fixture(nonzero, 6)
        captured = []
        actual = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero else (F(0),)*3
        fixed = challenge.temporal_source.consistency_witness(sources)
        beta = challenge.lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
        box = challenge.lift.rounded_box(-beta, beta)
        seen = set()
        def witness(program, state, frame):
            captured.append((state, frame))
            fixed(program, state, frame)
            for k, bounds in enumerate(program.bounds):
                if bounds == box and k not in seen:
                    value = actual[len(seen) % 3]; seen.add(k)
                    program.row({k: 1}, challenge.lift.rounded_box(value, value))
        started = time.perf_counter()
        program, current, _ = challenge.history.build(context, frames, attitudes, model, forces, 30,
                                                      challenge.norm.NormProgram, witness=witness)
        reports = [spans.constrain(program, state, frame, context, attitudes, model) for state, frame in captured]
        program.solve({current[0]: 1})
        results.append({"nonzero_attitude_error": nonzero, "consistent": True,
                        "extra_span_rows": sum(r["added_rows"] for r in reports),
                        "elapsed_s": time.perf_counter()-started})
    return {"kind": "gyro_span_closed_form_consistency_not_qualification", "results": results,
            "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    if "--solver-challenge" in sys.argv: print(json.dumps(solver_challenge(), allow_nan=False))
    else: unittest.main()

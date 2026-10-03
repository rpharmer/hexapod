"""Forward, stop and turn IMU shadow trial on the production gait test path."""
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hexapod-server/tools"), str(ROOT / "hexapod-common/python"),
                str(ROOT / "hexapod-pi-bridge/tools")]

from imu_physics_velocity_shadow import (PhysicsKinematicsFrame, PhysicsSimObservationFeed,
                                          PhysicsVelocitySettings, _rpy_quaternion)
from imu_shadow import rotate
from imu_velocity_shadow import DirectVelocityShadowEstimator

WALK_TEST = sys.argv[1] if len(sys.argv) > 1 else None
PHASES = ("forward_walk:stand", "forward_walk:motion",
          "turn_in_place:stand", "turn_in_place:motion")
MAX_CONDITIONAL_TILT_ERROR_DEG = 3.0  # Test-local integration screen, not sensor confidence.


def capture():
    env = dict(os.environ)
    env["HEXAPOD_IMU_DYNAMIC_TRACE"] = "1"
    env["HEXAPOD_WALK_TEST_STEP_LIMIT"] = "800"
    env["HEXAPOD_WALK_TEST_SOLVER_MODE"] = "pinocchio-proximal"
    run = subprocess.run([WALK_TEST], env=env, capture_output=True,
                         text=True, timeout=120, check=True)
    prefix = "@imu_dynamic "
    records = [json.loads(line[len(prefix):]) for line in run.stdout.splitlines()
               if line.startswith(prefix)]
    if not records:
        raise ValueError("walk harness produced no IMU motion trace")
    return records


def body_up(rpy):
    q = _rpy_quaternion(tuple(rpy))
    return rotate((q[0], -q[1], -q[2], -q[3]), (0., 0., 1.))


def score(records, dropout=(), outlier_after_ms=None):
    source = PhysicsSimObservationFeed(PhysicsVelocitySettings(
        point_server_body_m=(0., 0., 0.), velocity_drop_windows_ms=dropout,
        imu_interval_average=True, velocity_jitter_ms=3., seed=19))
    estimator = DirectVelocityShadowEstimator()
    counts = {phase: dict(polls=0, tilt_valid=0, max_tilt_error_deg=0.) for phase in PHASES}
    snapshots = []
    timings = []
    outlier_injected = rejection_seen = recovered_after_outlier = False
    last_result = None
    for raw in records:
        frame = PhysicsKinematicsFrame.from_server_bridge_trace(raw)
        source.push(frame)
        # The walk harness uses the production 5 ms bus cadence (200 Hz).
        now = frame.acquisition_ms
        imu, velocity = source.poll(now)
        if outlier_after_ms is not None and not outlier_injected:
            changed = []
            for packet in velocity:
                if packet.acquisition_ms >= outlier_after_ms and not outlier_injected:
                    v = packet.velocity_world_mps
                    packet = replace(packet, velocity_world_mps=(v[0]+2., v[1], v[2]))
                    outlier_injected = True
                changed.append(packet)
            velocity = tuple(changed)
        start = time.perf_counter()
        result = estimator.observe_simulated(imu, now, velocity)
        last_result = result
        timings.append((time.perf_counter()-start)*1000)
        if outlier_injected and result["reason"] == "velocity_innovation_rejected":
            rejection_seen = True
        if rejection_seen and result["tilt_valid"]:
            recovered_after_outlier = True
        phase = raw["phase"]
        counts[phase]["polls"] += 1
        counts[phase]["tilt_valid"] += result["tilt_valid"]
        if result["tilt_valid"]:
            if imu is None or not imu.recent(now) or not result["velocity_aiding_valid"]:
                raise AssertionError("tilt published without fresh IMU and velocity aiding")
            estimate = result["quaternion_wxyz"]
            up = rotate((estimate[0], -estimate[1], -estimate[2], -estimate[3]), (0., 0., 1.))
            truth = body_up(raw["rpy_server_rad"])
            dot = sum(a*b for a,b in zip(up, truth))
            error = math.degrees(math.acos(max(-1., min(1., dot))))
            counts[phase]["max_tilt_error_deg"] = max(counts[phase]["max_tilt_error_deg"], error)
        if result["heading_valid"] or result["qualified_for_control"]:
            raise AssertionError("test-only motion promoted heading or control qualification")
        snapshots.append((phase, now, result["tilt_valid"], result["velocity_aiding_valid"]))
    timings.sort()
    diagnostics = dict(outlier_injected=outlier_injected,
        innovation_rejected=rejection_seen, recovered_after_outlier=recovered_after_outlier,
        nis_mean=last_result.get("velocity_nis_mean"),
        nis_count=last_result.get("velocity_nis_count"))
    return counts, snapshots, source.counts, timings[int(.99*(len(timings)-1))], diagnostics


class DynamicPhysicsVelocityTests(unittest.TestCase):
    @unittest.skipUnless(WALK_TEST and os.environ.get("HEXAPOD_PHYSICS_SIM_EXE"),
                         "live walk harness and simulator not explicitly provided")
    def test_forward_stop_turn_and_motion_dropout(self):
        records = capture()
        phases = [raw["phase"] for raw in records]
        self.assertEqual(tuple(dict.fromkeys(phases)), PHASES)
        self.assertEqual(len(records), 2400)
        self.assertAlmostEqual(records[1]["acquisition_ms"] - records[0]["acquisition_ms"], 5.)
        self.assertEqual([raw["sequence"] for raw in records],
                         list(range(records[0]["sequence"], records[0]["sequence"]+len(records))))
        self.assertTrue(all(raw["imu_valid"] for raw in records))
        self.assertTrue(all(raw["solver_status"] in ("Healthy", "RecoveredRetry") for raw in records))
        by_phase = {phase: [raw for raw in records if raw["phase"] == phase] for phase in PHASES}
        forward = by_phase["forward_walk:motion"]
        turn = by_phase["turn_in_place:motion"]
        forward_dx = forward[-1]["position_server_world_m"][0] - forward[0]["position_server_world_m"][0]
        turn_yaw = turn[-1]["rpy_server_rad"][2] - turn[0]["rpy_server_rad"][2]
        self.assertGreater(abs(forward_dx), .005)
        self.assertGreater(abs(turn_yaw), .01)

        baseline, _, base_source, p99_ms, base_diagnostics = score(records)
        for phase in PHASES:
            self.assertGreater(baseline[phase]["tilt_valid"], 0, phase)
            self.assertLess(baseline[phase]["max_tilt_error_deg"],
                            MAX_CONDITIONAL_TILT_ERROR_DEG, phase)
        for phase in ("forward_walk:motion", "turn_in_place:motion"):
            self.assertGreaterEqual(baseline[phase]["tilt_valid"], .95*baseline[phase]["polls"])
        self.assertEqual(base_source["velocity_dropped"], 0)

        forward_start = forward[0]["acquisition_ms"]
        drop_start, drop_end = forward_start+250., forward_start+600.
        challenged, snapshots, challenged_source, _, _ = score(records, ((drop_start, drop_end),))
        self.assertGreater(challenged_source["velocity_dropped"], 0)
        self.assertTrue(any(phase == "forward_walk:motion" and drop_start+220 <= t < drop_end
                            and not tilt and not aiding for phase,t,tilt,aiding in snapshots))
        self.assertTrue(any(phase == "forward_walk:motion" and t >= drop_end+80 and tilt
                            for phase,t,tilt,_ in snapshots))
        self.assertLess(challenged["forward_walk:motion"]["tilt_valid"],
                        baseline["forward_walk:motion"]["tilt_valid"])
        for phase in PHASES:
            self.assertLess(challenged[phase]["max_tilt_error_deg"],
                            MAX_CONDITIONAL_TILT_ERROR_DEG, phase)
        _, _, _, _, outlier = score(records, outlier_after_ms=forward_start+400.)
        self.assertTrue(outlier["outlier_injected"])
        self.assertTrue(outlier["innovation_rejected"])
        self.assertTrue(outlier["recovered_after_outlier"])
        self.assertGreater(base_diagnostics["nis_count"], 0)
        print("IMU dynamic shadow: " + json.dumps({
            "forward_dx_m": round(forward_dx, 4), "turn_yaw_rad": round(turn_yaw, 4),
            "baseline": baseline, "dropout": challenged,
            "velocity_dropped": challenged_source["velocity_dropped"],
            "baseline_velocity_nis_mean": base_diagnostics["nis_mean"],
            "outlier_rejected_and_recovered": outlier["recovered_after_outlier"],
            "python_shadow_p99_ms": round(p99_ms, 3),
            "heading_valid": False, "qualified_for_control": False}, sort_keys=True))


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])

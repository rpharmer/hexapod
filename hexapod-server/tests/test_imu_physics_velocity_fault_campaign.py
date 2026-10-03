"""Repeated live-gait shadow trials with deliberately mislabelled velocity data.

These are diagnostic, test-only observations. A successful CTest does not
qualify the estimator, its uncertainty, or any physical velocity source.
"""
from collections import Counter
from dataclasses import replace
import json
import math
import os
import sys
import time
import unittest

from test_imu_physics_velocity_motion import (MAX_CONDITIONAL_TILT_ERROR_DEG,
    PHASES, body_up, capture, PhysicsKinematicsFrame, PhysicsSimObservationFeed,
    PhysicsVelocitySettings, DirectVelocityShadowEstimator, rotate)
from imu_physics_velocity_shadow import _rpy_quaternion
from imu_velocity_shadow import VelocityFusionSettings


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[int(fraction*(len(ordered)-1))]


def replay(records, seed, challenge="baseline", collect_stream=False, fusion_settings=None):
    """Feed identical completed plant states through independent sampled streams."""
    if challenge not in ("baseline", "biased_velocity", "reversed_forward",
                         "clock_ahead_15ms", "source_restart"):
        raise ValueError("unknown shadow challenge")
    source = PhysicsSimObservationFeed(PhysicsVelocitySettings(
        point_server_body_m=(0., 0., 0.), imu_interval_average=True,
        velocity_jitter_ms=3., seed=seed))
    estimator = DirectVelocityShadowEstimator(fusion=fusion_settings)
    forward = next(raw["acquisition_ms"] for raw in records
                   if raw["phase"] == "forward_walk:motion")
    fault_start = forward + 500.
    phase_counts = {phase: dict(polls=0, valid=0, max_rejection_streak=0,
                               max_tilt_error_deg=0.,
                               tilt_over_3deg_published=0, velocity_over_0p05_published=0,
                               max_velocity_error_mps=0., exposed_valid=0) for phase in PHASES}
    reasons = Counter()
    bad_tilt_samples = []
    packets_injected = 0
    first_withheld_after_restart = False
    restarted = False
    stream = [] if collect_stream else None
    samples_ms = []
    final = None
    for raw in records:
        frame = PhysicsKinematicsFrame.from_server_bridge_trace(raw)
        now = frame.acquisition_ms
        if challenge == "source_restart" and not restarted and now >= fault_start:
            source.restart(now)
            restarted = True
        source.push(frame)
        imu, velocity = source.poll(now)
        if challenge in ("biased_velocity", "reversed_forward", "clock_ahead_15ms"):
            changed = []
            for packet in velocity:
                if packet.acquisition_ms >= fault_start:
                    if challenge == "biased_velocity":
                        v = packet.velocity_world_mps
                        packet = replace(packet, velocity_world_mps=(v[0]+.12, v[1], v[2]))
                    elif challenge == "reversed_forward":
                        v = packet.velocity_world_mps
                        packet = replace(packet, velocity_world_mps=(-v[0], v[1], v[2]))
                    else:
                        # Keep the receipt time truthful and causal: source delay
                        # is 17-23 ms, so a +15 ms acquisition offset has arrived.
                        packet = replace(packet, acquisition_ms=packet.acquisition_ms+15.)
                    packets_injected += 1
                changed.append(packet)
            velocity = tuple(changed)
        if stream is not None:
            stream.append((imu, now, velocity))
        start = time.perf_counter()
        result = estimator.observe_simulated(imu, now, velocity)
        samples_ms.append(1000*(time.perf_counter()-start))
        final = result
        phase = raw["phase"]
        bucket = phase_counts[phase]
        bucket["polls"] += 1
        bucket["valid"] += result["tilt_valid"]
        bucket["max_rejection_streak"] = max(bucket["max_rejection_streak"],
                                             result["velocity_rejection_streak"])
        reasons[result["reason"]] += 1
        if restarted and now >= fault_start and not result["tilt_valid"]:
            first_withheld_after_restart = True
        if result["tilt_valid"]:
            if imu is None or not imu.recent(now) or not result["velocity_aiding_valid"]:
                raise AssertionError("tilt published without fresh IMU and velocity aiding")
            estimate = result["quaternion_wxyz"]
            up = rotate((estimate[0], -estimate[1], -estimate[2], -estimate[3]),
                        (0., 0., 1.))
            truth = body_up(raw["rpy_server_rad"])
            dot = sum(a*b for a, b in zip(up, truth))
            error = math.degrees(math.acos(max(-1., min(1., dot))))
            bucket["max_tilt_error_deg"] = max(bucket["max_tilt_error_deg"], error)
            true_velocity = rotate(_rpy_quaternion(tuple(raw["rpy_server_rad"])),
                                   tuple(raw["linear_velocity_server_body_mps"]))
            velocity_error = math.dist(result["velocity_world_mps"], true_velocity)
            bucket["max_velocity_error_mps"] = max(
                bucket["max_velocity_error_mps"], velocity_error)
            if now >= fault_start+100.:
                bucket["exposed_valid"] += 1
                bucket["tilt_over_3deg_published"] += error > MAX_CONDITIONAL_TILT_ERROR_DEG
                bucket["velocity_over_0p05_published"] += velocity_error > .05
                if error > MAX_CONDITIONAL_TILT_ERROR_DEG and len(bad_tilt_samples) < 16:
                    bad_tilt_samples.append(dict(phase=phase, acquisition_ms=now,
                        tilt_error_deg=round(error, 3),
                        body_speed_mps=round(math.hypot(*raw["linear_velocity_server_body_mps"]), 3),
                        gyro_radps=round(math.hypot(*raw["gyro_server_body_radps"]), 3),
                        accel_mps2=round(math.hypot(*raw["accel_server_body_mps2"]), 3),
                        velocity_innovation_nis=result.get("velocity_innovation_nis"),
                        velocity_updates=result.get("velocity_updates"),
                        source_epoch=result["source_epoch"]))
        if result["heading_valid"] or result["qualified_for_control"]:
            raise AssertionError("test-only estimate promoted heading or control qualification")
    return dict(challenge=challenge, seed=seed, phases=phase_counts,
                packets_injected=packets_injected, source=dict(source.counts),
                restart_withheld=first_withheld_after_restart,
                turn_recovery_below_95pct=(phase_counts["turn_in_place:motion"]["valid"]
                    < .95*phase_counts["turn_in_place:motion"]["polls"]),
                last_epoch=final["source_epoch"],
                velocity_rejections=final.get("velocity_rejections", 0),
                nis_mean=final.get("velocity_nis_mean"),
                nis_count=final.get("velocity_nis_count", 0),
                bad_tilt_samples=bad_tilt_samples,
                reasons=dict(reasons), estimator_p99_ms=percentile(samples_ms, .99)), stream


def benchmark_estimator(stream, repeats=3):
    """Time only estimator calls on prepared packets, without sim/feed/scoring."""
    durations = []
    for _ in range(repeats):
        estimator = DirectVelocityShadowEstimator()
        for imu, now, velocity in stream:
            start = time.perf_counter()
            estimator.observe_simulated(imu, now, velocity)
            durations.append(1000*(time.perf_counter()-start))
    return dict(samples=len(durations), p50_ms=round(percentile(durations, .50), 3),
                p99_ms=round(percentile(durations, .99), 3),
                max_ms=round(max(durations), 3),
                over_5ms=sum(value >= 5. for value in durations))


class DynamicPhysicsFaultCampaign(unittest.TestCase):
    @unittest.skipUnless(os.environ.get("HEXAPOD_PHYSICS_SIM_EXE") and len(sys.argv) > 1,
                         "live walk harness and simulator not explicitly provided")
    def test_three_live_runs_and_fault_challenges(self):
        results = []
        for run_index, seed in enumerate((19, 37, 71), 1):
            start = time.perf_counter()
            records = capture()
            capture_seconds = time.perf_counter()-start
            self.assertEqual(len(records), 2400)
            self.assertEqual(tuple(dict.fromkeys(raw["phase"] for raw in records)), PHASES)
            self.assertTrue(all(raw["imu_valid"] and raw["solver_status"] in
                                ("Healthy", "RecoveredRetry") for raw in records))
            forward = [raw for raw in records if raw["phase"] == "forward_walk:motion"]
            turn = [raw for raw in records if raw["phase"] == "turn_in_place:motion"]
            forward_dx = (forward[-1]["position_server_world_m"][0]
                          - forward[0]["position_server_world_m"][0])
            turn_yaw = turn[-1]["rpy_server_rad"][2] - turn[0]["rpy_server_rad"][2]
            self.assertGreater(abs(forward_dx), .005)
            self.assertGreater(abs(turn_yaw), .01)
            baseline, stream = replay(records, seed, collect_stream=True)
            baseline["capture_seconds"] = round(capture_seconds, 3)
            baseline["estimator_only"] = benchmark_estimator(stream)
            self.assertEqual(baseline["reasons"].get("velocity_source_quarantined", 0), 0)
            for phase in PHASES:
                bucket = baseline["phases"][phase]
                self.assertLess(bucket["max_tilt_error_deg"],
                                MAX_CONDITIONAL_TILT_ERROR_DEG, (run_index, phase))
            for phase in ("forward_walk:motion", "turn_in_place:motion"):
                bucket = baseline["phases"][phase]
                self.assertGreaterEqual(bucket["valid"], .95*bucket["polls"],
                                        (run_index, phase))
            trials = [baseline]
            for challenge in ("biased_velocity", "reversed_forward",
                              "clock_ahead_15ms", "source_restart"):
                result, _ = replay(records, seed, challenge)
                trials.append(result)
                if result["bad_tilt_samples"]:
                    print("IMU velocity bad-tilt sample: " + json.dumps(dict(
                        run=run_index, challenge=challenge,
                        samples=result["bad_tilt_samples"]), sort_keys=True), flush=True)
                if challenge != "source_restart":
                    self.assertGreater(result["packets_injected"], 0)
                else:
                    self.assertEqual(result["source"]["source_restarts"], 1)
                    self.assertEqual(result["last_epoch"], 2)
                    self.assertTrue(result["restart_withheld"])
                    self.assertLess(result["phases"]["forward_walk:motion"]["valid"],
                                    baseline["phases"]["forward_walk:motion"]["valid"])
                    # A contact-disturbed stand may offer no trustworthy quiet
                    # window; withholding is safer than forcing rebootstrap.
                    # Clean quiet-epoch recovery is checked by the replay unit test.
                    self.assertEqual(sum(phase["tilt_over_3deg_published"]
                                         for phase in result["phases"].values()), 0)
                if challenge == "reversed_forward":
                    self.assertGreater(result["velocity_rejections"],
                                       baseline["velocity_rejections"])
                    self.assertLess(result["phases"]["forward_walk:motion"]["valid"],
                                    baseline["phases"]["forward_walk:motion"]["valid"])
                    self.assertGreater(result["reasons"].get("velocity_source_quarantined", 0), 0)
                    self.assertEqual(sum(phase["tilt_over_3deg_published"]
                                         for phase in result["phases"].values()), 0)
            results.append(dict(run=run_index, seed=seed,
                                forward_dx_m=round(forward_dx, 4),
                                turn_yaw_rad=round(turn_yaw, 4), trials=trials))
            print("IMU velocity fault campaign: " + json.dumps(results[-1], sort_keys=True),
                  flush=True)
        self.assertEqual(len(results), 3)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])

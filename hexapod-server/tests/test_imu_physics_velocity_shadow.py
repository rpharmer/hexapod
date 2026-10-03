"""Physics-sim point-velocity feed: frame, timing and safety boundaries."""
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
CAPTURE = sys.argv[1] if len(sys.argv) > 1 else None
sys.path[:0] = [str(ROOT / "hexapod-server/tools"), str(ROOT / "hexapod-common/python"),
                str(ROOT / "hexapod-pi-bridge/tools")]

from imu_physics_velocity_shadow import (PhysicsKinematicsFrame, PhysicsSimObservationFeed,
                                          PhysicsVelocitySettings, _server)
from imu_shadow import rotate
from imu_velocity_shadow import DirectVelocityShadowEstimator


def frame(t, sequence=None, **changes):
    base = PhysicsKinematicsFrame(float(t), int(sequence if sequence is not None else t/5+1),
        (1., 0., 0., 0.), (0., 0., 0.), (0., 0., 0.), (0., 0., 0.), (0., 0., 0.),
        (0., -9.80665, 0.))
    return replace(base, **changes)


class PhysicsVelocityTests(unittest.TestCase):
    def test_reflected_world_and_axial_rate_at_offset_point(self):
        sample = frame(0, linear_velocity_sim_world_mps=(1., 2., 3.),
                       angular_velocity_sim_world_radps=(0., 2., 0.))
        # Server body +X is sim -Z. omega x (-Z) is sim -X.
        velocity = sample.point_velocity_server_world((.05, 0., 0.))
        self.assertEqual(velocity, (-3., .9, 2.))
        accel, gyro = sample.imu_server_body((.05, 0., 0.))
        self.assertEqual(gyro, (0., 0., -2.))
        self.assertAlmostEqual(accel[0], -.2)
        self.assertAlmostEqual(accel[2], 9.80665)

    def test_rotation_and_angular_acceleration_use_body_point(self):
        q = (math.cos(math.pi/4), 0., math.sin(math.pi/4), 0.)
        sample = frame(0, orientation_wxyz=q,
                       angular_velocity_sim_world_radps=(0., 1., 0.),
                       angular_acceleration_sim_world_radps2=(0., 2., 0.))
        velocity = sample.point_velocity_server_world((.1, 0., 0.))
        self.assertAlmostEqual(math.hypot(*velocity), .1)
        accel, gyro = sample.imu_server_body((.1, 0., 0.))
        self.assertAlmostEqual(gyro[2], -1.)
        self.assertAlmostEqual(accel[0], -.1)
        self.assertAlmostEqual(accel[1], -.2)

    def test_production_bridge_com_trace_round_trip(self):
        q = (math.cos(math.pi/4), 0., math.sin(math.pi/4), 0.)
        original = frame(5, orientation_wxyz=q,
            linear_velocity_sim_world_mps=(1., 2., 3.),
            angular_velocity_sim_world_radps=(0., .4, 0.),
            linear_acceleration_sim_world_mps2=(.2, -.3, .1))
        q_server = (q[0], q[3], -q[1], -q[2])
        inverse = (q_server[0], *(-v for v in q_server[1:]))
        body_velocity = rotate(inverse, _server(original.linear_velocity_sim_world_mps))
        accel, gyro = original.imu_server_body((0., 0., 0.))
        record = dict(phase="forward_walk:motion", acquisition_ms=5., sequence=2,
            position_server_world_m=[0., 0., .14], rpy_server_rad=[0., 0., -math.pi/2],
            linear_velocity_server_body_mps=list(body_velocity),
            gyro_server_body_radps=list(gyro), accel_server_body_mps2=list(accel),
            imu_valid=True, solver_status="Healthy")
        reconstructed = PhysicsKinematicsFrame.from_server_bridge_trace(record)
        for a, b in zip(reconstructed.point_velocity_server_world((0., 0., 0.)),
                        original.point_velocity_server_world((0., 0., 0.))):
            self.assertAlmostEqual(a, b)
        for a, b in zip(reconstructed.imu_server_body((0., 0., 0.))[0], accel):
            self.assertAlmostEqual(a, b)
        with self.assertRaises(ValueError):
            PhysicsKinematicsFrame.from_server_bridge_trace({**record, "truth_pose": [0, 0, 0]})

    def test_separate_sampled_streams_delays_and_expiry(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(point_server_body_m=(.05, 0., 0.),
            imu_delay_ms=5., velocity_delay_ms=20., velocity_noise_std_mps=0.))
        states = []
        for t in range(0, 405, 5):
            source.push(frame(t))
            imu, velocity = source.poll(t)
            states.append((t, imu, velocity))
        self.assertIsNone(states[0][1])
        self.assertEqual(states[0][2], ())
        self.assertEqual(states[1][1].acquisition_time_ms, 0.)
        self.assertEqual(states[3][2], ())
        self.assertEqual(states[4][2][0].acquisition_ms, 0.)
        self.assertEqual(states[4][2][0].delivered_ms, 20.)
        self.assertNotEqual(states[4][1].identity, states[4][2][0].identity)
        self.assertEqual(states[4][2][0].world_frame_id, "physics-sim-server-world-v1")
        self.assertEqual(source.counts["velocity_acquired"], 11)
        self.assertEqual(source.counts["imu_acquired"], 21)

    def test_interval_imu_report_integrates_substeps_before_delivery(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(
            imu_interval_average=True, imu_delay_ms=5.,
            velocity_noise_std_mps=0.))
        for t in (0, 5, 10, 15, 20):
            sample = frame(t, linear_acceleration_sim_world_mps2=
                           (4., 0., 0.) if t == 5 else (0., 0., 0.))
            source.push(sample)
            imu, _ = source.poll(t)
            self.assertIsNone(imu)
        imu, _ = source.poll(25)
        self.assertEqual(imu.acquisition_time_ms, 0.)
        self.assertEqual(imu.observed_monotonic_ms, 25.)
        self.assertAlmostEqual(imu.accel_mps2[1], 1.)
        self.assertAlmostEqual(imu.accel_mps2[2], 9.80665)
        self.assertEqual(source.counts["imu_acquired"], 1)

    def test_interval_imu_report_splits_irregular_frames_and_restart_discards_partial(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(
            imu_interval_average=True, imu_delay_ms=0., velocity_noise_std_mps=0.))
        for t in (0, 12, 28, 40):
            source.push(frame(t, linear_acceleration_sim_world_mps2=(2., 0., 0.)))
            imu, _ = source.poll(t)
        self.assertEqual(source.counts["imu_acquired"], 2)
        self.assertEqual(imu.acquisition_time_ms, 20.)
        self.assertAlmostEqual(imu.accel_mps2[1], 2.)
        source.push(frame(47, linear_acceleration_sim_world_mps2=(6., 0., 0.)))
        source.poll(47)
        source.restart(47.)
        source.push(frame(50, linear_acceleration_sim_world_mps2=(0., 0., 0.)))
        source.poll(50)
        source.push(frame(70, linear_acceleration_sim_world_mps2=(4., 0., 0.)))
        imu, _ = source.poll(70)
        self.assertEqual(imu.identity.epoch, 2)
        self.assertEqual(imu.acquisition_time_ms, 50.)
        self.assertAlmostEqual(imu.accel_mps2[1], 4.)

    def test_estimator_sees_only_observations_and_never_promotes_heading(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(velocity_noise_std_mps=0.))
        estimator = DirectVelocityShadowEstimator()
        valid = 0
        for t in range(0, 605, 5):
            source.push(frame(t))
            imu, velocity = source.poll(t)
            result = estimator.observe_simulated(imu, t, velocity)
            valid += result["tilt_valid"]
            self.assertFalse(result["qualified_for_control"])
            self.assertFalse(result["heading_valid"])
        self.assertGreater(valid, 20)
        self.assertEqual(result["estimate_frame"], "simulated_server_inertial_world")
        self.assertEqual(result["velocity_world_frame_id"], "physics-sim-server-world-v1")
        self.assertNotIn("body_position", result)

    def test_invalid_sim_step_is_not_used_and_stream_expires(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(velocity_noise_std_mps=0.))
        for t in range(0, 205, 5):
            source.push(frame(t))
            source.poll(t)
        for t in range(205, 505, 5):
            source.push(frame(t, solver_status="HeldLastGood"))
            imu, velocity = source.poll(t)
            self.assertIsNone(imu)
            self.assertEqual(velocity, ())
        self.assertGreater(source.counts["invalid_frames"], 0)
        self.assertEqual(source.counts["source_restarts"], 1)
        self.assertGreater(source.counts["pending_discarded"], 0)
        source.push(frame(505))
        recovered_imu, velocity = source.poll(525)
        self.assertEqual(len(velocity), 1)
        self.assertEqual(velocity[0].acquisition_ms, 505.)
        self.assertEqual(velocity[0].identity.epoch, 2)
        self.assertEqual(recovered_imu.identity.epoch, 2)

    def test_explicit_sensor_restart_discards_old_epoch_without_invalidating_plant(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(velocity_noise_std_mps=0.))
        for t in range(0, 205, 5):
            source.push(frame(t))
            source.poll(t)
        source.restart(205.)
        self.assertEqual(source.counts["source_restarts"], 1)
        self.assertGreater(source.counts["pending_discarded"], 0)
        source.push(frame(205))
        imu, velocity = source.poll(205)
        self.assertIsNone(imu)
        self.assertEqual(velocity, ())
        source.push(frame(210))
        imu, velocity = source.poll(210)
        self.assertEqual(imu.identity.epoch, 2)
        for t in range(215, 230, 5):
            source.push(frame(t))
            imu, velocity = source.poll(t)
        self.assertEqual(len(velocity), 1)
        self.assertEqual(velocity[0].identity.epoch, 2)
        self.assertEqual(velocity[0].acquisition_ms, 205.)
        with self.assertRaises(ValueError):
            source.restart(200.)

    def test_velocity_dropout_withholds_then_recovers_without_changing_imu_clock(self):
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(
            velocity_noise_std_mps=0., velocity_jitter_ms=5.,
            velocity_drop_windows_ms=((240., 520.),)))
        estimator = DirectVelocityShadowEstimator()
        snapshots = {}
        seen_sequences = []
        for t in range(0, 805, 5):
            source.push(frame(t))
            imu, velocity = source.poll(t)
            seen_sequences.extend(packet.sequence for packet in velocity)
            snapshots[t] = estimator.observe_simulated(imu, t, velocity)
        self.assertTrue(snapshots[200]["tilt_valid"])
        self.assertFalse(snapshots[500]["velocity_aiding_valid"])
        self.assertFalse(snapshots[500]["tilt_valid"])
        self.assertTrue(snapshots[600]["tilt_valid"])
        self.assertGreater(source.counts["velocity_dropped"], 0)
        self.assertGreater(max(b-a for a, b in zip(seen_sequences, seen_sequences[1:])), 1)
        self.assertEqual(snapshots[600]["velocity_world_frame_id"], "physics-sim-server-world-v1")

    def test_bad_frames_and_clock_regressions_fail_closed(self):
        with self.assertRaises(ValueError): frame(0, orientation_wxyz=(0., 0., 0., 0.))
        with self.assertRaises(ValueError): frame(0, linear_velocity_sim_world_mps=(math.nan, 0., 0.))
        source = PhysicsSimObservationFeed()
        source.push(frame(0))
        source.poll(0)
        with self.assertRaises(ValueError): source.push(frame(0))
        with self.assertRaises(ValueError): source.poll(0)
        with self.assertRaises(ValueError): source.push(frame(1, solver_status="not_a_status"))

    @unittest.skipUnless(os.environ.get("HEXAPOD_PHYSICS_SIM_EXE") and CAPTURE,
                         "live simulator executable not explicitly provided")
    def test_live_pinocchio_states_feed_simulated_observations(self):
        result = subprocess.run([CAPTURE, os.environ["HEXAPOD_PHYSICS_SIM_EXE"]],
                                capture_output=True, text=True, timeout=75, check=True)
        records = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertEqual(len(records), 480)
        self.assertEqual([record["sequence"] for record in records], list(range(1, 481)))
        source = PhysicsSimObservationFeed(PhysicsVelocitySettings(
            point_server_body_m=(.05, .01, .02), velocity_noise_std_mps=.002, seed=7))
        estimator = DirectVelocityShadowEstimator(point=(.05, .01, .02))
        moving = accepted = valid = 0
        tilt_errors = []
        for record in records:
            sample = PhysicsKinematicsFrame(**{
                key: tuple(value) if isinstance(value, list) else value for key, value in record.items()})
            moving += math.hypot(*sample.linear_velocity_sim_world_mps) > .001
            accepted += sample.accepted
            source.push(sample)
            imu, velocity = source.poll(sample.acquisition_ms)
            self.assertTrue(all(packet.acquisition_ms <= sample.acquisition_ms for packet in velocity))
            snapshot = estimator.observe_simulated(imu, sample.acquisition_ms, velocity)
            valid += snapshot["tilt_valid"]
            if snapshot["tilt_valid"]:
                # Scoring truth stays here, outside the estimator's input.
                w, x, y, z = sample.orientation_wxyz
                truth = (w, z, -x, -y)  # reflected C R C^T quaternion
                estimate = snapshot["quaternion_wxyz"]
                true_up = rotate((truth[0], *(-v for v in truth[1:])), (0., 0., 1.))
                estimated_up = rotate((estimate[0], *(-v for v in estimate[1:])), (0., 0., 1.))
                dot = sum(a*b for a, b in zip(true_up, estimated_up))
                tilt_errors.append(math.acos(max(-1., min(1., dot))))
            self.assertFalse(snapshot["heading_valid"])
            self.assertFalse(snapshot["qualified_for_control"])
            self.assertNotIn("body_position", snapshot)
        self.assertGreater(moving, 0)
        self.assertGreater(accepted, 400)
        self.assertGreater(source.counts["velocity_delivered"], 30)
        self.assertGreater(valid, 0)
        self.assertLess(max(tilt_errors), math.radians(10))
        print(f"live physics IMU/velocity: accepted={accepted}/480 "
              f"velocity_packets={source.counts['velocity_delivered']} "
              f"tilt_valid={valid}/480 peak_tilt_error_deg={math.degrees(max(tilt_errors)):.3f} "
              "heading_valid=0 control_qualified=0")


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])

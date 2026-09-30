#!/usr/bin/env python3
"""Direct-velocity shadow algebra, causality, and negative-gate tests."""
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"hexapod-server/tools"),str(ROOT/"hexapod-common/python"),
              str(ROOT/"hexapod-pi-bridge/tools")]
from imu_noise_shadow import NoiseSettings
from imu_shadow import increment, multiply, normalise
from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_timing_campaign import PROFILES, Settings, SimulatedTimingSource, run_case
from imu_velocity_shadow import (DirectVelocityShadowEstimator, PointVelocityProgram,
    SimulatedVelocitySource, VelocityErrorState, VelocityFusionSettings,
    VelocityObservation, _fallback_sumprod, jacobian, mm, mv, solve_spd, transpose)


def tangent(q):
    theta=2*math.atan2(math.hypot(*q[1:]),q[0])
    magnitude=math.hypot(*q[1:])
    return tuple(theta*v/magnitude for v in q[1:]) if magnitude else (0.,0.,0.)


class DirectVelocityTests(unittest.TestCase):
    def test_small_matrix_products_match_portable_dot_path(self):
        left=[[math.sin(i*17+j) for j in range(18)] for i in range(18)]
        right=[[math.cos(i+j*13) for j in range(18)] for i in range(18)]
        product=mm(left,right)
        for i in range(18):
            for j in range(18):
                expected=_fallback_sumprod(left[i],tuple(row[j] for row in right))
                self.assertAlmostEqual(product[i][j],expected,delta=1e-12)
        vector=tuple(math.sin(i) for i in range(18))
        for actual,row in zip(mv(left,vector),left):
            self.assertAlmostEqual(actual,_fallback_sumprod(row,vector),delta=1e-12)

    def test_trajectory_is_independent_of_imu_and_truth_reference(self):
        point=(.05,.01,0.)
        program=PointVelocityProgram("rotating_translation",point)
        with patch("imu_timing_campaign.reference",side_effect=AssertionError("truth accessed")), \
             patch("imu_motion_shadow.VelocityMotionFixture.evidence",side_effect=AssertionError("analytic derivative accessed")):
            velocity=program.velocity(.5)
            source=SimulatedVelocitySource("rotating_translation",NoiseSettings(velocity_delay_ms=0),
                Settings(sensor_point_body_m=point),VelocityFusionSettings())
            packets=source.poll(80)
        self.assertEqual(len(packets),3)
        self.assertAlmostEqual(velocity[0],-.4*(math.sin(.2)*point[0]+math.cos(.2)*point[1]))
        self.assertEqual(packets[0].point_body_m,point)
        self.assertTrue(all(p.delivered_ms<=80 for p in packets))
        self.assertEqual(packets[0].frame,"analytic_inertial_world_assumed")

    def test_velocity_aid_arrives_without_future_endpoint_or_age_refresh(self):
        settings=Settings()
        source=SimulatedTimingSource(settings)
        velocity=SimulatedVelocitySource("smooth_acceleration",NoiseSettings(),settings,VelocityFusionSettings())
        estimator=DirectVelocityShadowEstimator()
        for now in range(0,40,5):
            result=estimator.observe_simulated(source.poll(now,"smooth_acceleration"),now,velocity.poll(now))
            self.assertFalse(result["estimate_available"])
        sample=source.poll(40,"smooth_acceleration")
        packets=velocity.poll(40)
        self.assertEqual(packets[0].acquisition_ms,0)
        self.assertEqual(packets[0].delivered_ms,40)
        estimator.observe_simulated(sample,40,packets)
        self.assertEqual(sample.acquisition_time_ms,40)
        self.assertEqual(sample.observed_monotonic_ms,40)
        self.assertEqual(sample.receipt_age_upper_ms,0)
        after=estimator.observe_simulated(sample,45,velocity.poll(45))
        self.assertFalse(after["estimate_available"])
        self.assertEqual(after["receipt_age_upper_ms"],5)

    def test_so3_jacobian_and_right_error_transition(self):
        phi=(.013,-.024,.031)
        jl=jacobian(phi)
        self.assertTrue(all(abs(a-b)<1e-12 for rowa,rowb in zip(jl,transpose(jacobian(tuple(-x for x in phi)))) for a,b in zip(rowa,rowb)))
        a=VelocityErrorState(VelocityFusionSettings(),NoiseSettings())
        a.q=normalise((.97,.15,.12,.08)); a.v=[.2,-.1,.3]
        a.ba=[.01,-.02,.03]; a.bg=[.02,.01,-.015]
        a.ea=[.02,-.01,.03]; a.eg=[.003,.001,-.002]
        accel=(.2,.5,9.7); gyro=(.3,-.2,.1); dt=.04
        matrix=a.transition(accel,gyro,dt)[0]
        nominal=a.copy(); nominal.propagate(accel,gyro,dt)
        eps=1e-6
        for column in range(18):
            b=a.copy()
            if column<3: b.v[column]+=eps
            elif column<6: b.q=normalise(multiply(b.q,increment(tuple(eps if i==column-3 else 0. for i in range(3)),1)))
            elif column<9: b.ba[column-6]+=eps
            elif column<12: b.bg[column-9]+=eps
            elif column<15: b.ea[column-12]+=eps
            else: b.eg[column-15]+=eps
            b.propagate(accel,gyro,dt)
            qerr=multiply((nominal.q[0],*(-x for x in nominal.q[1:])),b.q)
            observed=[*(b.v[i]-nominal.v[i] for i in range(3)),*tangent(qerr),
                *(b.ba[i]-nominal.ba[i] for i in range(3)),*(b.bg[i]-nominal.bg[i] for i in range(3)),
                *(b.ea[i]-nominal.ea[i] for i in range(3)),*(b.eg[i]-nominal.eg[i] for i in range(3))]
            for row in range(18): self.assertAlmostEqual(observed[row]/eps,matrix[row][column],delta=3e-5,
                msg=f"transition[{row},{column}]")

    def test_world_velocity_yaw_sensitivity_needs_horizontal_excitation(self):
        # This is local model sensitivity, not a qualified heading estimate.
        state=VelocityErrorState(VelocityFusionSettings(),NoiseSettings())
        quiet=state.transition((0.,0.,9.80665),(0.,0.,0.),.04)[0]
        excited=state.transition((1.5,0.,9.80665),(0.,0.,0.),.04)[0]
        self.assertLess(max(abs(quiet[row][5]) for row in range(3)),1e-12)
        self.assertAlmostEqual(excited[1][5],.06,delta=1e-10)

    def test_split_step_retains_held_input_correlation_and_covariance_symmetry(self):
        s=VelocityFusionSettings()
        noise=NoiseSettings()
        one=VelocityErrorState(s,noise); two=one.copy()
        accel=(.2,.1,9.8); gyro=(.2,.1,.05)
        one.propagate(accel,gyro,.04)
        two.propagate(accel,gyro,.02);two.propagate(accel,gyro,.02)
        for x,y in zip(one.v,two.v): self.assertAlmostEqual(x,y,delta=1e-10)
        self.assertAlmostEqual(sum((a-b)**2 for a,b in zip(one.q,two.q)),0,delta=1e-12)
        for i in range(18):
            self.assertAlmostEqual(one.p[i][i],two.p[i][i],delta=5e-5)
            for j in range(18): self.assertAlmostEqual(two.p[i][j],two.p[j][i],delta=1e-10)
        self.assertGreater(solve_spd([[two.p[i][j]+(1e-9 if i==j else 0) for j in range(18)] for i in range(18)],
            [1.]+[0.]*17)[0],0)

    def test_source_and_point_boundaries(self):
        physical=ImuSourceIdentity(ImuSourceKind.PHYSICAL_UNQUALIFIED,"test","0"*31+"1",1)
        with self.assertRaises(ValueError): VelocityObservation(physical,1,0,0,(0.,0.,0.))
        simulated=ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,"test","0"*31+"1",1)
        packet=VelocityObservation(simulated,1,0,0,(0.,0.,0.),declared_std_mps=.002)
        estimator=DirectVelocityShadowEstimator(point=(.05,0.,0.))
        with self.assertRaises(ValueError): estimator.observe_simulated(None,0,(packet,))
        with self.assertRaises(ValueError): DirectVelocityShadowEstimator().observe({},0)
        with self.assertRaises(ValueError): DirectVelocityShadowEstimator().observe_simulated(None,0,(
            VelocityObservation(simulated,1,0,20,(0.,0.,0.),declared_std_mps=.002),))
        with self.assertRaises(ValueError): VelocityObservation(simulated,1,0,0,
            (float("nan"),0.,0.),declared_std_mps=.002)
        with self.assertRaises(ValueError): VelocityObservation(simulated,1,0,0,(0.,0.,0.))
        with self.assertRaises(ValueError): VelocityObservation(simulated,1,0,0,(0.,0.,0.),
            declared_std_mps=.002,quality="invalid")
        with self.assertRaises(ValueError): VelocityObservation(simulated,1,0,0,(0.,0.,0.),
            declared_std_mps=.002,world_frame_id="body")
        with self.assertRaises(ValueError): VelocityObservation(simulated,1,0,0,(0.,0.,0.),
            declared_std_mps=.002,acquisition_clock="server_poll")
        with self.assertRaises(ValueError): VelocityFusionSettings(velocity_colored_rho=1)

    def test_repeated_post_bootstrap_disagreement_quarantines_source_epoch(self):
        identity=ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,"test","0"*31+"1",1)
        state=VelocityErrorState(VelocityFusionSettings(),NoiseSettings())
        state.gravity_bootstrapped=True
        for axis in range(3): state.p[axis][axis]=1e-4
        for i,t in enumerate((200.,240.,280.),1):
            packet=VelocityObservation(identity,i,t,t,(2.,0.,0.),declared_std_mps=.002)
            self.assertFalse(state.update_velocity(packet))
        self.assertTrue(state.source_quarantined)
        self.assertEqual(state.consecutive_rejections,3)
        self.assertEqual(state.copy().last_aiding_issue,"velocity_source_quarantined")
        good=VelocityObservation(identity,4,320.,320.,(0.,0.,0.),declared_std_mps=.002)
        self.assertFalse(state.update_velocity(good))
        self.assertFalse(state.aiding_healthy)
        self.assertEqual(state.last_aiding_issue,"velocity_source_quarantined")
        # A fresh epoch gets a fresh filter; a single bad packet cannot latch.
        replacement=VelocityErrorState(VelocityFusionSettings(),NoiseSettings(),restart_bootstrap=True)
        self.assertFalse(replacement.source_quarantined)
        replacement.gravity_bootstrapped=True
        for axis in range(3): replacement.p[axis][axis]=1e-4
        new_identity=ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,"test","0"*31+"1",2)
        new_packet=VelocityObservation(new_identity,1,400.,400.,(2.,0.,0.),declared_std_mps=.002)
        self.assertFalse(replacement.update_velocity(new_packet))
        self.assertFalse(replacement.source_quarantined)

    def test_restart_alignment_waits_for_low_gyro_and_speed(self):
        identity=ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,"test","0"*31+"1",2)
        state=VelocityErrorState(VelocityFusionSettings(),NoiseSettings(),restart_bootstrap=True)
        gravity=(0.,0.,9.80665)
        for i,t in enumerate((0.,40.,80.,120.),1):
            state.bootstrap_imu.append((t,gravity,(0.,0.,.2)))
            packet=VelocityObservation(identity,i,t,t,(0.,0.,0.),declared_std_mps=.002)
            self.assertFalse(state.try_stationary_bootstrap(packet,gravity))
        for i,t in enumerate((200.,240.,280.,320.),5):
            state.bootstrap_imu.append((t,gravity,(0.,0.,0.)))
            packet=VelocityObservation(identity,i,t,t,(0.,0.,.08),declared_std_mps=.002)
            self.assertFalse(state.try_stationary_bootstrap(packet,gravity))
        for i,t in enumerate((400.,440.,480.,520.),9):
            # A single 0.8 m/s² contact spike would create ~4.7° false tilt
            # if restart alignment used the last IMU frame instead of median.
            accel=(.8,0.,9.80665) if t==520. else gravity
            state.bootstrap_imu.append((t,accel,(0.,0.,0.)))
            packet=VelocityObservation(identity,i,t,t,(0.,0.,0.),declared_std_mps=.002)
            result=state.try_stationary_bootstrap(packet,accel)
        self.assertTrue(result)
        self.assertTrue(state.gravity_bootstrapped)
        q=state.q
        self.assertLess(2*math.degrees(math.acos(min(1.,max(-1.,q[0])))),1.)

    def test_original_gates_and_capacity_are_reported_not_hidden(self):
        for case in ("stand","static_tilt","tilt_rotation","yaw_turn","acceleration_stop",
                     "tilted_acceleration","smooth_acceleration","rotating_translation"):
            r=run_case(case,Settings(),estimator="direct-velocity",motion_evidence="point-velocity")
            self.assertTrue(r["accuracy_screen_passed"],(case,r))
            self.assertGreater(r["availability_fraction"],.95)
            self.assertEqual(r["stale_available_polls"],0)
        unreachable=run_case("accelerated_start",Settings(),estimator="direct-velocity",motion_evidence="point-velocity")
        self.assertEqual(unreachable["available_polls"],0)
        self.assertFalse(unreachable["accuracy_screen_passed"])
        self.assertFalse(unreachable["evaluation_checks"]["has_estimates"])
        late=run_case("stand",Settings(),estimator="direct-velocity",motion_evidence="point-velocity",
            noise_settings=NoiseSettings(velocity_delay_ms=500))
        self.assertEqual(late["available_polls"],0)
        self.assertFalse(late["accuracy_screen_passed"])

    def test_delay_restart_dropout_and_lever_arm(self):
        delay=run_case("smooth_acceleration",Settings(**PROFILES["delay"]),estimator="direct-velocity",motion_evidence="point-velocity")
        self.assertTrue(delay["accuracy_screen_passed"])
        self.assertGreater(delay["availability_fraction"],.45)
        offset=run_case("rotating_translation",Settings(sensor_point_body_m=(.05,0.,0.)),
            estimator="direct-velocity",motion_evidence="point-velocity")
        self.assertTrue(offset["accuracy_screen_passed"])
        for profile in ("dropout","restart"):
            r=run_case("rotating_translation",Settings(**PROFILES[profile]),estimator="direct-velocity",motion_evidence="point-velocity")
            # A longer bootstrap now withholds the uncertain transition rather
            # than manufacturing a passing result by moving the score window.
            self.assertTrue(r["accuracy_screen_passed"])
            self.assertLess(r["availability_fraction"],.7)
            self.assertTrue(r["evaluation_checks"]["finite_unit_estimates"])
            self.assertEqual(r["stale_available_polls"],0)

    def test_clock_order_and_gyro_bias_counterexamples(self):
        inaccurate=run_case("stand",Settings(gyro_bias_radps=(0.,0.,.01)),estimator="direct-velocity",motion_evidence="point-velocity")
        self.assertGreater(inaccurate["max_current_relative_yaw_error_deg"],2)
        self.assertFalse(inaccurate["accuracy_screen_passed"])
        altered=run_case("smooth_acceleration",Settings(),estimator="direct-velocity",motion_evidence="point-velocity",
            noise_settings=NoiseSettings(velocity_timestamp_offset_ms=-10,timestamp_uncertainty_ms=10))
        self.assertEqual(altered["stale_available_polls"],0)
        self.assertGreater(altered["velocity_source_counts"]["clock_discarded"],0)
        for key in ("finite_unit_estimates","no_stale_estimates"):
            self.assertTrue(altered["evaluation_checks"][key])

    def test_aiding_model_challenges_cannot_report_full_pass(self):
        for fusion in (VelocityFusionSettings(velocity_colored_rho=.9),
                       VelocityFusionSettings(velocity_outlier_mps=.5),
                       VelocityFusionSettings(velocity_drift_mps2=.1)):
            result=run_case("smooth_acceleration",Settings(),estimator="direct-velocity",
                motion_evidence="point-velocity",fusion_settings=fusion)
            self.assertFalse(result["evaluation_checks"]["white_zero_mean_velocity_assumption_met"])
            self.assertFalse(result["accuracy_screen_passed"])
        underreported=run_case("stand",Settings(),estimator="direct-velocity",
            motion_evidence="point-velocity",noise_settings=NoiseSettings(
                velocity_noise_std_mps=.02,velocity_noise_assumed_mps=.002))
        self.assertFalse(underreported["evaluation_checks"]["declared_velocity_noise_at_least_generated_std"])
        self.assertFalse(underreported["accuracy_screen_passed"])

    def test_false_stationarity_is_not_certified_by_two_agreeing_packets(self):
        # Deliberately dishonest auxiliary source: the IMU really accelerates
        # at startup, but every point-velocity packet claims to be stationary.
        with patch("imu_velocity_shadow.PointVelocityProgram.velocity",return_value=(0.,0.,0.)):
            result=run_case("accelerated_start",Settings(),estimator="direct-velocity",
                motion_evidence="point-velocity")
        self.assertGreater(result["available_polls"],0)
        self.assertGreater(result["max_current_tilt_error_deg"],8)
        self.assertGreater(result["conditional_tilt_envelope_violations"],0)
        self.assertFalse(result["accuracy_screen_passed"])

    def test_cli_opt_in_and_no_overwrite(self):
        command=[sys.executable,str(ROOT/"hexapod-server/tools/imu_timing_campaign.py")]
        with tempfile.TemporaryDirectory() as folder:
            target=Path(folder)/"summary.jsonl"
            args=["--estimator","direct-velocity","--motion-evidence","point-velocity","--case","stand",
                  "--duration-s","1","--output",str(target)]
            done=subprocess.run(command+args,capture_output=True,text=True)
            self.assertEqual(done.returncode,0,done.stderr)
            self.assertEqual(target.stat().st_mode&0o777,0o600)
            self.assertNotEqual(subprocess.run(command+args,capture_output=True).returncode,0)
        for args in (["--estimator","direct-velocity"],["--sensor-point-body-m",".05","0","0"],
                     ["--estimator","direct-velocity","--motion-evidence","point-velocity","--derivative-window-ms","80"]):
            self.assertNotEqual(subprocess.run(command+args,capture_output=True).returncode,0)


if __name__=="__main__": unittest.main()

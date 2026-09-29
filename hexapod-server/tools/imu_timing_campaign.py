#!/usr/bin/env python3
"""Host-only analytic IMU timing/attitude campaign. No devices or control sockets.

The live physics sensor and TLS physical observer are unchanged. Acquisition
timestamps here belong ONLY to the explicitly shared simulation clock.
"""
import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import heapq
import hashlib
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "hexapod-common/python"), str(ROOT / "hexapod-pi-bridge/tools")]
from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_shadow import GRAVITY, ImuShadowEstimator, cross, rotate
from imu_motion_shadow import MotionAwareShadowEstimator, MotionSettings, VelocityMotionFixture
from imu_noise_shadow import NoiseAwareShadowEstimator, NoiseSettings, SampledVelocityMatcher
from imu_velocity_shadow import DirectVelocityShadowEstimator, SimulatedVelocitySource, VelocityFusionSettings

CASES = ("stand", "static_tilt", "tilt_rotation", "yaw_turn", "acceleration_stop")
EXTENDED_CASES = ("tilted_acceleration", "accelerated_start", "smooth_acceleration", "rotating_translation")
PROFILES = {
    "baseline": {},
    "delay": {"delay_ms": 80},
    "jitter": {"delay_ms": 30, "jitter_ms": 20},
    "dropout": {"drop_windows_ms": ((1000, 1400),)},
    "restart": {"delay_ms": 80, "restart_times_ms": (1500,)},
}


@dataclass(frozen=True)
class Settings:
    sample_hz: float = 25
    control_hz: float = 200
    delay_ms: float = 0
    jitter_ms: float = 0
    stale_after_ms: float = 200
    drop_windows_ms: tuple = ()
    restart_times_ms: tuple = ()
    gyro_bias_radps: tuple = (0., 0., 0.)
    accel_bias_mps2: tuple = (0., 0., 0.)
    gyro_noise_std_radps: float = 0
    accel_noise_std_mps2: float = 0
    seed: int = 0
    queue_capacity: int = 1024
    sensor_point_body_m: tuple = (0., 0., 0.)

    def __post_init__(self):
        for value, low, high in ((self.sample_hz, 1, 1000), (self.control_hz, 1, 1000),
                                 (self.delay_ms, 0, 5000), (self.jitter_ms, 0, 5000),
                                 (self.stale_after_ms, 1, 60000),
                                 (self.gyro_noise_std_radps, 0, 10), (self.accel_noise_std_mps2, 0, 100)):
            if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError("timing/noise setting outside documented bounds")
        if type(self.seed) is not int or not 0 <= self.seed <= 2**32-1:
            raise ValueError("seed must be 0..2^32-1")
        if type(self.queue_capacity) is not int or not 1 <= self.queue_capacity <= 4096:
            raise ValueError("queue capacity must be 1..4096")
        for bias in (self.gyro_bias_radps, self.accel_bias_mps2):
            if not isinstance(bias, tuple) or len(bias) != 3 or any(
                    type(v) not in (int, float) or not math.isfinite(v) or abs(v) > 100 for v in bias):
                raise ValueError("bias must be three finite values in -100..100 SI units")
        if (type(self.sensor_point_body_m) is not tuple or len(self.sensor_point_body_m) != 3
                or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>1 for v in self.sensor_point_body_m)):
            raise ValueError("sensor point offset must be a finite body-frame SI triple")
        for start, end in self.drop_windows_ms:
            if not math.isfinite(start) or not math.isfinite(end) or not 0 <= start < end <= 60000:
                raise ValueError("dropout window must be 0 <= start < end <= 60000 ms")
        if any(not math.isfinite(v) or not 0 <= v <= 60000 for v in self.restart_times_ms):
            raise ValueError("restart times must be 0..60000 ms")
        if tuple(sorted(set(self.restart_times_ms))) != self.restart_times_ms:
            raise ValueError("restart times must be strictly increasing")


def orientation(axis, angle):
    half = angle/2
    return (math.cos(half), *(math.sin(half) if i == axis else 0 for i in range(3)))


def reference(case, seconds):
    """Known body-to-world attitude, body gyro and COM world acceleration.

    Analytic references, not a second contact solver or a live physics replay.
    """
    if case == "stand": return (1., 0., 0., 0.), (0., 0., 0.), (0., 0., 0.)
    if case == "static_tilt": return orientation(1, 0.35), (0., 0., 0.), (0., 0., 0.)
    if case == "tilt_rotation":
        return orientation(0, 0.25*math.sin(0.8*seconds)), (0.2*math.cos(0.8*seconds), 0., 0.), (0., 0., 0.)
    if case == "yaw_turn":
        angle = 0.4*max(0., min(seconds-1, 2.))
        return orientation(2, angle), (0., 0., 0.4 if 1 <= seconds < 3 else 0.), (0., 0., 0.)
    if case == "acceleration_stop":
        return (1., 0., 0., 0.), (0., 0., 0.), (1.5 if 1 <= seconds < 3 else 0., 0., 0.)
    if case == "tilted_acceleration":
        q = orientation(1, 0.35)
        return q, (0., 0., 0.), rotate(q, (1.5 if 1 <= seconds < 3 else 0., 0., 0.))
    if case == "accelerated_start":
        return (1., 0., 0., 0.), (0., 0., 0.), (1.5, 0., 0.)
    if case in ("smooth_acceleration", "rotating_translation"):
        a = 0.75*(1-math.cos(math.pi*(seconds-1))) if 1 <= seconds < 3 else 0.
        return (orientation(2, .4*seconds), (0.,0.,.4), (a,0.,0.)) if case == "rotating_translation" else (
            (1., 0., 0., 0.), (0., 0., 0.), (a, 0., 0.))
    raise ValueError("unknown analytic case")


class SimulatedTimingSource:
    def __init__(self, settings):
        self.settings = settings
        self.noise = random.Random(settings.seed)
        self.transit = random.Random(settings.seed ^ 0x494d55)
        self.epoch = 1
        self.frame = self.sample_index = self.restart_index = 0
        self.origin_ms = 0.
        self.latest = None
        self.queue = []
        self.last_poll_ms = None
        self.counts = dict(acquired=0, dropped=0, reordered_discarded=0, queue_overflow=0,
                           restart_queue_discarded=0, restarts=0, delivered=0)

    def _restart(self, now_ms):
        self.counts["restart_queue_discarded"] += len(self.queue)
        self.queue.clear()
        self.latest = None
        self.epoch += 1
        self.frame = self.sample_index = 0
        self.origin_ms = now_ms
        self.counts["restarts"] += 1

    def _acquire_until(self, now_ms, case):
        settings = self.settings
        while True:
            # Represent the known simulated clock to 1 ns. Never clip a future
            # acquisition into a poll timestamp just to satisfy freshness.
            acquired_ms = round(self.origin_ms + self.sample_index*1000/settings.sample_hz, 6)
            if acquired_ms > now_ms: break
            self.sample_index += 1
            self.frame += 1
            self.counts["acquired"] += 1
            q, gyro, acceleration = reference(case, acquired_ms/1000)
            true_gyro = gyro
            inverse = (q[0], -q[1], -q[2], -q[3])
            accel = rotate(inverse, (acceleration[0], acceleration[1], acceleration[2]+GRAVITY))
            if any(settings.sensor_point_body_m):
                if case == "yaw_turn": raise ValueError("stepped yaw rate has undefined lever-arm acceleration")
                alpha = (-.16*math.sin(.8*acquired_ms/1000),0.,0.) if case=="tilt_rotation" else (0.,0.,0.)
                rotational = tuple(a+b for a,b in zip(cross(alpha,settings.sensor_point_body_m),
                    cross(true_gyro,cross(true_gyro,settings.sensor_point_body_m))))
                accel = tuple(a+b for a,b in zip(accel,rotational))
            # RNG use is per acquired frame, not per server poll. Changing control
            # cadence cannot change the generated noise or delivery schedule.
            accel = tuple(v+b+self.noise.gauss(0, settings.accel_noise_std_mps2)
                          for v, b in zip(accel, settings.accel_bias_mps2))
            gyro = tuple(v+b+self.noise.gauss(0, settings.gyro_noise_std_radps)
                         for v, b in zip(gyro, settings.gyro_bias_radps))
            delay = max(0., settings.delay_ms+self.transit.uniform(-settings.jitter_ms, settings.jitter_ms))
            if any(start <= acquired_ms < end for start, end in settings.drop_windows_ms):
                self.counts["dropped"] += 1
                continue
            if len(self.queue) >= settings.queue_capacity:
                self.counts["queue_overflow"] += 1
                continue  # Bounded queue; never mint another sample or refresh age.
            heapq.heappush(self.queue, (acquired_ms+delay, self.frame, self.epoch, acquired_ms, accel, gyro))

    def poll(self, now_ms, case):
        if not math.isfinite(now_ms) or now_ms < 0 or (self.last_poll_ms is not None and now_ms <= self.last_poll_ms):
            raise ValueError("simulation poll clock must increase")
        self.last_poll_ms = now_ms
        # Process acquisition and restarts in simulation time, not delayed until
        # the next control poll. No queued packet can cross an epoch reset.
        while self.restart_index < len(self.settings.restart_times_ms) and self.settings.restart_times_ms[self.restart_index] <= now_ms:
            boundary = self.settings.restart_times_ms[self.restart_index]
            self._acquire_until(math.nextafter(boundary, -math.inf), case)
            self._restart(boundary)
            self.restart_index += 1
        self._acquire_until(now_ms, case)
        while self.queue and self.queue[0][0] <= now_ms:
            _, frame, epoch, acquired_ms, accel, gyro = heapq.heappop(self.queue)
            if epoch != self.epoch or (self.latest is not None and frame <= self.latest.frame_sequence):
                self.counts["reordered_discarded"] += 1
                continue
            identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION, "analytic-timing-test", "0"*31+"1", epoch)
            self.latest = ImuSourceSample(identity, frame, now_ms, max(0., now_ms-acquired_ms),
                                         self.settings.stale_after_ms, accel, gyro,
                                         acquisition_time_ms=acquired_ms, acquisition_clock="simulation_time")
            self.counts["delivered"] += 1
        return self.latest  # Original sample/time/age, even across many control polls.


def yaw(q):
    w, x, y, z = q
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def angle_between(a, b):
    return math.acos(max(-1., min(1., sum(x*y for x, y in zip(a, b)) / (math.hypot(*a)*math.hypot(*b)))))


def run_case(case, settings, duration_s=6, emit=None, estimator="baseline", motion_evidence="none",
             motion_settings=None, motion_error_bound_mps2=0.02, noise_settings=None, fusion_settings=None):
    if not math.isfinite(duration_s) or not 1 <= duration_s <= 60:
        raise ValueError("duration must be 1..60 seconds")
    source = SimulatedTimingSource(settings)
    if estimator not in ("baseline", "motion-aware", "noise-aware", "direct-velocity") or motion_evidence not in ("none", "fixture-velocity", "sampled-velocity", "point-velocity"):
        raise ValueError("unknown estimator or motion evidence")
    if estimator == "baseline" and (motion_evidence != "none" or motion_settings is not None or noise_settings is not None or fusion_settings is not None):
        raise ValueError("motion inputs/settings require the explicit experimental estimator")
    if (motion_evidence == "sampled-velocity") != (estimator == "noise-aware"):
        raise ValueError("noise-aware requires sampled-velocity evidence, exclusively")
    if noise_settings is not None and estimator not in ("noise-aware","direct-velocity"):
        raise ValueError("noise settings require noise-aware or direct-velocity")
    if (motion_evidence == "point-velocity") != (estimator == "direct-velocity"):
        raise ValueError("direct-velocity requires point-velocity evidence, exclusively")
    if fusion_settings is not None and estimator != "direct-velocity": raise ValueError("fusion settings require direct-velocity")
    if estimator in ("motion-aware","noise-aware") and any(settings.sensor_point_body_m):
        raise ValueError("acceleration-compensation candidates require COM-mounted fixtures")
    noise_settings = NoiseSettings() if estimator == "noise-aware" and noise_settings is None else noise_settings
    direct_noise = NoiseSettings() if estimator == "direct-velocity" and noise_settings is None else noise_settings
    fusion_settings = VelocityFusionSettings() if estimator == "direct-velocity" and fusion_settings is None else fusion_settings
    shadow = (ImuShadowEstimator() if estimator == "baseline" else
              NoiseAwareShadowEstimator(noise_settings, motion_settings) if estimator == "noise-aware" else
              DirectVelocityShadowEstimator(fusion_settings,direct_noise,motion_settings,settings.sensor_point_body_m)
                if estimator == "direct-velocity" else MotionAwareShadowEstimator(motion_settings))
    motion = VelocityMotionFixture(case, motion_error_bound_mps2) if motion_evidence == "fixture-velocity" else None
    matcher = SampledVelocityMatcher(case, noise_settings, settings) if estimator == "noise-aware" else None
    direct_source = SimulatedVelocitySource(case, direct_noise, settings, fusion_settings) if estimator == "direct-velocity" else None
    audit_motion = VelocityMotionFixture(case, 0) if matcher else None  # Scorer only, never estimator.
    auxiliary_frames = auxiliary_radius_violations = 0
    auxiliary_peak_error = auxiliary_peak_radius = 0.
    last_auxiliary_key = None
    available = unavailable = stale_available = relative_segments = 0
    peak_tilt = peak_yaw = recovery_tilt = peak_age = 0.
    acquired_peak_tilt = acquired_peak_yaw = 0.
    finite = True
    heading_offset = None
    acquired_heading_offset = None
    last_heading_key = None
    prediction_polls = envelope_violations = 0
    peak_tilt_bound = 0.
    unavailable_reasons = Counter()
    step_times = []
    for tick in range(math.floor(duration_s*settings.control_hz)+1):
        now_ms = round(tick*1000/settings.control_hz, 6)
        sample = source.poll(now_ms, case)
        motion_packets = direct_source.poll(now_ms) if direct_source else ()
        started = time.perf_counter_ns()
        evidence = motion.evidence(sample) if motion else None
        if matcher:
            sample, evidence = matcher.poll(sample, now_ms)
        estimate = (shadow.observe_simulated(sample, now_ms) if estimator == "baseline" else
                    shadow.observe_simulated(sample, now_ms, motion_packets) if direct_source else
                    shadow.observe_simulated(sample, now_ms, evidence))
        step_times.append((time.perf_counter_ns()-started)/1e6)
        if matcher and evidence is not None:
            key = (sample.identity, sample.frame_sequence)
            if key != last_auxiliary_key:
                last_auxiliary_key = key
                expected = audit_motion.evidence(sample).acceleration_body_mps2
                error = math.hypot(*(a-b for a, b in zip(expected, evidence.aligned.acceleration_body_mps2)))
                radius = evidence.temporal_error_bound_mps2 + noise_settings.noise_tube_sigma*math.sqrt(3)*evidence.acceleration_std_mps2
                auxiliary_frames += 1
                auxiliary_radius_violations += error > radius+1e-9
                auxiliary_peak_error, auxiliary_peak_radius = max(auxiliary_peak_error, error), max(auxiliary_peak_radius, radius)
        truth_q = reference(case, now_ms/1000)[0]
        tilt_error = heading_error = None
        if estimate["estimate_available"]:
            available += 1
            q = estimate["quaternion_wxyz"]
            acquisition_estimate = estimate.get("acquisition_quaternion_wxyz", q)
            finite &= all(math.isfinite(v) for v in q) and abs(math.hypot(*q)-1) < 1e-9
            age = estimate["receipt_age_upper_ms"]
            peak_age = max(peak_age, age)
            stale_available += age >= settings.stale_after_ms
            heading_key = (estimate["source_stream_id"], estimate["source_epoch"],
                           estimate["reset_count"], estimate.get("attitude_generation", 0))
            if heading_key != last_heading_key:
                heading_offset = yaw(q)-yaw(truth_q)
                fusion_ms=estimate.get("estimate_acquisition_time_ms",sample.acquisition_time_ms)
                acquired_heading_offset = yaw(acquisition_estimate)-yaw(reference(case, fusion_ms/1000)[0])
                relative_segments += 1
                last_heading_key = heading_key
            up_est = rotate((q[0], -q[1], -q[2], -q[3]), (0, 0, 1))
            up_true = rotate((truth_q[0], -truth_q[1], -truth_q[2], -truth_q[3]), (0, 0, 1))
            tilt_error = angle_between(up_est, up_true)
            heading_error = abs(math.remainder(yaw(q)-yaw(truth_q)-heading_offset, 2*math.pi))
            peak_tilt, peak_yaw = max(peak_tilt, tilt_error), max(peak_yaw, heading_error)
            prediction_polls += bool(estimate.get("prediction_applied"))
            if estimate.get("current_tilt_error_bound_rad") is not None:
                bound = estimate["current_tilt_error_bound_rad"]
                peak_tilt_bound = max(peak_tilt_bound, bound)
                envelope_violations += tilt_error > bound+1e-8
            acquired_q = reference(case, estimate.get("estimate_acquisition_time_ms",sample.acquisition_time_ms)/1000)[0]
            acquired_up = rotate((acquired_q[0], -acquired_q[1], -acquired_q[2], -acquired_q[3]), (0, 0, 1))
            estimated_acquired_up = rotate((acquisition_estimate[0], -acquisition_estimate[1], -acquisition_estimate[2], -acquisition_estimate[3]), (0, 0, 1))
            acquired_peak_tilt = max(acquired_peak_tilt, angle_between(estimated_acquired_up, acquired_up))
            acquired_peak_yaw = max(acquired_peak_yaw, abs(math.remainder(yaw(acquisition_estimate)-yaw(acquired_q)-acquired_heading_offset, 2*math.pi)))
            if now_ms >= (duration_s-1)*1000: recovery_tilt = max(recovery_tilt, tilt_error)
        else:
            unavailable += 1
            unavailable_reasons[estimate["reason"]] += 1
        if emit:
            emit({"type": "imu_timing_trace", "case": case, "simulation_time_ms": now_ms,
                  "sample_frame_sequence": sample.frame_sequence if sample else None,
                  "sample_acquisition_time_ms": sample.acquisition_time_ms if sample else None,
                  "truth_quaternion_wxyz": truth_q, "tilt_error_rad": tilt_error,
                  "relative_yaw_error_rad": heading_error, "estimate": estimate})
    checks = {"finite_unit_estimates": finite, "no_stale_estimates": stale_available == 0,
              "has_estimates": available > 0, "current_tilt_within_2deg": peak_tilt <= math.radians(2),
              "relative_yaw_within_2deg": peak_yaw <= math.radians(2)}
    if estimator in ("motion-aware","noise-aware"):
        checks["conditional_tilt_envelope_contains_reference"] = envelope_violations == 0
    if direct_source:
        checks["assumed_covariance_tilt_tube_contains_reference"] = envelope_violations == 0
        # Passing the angle screen is not evidence that an intentionally
        # misspecified aiding model is sound. These knobs inject violations of
        # the filter's white, zero-mean velocity assumption; keep them red even
        # when an innovation gate happens to hide the visible angle error.
        checks["white_zero_mean_velocity_assumption_met"] = (
            fusion_settings.velocity_colored_rho == 0
            and fusion_settings.velocity_outlier_mps == 0
            and fusion_settings.velocity_drift_mps2 == 0)
        checks["declared_velocity_noise_at_least_generated_std"] = (
            direct_noise.velocity_noise_assumed_mps >= direct_noise.velocity_noise_std_mps)
    if matcher: checks["declared_auxiliary_radius_contains_reference"] = auxiliary_radius_violations == 0
    return {"type": "imu_timing_summary", "schema_version": 1, "case": case,
            "reference": "analytic_simulation_not_live_physics", "shadow_only": True,
            "qualified_for_control": False, "settings": asdict(settings), "duration_s": duration_s,
            "estimator": estimator, "motion_evidence": motion_evidence,
            "motion_settings": asdict(shadow.settings) if estimator != "baseline" else None,
            "noise_settings": asdict(noise_settings if matcher else direct_noise) if matcher or direct_source else None,
            "fusion_settings": asdict(fusion_settings) if direct_source else None,
            "velocity_source_counts": matcher.counts if matcher else direct_source.counts if direct_source else None,
            "auxiliary_audit_frames": auxiliary_frames, "auxiliary_radius_violations": auxiliary_radius_violations,
            "max_auxiliary_error_mps2": auxiliary_peak_error, "max_auxiliary_radius_mps2": auxiliary_peak_radius,
            "motion_error_bound_mps2": motion_error_bound_mps2 if motion else None,
            "available_polls": available, "unavailable_polls": unavailable,
            "stale_available_polls": stale_available, "source_counts": source.counts,
            "availability_fraction": available/(available+unavailable), "unavailable_reasons": dict(unavailable_reasons),
            "prediction_polls": prediction_polls, "conditional_tilt_envelope_violations": envelope_violations,
            "max_conditional_tilt_bound_deg": math.degrees(peak_tilt_bound) if estimator in ("motion-aware","noise-aware") else None,
            "max_assumed_covariance_tilt_radius_deg": math.degrees(peak_tilt_bound) if direct_source else None,
            "velocity_update_count": shadow.model.accepted if direct_source and shadow.model else None,
            "velocity_rejection_count": shadow.model.rejected if direct_source and shadow.model else None,
            "velocity_nis_count": shadow.model.nis_count if direct_source and shadow.model else None,
            "velocity_nis_mean": shadow.model.nis_sum/shadow.model.nis_count if direct_source and shadow.model and shadow.model.nis_count else None,
            "velocity_nis_over_chi2_95": shadow.model.nis_over_chi2_95 if direct_source and shadow.model else None,
            "replayed_events": shadow.replayed if direct_source else None,
            "reset_count": shadow.resets, "relative_heading_segments": relative_segments,
            "max_current_tilt_error_deg": math.degrees(peak_tilt),
            "max_current_relative_yaw_error_deg": math.degrees(peak_yaw),
            "max_acquisition_tilt_error_deg": math.degrees(acquired_peak_tilt),
            "max_acquisition_yaw_error_deg": math.degrees(acquired_peak_yaw),
            "last_second_tilt_error_deg": math.degrees(recovery_tilt), "max_receipt_age_ms": peak_age,
            "shadow_step_p99_ms": sorted(step_times)[math.ceil(0.99*len(step_times))-1],
            "evaluation_checks": checks, "accuracy_screen_passed": all(checks.values()),
            "evaluation_note": "Diagnostic 2-degree screen on available estimates, not a control gate; report availability separately. Heading re-anchors only after attitude reset/source change, not temporary prediction withholding."}


def campaign_metadata():
    """Read-only tree/source identity for retained CLI experiment records."""
    revision, dirty = "unavailable", None
    try:
        revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT,
                                           text=True, stderr=subprocess.DEVNULL, timeout=2).strip()
        dirty = bool(subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT,
                                             text=True, stderr=subprocess.DEVNULL, timeout=2))
    except (OSError, subprocess.SubprocessError):
        pass  # Exported source trees still run; unavailable identity is explicit.
    paths = ("hexapod-common/python/imu_source.py", "hexapod-server/tools/imu_shadow.py",
             "hexapod-server/tools/imu_timing_campaign.py", "hexapod-server/tools/imu_motion_shadow.py",
             "hexapod-server/tools/imu_noise_shadow.py", "hexapod-server/tools/imu_velocity_shadow.py")
    return {"tree_revision": revision, "tree_dirty": dirty, "analytic_reference_version": 1,
            "source_sha256": {path: hashlib.sha256((ROOT/path).read_bytes()).hexdigest() for path in paths}}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("all", *CASES, *EXTENDED_CASES), default="all")
    parser.add_argument("--estimator", choices=("baseline", "motion-aware", "noise-aware", "direct-velocity"), default="baseline")
    parser.add_argument("--motion-evidence", choices=("none", "fixture-velocity", "sampled-velocity", "point-velocity"), default="none")
    for field in NoiseSettings.__dataclass_fields__:
        parser.add_argument("--"+field.replace("_", "-"), type=float, help="explicit sampled-velocity experiment setting")
    for field in VelocityFusionSettings.__dataclass_fields__:
        parser.add_argument("--"+field.replace("_", "-"), type=float, help="explicit direct-velocity experiment setting")
    parser.add_argument("--sensor-point-body-m",type=float,nargs=3,default=(0.,0.,0.))
    parser.add_argument("--prediction-ms", type=float)
    parser.add_argument("--motion-error-bound-mps2", type=float)
    parser.add_argument("--accel-error-bound-mps2", type=float)
    parser.add_argument("--gyro-error-bound-radps", type=float)
    parser.add_argument("--max-true-angular-rate-radps", type=float)
    parser.add_argument("--max-tilt-uncertainty-deg", type=float)
    parser.add_argument("--profile", choices=tuple(PROFILES), default="baseline", help="faults are opt-in analytic challenges, not hardware specifications")
    parser.add_argument("--sample-hz", type=float, default=25)
    parser.add_argument("--control-hz", type=float, default=200)
    parser.add_argument("--duration-s", type=float, default=6)
    parser.add_argument("--delay-ms", type=float)
    parser.add_argument("--jitter-ms", type=float)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--gyro-bias-radps", type=float, nargs=3, default=(0, 0, 0))
    parser.add_argument("--accel-bias-mps2", type=float, nargs=3, default=(0, 0, 0))
    parser.add_argument("--gyro-noise-std-radps", type=float, default=0)
    parser.add_argument("--accel-noise-std-mps2", type=float, default=0)
    parser.add_argument("--output", type=Path, help="NEW private summary JSONL file; never overwrites")
    parser.add_argument("--trace-output", type=Path, help="NEW private per-poll JSONL file; never overwrites")
    parser.add_argument("--require-accuracy", action="store_true", help="exit 1 if any selected diagnostic accuracy screen fails")
    args = parser.parse_args(argv)
    try:
        fields = tuple(MotionSettings.__dataclass_fields__)
        overrides = {field: getattr(args, field) for field in fields if getattr(args, field) is not None}
        noise_overrides = {field: getattr(args, field) for field in NoiseSettings.__dataclass_fields__ if getattr(args, field) is not None}
        fusion_overrides = {field: getattr(args, field) for field in VelocityFusionSettings.__dataclass_fields__ if getattr(args, field) is not None}
        if args.estimator == "baseline" and (overrides or args.motion_evidence != "none" or args.motion_error_bound_mps2 is not None):
            raise ValueError("motion options require --estimator motion-aware")
        if noise_overrides and args.estimator not in ("noise-aware","direct-velocity"):
            raise ValueError("noise/source options require noise-aware or direct-velocity")
        if fusion_overrides and args.estimator != "direct-velocity": raise ValueError("fusion options require direct-velocity")
        if (args.motion_evidence == "sampled-velocity") != (args.estimator == "noise-aware"):
            raise ValueError("noise-aware requires --motion-evidence sampled-velocity, exclusively")
        if args.estimator == "noise-aware" and args.motion_error_bound_mps2 is not None:
            raise ValueError("motion-error-bound belongs to ideal fixture-velocity, not differentiated evidence")
        if (args.motion_evidence == "point-velocity") != (args.estimator == "direct-velocity"):
            raise ValueError("direct-velocity requires point-velocity evidence, exclusively")
        if args.estimator == "direct-velocity" and (args.motion_error_bound_mps2 is not None or args.accel_error_bound_mps2 is not None):
            raise ValueError("gravity-projection hard-error options do not apply to direct-velocity")
        if args.estimator == "direct-velocity" and any(field in noise_overrides for field in
                ("derivative_window_ms","motion_jerk_bound_mps3","fusion_tau_s")):
            raise ValueError("derivative/projection options do not apply to direct-velocity")
        if args.estimator != "direct-velocity" and any(args.sensor_point_body_m):
            raise ValueError("nonzero sensor-point fixture is only supported by direct-velocity")
        candidate_settings = MotionSettings(**overrides) if args.estimator != "baseline" else None
        noise_settings = NoiseSettings(**noise_overrides) if args.estimator == "noise-aware" else None
        direct_noise = NoiseSettings(**noise_overrides) if args.estimator == "direct-velocity" else None
        fusion_settings = VelocityFusionSettings(**fusion_overrides) if args.estimator == "direct-velocity" else None
        motion_error = args.motion_error_bound_mps2 if args.motion_error_bound_mps2 is not None else 0.02
        if not math.isfinite(motion_error) or not 0 <= motion_error <= 100:
            raise ValueError("motion error bound must be 0..100 m/s²")
        profile = dict(PROFILES[args.profile])
        for field in ("delay_ms", "jitter_ms"):
            if getattr(args, field) is not None: profile[field] = getattr(args, field)
        settings = Settings(**profile, sample_hz=args.sample_hz, control_hz=args.control_hz,
                            seed=args.seed, gyro_bias_radps=tuple(args.gyro_bias_radps),
                            accel_bias_mps2=tuple(args.accel_bias_mps2),sensor_point_body_m=tuple(args.sensor_point_body_m),
                            gyro_noise_std_radps=args.gyro_noise_std_radps,
                            accel_noise_std_mps2=args.accel_noise_std_mps2)
        if not math.isfinite(args.duration_s) or not 1 <= args.duration_s <= 60:
            raise ValueError("duration must be 1..60 seconds")
        paths = [p.resolve() for p in (args.output, args.trace_output) if p is not None]
        if len(set(paths)) != len(paths) or any(p.exists() or not p.parent.is_dir() for p in paths):
            raise ValueError("outputs must be distinct NEW files in existing directories")
    except ValueError as error: parser.error(str(error))
    metadata = campaign_metadata()
    from contextlib import ExitStack
    import os
    with ExitStack() as stack:
        def opened(path):
            return stack.enter_context(os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w")) if path else None
        summaries, trace = opened(args.output), opened(args.trace_output)
        def write_trace(record): trace.write(json.dumps(record, allow_nan=False)+"\n")
        passed = True
        for case in CASES if args.case == "all" else (args.case,):
            result = run_case(case, settings, args.duration_s, write_trace if trace else None,
                              args.estimator, args.motion_evidence, candidate_settings, motion_error,
                              noise_settings if noise_settings is not None else direct_noise,fusion_settings)
            result["profile"] = args.profile
            result.update(metadata)
            line = json.dumps(result, allow_nan=False, sort_keys=True)
            print(line)
            if summaries: summaries.write(line+"\n")
            passed &= result["accuracy_screen_passed"]
    return 1 if args.require_accuracy and not passed else 0


if __name__ == "__main__":
    try: raise SystemExit(main())
    except (OSError, ValueError) as error:
        print("IMU timing campaign rejected: " + str(error), file=sys.stderr)
        raise SystemExit(1)

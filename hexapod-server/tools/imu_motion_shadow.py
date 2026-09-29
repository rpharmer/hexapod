"""Test-local motion-aided tilt projection and bounded-age gyro prediction.

Not an EKF, calibrated covariance, physical observer option or control source.
All error/rate envelopes are explicit assumptions for the analytic experiment.
"""
from dataclasses import asdict, dataclass
import math

from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_shadow import GRAVITY, ImuShadowEstimator, gravity_alignment, increment, multiply, normalise, rotate


def finite(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError("motion experiment value outside documented bounds")


@dataclass(frozen=True)
class MotionSettings:
    prediction_ms: float = 100
    accel_error_bound_mps2: float = 0.05
    gyro_error_bound_radps: float = 0.02
    max_true_angular_rate_radps: float = 2
    max_tilt_uncertainty_deg: float = 20

    def __post_init__(self):
        for value, low, high in ((self.prediction_ms, 0, 200),
                                 (self.accel_error_bound_mps2, 0, GRAVITY/2),
                                 (self.gyro_error_bound_radps, 0, 10),
                                 (self.max_true_angular_rate_radps, 0.01, 20),
                                 (self.max_tilt_uncertainty_deg, 0.01, 180)):
            finite(value, low, high)


@dataclass(frozen=True)
class SimulatedMotionEvidence:
    """Explicit auxiliary acceleration at the IMU acquisition time and axes.

    Acceleration must be at the IMU point (COM in these fixtures), not merely
    chassis translation if there is a sensor lever arm. This is an ideal
    prescribed-velocity fixture, NOT measured odometry or a
    robot command. Its declared error bound is an assumption, not certification.
    There is deliberately no attitude/quaternion or IMU-value input here.
    """
    imu_identity: ImuSourceIdentity
    frame_sequence: int
    acquisition_time_ms: float
    acceleration_body_mps2: tuple
    error_bound_mps2: float = 0.02
    frame: str = "analytic_body_aligned"
    provenance: str = "prescribed_velocity_fixture_not_hardware"

    def __post_init__(self):
        if (not isinstance(self.imu_identity, ImuSourceIdentity)
                or self.imu_identity.kind is not ImuSourceKind.PHYSICS_SIMULATION):
            raise ValueError("motion evidence requires an explicit simulation identity")
        if type(self.frame_sequence) is not int or self.frame_sequence < 1:
            raise ValueError("motion frame sequence must be positive")
        finite(self.acquisition_time_ms, 0, 1e12)
        finite(self.error_bound_mps2, 0, 100)
        if (not isinstance(self.acceleration_body_mps2, tuple) or len(self.acceleration_body_mps2) != 3):
            raise ValueError("auxiliary acceleration must be an immutable SI triple")
        for value in self.acceleration_body_mps2: finite(value, -100, 100)
        if self.frame != "analytic_body_aligned" or self.provenance != "prescribed_velocity_fixture_not_hardware":
            raise ValueError("unrecognised motion frame/provenance")


class VelocityMotionFixture:
    """Right derivative of an independently declared body-velocity program.

    Uses ONLY source identity/sequence/time, never IMU values or reference
    attitude. Ideal input is explicitly enabled in the runner; it is not a
    real velocity differentiation pipeline or an available physical sensor.
    """
    def __init__(self, case, error_bound_mps2=0.02):
        finite(error_bound_mps2, 0, 100)
        self.error_bound = error_bound_mps2
        if case in ("acceleration_stop", "tilted_acceleration"):
            self.segments = ((0., 1., (0., 0., 0.), (0., 0., 0.)),
                             (1., 3., (0., 0., 0.), (1.5, 0., 0.)),
                             (3., math.inf, (3., 0., 0.), (0., 0., 0.)))
        elif case == "accelerated_start":
            self.segments = ((0., math.inf, (0., 0., 0.), (1.5, 0., 0.)),)
        elif case == "smooth_acceleration":
            self.segments = None  # Independently prescribed smooth velocity below.
        elif case in ("stand", "static_tilt", "tilt_rotation", "yaw_turn"):
            self.segments = ((0., math.inf, (0., 0., 0.), (0., 0., 0.)),)
        else:
            raise ValueError("unknown velocity fixture")

    def velocity_body(self, seconds):
        if self.segments is None:
            u = max(0., min(2., seconds-1))
            return (0.75*(u-math.sin(math.pi*u)/math.pi), 0., 0.)
        for start, end, velocity, acceleration in self.segments:
            if start <= seconds < end:
                return tuple(v+a*(seconds-start) for v, a in zip(velocity, acceleration))
        raise ValueError("velocity fixture clock outside schedule")

    def evidence(self, sample):
        if sample is None: return None
        if not isinstance(sample, ImuSourceSample) or sample.acquisition_time_ms is None:
            raise ValueError("velocity fixture requires known simulated acquisition time")
        seconds = sample.acquisition_time_ms/1000
        if self.segments is None:
            acceleration = 0.75*(1-math.cos(math.pi*(seconds-1))) if 1 <= seconds < 3 else 0.
            return SimulatedMotionEvidence(sample.identity, sample.frame_sequence,
                sample.acquisition_time_ms, (acceleration, 0., 0.), self.error_bound)
        for start, end, _, acceleration in self.segments:
            if start <= seconds < end:
                return SimulatedMotionEvidence(sample.identity, sample.frame_sequence,
                    sample.acquisition_time_ms, acceleration, self.error_bound)
        raise ValueError("motion fixture clock outside schedule")


class MotionAwareShadowEstimator(ImuShadowEstimator):
    """Shares source/clock rejection with baseline; no physical entry point."""
    def __init__(self, settings=None):
        super().__init__()
        self.settings = MotionSettings() if settings is None else settings
        if not isinstance(self.settings, MotionSettings): raise ValueError("invalid motion settings")
        self.motion = None
        self.evidence_state = "waiting_for_motion_evidence"
        self.motion_key = self.motion_values = None
        self.observation_bound_rad = self.tilt_bound_rad = None
        self.gravity_innovation_rad = None
        self.gravity_residual_mps2 = None
        self.attitude_generation = 0

    def observe(self, packet, now_ms):
        raise ValueError("motion-aware experiment accepts simulated typed input only")

    def observe_simulated(self, sample, now_ms, motion=None):
        self.integration_clock = "simulation_acquisition_time"
        self.motion = motion
        if not math.isfinite(now_ms) or now_ms < 0 or (self.last_poll_ms is not None and now_ms <= self.last_poll_ms):
            return super().observe_simulated(sample, now_ms)
        if (isinstance(sample, ImuSourceSample) and sample.identity.kind is ImuSourceKind.PHYSICS_SIMULATION
                and sample.acquisition_clock == "simulation_time" and sample.acquisition_time_ms is not None):
            key = (sample.identity, sample.frame_sequence)
            if key == self.motion_key and motion != self.motion_values:
                self._begin_poll(now_ms)
                self.clear("motion_evidence_rewritten")
                self.evidence_state = "rewritten"
                return self.snapshot(now_ms)
            if key != self.motion_key:
                self.motion_key, self.motion_values = key, motion
            if math.hypot(*sample.gyro_radps) > self.settings.max_true_angular_rate_radps + self.settings.gyro_error_bound_radps:
                self._begin_poll(now_ms)
                self.clear("gyro_rate_assumption_violated")
                return self.snapshot(now_ms)
        return super().observe_simulated(sample, now_ms)

    def _gravity_vector(self, sample, accel):
        self.observation_bound_rad = None
        self.gravity_innovation_rad = self.gravity_residual_mps2 = None
        if self.motion is None:
            self.evidence_state = "missing"
            return (0., 0., 0.)  # Missing motion does NOT imply zero acceleration.
        if not isinstance(self.motion, SimulatedMotionEvidence):
            self.evidence_state = "invalid"
            return (0., 0., 0.)
        evidence = self.motion
        if (evidence.imu_identity != sample.identity or evidence.frame_sequence != sample.frame_sequence
                or evidence.acquisition_time_ms != sample.acquisition_time_ms):
            self.evidence_state = "source_or_time_mismatch"
            return (0., 0., 0.)
        gravity = tuple(f-a for f, a in zip(accel, evidence.acceleration_body_mps2))
        norm = math.hypot(*gravity)
        error = self.settings.accel_error_bound_mps2 + evidence.error_bound_mps2
        self.gravity_residual_mps2 = abs(norm-GRAVITY)
        if norm <= error or abs(norm-GRAVITY) > error+1e-9:
            self.evidence_state = "gravity_magnitude_inconsistent"
            return (0., 0., 0.)
        bound = math.asin(min(1., error/norm))
        if bound > math.radians(self.settings.max_tilt_uncertainty_deg):
            self.evidence_state = "motion_uncertainty_exceeded"
            return (0., 0., 0.)
        if self.q is not None and self.last_step_ms is not None and self.tilt_bound_rad is not None:
            dt = (sample.acquisition_time_ms-self.last_step_ms)/1000
            previous_rate = self.sample.gyro_radps
            predicted = normalise(multiply(self.q, increment(previous_rate, dt)))
            up = rotate(predicted, tuple(v/norm for v in gravity))
            self.gravity_innovation_rad = math.acos(max(-1., min(1., up[2])))
            prior = self.tilt_bound_rad + (self.settings.max_true_angular_rate_radps+math.hypot(*previous_rate))*dt
            if self.gravity_innovation_rad > prior+bound+1e-9:
                self.evidence_state = "gravity_direction_inconsistent"
                return (0., 0., 0.)
        self.evidence_state = "aligned_assumed_motion"
        self.observation_bound_rad = bound
        return gravity

    def _initialise_attitude(self, up):
        super()._initialise_attitude(up)
        self.tilt_bound_rad = self.observation_bound_rad
        self.attitude_generation += 1

    def _advance_attitude(self, gyro, dt, up, usable_gravity):
        # Causal zero-order hold: the old rate was available over the past
        # interval. The newly acquired rate is reserved for forward prediction.
        previous_rate = self.sample.gyro_radps
        self.q = normalise(multiply(self.q, increment(previous_rate, dt)))
        if usable_gravity:
            # Exact shortest gravity-direction projection, not a retune of the
            # production/legacy complementary filter. Heading remains relative.
            correction = gravity_alignment(rotate(self.q, up))
            self.q = normalise(multiply(correction, self.q))
            self.tilt_bound_rad = self.observation_bound_rad
            self.gravity_corrected = True
        else:
            self.tilt_bound_rad = min(math.pi, self.tilt_bound_rad +
                (self.settings.max_true_angular_rate_radps+math.hypot(*previous_rate))*dt)

    def snapshot(self, now_ms):
        result = super().snapshot(now_ms)
        result.update(estimator_variant="motion_aware_projection_v1", attitude_generation=self.attitude_generation,
            motion_evidence_state=self.evidence_state,
            motion_evidence_provenance=self.motion.provenance if isinstance(self.motion, SimulatedMotionEvidence) else None,
            motion_assumptions=asdict(self.settings), uncertainty_model="conditional_tilt_envelope_not_covariance",
            uncertainty_qualified=False, absolute_heading_observable=False,
            gravity_innovation_rad=self.gravity_innovation_rad, gravity_residual_mps2=self.gravity_residual_mps2,
            prediction_applied=False, prediction_age_ms=None, current_tilt_error_bound_rad=None)
        result["estimate_frame"] = "analytic_body_aligned_assumed"
        result["motion_acceleration_body_mps2"] = self.motion.acceleration_body_mps2 if isinstance(self.motion, SimulatedMotionEvidence) else None
        result["motion_error_bound_mps2"] = self.motion.error_bound_mps2 if isinstance(self.motion, SimulatedMotionEvidence) else None
        # The baseline tau is irrelevant to the projection candidate.
        result.pop("tilt_tau_s", None)
        if result["estimate_available"]:
            age = max(0., now_ms-self.sample.acquisition_time_ms)
            gyro = self.sample.gyro_radps
            bound = min(math.pi, self.tilt_bound_rad +
                        (self.settings.max_true_angular_rate_radps+math.hypot(*gyro))*age/1000)
            result["prediction_age_ms"] = age
            result["current_tilt_error_bound_rad"] = bound
            horizon_exceeded = age > 0 and age >= self.settings.prediction_ms
            if horizon_exceeded or bound > math.radians(self.settings.max_tilt_uncertainty_deg):
                result["estimate_available"] = False
                result["reason"] = "prediction_horizon_exceeded" if horizon_exceeded else "tilt_uncertainty_exceeded"
                result.pop("quaternion_wxyz", None)
                result.pop("roll_pitch_yaw_rad", None)
            else:
                # Prediction is derived afresh from the acquisition state, never
                # fed back into it. Poll cadence cannot multiply integration.
                q = normalise(multiply(self.q, increment(gyro, age/1000)))
                w, x, y, z = q
                result["quaternion_wxyz"] = q
                result["acquisition_quaternion_wxyz"] = self.q
                result["roll_pitch_yaw_rad"] = (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
                    math.asin(max(-1., min(1., 2*(w*y-z*x)))), math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
                result["prediction_applied"] = age > 0
                result["reason"] = "bounded_prediction" if age > 0 else "motion_aided_acquisition"
        elif result["reason"] == "waiting_for_gravity_initialisation":
            result["reason"] = "waiting_for_valid_motion_evidence"
        return result

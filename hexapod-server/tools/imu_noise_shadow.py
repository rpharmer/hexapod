"""Simulation-only sampled velocity aiding and smoothed gravity correction.

No device, command, true-attitude or runtime-estimator entry point. Noise tubes
are assumed per-observation radii, NOT calibrated covariance/confidence. Body
velocity differentiation here assumes zero transport and a COM-mounted sensor.
"""
from collections import deque
from dataclasses import asdict, dataclass, replace
import heapq
import math
import random

from imu_motion_shadow import (MotionAwareShadowEstimator, MotionSettings,
    SimulatedMotionEvidence, VelocityMotionFixture, finite)
from imu_shadow import gravity_alignment, increment, multiply, normalise, rotate
from imu_source import ImuSourceKind, ImuSourceSample


@dataclass(frozen=True)
class NoiseSettings:
    velocity_hz: float = 25
    velocity_delay_ms: float = 40
    velocity_jitter_ms: float = 0
    derivative_window_ms: float = 80
    velocity_noise_std_mps: float = 0.002  # Generator, per axis.
    velocity_noise_assumed_mps: float = 0.002  # Declared model, not auto-fit.
    accel_noise_assumed_mps2: float = 0.05
    gyro_noise_assumed_radps: float = 0.001
    timestamp_uncertainty_ms: float = 0
    velocity_timestamp_offset_ms: float = 0  # Injected clock error, not compensation.
    motion_jerk_bound_mps3: float = 10
    motion_accel_bound_mps2: float = 3
    noise_tube_sigma: float = 3
    fusion_tau_s: float = 0.5

    def __post_init__(self):
        ranges = ((self.velocity_hz, 1, 1000), (self.velocity_delay_ms, 0, 5000),
            (self.velocity_jitter_ms, 0, 5000), (self.derivative_window_ms, 2, 200),
            (self.velocity_noise_std_mps, 0, 10), (self.velocity_noise_assumed_mps, 0, 10),
            (self.accel_noise_assumed_mps2, 0, 10), (self.gyro_noise_assumed_radps, 0, 10),
            (self.timestamp_uncertainty_ms, 0, 50), (self.motion_jerk_bound_mps3, 0, 1000),
            (self.velocity_timestamp_offset_ms, -50, 50),
            (self.motion_accel_bound_mps2, 0, 100), (self.noise_tube_sigma, 1, 10),
            (self.fusion_tau_s, 0.01, 60))
        for value, low, high in ranges: finite(value, low, high)


@dataclass(frozen=True)
class DifferentiatedMotionEvidence:
    aligned: SimulatedMotionEvidence
    endpoint_times_ms: tuple
    endpoint_sequences: tuple
    acceleration_std_mps2: float
    temporal_error_bound_mps2: float
    velocity_stream: str = "sampled_velocity_fixture_not_hardware"

    def __post_init__(self):
        if not isinstance(self.aligned, SimulatedMotionEvidence): raise ValueError("invalid aligned evidence")
        if (type(self.endpoint_times_ms) is not tuple or len(self.endpoint_times_ms) != 2
                or type(self.endpoint_sequences) is not tuple or len(self.endpoint_sequences) != 2):
            raise ValueError("two immutable velocity endpoints required")
        left, right = self.endpoint_times_ms
        finite(left, 0, 1e12)
        finite(right, 0, 1e12)
        if not left < self.aligned.acquisition_time_ms < right:
            raise ValueError("velocity endpoints must straddle IMU acquisition")
        if any(type(v) is not int or v < 1 for v in self.endpoint_sequences) or self.endpoint_sequences[0] >= self.endpoint_sequences[1]:
            raise ValueError("velocity endpoint sequences must increase")
        finite(self.acceleration_std_mps2, 0, 1e4)
        finite(self.temporal_error_bound_mps2, 0, 1e4)
        if self.velocity_stream != "sampled_velocity_fixture_not_hardware": raise ValueError("invalid velocity provenance")


class SampledVelocityMatcher:
    """Bounded queues match historical IMU to DELIVERED velocity endpoints.

    Centered differences wait for the right endpoint; they never read a future
    packet before delivery. Old IMU samples keep their original timestamp/age.
    Both synthetic streams use a declared shared clock and restart schedule,
    but independent sampling, sequences, noise and transport. Not real odometry.
    """
    def __init__(self, case, settings, timing):
        if not isinstance(settings, NoiseSettings): raise ValueError("invalid noise settings")
        self.settings, self.timing = settings, timing
        self.fixture = VelocityMotionFixture(case)
        self.noise = random.Random(timing.seed ^ 0x56454c)
        self.transit = random.Random(timing.seed ^ 0x4d4f54)
        self.epoch = 1
        self.index = self.sequence = self.restart_index = 0
        self.origin = 0.
        self.queue = []
        self.history = deque(maxlen=512)
        self.pending = {}
        self.latest = self.motion = None
        self.last_seen = self.last_poll = None
        self.last_input = None
        self.imu_context = None
        self.counts = dict(acquired=0, delivered=0, pending_expired=0, superseded=0,
                           queue_overflow=0, restarts=0, matched=0)

    def _acquire_until(self, now):
        s = self.settings
        while True:
            acquired = round(self.origin+self.index*1000/s.velocity_hz, 6)
            if acquired > now: break
            self.index += 1
            self.sequence += 1
            self.counts["acquired"] += 1
            velocity = tuple(v+self.noise.gauss(0, s.velocity_noise_std_mps)
                             for v in self.fixture.velocity_body(acquired/1000))
            delay = max(0., s.velocity_delay_ms+self.transit.uniform(-s.velocity_jitter_ms, s.velocity_jitter_ms))
            if len(self.queue) >= 1024:
                self.counts["queue_overflow"] += 1
                continue
            stamp = round(acquired+s.velocity_timestamp_offset_ms, 6)
            if stamp < 0: continue
            heapq.heappush(self.queue, (max(acquired+delay, stamp), self.sequence, stamp, velocity))

    def poll(self, sample, now):
        finite(now, 0, 1e12)
        if self.last_poll is not None and now <= self.last_poll: raise ValueError("matcher clock must increase")
        self.last_poll = now
        if sample is not None:
            if (not isinstance(sample, ImuSourceSample) or sample.identity.kind is not ImuSourceKind.PHYSICS_SIMULATION
                    or sample.acquisition_clock != "simulation_time" or sample.acquisition_time_ms is None):
                raise ValueError("matcher accepts known-clock simulated IMU only")
            if now < sample.observed_monotonic_ms or now < sample.acquisition_time_ms:
                raise ValueError("IMU input has not arrived on the declared clock")
            context = (sample.identity.kind, sample.identity.sensor_id, sample.identity.stream_id)
            if self.imu_context is not None and context != self.imu_context:
                raise ValueError("motion matcher has no mapping for a changed IMU stream")
            self.imu_context = context
            if self.last_input is not None and sample.identity == self.last_input.identity:
                if sample.frame_sequence < self.last_input.frame_sequence:
                    raise ValueError("matcher input sequence regressed")
                values = lambda v: (v.acquisition_time_ms, v.accel_mps2, v.gyro_radps)
                if sample.frame_sequence == self.last_input.frame_sequence and values(sample) != values(self.last_input):
                    raise ValueError("matcher input frame rewritten")
                if sample.frame_sequence > self.last_input.frame_sequence and sample.acquisition_time_ms <= self.last_input.acquisition_time_ms:
                    raise ValueError("matcher acquisition time regressed")
            self.last_input = sample
        while self.restart_index < len(self.timing.restart_times_ms) and self.timing.restart_times_ms[self.restart_index] <= now:
            boundary = self.timing.restart_times_ms[self.restart_index]
            self._acquire_until(math.nextafter(boundary, -math.inf))
            self.queue.clear()
            self.history.clear()
            self.pending.clear()
            self.latest = self.motion = self.last_seen = None
            self.origin = boundary
            self.index = self.sequence = 0
            self.epoch += 1
            self.restart_index += 1
            self.counts["restarts"] += 1
        self._acquire_until(now)
        while self.queue and self.queue[0][0] <= now:
            _, seq, stamp, velocity = heapq.heappop(self.queue)
            self.history.append((stamp, seq, velocity))
            self.counts["delivered"] += 1
        if sample is not None:
            if sample.identity.epoch != self.epoch:
                raise ValueError("IMU/motion epochs disagree with the declared restart schedule")
            key = (sample.identity, sample.frame_sequence)
            if key != self.last_seen and sample.identity.epoch == self.epoch:
                self.last_seen = key
                if len(self.pending) >= 1024:
                    self.counts["queue_overflow"] += 1
                else:
                    self.pending[key] = sample
        s = self.settings
        for key, pending in sorted(tuple(self.pending.items()), key=lambda item: item[1].frame_sequence):
            if not pending.recent(now):
                del self.pending[key]
                self.counts["pending_expired"] += 1
                continue
            if self.latest is not None and pending.frame_sequence <= self.latest.frame_sequence:
                del self.pending[key]
                self.counts["superseded"] += 1
                continue
            t = pending.acquisition_time_ms
            # Choose scheduled endpoints, NOT whichever packets happened to
            # arrive at this control poll. Jitter cannot change the derivative
            # or its window across polling cadences.
            origin = self.origin+s.velocity_timestamp_offset_ms
            left_seq = math.floor((t-s.derivative_window_ms/2-origin)*s.velocity_hz/1000+1e-9)+1
            right_seq = math.ceil((t+s.derivative_window_ms/2-origin)*s.velocity_hz/1000-1e-9)+1
            left = [v for v in self.history if v[1] == left_seq]
            right = [v for v in self.history if v[1] == right_seq]
            if not left or not right: continue
            a, b = max(left), min(right)
            dt = (b[0]-a[0])/1000
            if dt > 0.2: continue  # Do not differentiate across an unbounded hole.
            acceleration = tuple((vb-va)/dt for va, vb in zip(a[2], b[2]))
            if math.hypot(*acceleration) > 100: continue
            # Mean-vs-instant acceleration error under a declared Lipschitz
            # assumption. Step acceleration fixtures intentionally violate it.
            before, after = (t-a[0])/1000, (b[0]-t)/1000
            temporal = (s.motion_jerk_bound_mps3*(before**2+after**2)/(2*dt)
                        + 2*s.motion_accel_bound_mps2*s.timestamp_uncertainty_ms/1000/dt)
            std = math.sqrt(2)*s.velocity_noise_assumed_mps/dt
            aligned = SimulatedMotionEvidence(pending.identity, pending.frame_sequence, t, acceleration, 0)
            self.latest = pending
            self.motion = DifferentiatedMotionEvidence(aligned, (a[0], b[0]), (a[1], b[1]), std, temporal)
            self.counts["matched"] += 1
            del self.pending[key]
        return self.latest, self.motion


class NoiseAwareShadowEstimator(MotionAwareShadowEstimator):
    """Smoothed correction with explicit assumed-noise and timing radii.

    Retains the original causal gyro/prediction and source rejection. Does NOT
    recursively shrink covariance as if overlapping derivatives were independent.
    """
    def __init__(self, noise_settings=None, motion_settings=None):
        self.noise_settings = NoiseSettings() if noise_settings is None else noise_settings
        if not isinstance(self.noise_settings, NoiseSettings): raise ValueError("invalid noise settings")
        declared = MotionSettings() if motion_settings is None else motion_settings
        if not isinstance(declared, MotionSettings): raise ValueError("invalid motion settings")
        rate_radius = self.noise_settings.noise_tube_sigma*math.sqrt(3)*self.noise_settings.gyro_noise_assumed_radps
        super().__init__(replace(declared, gyro_error_bound_radps=declared.gyro_error_bound_radps+rate_radius))
        self.fusion_weight = 0.
        self.observation_radius = None

    def _gravity_vector(self, sample, accel):
        self.observation_radius = None
        self.gravity_innovation_rad = self.gravity_residual_mps2 = None
        evidence = self.motion
        if not isinstance(evidence, DifferentiatedMotionEvidence):
            self.evidence_state = "missing_or_invalid_sampled_velocity"
            self.observation_bound_rad = None
            return (0., 0., 0.)
        s = self.noise_settings
        radius = (evidence.temporal_error_bound_mps2 + self.settings.accel_error_bound_mps2
                  + s.noise_tube_sigma*math.sqrt(3)*math.hypot(s.accel_noise_assumed_mps2, evidence.acceleration_std_mps2))
        self.observation_radius = radius
        if radius > 100:
            self.evidence_state = "sampled_velocity_uncertainty_exceeded"
            self.observation_bound_rad = None
            return (0., 0., 0.)
        # Parent enforces identity/time, magnitude and direction consistency.
        # Its own accel bound is already included above, so avoid double count.
        converted = SimulatedMotionEvidence(evidence.aligned.imu_identity, evidence.aligned.frame_sequence,
            evidence.aligned.acquisition_time_ms, evidence.aligned.acceleration_body_mps2,
            max(0., radius-self.settings.accel_error_bound_mps2))
        self.motion = converted
        try: return super()._gravity_vector(sample, accel)
        finally: self.motion = evidence

    def _initialise_attitude(self, up):
        super()._initialise_attitude(up)
        self.fusion_weight = 1.  # Initialisation necessarily uses the full observation.

    def _advance_attitude(self, gyro, dt, up, usable_gravity):
        previous_rate = self.sample.gyro_radps
        self.q = normalise(multiply(self.q, increment(previous_rate, dt)))
        prior = min(math.pi, self.tilt_bound_rad+(self.settings.max_true_angular_rate_radps+math.hypot(*previous_rate))*dt)
        self.fusion_weight = 0.
        if not usable_gravity:
            self.tilt_bound_rad = prior
            return
        correction = gravity_alignment(rotate(self.q, up))
        angle = 2*math.atan2(math.hypot(*correction[1:]), max(0., correction[0]))
        self.fusion_weight = -math.expm1(-dt/self.noise_settings.fusion_tau_s)
        axis_norm = math.hypot(*correction[1:])
        axis = tuple(v/axis_norm for v in correction[1:]) if axis_norm > 1e-12 else (0., 0., 0.)
        self.q = normalise(multiply(increment(axis, angle*self.fusion_weight), self.q))
        # Two triangle inequalities on tilt error. No independence/covariance
        # claim for correlated or overlapping velocity differences.
        self.tilt_bound_rad = min(math.pi, prior+angle*self.fusion_weight,
                                 self.observation_bound_rad+angle*(1-self.fusion_weight))
        self.gravity_corrected = True

    def snapshot(self, now_ms):
        evidence = self.motion
        # Parent snapshot needs only the aligned acceleration/provenance.
        if isinstance(evidence, DifferentiatedMotionEvidence): self.motion = evidence.aligned
        try: result = super().snapshot(now_ms)
        finally: self.motion = evidence
        result.update(estimator_variant="sampled_velocity_smoothed_v1",
            noise_assumptions=asdict(self.noise_settings),
            uncertainty_model="assumed_noise_tube_triangle_radius_not_covariance_or_confidence",
            fusion_weight=self.fusion_weight, compensated_gravity_noise_radius_mps2=self.observation_radius,
            velocity_evidence=None, motion_error_bound_mps2=None,
            motion_evidence_provenance=evidence.velocity_stream if isinstance(evidence, DifferentiatedMotionEvidence) else None)
        # Explicit simple diagnostics, not a second wire format.
        if isinstance(evidence, DifferentiatedMotionEvidence):
            result["velocity_evidence"] = dict(endpoint_times_ms=evidence.endpoint_times_ms,
                endpoint_sequences=evidence.endpoint_sequences, velocity_stream=evidence.velocity_stream,
                acceleration_std_mps2=evidence.acceleration_std_mps2,
                temporal_error_bound_mps2=evidence.temporal_error_bound_mps2)
        return result

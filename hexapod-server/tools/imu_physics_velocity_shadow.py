"""Test-only sampled IMU/point-velocity observations from physics-sim states.

The input is a simulator state trace, not a physical velocity sensor. The two
observation streams have distinct identities, acquisition schedules, noise and
delivery delays. Raw chassis truth is never passed to the shadow estimator.
"""
from dataclasses import dataclass
import heapq
import math
import random

from imu_source import ImuSourceIdentity, ImuSourceKind, ImuSourceSample
from imu_shadow import cross, normalise, rotate
from imu_velocity_shadow import VelocityObservation


def _triple(value, limit):
    if type(value) is not tuple or len(value) != 3 or any(
            type(v) not in (float, int) or not math.isfinite(v) or abs(v) > limit for v in value):
        raise ValueError("invalid physics-sim vector")
    return value


def _server(vector):
    # Polar-vector basis C: sim Y-up -> server Z-up, +X forward = sim -Z.
    return (-vector[2], vector[0], vector[1])


def _sim(vector):
    return (vector[1], vector[2], -vector[0])


def _add(a, b):
    return tuple(x+y for x, y in zip(a, b))


def _rpy_quaternion(rpy):
    _triple(rpy, 100)
    roll, pitch, yaw = (value/2 for value in rpy)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return normalise((cr*cp*cy + sr*sp*sy, sr*cp*cy - cr*sp*sy,
                      cr*sp*cy + sr*cp*sy, cr*cp*sy - sr*sp*cy))


@dataclass(frozen=True)
class PhysicsKinematicsFrame:
    acquisition_ms: float
    sequence: int
    orientation_wxyz: tuple
    linear_velocity_sim_world_mps: tuple
    angular_velocity_sim_world_radps: tuple
    linear_acceleration_sim_world_mps2: tuple
    angular_acceleration_sim_world_radps2: tuple
    gravity_sim_world_mps2: tuple
    imu_kinematics_valid: bool = True
    solver_status: str = "Healthy"

    def __post_init__(self):
        if type(self.acquisition_ms) not in (float, int) or not math.isfinite(self.acquisition_ms) or self.acquisition_ms < 0:
            raise ValueError("invalid simulator acquisition time")
        if type(self.sequence) is not int or self.sequence < 1:
            raise ValueError("invalid simulator sequence")
        if type(self.orientation_wxyz) is not tuple or len(self.orientation_wxyz) != 4 or any(
                type(v) not in (float, int) or not math.isfinite(v) for v in self.orientation_wxyz):
            raise ValueError("invalid simulator orientation")
        if not 0.999 <= math.hypot(*self.orientation_wxyz) <= 1.001:
            raise ValueError("non-unit simulator orientation")
        for value, limit in ((self.linear_velocity_sim_world_mps, 100),
                             (self.angular_velocity_sim_world_radps, 100),
                             (self.linear_acceleration_sim_world_mps2, 1000),
                             (self.angular_acceleration_sim_world_radps2, 1000),
                             (self.gravity_sim_world_mps2, 100)):
            _triple(value, limit)
        if type(self.imu_kinematics_valid) is not bool or self.solver_status not in (
                "Healthy", "RecoveredRetry", "HeldLastGood", "UnsupportedIsland"):
            raise ValueError("invalid simulator sample status")

    @property
    def accepted(self):
        return self.imu_kinematics_valid and self.solver_status in ("Healthy", "RecoveredRetry")

    @classmethod
    def from_server_bridge_trace(cls, record):
        """Reconstruct the sim frame from the production bridge's COM trace.

        The bridge exposes body-frame ideal IMU and twist, not alpha at a
        displaced sensor. This path is valid ONLY for a virtual IMU at COM.
        The earlier raw-state capture separately tests offset-point transport.
        """
        fields = {"phase", "acquisition_ms", "sequence", "position_server_world_m", "rpy_server_rad",
                  "linear_velocity_server_body_mps", "gyro_server_body_radps",
                  "accel_server_body_mps2", "imu_valid", "solver_status"}
        if type(record) is not dict or set(record) != fields:
            raise ValueError("unrecognised bridge trace record")
        _triple(tuple(record["position_server_world_m"]), 100)
        rpy = _triple(tuple(record["rpy_server_rad"]), 100)
        velocity = _triple(tuple(record["linear_velocity_server_body_mps"]), 100)
        gyro = _triple(tuple(record["gyro_server_body_radps"]), 100)
        accel = _triple(tuple(record["accel_server_body_mps2"]), 1000)
        q_server = _rpy_quaternion(rpy)
        # The reflected basis C maps sim q=(w,x,y,z) to server q=(w,z,-x,-y).
        q_sim = (q_server[0], -q_server[2], -q_server[3], q_server[1])
        velocity_sim = _sim(rotate(q_server, velocity))
        angular_sim = tuple(-v for v in _sim(rotate(q_server, gyro)))
        gravity = (0., -9.80665, 0.)
        acceleration_sim = _add(_sim(rotate(q_server, accel)), gravity)
        return cls(record["acquisition_ms"], record["sequence"], q_sim,
                   velocity_sim, angular_sim, acceleration_sim, (0., 0., 0.),
                   gravity, record["imu_valid"], record["solver_status"])

    def point_velocity_server_world(self, point_server_body_m):
        """C(v + omega x R r); use sim axial omega before reflected C."""
        _triple(point_server_body_m, 1)
        q = normalise(self.orientation_wxyz)
        offset_sim_world = rotate(q, _sim(point_server_body_m))
        return _server(_add(self.linear_velocity_sim_world_mps,
                            cross(self.angular_velocity_sim_world_radps, offset_sim_world)))

    def imu_server_body(self, point_server_body_m):
        """Match imu_physics.cpp's reflected axial-vector and lever-arm rules."""
        _triple(point_server_body_m, 1)
        q = normalise(self.orientation_wxyz)
        inverse = (q[0], -q[1], -q[2], -q[3])
        body_omega = tuple(-v for v in _server(rotate(inverse, self.angular_velocity_sim_world_radps)))
        body_alpha = tuple(-v for v in _server(rotate(inverse, self.angular_acceleration_sim_world_radps2)))
        specific_sim = tuple(a-g for a, g in zip(self.linear_acceleration_sim_world_mps2,
                                                 self.gravity_sim_world_mps2))
        specific = _server(rotate(inverse, specific_sim))
        accel = _add(_add(specific, cross(body_alpha, point_server_body_m)),
                     cross(body_omega, cross(body_omega, point_server_body_m)))
        return accel, body_omega


@dataclass(frozen=True)
class PhysicsVelocitySettings:
    point_server_body_m: tuple = (0., 0., 0.)
    imu_hz: float = 50.
    # An integrated IMU report covers the preceding acquisition interval and
    # is delivered after that interval. The timestamp marks its start so the
    # fixed-lag estimator applies the average input over the matching span.
    imu_interval_average: bool = False
    velocity_hz: float = 25.
    imu_delay_ms: float = 5.
    velocity_delay_ms: float = 20.
    velocity_jitter_ms: float = 0.
    velocity_drop_windows_ms: tuple = ()
    velocity_noise_std_mps: float = .002
    declared_velocity_std_mps: float = .002
    accel_noise_std_mps2: float = 0.
    gyro_noise_std_radps: float = 0.
    stale_after_ms: float = 200.
    seed: int = 0

    def __post_init__(self):
        _triple(self.point_server_body_m, 1)
        for value, low, high in ((self.imu_hz, 1, 1000), (self.velocity_hz, 1, 1000),
                                 (self.imu_delay_ms, 0, 1000), (self.velocity_delay_ms, 0, 1000),
                                 (self.velocity_jitter_ms, 0, 1000),
                                 (self.velocity_noise_std_mps, 0, 10),
                                 (self.declared_velocity_std_mps, 0, 10),
                                 (self.accel_noise_std_mps2, 0, 100),
                                 (self.gyro_noise_std_radps, 0, 100),
                                 (self.stale_after_ms, 1, 60000)):
            if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError("invalid simulated observation setting")
        if type(self.seed) is not int or not 0 <= self.seed <= 2**32-1:
            raise ValueError("invalid simulated observation seed")
        if type(self.velocity_drop_windows_ms) is not tuple:
            raise ValueError("invalid velocity dropout windows")
        if type(self.imu_interval_average) is not bool:
            raise ValueError("invalid IMU interval-average setting")
        for window in self.velocity_drop_windows_ms:
            if (type(window) is not tuple or len(window) != 2
                or any(type(v) not in (float, int) or not math.isfinite(v) for v in window)
                or not 0 <= window[0] < window[1] <= 60000):
                raise ValueError("invalid velocity dropout window")


class PhysicsSimObservationFeed:
    """Push completed states, poll delivered observations; no simulator control."""
    def __init__(self, settings=PhysicsVelocitySettings()):
        self.settings = settings
        self.imu_rng = random.Random(settings.seed ^ 0x494d55)
        self.velocity_rng = random.Random(settings.seed ^ 0x56454c)
        self.transit_rng = random.Random(settings.seed ^ 0x545241)
        self.epoch = 1
        self.imu_identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,
            "physics-sim-imu", "0"*31+"3", self.epoch)
        self.velocity_identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,
            "physics-sim-point-velocity", "0"*31+"4", self.epoch)
        self.next_imu_ms = self.next_velocity_ms = 0.
        self.imu_window_start_ms = None
        self.imu_accel_integral = [0., 0., 0.]
        self.imu_gyro_integral = [0., 0., 0.]
        self.imu_sequence = self.velocity_sequence = 0
        self.last_frame_ms = self.last_poll_ms = None
        self.pending = []
        self.latest_imu = None
        self.invalid_latched = False
        self.counts = dict(imu_acquired=0, velocity_acquired=0, velocity_dropped=0, invalid_frames=0,
                           imu_delivered=0, velocity_delivered=0, source_restarts=0,
                           pending_discarded=0)

    def restart(self, acquisition_ms):
        """Test-only source restart; discard old-epoch packets before new samples.

        A sensor restart can occur while the simulator state remains healthy.
        The next pushed frame acquires fresh samples under the new identities.
        """
        if (type(acquisition_ms) not in (float, int) or not math.isfinite(acquisition_ms)
                or acquisition_ms < 0 or (self.last_frame_ms is not None
                and acquisition_ms < self.last_frame_ms)
                or (self.last_poll_ms is not None and acquisition_ms < self.last_poll_ms)):
            raise ValueError("invalid source restart time")
        self.counts["pending_discarded"] += len(self.pending)
        self.pending.clear()
        self.latest_imu = None
        self.epoch += 1
        self.imu_identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,
            "physics-sim-imu", "0"*31+"3", self.epoch)
        self.velocity_identity = ImuSourceIdentity(ImuSourceKind.PHYSICS_SIMULATION,
            "physics-sim-point-velocity", "0"*31+"4", self.epoch)
        self.imu_sequence = self.velocity_sequence = 0
        self.next_imu_ms = self.next_velocity_ms = acquisition_ms
        self.imu_window_start_ms = None
        self.imu_accel_integral = [0., 0., 0.]
        self.imu_gyro_integral = [0., 0., 0.]
        self.counts["source_restarts"] += 1

    def push(self, frame):
        if not isinstance(frame, PhysicsKinematicsFrame):
            raise ValueError("completed physics-sim frame required")
        if self.last_frame_ms is not None and frame.acquisition_ms <= self.last_frame_ms:
            raise ValueError("simulator frame clock regression")
        if self.last_poll_ms is not None and frame.acquisition_ms < self.last_poll_ms:
            raise ValueError("cannot insert an already-passed simulator frame")
        previous_frame_ms = self.last_frame_ms
        self.last_frame_ms = frame.acquisition_ms
        if not frame.accepted:
            self.counts["invalid_frames"] += 1
            if not self.invalid_latched:
                self.restart(frame.acquisition_ms)
                self.invalid_latched = True
            return
        self.invalid_latched = False
        settings = self.settings
        point = settings.point_server_body_m
        if settings.imu_interval_average:
            if self.imu_window_start_ms is None:
                self.imu_window_start_ms = frame.acquisition_ms
            elif previous_frame_ms is not None:
                accel, gyro = frame.imu_server_body(point)
                period_ms = 1000 / settings.imu_hz
                segment_start = previous_frame_ms
                while segment_start + 1e-9 < frame.acquisition_ms:
                    boundary = self.imu_window_start_ms + period_ms
                    segment_end = min(frame.acquisition_ms, boundary)
                    duration = segment_end - segment_start
                    for axis in range(3):
                        self.imu_accel_integral[axis] += accel[axis] * duration
                        self.imu_gyro_integral[axis] += gyro[axis] * duration
                    segment_start = segment_end
                    if segment_start + 1e-9 >= boundary:
                        averaged_accel = tuple(value / period_ms for value in self.imu_accel_integral)
                        averaged_gyro = tuple(value / period_ms for value in self.imu_gyro_integral)
                        self._queue_imu(self.imu_window_start_ms,
                                        boundary + settings.imu_delay_ms,
                                        averaged_accel, averaged_gyro)
                        self.imu_window_start_ms = boundary
                        self.imu_accel_integral = [0., 0., 0.]
                        self.imu_gyro_integral = [0., 0., 0.]
        elif frame.acquisition_ms + 1e-9 >= self.next_imu_ms:
            self.next_imu_ms = frame.acquisition_ms + 1000/settings.imu_hz
            accel, gyro = frame.imu_server_body(point)
            self._queue_imu(frame.acquisition_ms,
                            frame.acquisition_ms + settings.imu_delay_ms, accel, gyro)
        if frame.acquisition_ms + 1e-9 >= self.next_velocity_ms:
            self.next_velocity_ms = frame.acquisition_ms + 1000/settings.velocity_hz
            self.velocity_sequence += 1
            if any(start <= frame.acquisition_ms < end for start, end in settings.velocity_drop_windows_ms):
                self.counts["velocity_dropped"] += 1
                return
            velocity = frame.point_velocity_server_world(point)
            velocity = tuple(v+self.velocity_rng.gauss(0, settings.velocity_noise_std_mps) for v in velocity)
            due = frame.acquisition_ms + max(0., settings.velocity_delay_ms
                + self.transit_rng.uniform(-settings.velocity_jitter_ms, settings.velocity_jitter_ms))
            heapq.heappush(self.pending, (due, 1, self.velocity_sequence, frame.acquisition_ms,
                                          velocity))
            self.counts["velocity_acquired"] += 1

    def _queue_imu(self, acquisition_ms, due_ms, accel, gyro):
        self.imu_sequence += 1
        settings = self.settings
        accel = tuple(v+self.imu_rng.gauss(0, settings.accel_noise_std_mps2) for v in accel)
        gyro = tuple(v+self.imu_rng.gauss(0, settings.gyro_noise_std_radps) for v in gyro)
        heapq.heappush(self.pending, (due_ms, 0, self.imu_sequence, acquisition_ms,
                                      (accel, gyro)))
        self.counts["imu_acquired"] += 1

    def poll(self, now_ms):
        if type(now_ms) not in (int, float) or not math.isfinite(now_ms) or now_ms < 0:
            raise ValueError("invalid observation poll time")
        if self.last_poll_ms is not None and now_ms <= self.last_poll_ms:
            raise ValueError("observation poll clock regression")
        self.last_poll_ms = now_ms
        packets = []
        while self.pending and self.pending[0][0] <= now_ms:
            due, kind, seq, acquired, values = heapq.heappop(self.pending)
            if kind == 0:
                self.latest_imu = ImuSourceSample(self.imu_identity, seq, due, due-acquired,
                    self.settings.stale_after_ms, *values, acquisition_time_ms=acquired,
                    acquisition_clock="simulation_time")
                self.counts["imu_delivered"] += 1
            else:
                packets.append(VelocityObservation(self.velocity_identity, seq, acquired, due,
                    values, self.settings.point_server_body_m,
                    frame="simulated_server_inertial_world",
                    world_frame_id="physics-sim-server-world-v1",
                    declared_std_mps=self.settings.declared_velocity_std_mps))
                self.counts["velocity_delivered"] += 1
        return self.latest_imu, tuple(packets)

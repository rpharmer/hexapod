"""Experimental gyro/gravity attitude estimate; structurally outside control.

No RobotState, hardware bridge, motor/command socket or live simulator dependency.
Relative heading only. Physical observations integrate poll time, not sensor
time; the explicit analytic-test entry requires known simulated acquisition time.
"""
from collections import deque
import math

from imu_source import ImuSourceKind, ImuSourceSample, source_sample_from_observer

GRAVITY = 9.80665


def cross(a, b):
    return (a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0])


def multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw*bw - ax*bx - ay*by - az*bz,
            aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw)


def normalise(q):
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid shadow quaternion")
    return tuple(value/norm for value in q)


def rotate(q, vector):
    result = multiply(multiply(q, (0, *vector)), (q[0], -q[1], -q[2], -q[3]))
    return result[1:]


def increment(rate, dt):
    speed = math.hypot(*rate)
    half_angle = speed * dt / 2
    scale = math.sin(half_angle)/speed if speed > 1e-12 else dt/2
    return (math.cos(half_angle), *(value*scale for value in rate))


def gravity_alignment(unit_up):
    if unit_up[2] < -1 + 1e-9:
        return (0, 1, 0, 0)  # Deterministic antipodal rotation, arbitrary heading.
    return normalise((1 + unit_up[2], *cross(unit_up, (0, 0, 1))))


class ImuShadowEstimator:
    def __init__(self, mounting_quaternion=None, tilt_tau_s=0.5):
        if not math.isfinite(tilt_tau_s) or not 0.01 <= tilt_tau_s <= 60:
            raise ValueError("shadow tilt time constant must be 0.01..60 s")
        if mounting_quaternion is not None:
            if (len(mounting_quaternion) != 4 or not all(math.isfinite(v) for v in mounting_quaternion)
                    or abs(math.hypot(*mounting_quaternion) - 1) > 1e-6):
                raise ValueError("shadow mounting must be an explicit unit wxyz quaternion")
            mounting_quaternion = tuple(mounting_quaternion)
        self.mounting = mounting_quaternion
        self.tilt_tau_s = tilt_tau_s
        self.identity = None
        self.retired = deque(maxlen=32)
        self.sample = None
        self.q = None
        self.last_frame = 0
        self.last_wire_values = None
        self.last_poll_ms = None
        self.last_step_ms = None
        self.last_acquisition_ms = None
        self.sequence = self.resets = 0
        self.reason = "waiting_for_source"
        self.dt_ms = None
        self.gravity_corrected = False
        self.integration_clock = "server_poll_not_sensor_acquisition"

    def clear(self, reason):
        if self.q is not None:
            self.resets += 1
        self.q = self.sample = None
        self.last_step_ms = None
        self.reason = reason
        self.dt_ms = None
        self.gravity_corrected = False

    def _begin_poll(self, now_ms):
        if not math.isfinite(now_ms) or now_ms < 0:
            self.clear("invalid_clock")
            return False
        if self.last_poll_ms is not None and now_ms <= self.last_poll_ms:
            self.clear("clock_regression")
            return False
        self.last_poll_ms = now_ms
        self.gravity_corrected = False
        return True

    def observe(self, packet, now_ms):
        self.integration_clock = "server_poll_not_sensor_acquisition"
        if not self._begin_poll(now_ms):
            return self.snapshot(max(0, now_ms) if math.isfinite(now_ms) else 0)
        try:
            sample = source_sample_from_observer(packet, now_ms)
        except (ValueError, KeyError, TypeError, OverflowError):
            self.clear("source_unavailable_or_invalid")
            return self.snapshot(now_ms)
        return self._consume_sample(sample, now_ms)

    def observe_simulated(self, sample, now_ms):
        """Explicit test-local entry: known same-clock simulated acquisition only.

        Not reachable from the TLS observer. Physical/recorded samples cannot
        select this clock or acquire fabricated timestamps through this API.
        """
        self.integration_clock = "simulation_acquisition_time"
        if not self._begin_poll(now_ms):
            return self.snapshot(max(0, now_ms) if math.isfinite(now_ms) else 0)
        if (not isinstance(sample, ImuSourceSample)
                or sample.identity.kind is not ImuSourceKind.PHYSICS_SIMULATION
                or sample.acquisition_clock != "simulation_time"
                or sample.acquisition_time_ms is None):
            self.clear("simulated_source_unavailable_or_invalid")
            return self.snapshot(now_ms)
        return self._consume_sample(sample, now_ms)

    def _consume_sample(self, sample, now_ms):
        if not sample.recent(now_ms):
            self.clear("stale_or_clock_invalid")
            return self.snapshot(now_ms)
        identity = sample.identity
        if identity != self.identity:
            # Epoch regression or source provenance changes may not resurrect old attitude.
            if self.identity is not None:
                same_stream = identity.stream_id == self.identity.stream_id
                if same_stream and (identity.epoch < self.identity.epoch or identity.kind != self.identity.kind
                                    or identity.sensor_id != self.identity.sensor_id):
                    self.clear("source_order_rejected")
                    return self.snapshot(now_ms)
                if identity in self.retired:
                    self.clear("retired_source_rejected")
                    return self.snapshot(now_ms)
                self.retired.append(self.identity)
            self.clear("source_changed")
            self.identity = identity
            self.last_frame = 0
            self.last_wire_values = None
            self.last_acquisition_ms = None
        values = (sample.accel_mps2, sample.gyro_radps, sample.acquisition_time_ms, sample.acquisition_clock)
        if sample.frame_sequence < self.last_frame:
            self.clear("frame_order_rejected")
            return self.snapshot(now_ms)
        if sample.frame_sequence == self.last_frame:
            if values != self.last_wire_values:
                # Same frame cannot acquire different values. RTT bounds can
                # legitimately improve on a later poll, but we deliberately
                # retain the first conservative receipt-age bound until expiry.
                self.clear("cached_frame_rewritten")
            elif self.sample is not None and not self.sample.recent(now_ms):
                self.clear("stale")
            return self.snapshot(now_ms)  # Repeated polls never integrate twice or refresh sample age.
        if sample.acquisition_time_ms is not None:
            if self.last_acquisition_ms is not None and sample.acquisition_time_ms <= self.last_acquisition_ms:
                self.clear("acquisition_clock_regression")
                return self.snapshot(now_ms)
            # This high-water mark survives estimate invalidation. Only a new
            # source/epoch can restart its clock; clearing q cannot accept a
            # second regressing timestamp as a fresh initialisation.
            self.last_acquisition_ms = sample.acquisition_time_ms
        self.last_frame = sample.frame_sequence
        self.last_wire_values = values
        accel, gyro = sample.accel_mps2, sample.gyro_radps
        if self.mounting is not None:
            accel, gyro = rotate(self.mounting, accel), rotate(self.mounting, gyro)
        accel = self._gravity_vector(sample, accel)
        norm = math.hypot(*accel)
        usable_gravity = abs(norm - GRAVITY) <= 0.15 * GRAVITY
        up = tuple(value/norm for value in accel) if norm > 1e-12 else None
        if self.q is None:
            if not usable_gravity:
                self.clear("waiting_for_gravity_initialisation")
                return self.snapshot(now_ms)
            self._initialise_attitude(up)
            self.reason = "initialised"
        else:
            integration_ms = sample.acquisition_time_ms if sample.acquisition_time_ms is not None else now_ms
            dt = (integration_ms - self.last_step_ms) / 1000
            self.dt_ms = dt * 1000
            if not 0 < dt <= min(sample.stale_after_ms / 1000, 0.2):
                self.clear("acquisition_clock_regression" if dt <= 0 and sample.acquisition_time_ms is not None
                           else "integration_gap")
                return self.snapshot(now_ms)
            self._advance_attitude(gyro, dt, up, usable_gravity)
            self.reason = "tracking"
        self.sample = sample
        self.last_step_ms = sample.acquisition_time_ms if sample.acquisition_time_ms is not None else now_ms
        return self.snapshot(now_ms)

    def _gravity_vector(self, sample, accel):
        return accel

    def _initialise_attitude(self, up):
        self.q = gravity_alignment(up)

    def _advance_attitude(self, gyro, dt, up, usable_gravity):
        self.q = normalise(multiply(self.q, increment(gyro, dt)))
        if usable_gravity:
            inverse = (self.q[0], -self.q[1], -self.q[2], -self.q[3])
            predicted_up = rotate(inverse, (0, 0, 1))
            correction = tuple(value/self.tilt_tau_s for value in cross(up, predicted_up))
            self.q = normalise(multiply(self.q, increment(correction, dt)))
            self.gravity_corrected = True

    def snapshot(self, now_ms):
        if self.sample is not None and not self.sample.recent(now_ms):
            self.clear("stale_or_clock_invalid")
        self.sequence += 1
        result = {"type": "imu_shadow", "schema_version": 1, "shadow_sequence": self.sequence,
                  "shadow_only": True, "qualified_for_control": False,
                  "estimate_available": self.q is not None, "reason": self.reason,
                  "published_monotonic_ms": now_ms, "reset_count": self.resets,
                  "estimate_frame": "server_body_assumed" if self.mounting else "sensor_unmapped",
                  "mounting_verified": False, "mounting_quaternion_wxyz": self.mounting,
                  "tilt_tau_s": self.tilt_tau_s, "gravity_correction_applied": self.gravity_corrected,
                  "integration_dt_ms": self.dt_ms, "integration_clock": self.integration_clock,
                  "yaw_reference": "arbitrary_initial_relative_unqualified",
                  "source_kind": self.identity.kind.value if self.identity else "unknown",
                  "sensor_id": self.identity.sensor_id if self.identity else None,
                  "source_stream_id": self.identity.stream_id if self.identity else None,
                  "source_epoch": self.identity.epoch if self.identity else 0,
                  "raw_frame_sequence": self.last_frame}
        if self.sample is not None and self.q is not None:
            w, x, y, z = self.q
            result["quaternion_wxyz"] = self.q
            result["roll_pitch_yaw_rad"] = (math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y)),
                math.asin(max(-1, min(1, 2*(w*y - z*x)))), math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z)))
            result["receipt_age_upper_ms"] = (self.sample.receipt_age_upper_ms + now_ms
                                               - self.sample.observed_monotonic_ms)
            result["accel_norm_mps2"] = math.hypot(*self.sample.accel_mps2)
            result["gyro_norm_radps"] = math.hypot(*self.sample.gyro_radps)
            if self.sample.acquisition_time_ms is not None:
                result["simulation_acquisition_time_ms"] = self.sample.acquisition_time_ms
        return result

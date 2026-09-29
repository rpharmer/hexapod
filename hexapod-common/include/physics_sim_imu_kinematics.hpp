#pragma once

#include "physics_sim_protocol.hpp"

namespace physics_sim {

/// Sample only the physics interval, never the change across a correction or
/// network delay. Inputs are double-precision sim-world velocities/gravity.
inline bool fillImuKinematics(const std::array<double, 3>& linear_before,
                              const std::array<double, 3>& angular_before,
                              const std::array<double, 3>& linear_after,
                              const std::array<double, 3>& angular_after,
                              const std::array<double, 3>& gravity,
                              double dt_seconds,
                              bool completed,
                              StateResponse& out) {
    out.imu_kinematics_revision = 1;
    out.imu_kinematics_valid = 0;
    out.imu_interval_seconds = 0;
    out.body_linear_acceleration.fill(0);
    out.body_angular_acceleration.fill(0);
    for (std::size_t axis = 0; axis < 3; ++axis) {
        out.world_gravity[axis] = static_cast<float>(gravity[axis]);
    }
    if (!completed || out.sequence_id == 0 || !std::isfinite(dt_seconds) || dt_seconds <= 0
        || (out.solver_status != SolverStatus::Healthy
            && out.solver_status != SolverStatus::RecoveredRetry)) return false;
    std::array<float, 3> acceleration{}, angular_acceleration{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        acceleration[axis] = static_cast<float>((linear_after[axis] - linear_before[axis]) / dt_seconds);
        angular_acceleration[axis] = static_cast<float>((angular_after[axis] - angular_before[axis]) / dt_seconds);
        if (!std::isfinite(linear_before[axis]) || !std::isfinite(linear_after[axis])
            || !std::isfinite(angular_before[axis]) || !std::isfinite(angular_after[axis])
            || !std::isfinite(acceleration[axis]) || !std::isfinite(angular_acceleration[axis])
            || !std::isfinite(out.world_gravity[axis])) return false;
    }
    const float interval = static_cast<float>(dt_seconds);
    if (!std::isfinite(interval) || interval <= 0) return false;
    out.body_linear_acceleration = acceleration;
    out.body_angular_acceleration = angular_acceleration;
    out.imu_interval_seconds = interval;
    out.imu_kinematics_valid = 1;
    return true;
}

} // namespace physics_sim

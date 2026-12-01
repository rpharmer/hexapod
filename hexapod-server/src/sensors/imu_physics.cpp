#include "imu_physics.hpp"

#include <cmath>

namespace {

Vec3 simVecToServer(const float x, const float y, const float z) {
    return Vec3{-static_cast<double>(z), static_cast<double>(x), static_cast<double>(y)};
}

Mat3 quatWxyzToMat3(const double w, const double x, const double y, const double z) {
    const double n = w * w + x * x + y * y + z * z;
    const double s = n > 0.0 ? 2.0 / n : 0.0;
    const double wx = s * w * x;
    const double wy = s * w * y;
    const double wz = s * w * z;
    const double xx = s * x * x;
    const double xy = s * x * y;
    const double xz = s * x * z;
    const double yy = s * y * y;
    const double yz = s * y * z;
    const double zz = s * z * z;
    Mat3 r{};
    r.m[0][0] = 1.0 - (yy + zz);
    r.m[0][1] = xy - wz;
    r.m[0][2] = xz + wy;
    r.m[1][0] = xy + wz;
    r.m[1][1] = 1.0 - (xx + zz);
    r.m[1][2] = yz - wx;
    r.m[2][0] = xz - wy;
    r.m[2][1] = yz + wx;
    r.m[2][2] = 1.0 - (xx + yy);
    return r;
}

Mat3 frameSimToServer() {
    Mat3 r{};
    r.m[0][0] = 0.0;
    r.m[0][1] = 0.0;
    r.m[0][2] = -1.0;
    r.m[1][0] = 1.0;
    r.m[1][1] = 0.0;
    r.m[1][2] = 0.0;
    r.m[2][0] = 0.0;
    r.m[2][1] = 1.0;
    r.m[2][2] = 0.0;
    return r;
}

} // namespace

void imuSampleFromPhysicsStateResponse(const physics_sim::StateResponse& rsp,
                                      const TimePointUs timestamp_us,
                                      ImuSample& out,
                                      const Vec3& sensor_offset_body_m) {
    out = ImuSample{};
    out.timestamp_us = timestamp_us;
    out.source = ImuSourceKind::PhysicsSimulation;
    double quaternion_norm_squared = 0;
    for (float value : rsp.body_orientation) {
        if (!std::isfinite(value)) return;
        quaternion_norm_squared += static_cast<double>(value) * value;
    }
    if (quaternion_norm_squared <= 0) return;
    for (float value : rsp.body_angular_velocity) if (!std::isfinite(value)) return;

    const Vec3 w_srv = simVecToServer(
        rsp.body_angular_velocity[0], rsp.body_angular_velocity[1], rsp.body_angular_velocity[2]);

    const Mat3 R_sim = quatWxyzToMat3(static_cast<double>(rsp.body_orientation[0]),
                                      static_cast<double>(rsp.body_orientation[1]),
                                      static_cast<double>(rsp.body_orientation[2]),
                                      static_cast<double>(rsp.body_orientation[3]));
    const Mat3 R_ws = frameSimToServer();
    const Mat3 R_srv = R_ws * R_sim * R_ws.transpose();

    // C maps polar vectors (-z,x,y), but det(C)=-1. Angular velocity is
    // axial: w_server_world = det(C) C w_sim_world. Then express it in
    // body axes, just like the accelerometer and the ImuSample contract.
    const Vec3 w_body = R_srv.transpose() * (w_srv * -1.0);
    out.gyro_radps = AngularVelocityRadPerSec3{w_body};

    // A current pose/rate still defines the bridge's body twist, even if no
    // acceleration interval exists. The complete IMU remains invalid, with
    // zero accel; never mark that partial information as a fresh IMU sample.
    if (rsp.imu_kinematics_revision != 1 || rsp.imu_kinematics_valid != 1 || rsp.sequence_id == 0
        || !std::isfinite(rsp.imu_interval_seconds) || rsp.imu_interval_seconds <= 0
        || (rsp.solver_status != physics_sim::SolverStatus::Healthy
            && rsp.solver_status != physics_sim::SolverStatus::RecoveredRetry)
        || !std::isfinite(sensor_offset_body_m.x) || !std::isfinite(sensor_offset_body_m.y)
        || !std::isfinite(sensor_offset_body_m.z)) return;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        if (!std::isfinite(rsp.body_linear_acceleration[axis])
            || !std::isfinite(rsp.body_angular_acceleration[axis])
            || !std::isfinite(rsp.world_gravity[axis])) return;
    }

    const Vec3 acceleration_world = simVecToServer(
        rsp.body_linear_acceleration[0], rsp.body_linear_acceleration[1], rsp.body_linear_acceleration[2]);
    const Vec3 gravity_world = simVecToServer(rsp.world_gravity[0], rsp.world_gravity[1], rsp.world_gravity[2]);
    const Vec3 alpha_world = simVecToServer(
        rsp.body_angular_acceleration[0], rsp.body_angular_acceleration[1], rsp.body_angular_acceleration[2]) * -1.0;
    const Vec3 alpha_body = R_srv.transpose() * alpha_world;
    out.accel_mps2 = R_srv.transpose() * (acceleration_world - gravity_world)
        + cross(alpha_body, sensor_offset_body_m)
        + cross(w_body, cross(w_body, sensor_offset_body_m));
    if (!std::isfinite(out.accel_mps2.x) || !std::isfinite(out.accel_mps2.y)
        || !std::isfinite(out.accel_mps2.z)) {
        out.accel_mps2 = Vec3{};
        out.gyro_radps = AngularVelocityRadPerSec3{};
        return;
    }
    out.integration_interval_s=static_cast<double>(rsp.imu_interval_seconds);
    out.acceleration_operator=(sensor_offset_body_m.x==0&&sensor_offset_body_m.y==0&&sensor_offset_body_m.z==0)?
        ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom:
        ImuAccelerationOperator::PhysicsMeanWithEndpointLeverApproximation;
    out.valid = true;
}

Vec3 physicsSimWorldAngularVelocity(const Mat3& server_body_to_world,
                                   const AngularVelocityRadPerSec3& body_rate) {
    // Inverse axial transform: det(C) C^T R_server_body_to_world w_body.
    const Vec3 world_rate = server_body_to_world * body_rate.raw();
    return Vec3{-world_rate.y, -world_rate.z, world_rate.x};
}

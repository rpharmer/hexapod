#include "dummy_imu.hpp"
#include "estimator.hpp"
#include "imu_physics.hpp"
#include "math_types.hpp"
#include "physics_sim_protocol.hpp"
#include "software_imu.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>

namespace {

bool expect(bool condition, const char* message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

bool nearlyEqual(double lhs, double rhs, double eps = 1e-5) {
    return std::abs(lhs - rhs) <= eps;
}

physics_sim::StateResponse sampledState() {
    physics_sim::StateResponse rsp{};
    rsp.sequence_id = 1;
    rsp.body_orientation = {1, 0, 0, 0};
    rsp.imu_kinematics_valid = 1;
    rsp.imu_interval_seconds = 0.005f;
    return rsp;
}

bool specificForceAudit() {
    auto rsp = sampledState();
    ImuSample imu;
    // Actual simulated gravity, including non-standard and zero-g worlds.
    rsp.world_gravity = {0, -10, 0};
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{1}, imu);
    if (!expect(imu.valid && vecNorm(imu.accel_mps2 - Vec3{0, 0, 10}) < 1e-10,
                "supported rest reads upward specific force using configured gravity")) return false;
    if(!expect(imu.acceleration_operator==ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom&&
        imu.integration_interval_s==double(rsp.imu_interval_seconds),"physics mean must retain operator and duration, not a point label"))return false;
    rsp.body_linear_acceleration = rsp.world_gravity;
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{2}, imu);
    if (!expect(imu.valid && vecNorm(imu.accel_mps2) < 1e-10,
                "free fall must read zero specific force")) return false;
    rsp.body_linear_acceleration = {2, 3, -4};
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{3}, imu);
    if (!expect(imu.valid && vecNorm(imu.accel_mps2 - Vec3{4, 2, 13}) < 1e-10,
                "linear acceleration is polar-mapped and gravity is subtracted")) return false;
    rsp.world_gravity.fill(0);
    rsp.body_linear_acceleration.fill(0);
    rsp.body_linear_velocity = {1, 2, 3};
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{4}, imu);
    if (!expect(imu.valid && vecNorm(imu.accel_mps2) == 0,
                "constant velocity in zero gravity reads zero")) return false;
    // Sim +Y angular velocity is server -Z. With r_body=(1,0,0),
    // centripetal acceleration is -4X, angular-acceleration term is -3Y.
    rsp.body_angular_velocity = {0, 2, 0};
    rsp.body_angular_acceleration = {0, 3, 0};
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{5}, imu, Vec3{1, 0, 0});
    if (!expect(imu.valid && vecNorm(imu.accel_mps2 - Vec3{-4, -3, 0}) < 1e-10,
                "offset sensor includes centripetal and tangential acceleration")) return false;
    if(!expect(imu.acceleration_operator==ImuAccelerationOperator::PhysicsMeanWithEndpointLeverApproximation,
        "endpoint lever approximation must not claim the COM interval operator"))return false;
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{6}, imu);
    if (!expect(imu.valid && vecNorm(imu.accel_mps2) == 0,
                "COM sensor has no fictitious rotation-only acceleration")) return false;

    for (auto status : {physics_sim::SolverStatus::HeldLastGood, physics_sim::SolverStatus::UnsupportedIsland}) {
        rsp.solver_status = status;
        imuSampleFromPhysicsStateResponse(rsp, TimePointUs{7}, imu);
        if (!expect(!imu.valid, "held/unsupported state cannot yield fresh IMU")) return false;
        if(!expect(imu.acceleration_operator==ImuAccelerationOperator::Unknown&&imu.integration_interval_s==0,
            "failed IMU retained a previous valid operator/duration"))return false;
    }
    rsp = sampledState();
    rsp.sequence_id = 0;
    rsp.body_angular_velocity = {0, 2, 0};
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{8}, imu);
    if (!expect(!imu.valid && imu.gyro_radps.z == -2 && vecNorm(imu.accel_mps2) == 0,
                "snapshot has no valid IMU, but current body-rate conversion is preserved")) return false;
    rsp = sampledState();
    rsp.imu_kinematics_valid = 0;
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{9}, imu);
    if (!expect(!imu.valid, "incomplete interval is rejected, not gravity-only fallback")) return false;
    rsp = sampledState();
    rsp.body_orientation.fill(0);
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{10}, imu);
    if (!expect(!imu.valid, "zero quaternion is rejected")) return false;
    rsp = sampledState();
    rsp.body_linear_acceleration[0] = std::numeric_limits<float>::quiet_NaN();
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{11}, imu);
    if (!expect(!imu.valid, "nonfinite dynamics is rejected")) return false;
    rsp = sampledState();
    rsp.imu_interval_seconds = 0;
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{12}, imu);
    if (!expect(!imu.valid, "zero interval is rejected")) return false;
    rsp = sampledState();
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{13}, imu,
                                     Vec3{std::numeric_limits<double>::infinity(), 0, 0});
    return expect(!imu.valid, "nonfinite sensor location is rejected");
}

// Independent quaternion-vector rotation, used to differentiate the mapped pose.
Mat3 rotation(const std::array<float, 4>& q) {
    const double norm = std::sqrt(q[0]*double(q[0]) + q[1]*double(q[1]) +
                                  q[2]*double(q[2]) + q[3]*double(q[3]));
    const Vec3 vector{q[1]/norm, q[2]/norm, q[3]/norm};
    Mat3 result{};
    for (int col = 0; col < 3; ++col) {
        Vec3 axis{};
        if (col == 0) axis.x = 1;
        if (col == 1) axis.y = 1;
        if (col == 2) axis.z = 1;
        const Vec3 twice_cross = cross(vector, axis) * 2.0;
        const Vec3 mapped = axis + twice_cross * (q[0]/norm) + cross(vector, twice_cross);
        result.m[0][col] = mapped.x; result.m[1][col] = mapped.y; result.m[2][col] = mapped.z;
    }
    return result;
}

bool rotatedOffsetAudit() {
    Mat3 basis{};
    basis.m[0][2] = -1; basis.m[1][0] = 1; basis.m[2][1] = 1;
    std::mt19937 random(146);
    std::uniform_real_distribution<double> coordinate(-1, 1);
    for (int sample = 0; sample < 1000; ++sample) {
        auto rsp = sampledState();
        for (auto& value : rsp.body_orientation) value = static_cast<float>(coordinate(random));
        for (auto& value : rsp.body_angular_velocity) value = static_cast<float>(coordinate(random));
        for (auto& value : rsp.body_angular_acceleration) value = static_cast<float>(coordinate(random));
        for (auto& value : rsp.body_linear_acceleration) value = static_cast<float>(coordinate(random));
        const Vec3 offset_body{coordinate(random)*0.1, coordinate(random)*0.1, coordinate(random)*0.1};
        const Mat3 sim_rotation = rotation(rsp.body_orientation);
        const Mat3 server_rotation = basis * sim_rotation * basis.transpose();
        const Vec3 r_world_sim = sim_rotation * (basis.transpose() * offset_body);
        const Vec3 w{rsp.body_angular_velocity[0], rsp.body_angular_velocity[1], rsp.body_angular_velocity[2]};
        const Vec3 alpha{rsp.body_angular_acceleration[0], rsp.body_angular_acceleration[1], rsp.body_angular_acceleration[2]};
        const Vec3 accel{rsp.body_linear_acceleration[0], rsp.body_linear_acceleration[1], rsp.body_linear_acceleration[2]};
        const Vec3 gravity{rsp.world_gravity[0], rsp.world_gravity[1], rsp.world_gravity[2]};
        // Oracle constructed entirely in the proper, right-handed sim frame,
        // before polar mapping the resulting sensor-point acceleration.
        const Vec3 expected = server_rotation.transpose() * (basis *
            (accel + cross(alpha, r_world_sim) + cross(w, cross(w, r_world_sim)) - gravity));
        ImuSample imu;
        imuSampleFromPhysicsStateResponse(rsp, TimePointUs{44}, imu, offset_body);
        if (!expect(imu.valid && vecNorm(imu.accel_mps2 - expected) < 1e-10,
                    "rotated offset specific force agrees with sim-world rigid-point oracle")) return false;
    }
    return true;
}

bool rotatedRateAudit() {
    Mat3 basis{};
    basis.m[0][2] = -1; basis.m[1][0] = 1; basis.m[2][1] = 1;
    std::mt19937 random(145);
    std::uniform_real_distribution<double> coordinate(-1, 1);
    constexpr double dt = 1e-6;
    for (int sample = 0; sample < 1000; ++sample) {
        physics_sim::StateResponse rsp = sampledState();
        for (auto& entry : rsp.body_orientation) entry = static_cast<float>(coordinate(random));
        for (auto& entry : rsp.body_angular_velocity) entry = static_cast<float>(coordinate(random));
        const Mat3 sim_rotation = rotation(rsp.body_orientation);
        const Mat3 server_rotation = basis * sim_rotation * basis.transpose();
        const Vec3 sim_rate{rsp.body_angular_velocity[0], rsp.body_angular_velocity[1], rsp.body_angular_velocity[2]};
        // World angular velocity integrates by LEFT multiplication in minphys3d.
        Mat3 delta = Mat3::identity();
        delta.m[0][1] = -sim_rate.z * dt; delta.m[0][2] = sim_rate.y * dt;
        delta.m[1][0] = sim_rate.z * dt; delta.m[1][2] = -sim_rate.x * dt;
        delta.m[2][0] = -sim_rate.y * dt; delta.m[2][1] = sim_rate.x * dt;
        const Mat3 next_server = basis * (delta * sim_rotation) * basis.transpose();
        const Mat3 difference = server_rotation.transpose() * next_server;
        const Vec3 differentiated{
            (difference.m[2][1] - difference.m[1][2]) / (2*dt),
            (difference.m[0][2] - difference.m[2][0]) / (2*dt),
            (difference.m[1][0] - difference.m[0][1]) / (2*dt)};
        ImuSample imu;
        imuSampleFromPhysicsStateResponse(rsp, TimePointUs{42}, imu);
        const Vec3 round_trip = physicsSimWorldAngularVelocity(server_rotation, imu.gyro_radps);
        if (!expect(vecNorm(imu.gyro_radps.raw() - differentiated) < 1e-7,
                    "body gyro must match the derivative of the mapped orientation") ||
            !expect(vecNorm(round_trip - sim_rate) < 1e-7, "correction angular rate must round-trip") ||
            !expect(nearlyEqual(vecNorm(imu.accel_mps2), 9.80665, 5e-7), "zero-acceleration magnitude stays 1g")) return false;
    }
    return true;
}

} // namespace

int main() {
    physics_sim::StateResponse rsp = sampledState();
    rsp.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::StateResponse);
    rsp.body_orientation[0] = 1.0f;
    rsp.body_orientation[1] = 0.0f;
    rsp.body_orientation[2] = 0.0f;
    rsp.body_orientation[3] = 0.0f;
    rsp.body_angular_velocity[0] = 0.0f;
    rsp.body_angular_velocity[1] = 0.0f;
    rsp.body_angular_velocity[2] = 0.0f;

    ImuSample imu{};
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{42}, imu);
    if (!expect(imu.valid, "IMU sample should be marked valid") ||
        !expect(nearlyEqual(imu.accel_mps2.x, 0.0) && nearlyEqual(imu.accel_mps2.y, 0.0) &&
                    nearlyEqual(imu.accel_mps2.z, 9.80665),
                "upright identity pose should read ~+Z gravity specific force") ||
        !expect(nearlyEqual(imu.gyro_radps.x, 0.0) && nearlyEqual(imu.gyro_radps.y, 0.0) &&
                    nearlyEqual(imu.gyro_radps.z, 0.0),
                "zero sim angular velocity should map to zero gyro")) {
        return EXIT_FAILURE;
    }

    const double half = static_cast<double>(std::sqrt(2.0) * 0.5);
    rsp.body_orientation[0] = static_cast<float>(half);
    rsp.body_orientation[1] = static_cast<float>(half);
    rsp.body_orientation[2] = 0.0f;
    rsp.body_orientation[3] = 0.0f;
    rsp.body_angular_velocity[0] = 0.0f;
    rsp.body_angular_velocity[1] = 0.1f;
    rsp.body_angular_velocity[2] = 0.0f;
    imuSampleFromPhysicsStateResponse(rsp, TimePointUs{43}, imu);
    const double an = vecNorm(imu.accel_mps2);
    if (!expect(nearlyEqual(an, 9.80665, 1e-3),
                "rotated rest pose should keep specific-force magnitude near 1g") ||
        !expect(nearlyEqual(imu.gyro_radps.x, -0.1) && nearlyEqual(imu.gyro_radps.y, 0.0) &&
                    nearlyEqual(imu.gyro_radps.z, 0.0),
                "gyro must include axial sign and world-to-body rotation") ||
        !expect(imu.source == ImuSourceKind::PhysicsSimulation, "physics provenance must be explicit") ||
        !rotatedRateAudit() || !specificForceAudit() || !rotatedOffsetAudit()) {
        return EXIT_FAILURE;
    }

    RobotState st{};
    DummyImu dummy{};
    dummy.sample.gyro_radps = AngularVelocityRadPerSec3{0.2, 0.0, 0.0};
    dummy.sample.accel_mps2 = Vec3{0.0, 1.0, 9.0};
    dummy.sample.valid = true;
    dummy.inject(st, TimePointUs{100});
    if (!expect(st.imu.source == ImuSourceKind::TestInjection, "dummy source cannot masquerade as hardware")) return EXIT_FAILURE;
    if (!expect(st.has_imu && st.imu.valid && st.imu.timestamp_us.value == 100,
                 "dummy IMU should stamp RobotState") ||
        !expect(nearlyEqual(st.imu.accel_mps2.y, 1.0), "dummy should copy accel")) {
        return EXIT_FAILURE;
    }
    dummy.enabled = false;
    dummy.inject(st, TimePointUs{101});
    if (!expect(!st.has_imu, "disabled dummy should clear has_imu")) {
        return EXIT_FAILURE;
    }

    SimpleEstimator est{};
    RobotState raw{};
    raw.sample_id = 7;
    raw.timestamp_us = TimePointUs{9'000'000};
    raw.foot_contacts.fill(true);
    raw.has_imu = true;
    raw.imu.valid = true;
    raw.imu.gyro_radps = AngularVelocityRadPerSec3{0.03, -0.02, 0.01};
    raw.imu.accel_mps2 = Vec3{0.1, -0.2, 9.7};
    const RobotState out = est.update(raw);
    if (!expect(out.has_imu && out.imu.valid && nearlyEqual(out.imu.accel_mps2.z, 9.7),
                 "SimpleEstimator should pass IMU through from raw state")) {
        return EXIT_FAILURE;
    }

    RobotState raw_sw{};
    raw_sw.has_imu = false;
    RobotState est_sw{};
    est_sw.has_body_twist_state = true;
    est_sw.timestamp_us = TimePointUs{500};
    est_sw.body_twist_state.twist_pos_rad = EulerAnglesRad3{0.1, -0.05, 0.0};
    est_sw.body_twist_state.twist_vel_radps = AngularVelocityRadPerSec3{0.01, -0.02, 0.0};
    fillSoftwareImuIfNoHardware(raw_sw, est_sw);
    if (!expect(est_sw.imu.source == ImuSourceKind::ContactPlaneSynthetic,
                "plane fallback source must be identifiable")) return EXIT_FAILURE;
    if (!expect(est_sw.has_imu && est_sw.imu.valid && est_sw.imu.timestamp_us.value == 500,
                 "fillSoftwareImuIfNoHardware should mark IMU valid") ||
        !expect(nearlyEqual(est_sw.imu.gyro_radps.x, 0.01) && nearlyEqual(est_sw.imu.gyro_radps.y, -0.02) &&
                    nearlyEqual(est_sw.imu.gyro_radps.z, 0.0),
                 "software gyro should copy converted plane body rates, still synthetic") ||
        !expect(nearlyEqual(vecNorm(est_sw.imu.accel_mps2), 9.80665, 2e-3),
                 "software accel magnitude should stay ~1g for tilted plane attitude")) {
        return EXIT_FAILURE;
    }

    RobotState raw_hw{};
    if(!expect(est_sw.imu.acceleration_operator==ImuAccelerationOperator::GravityOnlyProxy&&est_sw.imu.integration_interval_s==0,
        "synthetic gravity proxy must not claim an inertial interval measurement"))return EXIT_FAILURE;
    raw_hw.has_imu = true;
    raw_hw.imu.valid = true;
    raw_hw.imu.accel_mps2 = Vec3{1.0, 2.0, 3.0};
    RobotState est_hw{};
    est_hw.has_body_twist_state = true;
    est_hw.body_twist_state.twist_pos_rad = EulerAnglesRad3{0.5, 0.5, 0.0};
    fillSoftwareImuIfNoHardware(raw_hw, est_hw);
    if (!expect(!est_hw.has_imu,
                 "software IMU fill should be skipped when raw already carries IMU")) {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

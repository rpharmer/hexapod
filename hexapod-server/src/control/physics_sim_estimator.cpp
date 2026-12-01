#include "physics_sim_estimator.hpp"

void PhysicsSimEstimator::configure(const control_config::FusionConfig& config) {
    fusion_.configure(config);
}

void PhysicsSimEstimator::reset() {
    fusion_.reset();
}

RobotState PhysicsSimEstimator::update(const RobotState& raw) {
    RobotState source=raw;
    source.estimation_evidence.simulated=true;
    source.estimation_evidence.planar_position_measured=raw.has_body_twist_state;
    source.estimation_evidence.planar_velocity_measured=raw.has_body_twist_state;
    source.estimation_evidence.heading_measured=raw.has_body_twist_state;
    source.estimation_evidence.independent_body_gyro=raw.has_imu&&raw.imu.valid&&raw.imu.source==ImuSourceKind::PhysicsSimulation;
    RobotState out = fusion_.update(source, state_fusion::FusionSourceMode::Measured);
    if (raw.has_body_twist_state) {
        out.has_body_twist_state = true;
    }
    return out;
}

#include "robot_runtime.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_config.hpp"
#include "foot_terrain.hpp"
#include "leg_fk.hpp"
#include "local_map.hpp"
#include "plane_estimation.hpp"
#include "replay_json.hpp"
#include "physics_sim_bridge.hpp"
#include "imu_physics.hpp"
#include "servo_dynamics_clamp.hpp"
#include "swing_link_rate_governor.hpp"

namespace {

enum class PhysicsSimCorrectionMode {
    None = 0,
    Soft,
    Strong,
    HardReset,
};

const char* correctionModeName(const PhysicsSimCorrectionMode mode) {
    switch (mode) {
        case PhysicsSimCorrectionMode::Soft:
            return "soft";
        case PhysicsSimCorrectionMode::Strong:
            return "strong";
        case PhysicsSimCorrectionMode::HardReset:
            return "hard_reset";
        case PhysicsSimCorrectionMode::None:
        default:
            return "none";
    }
}

const char* robotModeName(const RobotMode mode) {
    switch (mode) {
        case RobotMode::SAFE_IDLE:
            return "SAFE_IDLE";
        case RobotMode::HOMING:
            return "HOMING";
        case RobotMode::STAND:
            return "STAND";
        case RobotMode::WALK:
            return "WALK";
        case RobotMode::FAULT:
            return "FAULT";
    }
    return "UNKNOWN";
}

const char* faultCodeName(const FaultCode fault) {
    switch (fault) {
        case FaultCode::NONE:
            return "NONE";
        case FaultCode::BUS_TIMEOUT:
            return "BUS_TIMEOUT";
        case FaultCode::ESTOP:
            return "ESTOP";
        case FaultCode::TIP_OVER:
            return "TIP_OVER";
        case FaultCode::ESTIMATOR_INVALID:
            return "ESTIMATOR_INVALID";
        case FaultCode::MOTOR_FAULT:
            return "MOTOR_FAULT";
        case FaultCode::JOINT_LIMIT:
            return "JOINT_LIMIT";
        case FaultCode::COMMAND_TIMEOUT:
            return "COMMAND_TIMEOUT";
        case FaultCode::BODY_COLLAPSE:
            return "BODY_COLLAPSE";
    }
    return "UNKNOWN";
}

const char* bridgeErrorName(const BridgeError error) {
    switch (error) {
        case BridgeError::None:
            return "none";
        case BridgeError::NotReady:
            return "not_ready";
        case BridgeError::TransportFailure:
            return "transport_failure";
        case BridgeError::ProtocolFailure:
            return "protocol_failure";
        case BridgeError::Timeout:
            return "timeout";
        case BridgeError::Unsupported:
            return "unsupported";
    }
    return "unknown";
}

const char* bridgePhaseName(const BridgeFailurePhase phase) {
    switch (phase) {
        case BridgeFailurePhase::None:
            return "none";
        case BridgeFailurePhase::Readiness:
            return "readiness";
        case BridgeFailurePhase::CapabilityNegotiation:
            return "capability_negotiation";
        case BridgeFailurePhase::CommandTransport:
            return "command_transport";
        case BridgeFailurePhase::CommandResponse:
            return "command_response";
        case BridgeFailurePhase::CommandDecode:
            return "command_decode";
        case BridgeFailurePhase::CommandExecution:
            return "command_execution";
        case BridgeFailurePhase::Initialization:
            return "initialization";
    }
    return "unknown";
}

uint64_t ageUsAt(const TimePointUs now, const TimePointUs then) {
    if (then.isZero() || now.value <= then.value) {
        return 0;
    }
    return now.value - then.value;
}

telemetry::FusionCorrectionMode toTelemetryCorrectionMode(const PhysicsSimCorrectionMode mode) {
    switch (mode) {
        case PhysicsSimCorrectionMode::Soft:
            return telemetry::FusionCorrectionMode::Soft;
        case PhysicsSimCorrectionMode::Strong:
            return telemetry::FusionCorrectionMode::Strong;
        case PhysicsSimCorrectionMode::HardReset:
            return telemetry::FusionCorrectionMode::HardReset;
        case PhysicsSimCorrectionMode::None:
        default:
            return telemetry::FusionCorrectionMode::None;
    }
}

physics_sim::ContactPhase toPhysicsSimPhase(const ContactPhase phase) {
    switch (phase) {
        case ContactPhase::Swing:
            return physics_sim::ContactPhase::Swing;
        case ContactPhase::ExpectedTouchdown:
            return physics_sim::ContactPhase::ExpectedTouchdown;
        case ContactPhase::ContactCandidate:
            return physics_sim::ContactPhase::ContactCandidate;
        case ContactPhase::ConfirmedStance:
            return physics_sim::ContactPhase::ConfirmedStance;
        case ContactPhase::LostCandidate:
            return physics_sim::ContactPhase::LostCandidate;
        case ContactPhase::Search:
        default:
            return physics_sim::ContactPhase::Search;
    }
}

const char* contactPhaseName(const ContactPhase phase) {
    switch (phase) {
        case ContactPhase::Swing:
            return "swing";
        case ContactPhase::ExpectedTouchdown:
            return "expected_touchdown";
        case ContactPhase::ContactCandidate:
            return "contact_candidate";
        case ContactPhase::ConfirmedStance:
            return "confirmed_stance";
        case ContactPhase::LostCandidate:
            return "lost_candidate";
        case ContactPhase::Search:
        default:
            return "search";
    }
}

template <typename T, std::size_t N, typename Formatter>
void appendArray(std::ostringstream& out, const std::array<T, N>& values, Formatter formatter) {
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (i > 0) {
            out << ',';
        }
        formatter(out, values[i]);
    }
}

void appendBoolArray01(std::ostringstream& out, const std::array<bool, kNumLegs>& values) {
    appendArray(out, values, [](std::ostringstream& stream, const bool value) { stream << (value ? '1' : '0'); });
}

void appendDoubleArray(std::ostringstream& out, const std::array<double, kNumLegs>& values) {
    appendArray(out, values, [](std::ostringstream& stream, const double value) { stream << value; });
}

void appendContactPhaseArray(std::ostringstream& out, const RobotState& est) {
    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        if (leg > 0) {
            out << ',';
        }
        out << contactPhaseName(est.foot_contact_fusion[leg].phase);
    }
}

void appendContactConfidenceArray(std::ostringstream& out, const RobotState& est) {
    for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
        if (leg > 0) {
            out << ',';
        }
        out << est.foot_contact_fusion[leg].confidence;
    }
}

Vec3 serverToSimVec(const Vec3& v) {
    return Vec3{v.y, v.z, -v.x};
}

std::array<float, 4> mat3ToQuaternion(const Mat3& m) {
    const double trace = m.m[0][0] + m.m[1][1] + m.m[2][2];
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        w = 0.25 * s;
        x = (m.m[2][1] - m.m[1][2]) / s;
        y = (m.m[0][2] - m.m[2][0]) / s;
        z = (m.m[1][0] - m.m[0][1]) / s;
    } else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
        const double s = std::sqrt(1.0 + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2.0;
        w = (m.m[2][1] - m.m[1][2]) / s;
        x = 0.25 * s;
        y = (m.m[0][1] + m.m[1][0]) / s;
        z = (m.m[0][2] + m.m[2][0]) / s;
    } else if (m.m[1][1] > m.m[2][2]) {
        const double s = std::sqrt(1.0 + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2.0;
        w = (m.m[0][2] - m.m[2][0]) / s;
        x = (m.m[0][1] + m.m[1][0]) / s;
        y = 0.25 * s;
        z = (m.m[1][2] + m.m[2][1]) / s;
    } else {
        const double s = std::sqrt(1.0 + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2.0;
        w = (m.m[1][0] - m.m[0][1]) / s;
        x = (m.m[0][2] + m.m[2][0]) / s;
        y = (m.m[1][2] + m.m[2][1]) / s;
        z = 0.25 * s;
    }
    const double norm = std::sqrt(w * w + x * x + y * y + z * z);
    if (norm <= 0.0) {
        return {1.0f, 0.0f, 0.0f, 0.0f};
    }
    return {static_cast<float>(w / norm),
            static_cast<float>(x / norm),
            static_cast<float>(y / norm),
            static_cast<float>(z / norm)};
}

BodyPose makeBodyPose(const RobotState& est) {
    BodyPose pose{};
    if (!est.has_body_twist_state) {
        return pose;
    }
    pose.position = est.body_twist_state.body_trans_m;
    pose.yaw = AngleRad{est.body_twist_state.twist_pos_rad.z};
    pose.pitch = AngleRad{est.body_twist_state.twist_pos_rad.y};
    pose.roll = AngleRad{est.body_twist_state.twist_pos_rad.x};
    return pose;
}

telemetry::LocomotionDebugSnapshot buildLocomotionDebugSnapshot(
    const RobotState& raw,
    const RobotState& estimated,
    const GaitState* gait_state,
    const LegTargets* planned_leg_targets,
    const JointTargets& joint_targets,
    const JointTargets* pre_slew_joint_targets,
    const std::array<double, kNumLegs>* latched_stroke_length_m,
    const std::array<Vec3, kNumLegs>* latched_plant_position_m,
    const HexapodGeometry& geometry,
    std::array<bool, kNumLegs>& contact_anchor_valid,
    std::array<Vec3, kNumLegs>& contact_anchor_world,
    std::array<double, kNumLegs>& contact_anchor_max_drift_m) {
    telemetry::LocomotionDebugSnapshot snapshot{};
    if (!estimated.has_body_twist_state) {
        contact_anchor_valid.fill(false);
        contact_anchor_max_drift_m.fill(0.0);
        return snapshot;
    }

    snapshot.valid = true;
    snapshot.min_measured_foot_world_z_m = std::numeric_limits<double>::infinity();
    snapshot.min_commanded_foot_world_z_m = std::numeric_limits<double>::infinity();

    const BodyPose body_pose = makeBodyPose(estimated);
    LegFK fk{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const std::size_t leg_index = static_cast<std::size_t>(leg);
        const LegGeometry& leg_geometry = geometry.legGeometry[leg_index];
        const FootContactFusion& contact_fusion = estimated.foot_contact_fusion[leg_index];
        const bool planned_stance = gait_state != nullptr ? gait_state->in_stance[leg_index] : false;
        const bool hold_stance = gait_state != nullptr ? gait_state->stability_hold_stance[leg_index] : false;
        const bool raw_contact = raw.foot_contacts[leg_index];
        const bool fused_load_bearing = estimated.foot_contacts[leg_index];
        const bool fusion_phase_active =
            contact_fusion.phase != ContactPhase::Swing && contact_fusion.phase != ContactPhase::Search;
        const bool anchor_support_active =
            fused_load_bearing || (planned_stance && contact_fusion.phase == ContactPhase::LostCandidate);

        snapshot.planned_stance[leg_index] = planned_stance;
        snapshot.hold_stance[leg_index] = hold_stance;
        snapshot.raw_contact[leg_index] = raw_contact;
        snapshot.fused_load_bearing[leg_index] = fused_load_bearing;
        snapshot.fusion_phase_active[leg_index] = fusion_phase_active;
        snapshot.fused_support[leg_index] = fused_load_bearing;
        snapshot.fused_contact_phase[leg_index] = static_cast<std::uint8_t>(contact_fusion.phase);
        snapshot.fused_contact_confidence[leg_index] = contact_fusion.confidence;

        const FootTarget measured_body = fk.footInBodyFrame(estimated.leg_states[leg_index], leg_geometry);
        const FootTarget measured_world = fk.footInWorldFrame(estimated.leg_states[leg_index], body_pose, leg_geometry);
        const FootTarget commanded_body = fk.footInBodyFrame(joint_targets.leg_states[leg_index], leg_geometry);
        const FootTarget commanded_world =
            fk.footInWorldFrame(joint_targets.leg_states[leg_index], body_pose, leg_geometry);

        snapshot.measured_foot_body_m[leg_index] = measured_body.pos_body_m.raw();
        snapshot.measured_foot_world_m[leg_index] = measured_world.pos_body_m.raw();
        snapshot.commanded_foot_body_m[leg_index] = commanded_body.pos_body_m.raw();
        snapshot.commanded_foot_world_m[leg_index] = commanded_world.pos_body_m.raw();
        snapshot.post_clamp_fk_body_m[leg_index] = commanded_body.pos_body_m.raw();
        if (pre_slew_joint_targets != nullptr) {
            snapshot.pre_slew_fk_body_m[leg_index] =
                fk.footInBodyFrame(pre_slew_joint_targets->leg_states[leg_index], leg_geometry)
                    .pos_body_m.raw();
        } else {
            snapshot.pre_slew_fk_body_m[leg_index] = snapshot.post_clamp_fk_body_m[leg_index];
        }
        if (planned_leg_targets != nullptr) {
            snapshot.planned_leg_target_body_m[leg_index] =
                planned_leg_targets->feet[leg_index].pos_body_m.raw();
            snapshot.post_clamp_distortion_m[leg_index] = vecNorm(
                snapshot.post_clamp_fk_body_m[leg_index] - snapshot.planned_leg_target_body_m[leg_index]);
            snapshot.max_post_clamp_distortion_m =
                std::max(snapshot.max_post_clamp_distortion_m, snapshot.post_clamp_distortion_m[leg_index]);
            const Vec3 velocity_delta =
                commanded_body.vel_body_mps.raw() - planned_leg_targets->feet[leg_index].vel_body_mps.raw();
            snapshot.post_clamp_fk_vel_body_mps[leg_index] = commanded_body.vel_body_mps.raw();
            snapshot.post_clamp_distortion_mps[leg_index] = vecNorm(velocity_delta);
            snapshot.max_post_clamp_distortion_mps =
                std::max(snapshot.max_post_clamp_distortion_mps, snapshot.post_clamp_distortion_mps[leg_index]);
        }

        snapshot.min_measured_foot_world_z_m =
            std::min(snapshot.min_measured_foot_world_z_m, snapshot.measured_foot_world_m[leg_index].z);
        snapshot.min_commanded_foot_world_z_m =
            std::min(snapshot.min_commanded_foot_world_z_m, snapshot.commanded_foot_world_m[leg_index].z);

        const Vec3 commanded_tracking_error =
            snapshot.commanded_foot_world_m[leg_index] - snapshot.measured_foot_world_m[leg_index];
        const double tracking_error_m = vecNorm(commanded_tracking_error);
        snapshot.commanded_tracking_error_m[leg_index] = tracking_error_m;
        snapshot.max_commanded_tracking_error_m =
            std::max(snapshot.max_commanded_tracking_error_m, tracking_error_m);

        if (latched_stroke_length_m != nullptr && latched_plant_position_m != nullptr) {
            snapshot.latched_stroke_length_m[leg_index] = (*latched_stroke_length_m)[leg_index];
            const Vec3 stroke_delta =
                snapshot.post_clamp_fk_body_m[leg_index] - (*latched_plant_position_m)[leg_index];
            snapshot.latched_stroke_used_m[leg_index] = std::hypot(stroke_delta.x, stroke_delta.y);
        }

        if (!anchor_support_active) {
            contact_anchor_valid[leg_index] = false;
            contact_anchor_max_drift_m[leg_index] = 0.0;
            continue;
        }

        if (!contact_anchor_valid[leg_index]) {
            contact_anchor_valid[leg_index] = true;
            contact_anchor_world[leg_index] = snapshot.measured_foot_world_m[leg_index];
            contact_anchor_max_drift_m[leg_index] = 0.0;
        }

        snapshot.contact_anchor_valid[leg_index] = true;
        snapshot.contact_anchor_world_m[leg_index] = contact_anchor_world[leg_index];
        const double contact_anchor_drift_m = vecNorm(
            snapshot.measured_foot_world_m[leg_index] - contact_anchor_world[leg_index]);
        snapshot.contact_anchor_drift_m[leg_index] = contact_anchor_drift_m;
        contact_anchor_max_drift_m[leg_index] =
            std::max(contact_anchor_max_drift_m[leg_index], contact_anchor_drift_m);
        snapshot.contact_anchor_max_drift_m[leg_index] = contact_anchor_max_drift_m[leg_index];
    }

    if (!std::isfinite(snapshot.min_measured_foot_world_z_m)) {
        snapshot.min_measured_foot_world_z_m = 0.0;
    }
    if (!std::isfinite(snapshot.min_commanded_foot_world_z_m)) {
        snapshot.min_commanded_foot_world_z_m = 0.0;
    }
    return snapshot;
}

bool solveTerrainPlane(const std::array<Vec3, kNumLegs>& points,
                       const std::array<bool, kNumLegs>& valid,
                       double& a,
                       double& b,
                       double& c) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    double sum_z = 0.0;
    double sum_xx = 0.0;
    double sum_yy = 0.0;
    double sum_xy = 0.0;
    double sum_xz = 0.0;
    double sum_yz = 0.0;
    int n = 0;

    for (int i = 0; i < kNumLegs; ++i) {
        if (!valid[i]) {
            continue;
        }
        const Vec3& p = points[static_cast<std::size_t>(i)];
        sum_x += p.x;
        sum_y += p.y;
        sum_z += p.z;
        sum_xx += p.x * p.x;
        sum_yy += p.y * p.y;
        sum_xy += p.x * p.y;
        sum_xz += p.x * p.z;
        sum_yz += p.y * p.z;
        ++n;
    }

    if (n < 3) {
        return false;
    }

    const double dn = static_cast<double>(n);
    const double m00 = sum_xx;
    const double m01 = sum_xy;
    const double m02 = sum_x;
    const double m10 = sum_xy;
    const double m11 = sum_yy;
    const double m12 = sum_y;
    const double m20 = sum_x;
    const double m21 = sum_y;
    const double m22 = dn;

    const double det = m00 * (m11 * m22 - m12 * m21) -
                       m01 * (m10 * m22 - m12 * m20) +
                       m02 * (m10 * m21 - m11 * m20);
    if (std::abs(det) < 1e-8) {
        return false;
    }

    const double r0 = sum_xz;
    const double r1 = sum_yz;
    const double r2 = sum_z;

    const double det_a = r0 * (m11 * m22 - m12 * m21) -
                         m01 * (r1 * m22 - m12 * r2) +
                         m02 * (r1 * m21 - m11 * r2);
    const double det_b = m00 * (r1 * m22 - m12 * r2) -
                         r0 * (m10 * m22 - m12 * m20) +
                         m02 * (m10 * r2 - r1 * m20);
    const double det_c = m00 * (m11 * r2 - r1 * m21) -
                         m01 * (m10 * r2 - r1 * m20) +
                         r0 * (m10 * m21 - m11 * m20);

    a = det_a / det;
    b = det_b / det;
    c = det_c / det;
    return true;
}

struct PhysicsSimCorrectionPacket {
    physics_sim::StateCorrection packet{};
    PhysicsSimCorrectionMode mode{PhysicsSimCorrectionMode::None};
};

PhysicsSimCorrectionPacket buildPhysicsSimCorrection(const RobotState& est,
                                                     TimePointUs now,
                                                     const LocalMapSnapshot* terrain_snapshot,
                                                     const control_config::FusionConfig& fusion_cfg,
                                                     const PhysicsSimCorrectionMode last_mode,
                                                     const uint64_t last_mode_sample_id) {
    PhysicsSimCorrectionPacket out{};
    out.packet.message_type = static_cast<std::uint8_t>(physics_sim::MessageType::StateCorrection);
    out.packet.sequence_id = est.sample_id != 0 ? static_cast<std::uint32_t>(est.sample_id) : 0;
    out.packet.timestamp_us = now.value;

    const bool has_pose = est.has_body_twist_state;
    if (has_pose) {
        const Vec3 pos_sim = serverToSimVec(est.body_twist_state.body_trans_m.raw());
        const Vec3 vel_sim = serverToSimVec(est.body_twist_state.body_trans_mps.raw());
        const BodyPose body_pose = makeBodyPose(est);
        const Mat3 server_rot = body_pose.rotationBodyToWorld();
        Mat3 sim_to_server{};
        sim_to_server.m[0][0] = 0.0;
        sim_to_server.m[0][1] = 0.0;
        sim_to_server.m[0][2] = -1.0;
        sim_to_server.m[1][0] = 1.0;
        sim_to_server.m[1][1] = 0.0;
        sim_to_server.m[1][2] = 0.0;
        sim_to_server.m[2][0] = 0.0;
        sim_to_server.m[2][1] = 1.0;
        sim_to_server.m[2][2] = 0.0;
        const Mat3 server_to_sim = sim_to_server.transpose();
        const Mat3 sim_rot = server_to_sim * server_rot * sim_to_server;

        out.packet.flags |= physics_sim::kStateCorrectionPoseValid;
        out.packet.flags |= physics_sim::kStateCorrectionTwistValid;
        out.packet.body_position = {static_cast<float>(pos_sim.x),
                                    static_cast<float>(pos_sim.y),
                                    static_cast<float>(pos_sim.z)};
        out.packet.body_orientation = mat3ToQuaternion(sim_rot);
        out.packet.body_linear_velocity = {static_cast<float>(vel_sim.x),
                                           static_cast<float>(vel_sim.y),
                                           static_cast<float>(vel_sim.z)};
        const Vec3 ang_vel_sim = physicsSimWorldAngularVelocity(
            server_rot, est.body_twist_state.twist_vel_radps);
        out.packet.body_angular_velocity = {static_cast<float>(ang_vel_sim.x),
                                            static_cast<float>(ang_vel_sim.y),
                                            static_cast<float>(ang_vel_sim.z)};
    }

    bool have_contact = false;
    for (std::size_t leg = 0; leg < est.foot_contact_fusion.size(); ++leg) {
        const FootContactFusion& fc = est.foot_contact_fusion[leg];
        out.packet.foot_contact_phase[leg] = static_cast<std::uint8_t>(toPhysicsSimPhase(fc.phase));
        out.packet.foot_contact_confidence[leg] = std::clamp(fc.confidence, 0.0f, 1.0f);
        if (fc.confidence > 0.0f || fc.phase != ContactPhase::Search) {
            have_contact = true;
        }
    }
    if (have_contact) {
        out.packet.flags |= physics_sim::kStateCorrectionContactValid;
    }

    bool have_terrain = false;
    std::array<Vec3, kNumLegs> terrain_points_world{};
    std::array<bool, kNumLegs> valid_points{};
    std::array<double, kNumLegs> foot_ground_height{};
    std::array<float, kNumLegs> foot_ground_confidence{};
    foot_ground_height.fill(std::numeric_limits<double>::quiet_NaN());
    foot_ground_confidence.fill(0.0f);

    if (terrain_snapshot && terrain_snapshot->fresh && terrain_snapshot->ground_elevation_has_data &&
        has_pose) {
        const HexapodGeometry& geometry = geometry_config::activeHexapodGeometry();
        const BodyPose body_pose = makeBodyPose(est);
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            const Vec3 foot_world = computeFootWorldFromServoAngles(
                est.leg_states[leg], geometry.legGeometry[leg], body_pose);
            const double ground_z =
                sampleGroundMeanZWorldM(*terrain_snapshot, foot_world.x, foot_world.y);
            if (!std::isfinite(ground_z)) {
                continue;
            }
            valid_points[leg] = true;
            terrain_points_world[leg] = Vec3{foot_world.x, foot_world.y, ground_z};
            foot_ground_height[leg] = ground_z;
            const FootContactFusion& fc = est.foot_contact_fusion[leg];
            const double phase_confidence =
                std::clamp(static_cast<double>(fc.confidence), 0.0, 1.0);
            const double terrain_confidence = terrain_snapshot->has_primary_observations ? 1.0 : 0.6;
            foot_ground_confidence[leg] = static_cast<float>(
                std::clamp(0.35 + 0.65 * phase_confidence * terrain_confidence, 0.0, 1.0));
        }

        double a = 0.0;
        double b = 0.0;
        double c = 0.0;
        if (solveTerrainPlane(terrain_points_world, valid_points, a, b, c)) {
            const Vec3 normal_server{-a, -b, 1.0};
            const Vec3 normal_sim = serverToSimVec(normal_server);
            const double norm = vecNorm(normal_sim);
            if (norm > 1e-9) {
                out.packet.terrain_normal = {
                    static_cast<float>(normal_sim.x / norm),
                    static_cast<float>(normal_sim.y / norm),
                    static_cast<float>(normal_sim.z / norm),
                };
            }
            out.packet.terrain_height_m = static_cast<float>(c);
            have_terrain = true;
        } else {
            double weighted_sum = 0.0;
            double weight_total = 0.0;
            for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
                if (!valid_points[leg]) {
                    continue;
                }
                const FootContactFusion& fc = est.foot_contact_fusion[leg];
                const double weight = std::clamp(static_cast<double>(fc.confidence), 0.0, 1.0) *
                                      (fc.phase == ContactPhase::ConfirmedStance ? 1.0 : 0.5);
                if (weight <= 0.0) {
                    continue;
                }
                weighted_sum += weight * foot_ground_height[leg];
                weight_total += weight;
            }
            if (weight_total > 0.0) {
                out.packet.terrain_height_m = static_cast<float>(weighted_sum / weight_total);
                have_terrain = true;
            }
        }

        if (have_terrain) {
            out.packet.flags |= physics_sim::kStateCorrectionTerrainValid;
        }

        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            out.packet.foot_ground_height_m[leg] = static_cast<float>(foot_ground_height[leg]);
            out.packet.foot_ground_confidence[leg] = foot_ground_confidence[leg];
        }
    }

    const bool hard_reset = est.has_fusion_diagnostics && est.fusion.hard_reset_requested;
    const bool strong = est.has_fusion_diagnostics && est.fusion.resync_requested && !hard_reset;
    const double model_trust = est.has_fusion_diagnostics ? est.fusion.model_trust : 1.0;
    const bool soft_residual =
        est.has_fusion_diagnostics &&
        (est.fusion.residuals.max_body_position_error_m > 0.5 * fusion_cfg.soft_pose_resync_m ||
         est.fusion.residuals.max_body_orientation_error_rad >
             0.5 * fusion_cfg.soft_orientation_resync_rad);

    PhysicsSimCorrectionMode selected_mode = PhysicsSimCorrectionMode::None;
    if (hard_reset) {
        selected_mode = PhysicsSimCorrectionMode::HardReset;
        out.packet.flags |= physics_sim::kStateCorrectionHardReset;
        out.packet.correction_strength = 1.0f;
        if (est.has_fusion_diagnostics) {
            out.packet.flags |= physics_sim::kStateCorrectionRelocalize;
        }
    } else if (strong) {
        selected_mode = PhysicsSimCorrectionMode::Strong;
        out.packet.flags |= physics_sim::kStateCorrectionRelocalize;
        out.packet.correction_strength =
            static_cast<float>(std::clamp(0.68 + 0.25 * (1.0 - model_trust), 0.68, 0.95));
    } else if (soft_residual) {
        selected_mode = PhysicsSimCorrectionMode::Soft;
        out.packet.correction_strength =
            static_cast<float>(std::clamp(0.32 + 0.28 * (1.0 - model_trust), 0.32, 0.60));
    } else {
        selected_mode = PhysicsSimCorrectionMode::None;
        out.packet.correction_strength = static_cast<float>(std::clamp(0.20 + 0.15 * (1.0 - model_trust),
                                                                        0.20,
                                                                        0.50));
    }

    const uint64_t sample_age =
        (est.sample_id > last_mode_sample_id) ? (est.sample_id - last_mode_sample_id) : 0;
    const bool within_hold = fusion_cfg.correction_mode_hold_samples > 0 &&
                             sample_age > 0 &&
                             sample_age < static_cast<uint64_t>(fusion_cfg.correction_mode_hold_samples);
    const bool strong_release_guard =
        est.has_fusion_diagnostics &&
        (est.fusion.residuals.max_body_position_error_m >
             fusion_cfg.soft_pose_resync_m * fusion_cfg.correction_mode_strong_release_factor ||
         est.fusion.residuals.max_body_orientation_error_rad >
             fusion_cfg.soft_orientation_resync_rad * fusion_cfg.correction_mode_strong_release_factor);
    const bool soft_release_guard =
        est.has_fusion_diagnostics &&
        (est.fusion.residuals.max_body_position_error_m >
             fusion_cfg.soft_pose_resync_m * fusion_cfg.correction_mode_soft_release_factor ||
         est.fusion.residuals.max_body_orientation_error_rad >
             fusion_cfg.soft_orientation_resync_rad * fusion_cfg.correction_mode_soft_release_factor);

    if (selected_mode == PhysicsSimCorrectionMode::None) {
        if (last_mode == PhysicsSimCorrectionMode::Strong && (within_hold || strong_release_guard)) {
            selected_mode = PhysicsSimCorrectionMode::Strong;
            out.packet.correction_strength = std::max(out.packet.correction_strength, 0.68f);
        } else if (last_mode == PhysicsSimCorrectionMode::Soft && (within_hold || soft_release_guard)) {
            selected_mode = PhysicsSimCorrectionMode::Soft;
            out.packet.correction_strength = std::max(out.packet.correction_strength, 0.32f);
        }
    } else if (selected_mode == PhysicsSimCorrectionMode::Soft &&
               last_mode == PhysicsSimCorrectionMode::Strong &&
               (within_hold || strong_release_guard)) {
        selected_mode = PhysicsSimCorrectionMode::Strong;
        out.packet.correction_strength =
            std::max(out.packet.correction_strength, static_cast<float>(0.68f));
        out.packet.flags |= physics_sim::kStateCorrectionRelocalize;
    }

    out.mode = selected_mode;
    if (out.packet.correction_strength < 0.0f) {
        out.packet.correction_strength = 0.0f;
    }
    if (!has_pose && !have_contact && !have_terrain) {
        out.mode = PhysicsSimCorrectionMode::None;
    }
    return out;
}

bool maybeSendPhysicsSimCorrection(IHardwareBridge* bridge,
                                   const physics_sim::StateCorrection& packet) {
    auto* physics_sim_bridge = dynamic_cast<PhysicsSimBridge*>(bridge);
    if (!physics_sim_bridge) {
        return false;
    }
    return physics_sim_bridge->sendStateCorrection(packet);
}

replay_json::ReplayTransitionDiagnostics buildReplayTransitionDiagnostics(const RobotState& estimated,
                                                                         const GaitState& gait_state,
                                                                         const JointTargets& joint_targets) {
    replay_json::ReplayTransitionDiagnostics diagnostics{};
    if (estimated.has_body_twist_state) {
        diagnostics.body_height_m = estimated.body_twist_state.body_trans_m.z;
    }

    for (std::size_t leg = 0; leg < gait_state.in_stance.size(); ++leg) {
        diagnostics.stance_leg_count += gait_state.in_stance[leg] ? 1 : 0;
        diagnostics.contact_leg_count += estimated.foot_contacts[leg] ? 1 : 0;
        if (gait_state.in_stance[leg] != estimated.foot_contacts[leg]) {
            ++diagnostics.stance_contact_mismatch_count;
        }

        double sum_sq = 0.0;
        double max_abs = 0.0;
        for (std::size_t joint = 0; joint < joint_targets.leg_states[leg].joint_state.size(); ++joint) {
            const double commanded = joint_targets.leg_states[leg].joint_state[joint].pos_rad.value;
            const double measured = estimated.leg_states[leg].joint_state[joint].pos_rad.value;
            const double error = commanded - measured;
            sum_sq += error * error;
            max_abs = std::max(max_abs, std::abs(error));
        }
        const double denom = static_cast<double>(joint_targets.leg_states[leg].joint_state.size());
        diagnostics.joint_tracking_rms_error_rad[leg] = denom > 0.0 ? std::sqrt(sum_sq / denom) : 0.0;
        diagnostics.joint_tracking_max_abs_error_rad[leg] = max_abs;
    }

    return diagnostics;
}

constexpr int kR2CommandedFootDumpLeg = 2;
constexpr std::size_t kR2CommandedFootDumpCap = 256;
constexpr std::size_t kR2CommandedFootDumpPostEventMax = 1024;
constexpr std::size_t kR2CommandedFootDumpMaxSamples = 2048;
constexpr double kR2MedialDxyM = 0.040;
constexpr double kR2MedialDyM = 0.040;
constexpr double kR2DeepTuckYM = 0.15;

struct R2CommandedFootDumpSample {
    std::uint64_t loop{0};
    int mode{0};
    bool in_stance{false};
    bool hold_stance{false};
    bool slew_hit{false};
    bool ik_reach{false};
    bool departed{false};
    bool latched{false};
    const char* source{"swing"};
    const char* trigger_stage{"none"};
    double phase{0.0};
    double duty_factor{0.0};
    int active_mode{0};
    int active_fault{0};
    bool bus_ok{true};
    Vec3 planned{};
    Vec3 pre_slew_fk{};
    Vec3 post_slew_fk{};
    Vec3 nominal{};
    R2SwingDecompSnapshot decomp{};
};

struct R2CommandedFootDumpState {
    bool decided{false};
    bool active{false};
    bool written{false};
    bool logged{false};
    bool departed_seen{false};
    bool latched{false};
    std::size_t post_count{0};
    std::size_t walk_seen{0};
    std::uint64_t latch_loop{0};
    const char* latch_stage{"none"};
    const char* latch_source{"none"};
    const char* freeze_reason{"none"};
    std::string path;
    std::deque<R2CommandedFootDumpSample> samples;
};

R2CommandedFootDumpState& r2CommandedFootDumpState() {
    static R2CommandedFootDumpState state;
    return state;
}

void writeJsonVec3(std::ostream& out, const Vec3& v) {
    out << '[' << v.x << ',' << v.y << ',' << v.z << ']';
}

void writeR2SwingDecomp(std::ostream& out, const R2SwingDecompSnapshot& d) {
    out << ",\"decomp_valid\":" << (d.valid ? "true" : "false");
    if (!d.valid) {
        return;
    }
    out << ",\"tau01\":" << d.tau01
        << ",\"swing_span\":" << d.swing_span
        << ",\"f_hz\":" << d.f_hz
        << ",\"step_length_m\":" << d.step_length_m
        << ",\"swing_height_m\":" << d.swing_height_m
        << ",\"stance_lookahead_s\":" << d.stance_lookahead_s
        << ",\"static_stability_margin_m\":" << d.static_stability_margin_m
        << ",\"swing_time_ease_01\":" << d.swing_time_ease_01
        << ",\"cmd_accel_body_x_mps2\":" << d.cmd_accel_body_x_mps2
        << ",\"cmd_accel_body_y_mps2\":" << d.cmd_accel_body_y_mps2
        << ",\"anchor\":";
    writeJsonVec3(out, d.anchor);
    out << ",\"stance_end\":";
    writeJsonVec3(out, d.stance_end);
    out << ",\"v_liftoff_body\":";
    writeJsonVec3(out, d.v_liftoff_body);
    out << ",\"twist_linear_mps\":";
    writeJsonVec3(out, d.kinematic_twist.linear_mps);
    out << ",\"twist_angular_radps\":";
    writeJsonVec3(out, d.kinematic_twist.angular_radps);
    out << ",\"est_valid\":" << (d.est_valid ? "true" : "false")
        << ",\"est_has_body_twist\":" << (d.est_has_body_twist ? "true" : "false")
        << ",\"est_linear_mps\":";
    writeJsonVec3(out, d.est_linear_mps);
    out << ",\"est_angular_radps\":";
    writeJsonVec3(out, d.est_angular_radps);
    out << ",\"planned_pre_rot\":";
    writeJsonVec3(out, d.planned_pre_rot);
    out << ",\"after_terrain\":";
    writeJsonVec3(out, d.after_terrain);
    out << ",\"origin_rot\":";
    writeJsonVec3(out, d.origin_rot);
    out << ",\"coxa_rot\":";
    writeJsonVec3(out, d.coxa_rot);
    out << ",\"coxa\":";
    writeJsonVec3(out, d.coxa);
    out << ",\"target_clamped\":";
    writeJsonVec3(out, d.target_clamped);
    out << ",\"foothold_nominal\":";
    writeJsonVec3(out, d.foothold_nominal);
    out << ",\"capture_body\":";
    writeJsonVec3(out, d.capture_body);
    out << ",\"foothold_final\":";
    writeJsonVec3(out, d.foothold_final);
    out << ",\"terrain_xy_delta\":";
    writeJsonVec3(out, d.terrain_xy_delta);
    out << ",\"capture_limit_m\":" << d.capture_limit_m
        << ",\"clamp_dxy\":" << d.clamp_dxy
        << ",\"roll_rad\":" << d.roll_rad
        << ",\"pitch_rad\":" << d.pitch_rad
        << ",\"yaw_rad\":" << d.yaw_rad;
}

double r2PlanarXy(const Vec3& a, const Vec3& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

bool r2MedialOfNominal(const Vec3& foot, const Vec3& nominal) {
    return r2PlanarXy(foot, nominal) > kR2MedialDxyM && (nominal.y - foot.y) > kR2MedialDyM;
}

bool r2DeepTuck(const R2CommandedFootDumpSample& sample) {
    return sample.decomp.valid && sample.planned.y <= kR2DeepTuckYM;
}

const char* r2MedialTriggerStage(const R2CommandedFootDumpSample& sample) {
    if (r2MedialOfNominal(sample.planned, sample.nominal)) {
        return "planned";
    }
    if (r2MedialOfNominal(sample.pre_slew_fk, sample.nominal)) {
        return "pre_slew";
    }
    if (r2MedialOfNominal(sample.post_slew_fk, sample.nominal)) {
        return "post_slew";
    }
    return "none";
}

const char* r2CommandedFootSource(const bool hold_stance, const bool in_stance, const double f_hz) {
    if (hold_stance) {
        return "hold";
    }
    if (!in_stance && f_hz <= 1.0e-6) {
        return "recovery_swing";
    }
    if (!in_stance) {
        return "swing";
    }
    return "stance";
}

void writeR2CommandedFootDumpFile(const R2CommandedFootDumpState& state) {
    if (state.path.empty()) {
        return;
    }
    std::ofstream out(state.path, std::ios::out | std::ios::trunc);
    if (!out) {
        std::cerr << "[r2-commanded-foot-dump] failed to write path=" << state.path << '\n';
        return;
    }
    out << std::setprecision(17);
    out << "{\"schema_version\":3,\"kind\":\""
        << (state.latched ? "r2_nominal_departure_dump" : "r2_commanded_foot_dump")
        << "\",\"leg\":" << kR2CommandedFootDumpLeg
        << ",\"ring_cap\":" << kR2CommandedFootDumpCap
        << ",\"post_event_max\":" << kR2CommandedFootDumpPostEventMax
        << ",\"latched\":" << (state.latched ? "true" : "false")
        << ",\"latch_loop\":" << state.latch_loop
        << ",\"latch_stage\":\"" << state.latch_stage << '"'
        << ",\"latch_source\":\"" << state.latch_source << '"'
        << ",\"deep_tuck_y\":" << kR2DeepTuckYM
        << ",\"walk_seen\":" << state.walk_seen
        << ",\"freeze_reason\":\"" << state.freeze_reason << '"'
        << ",\"samples\":[";
    for (std::size_t i = 0; i < state.samples.size(); ++i) {
        const R2CommandedFootDumpSample& s = state.samples[i];
        if (i != 0) {
            out << ',';
        }
        out << "{\"loop\":" << s.loop
            << ",\"mode\":" << s.mode
            << ",\"in_stance\":" << (s.in_stance ? "true" : "false")
            << ",\"hold_stance\":" << (s.hold_stance ? "true" : "false")
            << ",\"slew_hit\":" << (s.slew_hit ? "true" : "false")
            << ",\"ik_reach\":" << (s.ik_reach ? "true" : "false")
            << ",\"departed\":" << (s.departed ? "true" : "false")
            << ",\"latched\":" << (s.latched ? "true" : "false")
            << ",\"source\":\"" << s.source << '"'
            << ",\"trigger_stage\":\"" << s.trigger_stage << '"'
            << ",\"phase\":" << s.phase
            << ",\"duty_factor\":" << s.duty_factor
            << ",\"active_mode\":" << s.active_mode
            << ",\"active_fault\":" << s.active_fault
            << ",\"bus_ok\":" << (s.bus_ok ? "true" : "false")
            << ",\"planned\":";
        writeJsonVec3(out, s.planned);
        out << ",\"pre_slew_fk\":";
        writeJsonVec3(out, s.pre_slew_fk);
        out << ",\"post_slew_fk\":";
        writeJsonVec3(out, s.post_slew_fk);
        out << ",\"nominal\":";
        writeJsonVec3(out, s.nominal);
        writeR2SwingDecomp(out, s.decomp);
        out << '}';
    }
    out << "]}\n";
}

void maybeRecordR2CommandedFootDump(
    std::uint64_t loop,
    RobotMode mode,
    const PipelineStepResult& result,
    const std::array<bool, kNumLegs>& slew_hits,
    const telemetry::LocomotionDebugSnapshot& loc_debug,
    const RobotState& est) {
    if (mode != RobotMode::WALK) {
        return;
    }
    R2CommandedFootDumpState& state = r2CommandedFootDumpState();
    if (state.written) {
        return;
    }
    if (!state.decided) {
        state.decided = true;
        const char* path = std::getenv("HEXAPOD_R2_COMMANDED_FOOT_DUMP_PATH");
        if (path == nullptr || path[0] == '\0') {
            return;
        }
        std::ifstream exists(path);
        if (exists.good()) {
            state.written = true;
            std::cerr << "[r2-commanded-foot-dump] skip existing path=" << path << '\n';
            return;
        }
        state.active = true;
        state.path = path;
    }
    if (!state.active) {
        return;
    }
    const std::size_t leg = static_cast<std::size_t>(kR2CommandedFootDumpLeg);
    R2CommandedFootDumpSample sample;
    sample.loop = loop;
    sample.mode = static_cast<int>(mode);
    sample.in_stance = result.gait_state.in_stance[leg];
    sample.hold_stance = result.gait_state.stability_hold_stance[leg];
    sample.slew_hit = slew_hits[leg];
    sample.ik_reach = result.ik_reach_clamp_hit[leg];
    sample.source = r2CommandedFootSource(
        sample.hold_stance, sample.in_stance, result.gait_state.stride_phase_rate_hz.value);
    sample.phase = result.gait_state.phase[leg];
    sample.duty_factor = result.gait_state.duty_factor;
    sample.active_mode = static_cast<int>(result.status.active_mode);
    sample.active_fault = static_cast<int>(result.status.active_fault);
    sample.bus_ok = result.status.bus_ok;
    sample.planned = Vec3{result.leg_targets.feet[leg].pos_body_m.x,
                          result.leg_targets.feet[leg].pos_body_m.y,
                          result.leg_targets.feet[leg].pos_body_m.z};
    if (loc_debug.valid) {
        sample.pre_slew_fk = loc_debug.pre_slew_fk_body_m[leg];
        sample.post_slew_fk = loc_debug.post_clamp_fk_body_m[leg];
    } else {
        sample.pre_slew_fk = sample.planned;
        sample.post_slew_fk = sample.planned;
    }
    double body_height_m = std::max(0.04, -sample.planned.z);
    if (est.has_body_twist_state) {
        body_height_m = std::max(0.04, est.body_twist_state.body_trans_m.z);
    }
    sample.nominal = computeNominalStance(geometry_config::activeHexapodGeometry(), body_height_m)[leg];
    sample.decomp = result.r2_swing_decomp;
    sample.departed = r2MedialOfNominal(sample.planned, sample.nominal)
        || r2MedialOfNominal(sample.pre_slew_fk, sample.nominal)
        || r2MedialOfNominal(sample.post_slew_fk, sample.nominal);
    sample.trigger_stage = sample.departed ? r2MedialTriggerStage(sample) : "none";
    if (!state.departed_seen && sample.departed) {
        state.departed_seen = true;
        std::cerr << "[r2-commanded-foot-dump] departed path=" << state.path
                  << " loop=" << loop
                  << " source=" << sample.source
                  << " stage=" << sample.trigger_stage
                  << " planned_y=" << sample.planned.y
                  << " post_slew_y=" << sample.post_slew_fk.y
                  << " nominal_y=" << sample.nominal.y << '\n';
    }
    if (!state.latched && r2DeepTuck(sample)) {
        state.latched = true;
        sample.latched = true;
        state.latch_loop = loop;
        state.latch_stage = "deep_planned";
        state.latch_source = sample.source;
        std::cerr << "[r2-commanded-foot-dump] deep-latched path=" << state.path
                  << " loop=" << loop
                  << " source=" << sample.source
                  << " planned_y=" << sample.planned.y
                  << " post_slew_y=" << sample.post_slew_fk.y
                  << " nominal_y=" << sample.nominal.y
                  << " untilted_y=" << sample.decomp.after_terrain.y
                  << " origin_rot_y=" << sample.decomp.origin_rot.y
                  << " coxa_rot_y=" << sample.decomp.coxa_rot.y << '\n';
    }
    state.samples.push_back(sample);
    ++state.walk_seen;
    if (!state.latched && state.samples.size() > kR2CommandedFootDumpCap) {
        state.samples.pop_front();
    }
    if (state.latched && !sample.latched) {
        ++state.post_count;
    }
    writeR2CommandedFootDumpFile(state);
    if (!state.logged) {
        state.logged = true;
        std::cerr << "[r2-commanded-foot-dump] path=" << state.path << '\n';
    }
    const bool trip = !sample.bus_ok
        || result.status.active_mode == RobotMode::FAULT
        || result.status.active_fault != FaultCode::NONE;
    if (trip) {
        state.freeze_reason = !sample.bus_ok ? "bus_not_ok" : "fault";
        state.written = true;
        state.active = false;
        writeR2CommandedFootDumpFile(state);
        std::cerr << "[r2-commanded-foot-dump] freeze path=" << state.path
                  << " reason=" << state.freeze_reason
                  << " loop=" << loop
                  << " planned_y=" << sample.planned.y
                  << " post_slew_y=" << sample.post_slew_fk.y
                  << " source=" << sample.source
                  << " deep_latched=" << (state.latched ? 1 : 0)
                  << " samples=" << state.samples.size() << '\n';
    } else if (state.latched && state.post_count >= kR2CommandedFootDumpPostEventMax) {
        state.freeze_reason = "post_cap";
        state.written = true;
        state.active = false;
        writeR2CommandedFootDumpFile(state);
        std::cerr << "[r2-commanded-foot-dump] freeze path=" << state.path
                  << " reason=" << state.freeze_reason
                  << " loop=" << loop
                  << " samples=" << state.samples.size() << '\n';
    } else if (state.latched && state.samples.size() >= kR2CommandedFootDumpMaxSamples) {
        state.freeze_reason = "max_samples";
        state.written = true;
        state.active = false;
        writeR2CommandedFootDumpFile(state);
        std::cerr << "[r2-commanded-foot-dump] freeze path=" << state.path
                  << " reason=" << state.freeze_reason
                  << " loop=" << loop
                  << " samples=" << state.samples.size() << '\n';
    } else if (!state.latched && state.walk_seen >= kR2CommandedFootDumpMaxSamples) {
        state.freeze_reason = "no_deep_tuck";
        state.written = true;
        state.active = false;
        writeR2CommandedFootDumpFile(state);
        std::cerr << "[r2-commanded-foot-dump] freeze path=" << state.path
                  << " reason=" << state.freeze_reason
                  << " loop=" << loop
                  << " samples=" << state.samples.size() << '\n';
    }
}

struct TipOverDumpState {
    bool decided{false};
    bool written{false};
    std::string path;
};

TipOverDumpState& tipOverDumpState() {
    static TipOverDumpState state;
    return state;
}

const char* classifyTipOverRule(bool angle, bool rate) {
    if (angle && rate) {
        return "both";
    }
    if (angle) {
        return "angle";
    }
    if (rate) {
        return "rate";
    }
    return "unknown";
}

void maybeRecordTipOverDump(std::uint64_t loop,
                            const SafetyState& safety,
                            const RobotState& raw,
                            const RobotState& est,
                            const MotionIntent& intent,
                            const CommandGovernorState& gov,
                            const control_config::SafetyConfig& safety_cfg) {
    if (safety.active_fault != FaultCode::TIP_OVER) {
        return;
    }
    TipOverDumpState& state = tipOverDumpState();
    if (state.written) {
        return;
    }
    if (!state.decided) {
        state.decided = true;
        const char* path = std::getenv("HEXAPOD_TIP_OVER_DUMP_PATH");
        if (path == nullptr || path[0] == '\0') {
            state.written = true;
            return;
        }
        std::ifstream exists(path);
        if (exists.good()) {
            state.written = true;
            std::cerr << "[tip-over-dump] skip existing path=" << path << '\n';
            return;
        }
        state.path = path;
    }
    if (state.path.empty()) {
        state.written = true;
        return;
    }

    const double roll = est.has_body_twist_state ? est.body_twist_state.twist_pos_rad.x : 0.0;
    const double pitch = est.has_body_twist_state ? est.body_twist_state.twist_pos_rad.y : 0.0;
    const double yaw = est.has_body_twist_state ? est.body_twist_state.twist_pos_rad.z : 0.0;
    const double height = est.has_body_twist_state ? est.body_twist_state.body_trans_m.z : 0.0;
    const double planar_speed = est.has_body_twist_state
        ? std::hypot(est.body_twist_state.body_trans_mps.x, est.body_twist_state.body_trans_mps.y)
        : 0.0;
    const double gyro_x = (est.has_imu && est.imu.valid) ? est.imu.gyro_radps.x : 0.0;
    const double gyro_y = (est.has_imu && est.imu.valid) ? est.imu.gyro_radps.y : 0.0;
    const double gyro_hypot = std::hypot(gyro_x, gyro_y);
    int raw_contacts = 0;
    int fused_contacts = 0;
    for (bool c : raw.foot_contacts) {
        if (c) {
            ++raw_contacts;
        }
    }
    for (bool c : est.foot_contacts) {
        if (c) {
            ++fused_contacts;
        }
    }
    const int support = std::max(raw_contacts, fused_contacts);
    const double max_tilt = safety_cfg.max_tilt_rad.value;
    const double rapid_rate = safety_cfg.rapid_body_rate_radps;
    const int rapid_contacts = safety_cfg.rapid_body_rate_max_contacts;
    const double yaw_cmd = std::abs(gov.requested_yaw_rate_radps);
    const bool angle = std::abs(roll) > max_tilt || std::abs(pitch) > max_tilt;
    const bool rate_gate = intent.requested_mode == RobotMode::WALK
        && (planar_speed >= 0.18 || yaw_cmd >= 0.35)
        && est.has_body_twist_state && est.has_imu && est.imu.valid
        && support <= rapid_contacts
        && rapid_rate > 0.0
        && std::isfinite(gyro_hypot) && gyro_hypot > rapid_rate;
    const char* rule = classifyTipOverRule(angle, rate_gate);

    std::ofstream out(state.path, std::ios::out | std::ios::trunc);
    if (!out) {
        std::cerr << "[tip-over-dump] failed to write path=" << state.path << '\n';
        state.written = true;
        return;
    }
    out << std::setprecision(17);
    out << "{\"schema_version\":1,\"kind\":\"tip_over_dump\""
        << ",\"loop\":" << loop
        << ",\"requested_mode\":" << static_cast<int>(intent.requested_mode)
        << ",\"bus_ok\":" << (raw.bus_ok ? "true" : "false")
        << ",\"active_fault\":" << static_cast<int>(safety.active_fault)
        << ",\"torque_cut\":" << (safety.torque_cut ? "true" : "false")
        << ",\"roll_rad\":" << roll
        << ",\"pitch_rad\":" << pitch
        << ",\"yaw_rad\":" << yaw
        << ",\"tilt_mag_rad\":" << std::hypot(roll, pitch)
        << ",\"height_m\":" << height
        << ",\"gyro_x_radps\":" << gyro_x
        << ",\"gyro_y_radps\":" << gyro_y
        << ",\"gyro_hypot_radps\":" << gyro_hypot
        << ",\"imu_valid\":" << ((est.has_imu && est.imu.valid) ? "true" : "false")
        << ",\"planar_speed_mps\":" << planar_speed
        << ",\"yaw_cmd_radps\":" << yaw_cmd
        << ",\"raw_contacts\":" << raw_contacts
        << ",\"fused_contacts\":" << fused_contacts
        << ",\"support_count\":" << support
        << ",\"gov_support_count\":" << gov.current_support_count
        << ",\"gov_confirmed_support_count\":" << gov.confirmed_support_count
        << ",\"gov_body_rate_radps\":" << gov.body_rate_radps
        << ",\"gov_body_tilt_rad\":" << gov.body_tilt_rad
        << ",\"max_tilt_rad\":" << max_tilt
        << ",\"rapid_body_rate_radps\":" << rapid_rate
        << ",\"rapid_body_rate_max_contacts\":" << rapid_contacts
        << ",\"rule\":\"" << rule << "\"}\n";
    state.written = true;
    std::cerr << "[tip-over-dump] path=" << state.path
              << " loop=" << loop
              << " rule=" << rule
              << " roll=" << roll
              << " pitch=" << pitch
              << " gyro_hypot=" << gyro_hypot
              << " support=" << support
              << " max_tilt=" << max_tilt
              << " rapid_rate=" << rapid_rate << '\n';
}

} // namespace

RobotRuntime::RobotRuntime(std::unique_ptr<IHardwareBridge> hw,
                           std::unique_ptr<IEstimator> estimator,
                           std::shared_ptr<logging::AsyncLogger> logger,
                           control_config::ControlConfig config,
                           std::unique_ptr<telemetry::ITelemetryPublisher> telemetry_publisher,
                           std::unique_ptr<replay::IReplayLogger> replay_logger)
    : hw_(std::move(hw)),
      estimator_(std::move(estimator)),
      logger_(std::move(logger)),
      config_(config),
      telemetry_publisher_(std::move(telemetry_publisher)),
      replay_logger_(std::move(replay_logger)),
      pipeline_(config_.gait,
                config_.locomotion_cmd,
                config_.safety,
                config_.command_governor,
                config_.foot_terrain,
                config_.gravity_feedforward,
                config_.locomotion_redesign,
                &resource_profiler_,
                hw_ && hw_->supportsAbsoluteBodyPositionFeedback()),
      safety_(config_.safety),
      freshness_policy_(config_.freshness),
      freshness_gate_(freshness_policy_),
      timing_metrics_(config_, control_dt_sum_us_, control_jitter_max_us_),
      diagnostics_reporter_(logger_, freshness_policy_) {}

bool RobotRuntime::init() {
    if (!hw_ || !estimator_) {
        if (logger_) {
            LOG_ERROR(logger_, "Missing components");
        }
        return false;
    }
    if (!hw_->init()) {
        if (logger_) {
            LOG_ERROR(logger_, "Hardware Bridge init failed");
        }
        return false;
    }

    MotionIntent initial{};
    initial.requested_mode = RobotMode::SAFE_IDLE;
    initial.timestamp_us = now_us();
    initial.sample_id = 1;

    motion_intent_.write(initial);
    status_.write(ControlStatus{});
    safety_leg_enabled_test_mask_.reset();
    safety_state_.write(SafetyState{});
    leg_targets_.write(LegTargets{});
    gait_state_.write(GaitState{});
    command_governor_state_.write(CommandGovernorState{});
    joint_targets_.write(JointTargets{});
    locomotion_debug_.write(telemetry::LocomotionDebugSnapshot{});
    locomotion_feasibility_.write(LocomotionFeasibility{});
    stroke_clamp_hit_.write(std::array<bool, kNumLegs>{});
    workspace_xy_hit_.write(std::array<bool, kNumLegs>{});
    ik_reach_clamp_hit_.write(std::array<bool, kNumLegs>{});
    slew_clamp_hit_.write(std::array<bool, kNumLegs>{});
    control_loop_counter_.store(0);
    control_dt_sum_us_.store(0);
    control_jitter_max_us_.store(0);
    stale_intent_count_.store(0);
    stale_estimator_count_.store(0);
    raw_sample_seq_.store(0);
    last_async_raw_sample_id_ = 0;
    last_async_estimator_sample_id_ = 0;
    last_async_submitted_control_loop_ = 0;
    async_raw_expires_at_us_ = {};
    async_startup_deadline_us_ = TimePointUs{initial.timestamp_us.value + 1'000'000ULL};
    async_startup_faulted_.store(false);
    intent_sample_seq_.store(1);
    freshness_gate_.reset();
    timing_metrics_.reset();
    next_telemetry_publish_at_ = TimePointUs{};
    next_geometry_refresh_at_ = TimePointUs{};
    last_effective_intent_estimator_sample_id_ = 0;
    last_fusion_reset_sample_id_ = 0;
    last_fusion_correction_sample_id_ = 0;
    last_logged_safety_fault_ = FaultCode::NONE;
    last_logged_recovery_hold_active_ = false;
    last_logged_recovery_stage_ = RecoveryStage::None;
    last_fusion_correction_mode_ = static_cast<std::uint8_t>(PhysicsSimCorrectionMode::None);
    last_fusion_correction_ = {};
    contact_anchor_valid_.fill(false);
    contact_anchor_max_drift_m_.fill(0.0);
    last_process_resources_.reset();
    last_resource_sections_.reset();
    resource_profiler_.reset();
    if (estimator_) {
        estimator_->configure(config_.fusion);
        estimator_->reset();
    }
    pipeline_.reset();
    if (logger_) {
        const auto& gov = pipeline_.commandGovernorConfig();
        LOG_INFO(logger_,
                 "command_governor_config",
                 " low_speed_planar_cutoff_mps=",
                 gov.low_speed_planar_cutoff_mps,
                 " low_speed_yaw_cutoff_radps=",
                 gov.low_speed_yaw_cutoff_radps,
                 " support_margin_soft_m=",
                 gov.support_margin_soft_m,
                 " support_margin_hard_m=",
                 gov.support_margin_hard_m,
                 " tilt_soft_rad=",
                 gov.tilt_soft_rad,
                 " tilt_hard_rad=",
                 gov.tilt_hard_rad,
                 " active_min_scale=",
                 gov.active_min_scale,
                 " active_cadence_min_scale=",
                 gov.active_cadence_min_scale,
                 " body_height_delta_slew_mps=",
                 gov.body_height_delta_slew_mps,
                 " ramp_out_health_entry=",
                 gov.ramp_out_health_entry,
                 " ramp_out_health_abort=",
                 gov.ramp_out_health_abort);
    }

    // Seed a valid idle estimate so the very first control cycle does not race
    // ahead of the estimator thread and latch ESTIMATOR_INVALID on startup.
    RobotState startup_estimate{};
    startup_estimate.sample_id = initial.sample_id;
    startup_estimate.timestamp_us = initial.timestamp_us;
    startup_estimate.valid = true;
    startup_estimate.has_valid_flag = true;
    startup_estimate.has_body_twist_state = true;
    startup_estimate.has_power_state = true;
    startup_estimate.bus_ok = true;
    startup_estimate.foot_contacts.fill(true);
    if (hw_->isReadOnlyAsyncStateSource() || hw_->isAsyncDrivingStateSource()) {
        // No synthetic physical observation may become a valid async estimate.
        startup_estimate.valid = false;
        startup_estimate.bus_ok = false;
    }
    estimated_state_.write(startup_estimate);

    // Parallel bus/estimator threads can run estimatorStep() before the first busStep().
    // Default-constructed RobotState has bus_ok == true, which would let fusion treat the
    // all-zero pose as a real measurement and later trip hard_pose_resync_m against sim truth.
    RobotState raw_seed{};
    raw_seed.bus_ok = false;
    raw_seed.valid = false;
    raw_state_.write(raw_seed);

    return true;
}

void RobotRuntime::startTelemetry() {
    if (!telemetry_publisher_ || !config_.telemetry.enabled) {
        return;
    }

    telemetry_publisher_->publishGeometry(geometry_config::activeHexapodGeometry());

    const TimePointUs now = now_us();
    next_telemetry_publish_at_ = now;
    next_geometry_refresh_at_ = TimePointUs{
        now.value + static_cast<uint64_t>(config_.telemetry.geometry_refresh_period.count()) * 1000ULL};
}

void RobotRuntime::busStep() {
    if (hw_->isReadOnlyAsyncStateSource() || hw_->isAsyncDrivingStateSource()) {
        const TimePointUs now = now_us();
        const AsyncStatePollResult result = hw_->isAsyncDrivingStateSource()
            ? hw_->pollAsyncDrivingState() : hw_->pollReadOnlyAsyncState();
        if (hw_->isAsyncDrivingStateSource() && result.status == AsyncStatePollStatus::Fault) {
            async_startup_faulted_.store(true);
        }
        const RobotState previous = raw_state_.read();
        if (result.status == AsyncStatePollStatus::NewSample) {
            const RobotState& sample = result.state;
            const bool valid_sample = sample.bus_ok && sample.sample_id != 0 &&
                sample.sample_id > last_async_raw_sample_id_ &&
                !sample.timestamp_us.isZero() && sample.timestamp_us.value <= now.value &&
                result.expires_at_us.value > now.value &&
                result.expires_at_us.value > sample.timestamp_us.value &&
                now.value - sample.timestamp_us.value <=
                    config_.freshness.estimator.max_allowed_age_us.value;
            if (valid_sample) {
                last_async_raw_sample_id_ = sample.sample_id;
                async_raw_expires_at_us_ = result.expires_at_us;
                raw_state_.write(sample);
            } else {
                if (hw_->isAsyncDrivingStateSource()) async_startup_faulted_.store(true);
                RobotState stale = previous;
                stale.bus_ok = false;
                raw_state_.write(stale);
                async_raw_expires_at_us_ = {};
            }
        } else if (result.status == AsyncStatePollStatus::Fault ||
                   async_raw_expires_at_us_.isZero() ||
                   now.value >= async_raw_expires_at_us_.value ||
                   (previous.timestamp_us.value <= now.value &&
                    now.value - previous.timestamp_us.value >=
                        config_.freshness.estimator.max_allowed_age_us.value)) {
            RobotState stale = previous;
            stale.bus_ok = false;
            raw_state_.write(stale);
            async_raw_expires_at_us_ = {};
        }
        const ControlStatus control_status = status_.read();
        const SafetyState safety = safety_state_.read();
        const bool may_submit_target =
            control_status.loop_counter != 0 &&
            (control_status.active_mode == RobotMode::STAND ||
             control_status.active_mode == RobotMode::WALK) &&
            control_status.active_fault == FaultCode::NONE &&
            !safety.torque_cut;
        if (hw_->isAsyncDrivingStateSource() && may_submit_target &&
            control_status.loop_counter > last_async_submitted_control_loop_ &&
            raw_state_.read().bus_ok) {
            if (hw_->submitAsyncJointTargets(joint_targets_.read())) {
                last_async_submitted_control_loop_ = control_status.loop_counter;
            } else {
                RobotState failed = raw_state_.read();
                failed.bus_ok = false;
                raw_state_.write(failed);
                async_raw_expires_at_us_ = {};
            }
        } else if (hw_->isAsyncDrivingStateSource() &&
                   ((last_async_submitted_control_loop_ != 0 &&
                     (!may_submit_target || !raw_state_.read().bus_ok)) ||
                    safety.active_fault != FaultCode::NONE || safety.torque_cut)) {
            // A queued target must not outlive the control generation or a
            // newly observed fault. Even before the first target, a failed
            // startup handshake must release the one-use Pi session rather
            // than leave a live owner waiting for its Pico watchdog.
            hw_->stopAsyncDriving();
        }
        // Async sources never block this bus step on a network round trip.
        return;
    }
    RobotState raw{};
    {
        const auto read_scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::BusRead));
        if (!hw_->read(raw)) {
            raw.bus_ok = false;
        }
        (void)read_scope;
    }
    if (raw.sample_id == 0) {
        raw.sample_id = raw_sample_seq_.fetch_add(1) + 1;
    }
    raw_state_.write(raw);

    const JointTargets cmd = joint_targets_.read();
    {
        const auto write_scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::BusWrite));
        (void)hw_->write(cmd);
        (void)write_scope;
    }
}

void RobotRuntime::estimatorStep() {
    const auto scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::EstimatorUpdate));
    const TimePointUs now = now_us();
    RobotState raw = raw_state_.read();
    if (!raw.bus_ok) {
        // Do not advance fusion on placeholder reads (pre-first-bus or transport failure).
        (void)scope;
        return;
    }
    if ((hw_->isReadOnlyAsyncStateSource() || hw_->isAsyncDrivingStateSource()) &&
        raw.sample_id == last_async_estimator_sample_id_) {
        // Waiting for the next wire sample is not another measurement.
        (void)scope;
        return;
    }
    if (raw.sample_id == 0) {
        raw.sample_id = raw_sample_seq_.fetch_add(1) + 1;
    }
    if (raw.timestamp_us.isZero()) {
        raw.timestamp_us = now;
    }
    const RobotState est = estimator_->update(raw);
    if (hw_->isReadOnlyAsyncStateSource() || hw_->isAsyncDrivingStateSource()) {
        last_async_estimator_sample_id_ = raw.sample_id;
    }
    if (logger_ && (last_estimator_snapshot_log_us_.isZero() ||
                    (now.value > last_estimator_snapshot_log_us_.value &&
                     now.value - last_estimator_snapshot_log_us_.value >= 1'000'000ULL))) {
        std::ostringstream snapshot;
        snapshot << "estimator_snapshot raw=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                snapshot << ',';
            }
            snapshot << (raw.foot_contacts[leg] ? '1' : '0');
        }
        snapshot << "] fused=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                snapshot << ',';
            }
            snapshot << (est.foot_contacts[leg] ? '1' : '0');
        }
        snapshot << "] phase=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                snapshot << ',';
            }
            snapshot << contactPhaseName(est.foot_contact_fusion[leg].phase);
        }
        snapshot << "] confidence=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                snapshot << ',';
            }
            snapshot << est.foot_contact_fusion[leg].confidence;
        }
        int raw_contact_count = 0;
        int fused_contact_count = 0;
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            raw_contact_count += raw.foot_contacts[leg] ? 1 : 0;
            fused_contact_count += est.foot_contacts[leg] ? 1 : 0;
        }
        snapshot << "] raw_contact_count=" << raw_contact_count
                 << " fused_contact_count=" << fused_contact_count
                 << " model_trust=" << est.fusion.model_trust
                 << " has_fusion_diagnostics=" << (est.has_fusion_diagnostics ? 1 : 0)
                 << " has_body_twist_state=" << (est.has_body_twist_state ? 1 : 0)
                 << " residual_contact_mismatch=" << est.fusion.residuals.contact_mismatch_ratio
                 << " residual_terrain_m=" << est.fusion.residuals.terrain_residual_m
                 << " residual_pos_m=" << est.fusion.residuals.max_body_position_error_m
                 << " residual_ori_rad=" << est.fusion.residuals.max_body_orientation_error_rad
                 << " raw_sid=" << raw.sample_id
                 << " est_sid=" << est.sample_id
                 << " raw_ts_us=" << raw.timestamp_us.value
                 << " est_ts_us=" << est.timestamp_us.value;
        LOG_INFO(logger_, snapshot.str());
        last_estimator_snapshot_log_us_ = now;
    }
    estimated_state_.write(est);
    (void)scope;
}

void RobotRuntime::controlStep() {
    const auto step_scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlStep));
    const TimePointUs now = now_us();
    timing_metrics_.update(now);
    ControlInputSnapshot snapshot{};
    snapshot.now = now;
    snapshot.previous_joint_targets = joint_targets_.read();
    snapshot.previous_gait_state = gait_state_.read();
    snapshot.estimated = estimated_state_.read();
    snapshot.raw = raw_state_.read();
    if (navigation_manager_ != nullptr) {
        navigation_manager_->refreshTerrainSnapshot(snapshot.estimated, now);
    }
    if (navigation_manager_ != nullptr) {
        snapshot.terrain_snapshot = navigation_manager_->footTerrainSnapshot(now);
        if (snapshot.terrain_snapshot != nullptr) {
            snapshot.terrain_timestamp_us = snapshot.terrain_snapshot->last_observation_timestamp;
        }
    }
    const FusionControlPolicy fusion_policy = applyFusionConsistency(snapshot.estimated, now, snapshot.terrain_snapshot);
    snapshot.intent = resolveEffectiveIntent(snapshot.estimated, now);
    if (fusion_policy.force_stand) {
        snapshot.intent.requested_mode = RobotMode::STAND;
        snapshot.intent.speed_mps = LinearRateMps{};
        snapshot.intent.cmd_vx_mps = LinearRateMps{};
        snapshot.intent.cmd_vy_mps = LinearRateMps{};
        snapshot.intent.cmd_yaw_radps = AngularRateRadPerSec{};
        snapshot.intent.twist.body_trans_m.x = 0.0;
        snapshot.intent.twist.body_trans_m.y = 0.0;
        snapshot.intent.twist.twist_vel_radps.x = 0.0;
        snapshot.intent.twist.twist_vel_radps.y = 0.0;
        snapshot.intent.twist.twist_vel_radps.z = 0.0;
    }
    snapshot.safety_state = safety_state_.read();
    snapshot.bus_ok = snapshot.raw.bus_ok;
    const RobotState& est = snapshot.estimated;
    const RobotState& raw = snapshot.raw;
    const MotionIntent& intent = snapshot.intent;
    const SafetyState& safety_state = snapshot.safety_state;
    const JointTargets& previous_joint_targets = snapshot.previous_joint_targets;
    const GaitState& previous_gait_state = snapshot.previous_gait_state;
    const LocalMapSnapshot* terrain_ptr = snapshot.terrain_snapshot;
    bool& bus_ok = snapshot.bus_ok;
    uint64_t& loop_counter = snapshot.loop_counter;
    FreshnessPolicy::Evaluation& freshness = snapshot.freshness;
    const auto traceControlLoop = [&](const ControlStatus& status,
                                      const bool accepted,
                                      const CommandGovernorState* governor) {
        if (!config_.control_loop_trace_enabled || !logger_) {
            return;
        }
        const auto bridge_result = hw_ ? hw_->last_bridge_result() : std::nullopt;
        LOG_INFO(logger_,
                 "control_loop_trace loop=",
                 loop_counter,
                 " accepted=",
                 accepted ? 1 : 0,
                 " requested_mode=",
                 robotModeName(intent.requested_mode),
                 " status_mode=",
                 robotModeName(status.active_mode),
                 " safety_fault=",
                 faultCodeName(status.active_fault),
                 " bus_ok=",
                 bus_ok ? 1 : 0,
                 " est_valid=",
                 status.estimator_valid ? 1 : 0,
                 " est_fresh=",
                 freshness.estimator.valid ? 1 : 0,
                 " intent_fresh=",
                 freshness.intent.valid ? 1 : 0,
                 " est_age_us=",
                 freshness.estimator.age_us,
                 " intent_age_us=",
                 freshness.intent.age_us,
                 " fusion_force_stand=",
                 fusion_policy.force_stand ? 1 : 0,
                 " fusion_aggr=",
                 fusion_policy.aggressiveness_scale,
                 " fusion_model_trust=",
                 est.fusion.model_trust,
                 " fusion_resync=",
                 est.fusion.resync_requested ? 1 : 0,
                 " fusion_hard_reset=",
                 est.fusion.hard_reset_requested ? 1 : 0,
                 " gov_scale=",
                 governor != nullptr ? governor->command_scale : 1.0,
                 " gov_req_speed_mps=",
                 governor != nullptr ? governor->requested_planar_speed_mps : 0.0,
                 " gov_out_speed_mps=",
                 governor != nullptr ? governor->governed_planar_speed_mps : 0.0,
                 " gov_req_yaw_radps=",
                 governor != nullptr ? governor->requested_yaw_rate_radps : 0.0,
                 " gov_out_yaw_radps=",
                 governor != nullptr ? governor->governed_yaw_rate_radps : 0.0,
                 " gov_req_body_h_m=",
                 governor != nullptr ? governor->requested_body_height_m : 0.0,
                 " gov_out_body_h_m=",
                 governor != nullptr ? governor->governed_body_height_m : 0.0,
                 " gov_cadence_scale=",
                 governor != nullptr ? governor->cadence_scale : 1.0,
                 " gov_severity=",
                 governor != nullptr ? governor->severity : 0.0,
                 " gov_support_m=",
                 governor != nullptr ? governor->support_margin_m : 0.0,
                 " gov_current_support_m=",
                 governor != nullptr ? governor->current_support_margin_m : 0.0,
                 " gov_current_support_count=",
                 governor != nullptr ? governor->current_support_count : 0,
                 " gov_tilt_rad=",
                 governor != nullptr ? governor->body_tilt_rad : 0.0,
                 " gov_body_rate_radps=",
                 governor != nullptr ? governor->body_rate_radps : 0.0,
                 " gov_fusion_trust=",
                 governor != nullptr ? governor->fusion_trust : 1.0,
                 " gov_contact_mismatch=",
                 governor != nullptr ? governor->contact_mismatch_ratio : 0.0,
                 " gov_accel_mps2=",
                 governor != nullptr ? governor->command_accel_mps2 : 0.0,
                 " gov_swing_floor_m=",
                 governor != nullptr ? governor->swing_height_floor_m : 0.0,
                 " gov_body_delta_m=",
                 governor != nullptr ? governor->body_height_delta_m : 0.0,
                 " gov_recovery_hold=",
                 governor != nullptr && governor->recovery_hold_active ? 1 : 0,
                 " gov_freeze_phase=",
                 governor != nullptr && governor->freeze_phase ? 1 : 0,
                 " gov_reason_mask=",
                 governor != nullptr ? static_cast<std::uint32_t>(governor->reasons) : 0u,
                 " fusion_max_pos_err=",
                 est.fusion.residuals.max_body_position_error_m,
                 " fusion_max_yaw_err=",
                 est.fusion.residuals.max_body_orientation_error_rad,
                 " fusion_contact_mismatch=",
                 est.fusion.residuals.contact_mismatch_ratio,
                 " fusion_terrain_err=",
                 est.fusion.residuals.terrain_residual_m,
                 " correction_mode=",
                 last_fusion_correction_.has_data ? correctionModeName(
                                                         static_cast<PhysicsSimCorrectionMode>(last_fusion_correction_.mode))
                                                  : "none",
                 " correction_sent=",
                 last_fusion_correction_.has_data ? 1 : 0,
                 " bridge_error=",
                 bridgeErrorName(bridge_result ? bridge_result->error : BridgeError::None),
                 " bridge_phase=",
                 bridgePhaseName(bridge_result ? bridge_result->phase : BridgeFailurePhase::None));
    };

    RuntimeFreshnessGate::Decision decision{};
    {
        const auto freshness_scope =
            resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlFreshnessGate));
        freshness = freshness_gate_.evaluate(
            RuntimeFreshnessGate::EvaluationMode::StrictControl, now, est, intent);
        freshness_gate_.recordStrictMetrics(freshness, stale_intent_count_, stale_estimator_count_);

        loop_counter = control_loop_counter_.fetch_add(1) + 1;
        decision = freshness_gate_.computeControlDecision(freshness, bus_ok, loop_counter);
        if (!decision.allow_pipeline) {
            RuntimeFreshnessGate::maybeLogReject(logger_, freshness, est, intent);
            status_.write(decision.status);
            leg_targets_.write(LegTargets{});
            gait_state_.write(GaitState{});
            command_governor_state_.write(CommandGovernorState{});
            joint_targets_.write(decision.joint_targets);
            locomotion_feasibility_.write(LocomotionFeasibility{});
            stroke_clamp_hit_.write(std::array<bool, kNumLegs>{});
            workspace_xy_hit_.write(std::array<bool, kNumLegs>{});
            ik_reach_clamp_hit_.write(std::array<bool, kNumLegs>{});
            slew_clamp_hit_.write(std::array<bool, kNumLegs>{});
            locomotion_debug_.write(buildLocomotionDebugSnapshot(
                raw,
                est,
                &previous_gait_state,
                nullptr,
                decision.joint_targets,
                nullptr,
                nullptr,
                nullptr,
                geometry_config::activeHexapodGeometry(),
                contact_anchor_valid_,
                contact_anchor_world_,
                contact_anchor_max_drift_m_));
            traceControlLoop(decision.status, false, nullptr);
            maybePublishTelemetry(snapshot);
            maybeWriteReplayRecord(snapshot);
            (void)freshness_scope;
            (void)step_scope;
            return;
        }
        (void)freshness_scope;
    }

    const PipelineStepResult result = pipeline_.runStep(
        est,
        intent,
        safety_state,
        bus_ok,
        loop_counter,
        terrain_ptr,
        static_cast<double>(config_.loop_timing.control_loop_period.count()) * 1.0e-6);

    JointTargets joint_targets = result.joint_targets;
    std::array<bool, kNumLegs> slew_hits{};
    // Keep actuator-feasible target motion while entering STAND as well as while
    // walking.  A WALK -> STAND transition can otherwise replace a displaced
    // swing-leg target with the static stand target in one control sample.  The
    // resulting position step is mechanically impossible and can drive a distal
    // link past the physics speed guard before the servo torque-speed envelope
    // has a chance to settle it.
    if (servoDynamicsClampApplies(intent.requested_mode)) {
        const double control_dt_s =
            std::max(static_cast<double>(config_.loop_timing.control_loop_period.count()) * 1.0e-6, 1.0e-6);
        // Walking only: STAND entry/recovery keeps the full envelope so the
        // untilt latch and WALK -> STAND transition screens are unchanged.
        const double slew_scale =
            (intent.requested_mode == RobotMode::WALK) ? walkSlewNoLoadFraction() : 1.0;
        const ServoDynamicsClampResult slew = clampJointTargetsToServoDynamics(
            previous_joint_targets,
            result.joint_targets,
            geometry_config::activeHexapodGeometry(),
            control_dt_s,
            slew_scale);
        joint_targets = slew.targets;
        slew_hits = slew.leg_limited;
        // Test-only coordinated rate experiment. An exact "1" opts in;
        // simulated joint provenance is additionally required by the helper.
        const char* experiment = std::getenv("HEXAPOD_SWING_LINK_RATE_EXPERIMENT");
        if (experiment && std::string{experiment} == "1" && intent.requested_mode == RobotMode::WALK
            && hw_->usesPhysicsSimBodyAngularConvention()) {
            double budget = 10.0;
            if (const char* setting = std::getenv("HEXAPOD_SWING_LINK_RATE_BUDGET_RADPS")) {
                // Deliberately bounded screen, not an arbitrary guard override.
                if (std::string{setting} == "9") budget = 9.0;
                else if (std::string{setting} == "8") budget = 8.0;
            }
            const auto governed = governSwingLinkRates(previous_joint_targets, slew.targets,
                geometry_config::activeHexapodGeometry(), raw, intent.requested_mode,
                result.gait_state.in_stance, control_dt_s, true, budget);
            joint_targets = governed.targets;
            const char* trace = std::getenv("HEXAPOD_SWING_LINK_RATE_TRACE");
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const auto& d = governed.legs[leg];
                if (d.status == SwingLinkRateStatus::Limited) slew_hits[leg] = true;
                if (!trace || std::string{trace} != "1" || d.status == SwingLinkRateStatus::Inactive) continue;
                double max_error = 0.0;
                for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                    max_error = std::max(max_error, std::abs(joint_targets.leg_states[leg].joint_state[joint].pos_rad.value
                        - raw.leg_states[leg].joint_state[joint].pos_rad.value));
                }
                std::fprintf(stderr, "[swing-link-rate] step=%llu leg=%d status=%d budget=%.9g scale=%.9g limiting_link=%d "
                    "requested_rates=%.9g,%.9g,%.9g predicted_before=%.9g,%.9g,%.9g predicted_after=%.9g,%.9g,%.9g "
                    "body_w=%.9g max_pd_error=%.9g\n",
                    static_cast<unsigned long long>(loop_counter), leg, static_cast<int>(d.status), budget, d.scale, d.limiting_link,
                    d.requested_rates[0], d.requested_rates[1], d.requested_rates[2],
                    vecNorm(d.predicted_before[0]), vecNorm(d.predicted_before[1]), vecNorm(d.predicted_before[2]),
                    vecNorm(d.predicted_after[0]), vecNorm(d.predicted_after[1]), vecNorm(d.predicted_after[2]),
                    vecNorm(raw.body_twist_state.twist_vel_radps.raw()), max_error);
            }
        }
        // Near-cap swing snap: dump incoming 9.996 already on the guard with
        // 0.71 rad PD still driving ABA-over. Not the always-on governor.
        if (intent.requested_mode == RobotMode::WALK && hw_->usesPhysicsSimBodyAngularConvention()) {
            const auto& geometry = geometry_config::activeHexapodGeometry();
            const auto near_cap = snapSwingTargetsNearMeasuredLinkCap(
                joint_targets,
                geometry,
                raw,
                intent.requested_mode,
                result.gait_state.in_stance,
                nearCapSnapEnabled());
            joint_targets = near_cap.targets;
            const char* snap_trace = std::getenv("HEXAPOD_NEAR_CAP_SNAP_TRACE");
            const bool log_snap =
                snap_trace != nullptr && snap_trace[0] != '\0' && std::string{snap_trace} != "0";
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const std::size_t leg_index = static_cast<std::size_t>(leg);
                if (near_cap.legs[leg_index].status == SwingLinkRateStatus::Limited) {
                    slew_hits[leg_index] = true;
                }
                if (!log_snap) {
                    continue;
                }
                const bool in_stance = result.gait_state.in_stance[leg_index];
                double peak = 0.0;
                const bool peak_ok = raw.bus_ok && raw.has_body_twist_state
                    && raw.joint_state_quality[leg_index].position_valid
                    && raw.joint_state_quality[leg_index].velocity_valid
                    && raw.joint_state_quality[leg_index].source == JointStateSource::Simulated;
                if (peak_ok) {
                    peak = measuredSwingLinkPeakRadps(
                        geometry.legGeometry[leg_index],
                        raw.leg_states[leg_index],
                        raw.body_twist_state.twist_vel_radps.raw());
                }
                const char* status_name = "inactive";
                if (in_stance) {
                    if (!std::isfinite(peak) || peak < kSwingLinkNearCapRadps) {
                        continue;
                    }
                    status_name = "skipped_stance";
                } else if (near_cap.legs[leg_index].status == SwingLinkRateStatus::Limited) {
                    status_name = "fired";
                } else if (near_cap.legs[leg_index].status == SwingLinkRateStatus::Unchanged) {
                    status_name = "unchanged";
                } else if (near_cap.legs[leg_index].status == SwingLinkRateStatus::Unavailable) {
                    status_name = "unavailable";
                } else {
                    continue;
                }
                std::fprintf(stderr,
                    "[near-cap-snap] step=%llu leg=%d peak=%.9g in_stance=%d status=%s\n",
                    static_cast<unsigned long long>(loop_counter),
                    leg,
                    peak,
                    in_stance ? 1 : 0,
                    status_name);
            }
        }
        const ServoDynamicsClampResult measured = clampJointTargetsTowardMeasured(joint_targets, est);
        joint_targets = measured.targets;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (measured.leg_limited[static_cast<std::size_t>(leg)]) {
                slew_hits[static_cast<std::size_t>(leg)] = true;
            }
        }
        // Contact-aware liftoff screen, default off. A planned-swing leg still
        // on the ground cannot work off its PD error, so bound what it can store
        // before the contact releases. Uses the raw manifold, not gait stance and
        // not the fused phase, because the question is whether the foot is still
        // physically touching.
        const char* liftoff = std::getenv("HEXAPOD_LOADED_SWING_HOLD");
        if (liftoff != nullptr && liftoff[0] != '\0' && std::string{liftoff} != "0"
            && intent.requested_mode == RobotMode::WALK) {
            double max_error_rad = kLoadedSwingTrackingErrorRad;
            if (const char* setting = std::getenv("HEXAPOD_LOADED_SWING_HOLD_ERROR_RAD")) {
                // Bounded screen alternatives only; the default is derived from
                // the servo model in the helper's comment.
                const std::string value{setting};
                if (value == "0.25") max_error_rad = 0.25;
                else if (value == "0.5") max_error_rad = 0.5;
                else if (value == "0.75") max_error_rad = 0.75;
            }
            const auto held = clampLoadedSwingTargetsTowardMeasured(
                joint_targets,
                est,
                intent.requested_mode,
                result.gait_state.in_stance,
                raw.foot_contacts,
                true,
                max_error_rad);
            joint_targets = held.targets;
            const char* hold_trace = std::getenv("HEXAPOD_LOADED_SWING_HOLD_TRACE");
            const bool log_hold =
                hold_trace != nullptr && hold_trace[0] != '\0' && std::string{hold_trace} != "0";
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const std::size_t leg_index = static_cast<std::size_t>(leg);
                if (held.legs[leg_index].status != SwingLinkRateStatus::Limited) {
                    continue;
                }
                slew_hits[leg_index] = true;
                if (!log_hold) {
                    continue;
                }
                std::fprintf(stderr,
                    "[loaded-swing-hold] step=%llu leg=%d joint=%d scale=%.9g max_error=%.9g\n",
                    static_cast<unsigned long long>(loop_counter),
                    leg,
                    held.legs[leg_index].limiting_link,
                    held.legs[leg_index].scale,
                    max_error_rad);
            }
        }
        // The near-cap snap and the remainder cap both run after the first slew
        // clamp and can step a target further than the servo can move in one
        // sample. Re-applying the envelope last makes actuator feasibility a
        // property of the emitted command rather than of one pipeline stage.
        if (finalSlewClampEnabled()) {
            const ServoDynamicsClampResult final_slew = clampJointTargetsToServoDynamics(
                previous_joint_targets,
                joint_targets,
                geometry_config::activeHexapodGeometry(),
                control_dt_s,
                slew_scale);
            joint_targets = final_slew.targets;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (final_slew.leg_limited[static_cast<std::size_t>(leg)]) {
                    slew_hits[static_cast<std::size_t>(leg)] = true;
                }
            }
        }
    }

    // Snap/remainder interventions above may change only the angle. Publish
    // the derivative of the final command, never the pre-intervention slew.
    if (servoDynamicsClampApplies(intent.requested_mode)) {
        const double dt_s = std::max(
            static_cast<double>(config_.loop_timing.control_loop_period.count()) * 1.0e-6, 1.0e-6);
        (void)refreshJointTargetVelocities(previous_joint_targets, joint_targets, dt_s);
    }

    leg_targets_.write(result.leg_targets);
    gait_state_.write(result.gait_state);
    command_governor_state_.write(result.command_governor);
    locomotion_feasibility_.write(result.locomotion_feasibility);
    stroke_clamp_hit_.write(result.stroke_clamp_hit);
    workspace_xy_hit_.write(result.workspace_xy_hit);
    ik_reach_clamp_hit_.write(result.ik_reach_clamp_hit);
    slew_clamp_hit_.write(slew_hits);
    joint_targets_.write(joint_targets);
    const telemetry::LocomotionDebugSnapshot loc_debug = buildLocomotionDebugSnapshot(
        raw,
        est,
        &result.gait_state,
        &result.leg_targets,
        joint_targets,
        &result.joint_targets,
        &result.latched_stroke_length_m,
        &result.latched_plant_position_m,
        geometry_config::activeHexapodGeometry(),
        contact_anchor_valid_,
        contact_anchor_world_,
        contact_anchor_max_drift_m_);
    maybeRecordR2CommandedFootDump(loop_counter, intent.requested_mode, result, slew_hits, loc_debug, est);
    locomotion_debug_.write(loc_debug);
    status_.write(result.status);
    traceControlLoop(result.status, true, &result.command_governor);

    if (logger_ && result.command_governor.recovery_stage != last_logged_recovery_stage_) {
        const RecoveryStage previous_stage = last_logged_recovery_stage_;
        LOG_INFO(logger_,
                 "recovery_stage_transition",
                 " loop=",
                 loop_counter,
                 " stage=",
                 recoveryStageName(result.command_governor.recovery_stage),
                 " support_count=",
                 result.command_governor.current_support_count,
                 " confirmed_support_count=",
                 result.command_governor.confirmed_support_count,
                 " uncertain_support_count=",
                 result.command_governor.uncertain_support_count,
                 " current_support_margin_m=",
                 result.command_governor.current_support_margin_m,
                 " legacy_support_margin_m=",
                 result.command_governor.support_margin_m,
                 " collapse_headroom_m=",
                 result.command_governor.recovery_collapse_headroom_m,
                 " body_rate_radps=",
                 result.command_governor.body_rate_radps,
                 " body_tilt_rad=",
                 result.command_governor.body_tilt_rad,
                 " requested_speed_mps=",
                 result.command_governor.requested_planar_speed_mps,
                 " requested_yaw_radps=",
                 result.command_governor.requested_yaw_rate_radps,
                 " command_scale=",
                 result.command_governor.command_scale,
                 " cadence_scale=",
                 result.command_governor.cadence_scale,
                 " release_ready=",
                 result.command_governor.recovery_release_ready ? 1 : 0);
        if (previous_stage == RecoveryStage::RampOut &&
            result.command_governor.recovery_stage == RecoveryStage::ActiveHold) {
            LOG_INFO(logger_,
                     "ramp_out_abort_reason",
                     " loop=",
                     loop_counter,
                     " support_count=",
                     result.command_governor.current_support_count,
                     " confirmed_support_count=",
                     result.command_governor.confirmed_support_count,
                     " uncertain_support_count=",
                     result.command_governor.uncertain_support_count,
                     " current_support_margin_m=",
                     result.command_governor.current_support_margin_m,
                     " collapse_headroom_m=",
                     result.command_governor.recovery_collapse_headroom_m,
                     " body_rate_radps=",
                     result.command_governor.body_rate_radps,
                     " body_tilt_rad=",
                     result.command_governor.body_tilt_rad);
        } else if (previous_stage == RecoveryStage::RampOut &&
                   result.command_governor.recovery_stage == RecoveryStage::None) {
            LOG_INFO(logger_,
                     "ramp_out_complete",
                     " loop=",
                     loop_counter,
                     " support_count=",
                     result.command_governor.current_support_count,
                     " current_support_margin_m=",
                     result.command_governor.current_support_margin_m,
                     " collapse_headroom_m=",
                     result.command_governor.recovery_collapse_headroom_m,
                     " body_rate_radps=",
                     result.command_governor.body_rate_radps,
                     " body_tilt_rad=",
                     result.command_governor.body_tilt_rad);
        }
        last_logged_recovery_stage_ = result.command_governor.recovery_stage;
        last_logged_recovery_hold_active_ = result.command_governor.recovery_hold_active;
    }

    if (logger_ && config_.control_loop_trace_enabled) {
        std::ostringstream support_snapshot;
        support_snapshot << "stance_support_snapshot clearance_m=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                support_snapshot << ',';
            }
            support_snapshot << result.gait_state.support_liftoff_clearance_m[leg];
        }
        support_snapshot << "] safe_to_lift=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                support_snapshot << ',';
            }
            support_snapshot << (result.gait_state.support_liftoff_safe_to_lift[leg] ? '1' : '0');
        }
        support_snapshot << "] static_margin_m=" << result.gait_state.static_stability_margin_m
                         << " hold_stance=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                support_snapshot << ',';
            }
            support_snapshot << (result.gait_state.stability_hold_stance[leg] ? '1' : '0');
        }
        support_snapshot << ']';
        LOG_INFO(logger_, support_snapshot.str());
    }

    maybePublishTelemetry(snapshot);
    maybeWriteReplayRecord(snapshot);
    (void)step_scope;
}

void RobotRuntime::maybePublishTelemetry(const ControlInputSnapshot& snapshot) {
    if (!telemetry_publisher_ || !config_.telemetry.enabled) {
        return;
    }

    if (snapshot.now.value < next_telemetry_publish_at_.value) {
        return;
    }

    const uint64_t publish_period_us =
        static_cast<uint64_t>(config_.telemetry.publish_period.count()) * 1000ULL;
    next_telemetry_publish_at_ = TimePointUs{snapshot.now.value + publish_period_us};

    if (snapshot.now.value >= next_geometry_refresh_at_.value) {
        telemetry_publisher_->publishGeometry(geometry_config::activeHexapodGeometry());
        const uint64_t geometry_refresh_period_us =
            static_cast<uint64_t>(config_.telemetry.geometry_refresh_period.count()) * 1000ULL;
        next_geometry_refresh_at_ = TimePointUs{snapshot.now.value + geometry_refresh_period_us};
    }

    const auto scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::TelemetryPublish));
    telemetry::ControlStepTelemetry telemetry_sample{};
    telemetry_sample.estimated_state = snapshot.estimated;
    telemetry_sample.joint_targets = joint_targets_.read();
    telemetry_sample.locomotion_debug = locomotion_debug_.read();
    telemetry_sample.status = status_.read();
    telemetry_sample.fusion.has_data = telemetry_sample.estimated_state.has_fusion_diagnostics;
    telemetry_sample.fusion.diagnostics = telemetry_sample.estimated_state.fusion;
    telemetry_sample.fusion.foot_contact_fusion = telemetry_sample.estimated_state.foot_contact_fusion;
    telemetry_sample.fusion.correction = last_fusion_correction_;
    if (navigation_manager_) {
        telemetry_sample.navigation = navigation_manager_->monitor();
        if (snapshot.now.value >= next_local_map_publish_at_.value) {
            telemetry_sample.local_map = navigation_manager_->latestMapSnapshot(snapshot.now);
            next_local_map_publish_at_ = TimePointUs{snapshot.now.value + 200000ULL}; // ~5 Hz
        }
    }
    telemetry_sample.command_authority = last_command_authority_;
    telemetry_sample.process_resources = last_process_resources_;
    telemetry_sample.resource_sections = last_resource_sections_;
    if (auto* physics_sim = telemetry_sample.status.bus_ok
            ? dynamic_cast<PhysicsSimBridge*>(hw_.get()) : nullptr) {
        if (const auto solver = physics_sim->latestSolverTelemetry();
            solver && std::isfinite(solver->peak_servo_torque_utilization)) {
            telemetry_sample.physics_peak_servo_torque_utilization =
                solver->peak_servo_torque_utilization;
        }
    }
    telemetry_sample.timestamp_us = snapshot.now;
    telemetry_sample.governor = command_governor_state_.read();
    telemetry_sample.governor_config = pipeline_.commandGovernorConfig();
    telemetry_sample.locomotion_feasibility = locomotion_feasibility_.read();
    telemetry_sample.epoch.control_seq_id = snapshot.loop_counter;
    telemetry_sample.epoch.raw_seq_id = snapshot.raw.sample_id;
    telemetry_sample.epoch.est_seq_id = snapshot.estimated.sample_id;
    telemetry_sample.epoch.intent_seq_id = snapshot.intent.sample_id;
    telemetry_sample.epoch.raw_timestamp_us = snapshot.raw.timestamp_us.value;
    telemetry_sample.epoch.est_timestamp_us = snapshot.estimated.timestamp_us.value;
    telemetry_sample.epoch.intent_timestamp_us = snapshot.intent.timestamp_us.value;
    telemetry_sample.epoch.terrain_timestamp_us = snapshot.terrain_timestamp_us.value;
    telemetry_sample.epoch.raw_age_us = ageUsAt(snapshot.now, snapshot.raw.timestamp_us);
    telemetry_sample.epoch.est_age_us = snapshot.freshness.estimator.age_us;
    telemetry_sample.epoch.intent_age_us = snapshot.freshness.intent.age_us;
    telemetry_sample.epoch.terrain_age_us = ageUsAt(snapshot.now, snapshot.terrain_timestamp_us);
    telemetry_sample.epoch.raw_valid = snapshot.raw.valid || !snapshot.raw.timestamp_us.isZero() || snapshot.raw.sample_id != 0;
    telemetry_sample.epoch.est_valid = snapshot.freshness.estimator.valid;
    telemetry_sample.epoch.intent_valid = snapshot.freshness.intent.valid;
    telemetry_sample.epoch.terrain_valid = snapshot.terrain_snapshot != nullptr && !snapshot.terrain_timestamp_us.isZero();
    telemetry_publisher_->publishControlStep(telemetry_sample);
    (void)scope;
}

void RobotRuntime::maybeWriteReplayRecord(const ControlInputSnapshot& snapshot) {
    if (!replay_logger_) {
        return;
    }

    const auto scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ReplayWrite));
    replay_json::ReplayTelemetryRecord record{};
    record.timestamp_us = snapshot.now;
    record.sample_id = snapshot.estimated.sample_id;
    record.status = status_.read();
    record.estimated_state = snapshot.estimated;
    record.leg_targets = leg_targets_.read();
    record.gait_state = gait_state_.read();
    record.joint_targets = joint_targets_.read();
    record.locomotion_debug = locomotion_debug_.read();
    record.governor = command_governor_state_.read();
    record.locomotion_feasibility = locomotion_feasibility_.read();
    record.transition_diagnostics =
        buildReplayTransitionDiagnostics(record.estimated_state, record.gait_state, record.joint_targets);
    if (navigation_manager_) {
        record.terrain_snapshot = navigation_manager_->latestMapSnapshot(snapshot.now);
    }
    replay_logger_->write(record);
    (void)scope;
}

void RobotRuntime::safetyStep() {
    const auto scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::SafetyEvaluate));
    const RobotState raw = raw_state_.read();
    const RobotState est = estimated_state_.read();
    const TimePointUs now = now_us();
    if (hw_->isAsyncDrivingStateSource() && raw.sample_id == 0 &&
        !async_startup_faulted_.load() && now.value < async_startup_deadline_us_.value) {
        // An async connection has no real bus sample at process start. Keep
        // the initial inhibit state without latching BUS_TIMEOUT during the
        // bounded first-sample handshake. A fault or elapsed deadline still
        // enters the ordinary latched safety path below.
        return;
    }
    const MotionIntent intent = resolveEffectiveIntent(est, now);
    const FreshnessPolicy::Evaluation freshness = freshness_gate_.evaluate(
        RuntimeFreshnessGate::EvaluationMode::SafetyLenient, now, est, intent);

    const bool automatic_bus_timeout_recovery = hw_->supportsAutomaticBusTimeoutRecovery();
    const bool bus_recovery_sample_healthy =
        automatic_bus_timeout_recovery && hw_->latestSampleHealthyForAutomaticRecovery();
    const SafetySupervisor::FreshnessInputs freshness_inputs{
        freshness.estimator.valid,
        freshness.intent.valid,
        automatic_bus_timeout_recovery,
        bus_recovery_sample_healthy};
    SafetyState s = safety_.evaluate(raw, est, intent, freshness_inputs);
    maybeRecordTipOverDump(control_loop_counter_.load(),
                           s,
                           raw,
                           est,
                           intent,
                           command_governor_state_.read(),
                           config_.safety);
    if (safety_leg_enabled_test_mask_.has_value()) {
        for (int i = 0; i < kNumLegs; ++i) {
            const std::size_t li = static_cast<std::size_t>(i);
            s.leg_enabled[li] = s.leg_enabled[li] && (*safety_leg_enabled_test_mask_)[li];
        }
    }
    if (logger_ && s.active_fault != last_logged_safety_fault_) {
        int contact_count = 0;
        for (const bool foot_contact : raw.foot_contacts) {
            if (foot_contact) {
                ++contact_count;
            }
        }
        LOG_WARN(logger_,
                 "safety_fault_transition fault=",
                 static_cast<int>(s.active_fault),
                 " lifecycle=",
                 static_cast<int>(s.fault_lifecycle),
                 " inhibit_motion=",
                 s.inhibit_motion ? 1 : 0,
                 " torque_cut=",
                 s.torque_cut ? 1 : 0,
                 " est_fresh=",
                 freshness.estimator.valid ? 1 : 0,
                 " est_stale_age=",
                 freshness.estimator.stale_age ? 1 : 0,
                 " est_missing_ts=",
                 freshness.estimator.missing_timestamp ? 1 : 0,
                 " est_invalid_sid=",
                 freshness.estimator.invalid_sample_id ? 1 : 0,
                 " est_nonmono_sid=",
                 freshness.estimator.non_monotonic_sample_id ? 1 : 0,
                 " intent_fresh=",
                 freshness.intent.valid ? 1 : 0,
                 " intent_stale_age=",
                 freshness.intent.stale_age ? 1 : 0,
                 " intent_missing_ts=",
                 freshness.intent.missing_timestamp ? 1 : 0,
                 " intent_invalid_sid=",
                 freshness.intent.invalid_sample_id ? 1 : 0,
                 " intent_nonmono_sid=",
                 freshness.intent.non_monotonic_sample_id ? 1 : 0,
                 " est_age_us=",
                 freshness.estimator.age_us,
                 " intent_age_us=",
                 freshness.intent.age_us,
                 " est_sid=",
                 est.sample_id,
                 " intent_sid=",
                 intent.sample_id,
                 " contacts=",
                 contact_count,
                 " bus_ok=",
                 raw.bus_ok ? 1 : 0,
                 " has_power=",
                 raw.has_power_state ? 1 : 0,
                 " voltage=",
                 raw.voltage,
                 " current=",
                 raw.current,
                 " roll=",
                 est.body_twist_state.twist_pos_rad.x,
                 " pitch=",
                 est.body_twist_state.twist_pos_rad.y,
                 " body_rate_radps=",
                 (est.has_imu && est.imu.valid)
                     ? std::hypot(est.imu.gyro_radps.x, est.imu.gyro_radps.y)
                     : 0.0,
                 " mode=",
                 static_cast<int>(intent.requested_mode));
        if (s.active_fault == FaultCode::BODY_COLLAPSE) {
            const GaitState gait = gait_state_.read();
            const int fused_contact_count = std::count(est.foot_contacts.begin(), est.foot_contacts.end(), true);
            const double measured_body_height_m =
                est.has_body_twist_state ? est.body_twist_state.body_trans_m.z : std::numeric_limits<double>::quiet_NaN();
            const double commanded_body_height_m = intent.twist.body_trans_m.z;
            const double collapse_delta_m = commanded_body_height_m - measured_body_height_m;
            const bool using_min_safe_height = config_.safety.body_height_collapse_min_safe_m > 0.0;
            std::ostringstream collapse_snapshot;
            collapse_snapshot << "body_collapse_context"
                              << " recovery_stage=" << recoveryStageName(command_governor_state_.read().recovery_stage)
                              << " cmd_body_height_m=" << commanded_body_height_m
                              << " measured_body_height_m=" << measured_body_height_m
                              << " collapse_delta_m=" << collapse_delta_m
                              << " rule=" << (using_min_safe_height ? "min_safe_height" : "margin_drop")
                              << " threshold_m="
                              << (using_min_safe_height ? config_.safety.body_height_collapse_min_safe_m
                                                        : config_.safety.body_height_collapse_margin_m)
                              << " raw_contact_count=" << contact_count
                              << " fused_contact_count=" << fused_contact_count
                              << " body_height_collapse_max_contacts=" << config_.safety.body_height_collapse_max_contacts
                              << " gait=" << static_cast<int>(intent.gait)
                              << " cmd_vx_mps=" << intent.cmd_vx_mps.value
                              << " cmd_vy_mps=" << intent.cmd_vy_mps.value
                              << " cmd_yaw_radps=" << intent.cmd_yaw_radps.value
                              << " meas_vx_mps=" << est.body_twist_state.body_trans_mps.x
                              << " meas_vy_mps=" << est.body_twist_state.body_trans_mps.y
                              << " roll_rad=" << est.body_twist_state.twist_pos_rad.x
                              << " pitch_rad=" << est.body_twist_state.twist_pos_rad.y
                              << " stride_phase_rate_hz=" << gait.stride_phase_rate_hz.value
                              << " duty_factor=" << gait.duty_factor
                              << " step_length_m=" << gait.step_length_m
                              << " swing_height_m=" << gait.swing_height_m
                              << " static_margin_m=" << gait.static_stability_margin_m
                              << " raw_contacts=[";
            appendBoolArray01(collapse_snapshot, raw.foot_contacts);
            collapse_snapshot << "] fused_contacts=[";
            appendBoolArray01(collapse_snapshot, est.foot_contacts);
            collapse_snapshot << "] phase=[";
            appendDoubleArray(collapse_snapshot, gait.phase);
            collapse_snapshot << "] in_stance=[";
            appendBoolArray01(collapse_snapshot, gait.in_stance);
            collapse_snapshot << "] hold_stance=[";
            appendBoolArray01(collapse_snapshot, gait.stability_hold_stance);
            collapse_snapshot << "] safe_to_lift=[";
            appendBoolArray01(collapse_snapshot, gait.support_liftoff_safe_to_lift);
            collapse_snapshot << "] clearance_m=[";
            appendDoubleArray(collapse_snapshot, gait.support_liftoff_clearance_m);
            collapse_snapshot << "] contact_phase=[";
            appendContactPhaseArray(collapse_snapshot, est);
            collapse_snapshot << "] contact_confidence=[";
            appendContactConfidenceArray(collapse_snapshot, est);
            collapse_snapshot << ']';
            LOG_WARN(logger_, collapse_snapshot.str());
        }
        last_logged_safety_fault_ = s.active_fault;
    }
    safety_state_.write(s);
    (void)scope;
}

void RobotRuntime::diagnosticsStep() {
    resource_monitoring::ProcessResourceSnapshot process_resources{};
    {
        const auto sample_scope =
            resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::DiagnosticsSampleResources));
        process_resources = process_resource_sampler_.sample();
        (void)sample_scope;
    }
    last_process_resources_ = process_resources;
    last_resource_sections_ = resource_profiler_.topSections(runtime_resource_monitoring::kTopSectionsToReport);
    const auto report_scope = resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::DiagnosticsReport));
    const auto st = status_.read();
    const RobotState raw = raw_state_.read();
    const RobotState est = estimated_state_.read();
    const SafetyState safety = safety_state_.read();
    const auto bridge_result = hw_ ? hw_->last_bridge_result() : std::nullopt;
    const uint64_t loops = control_loop_counter_.load();
    diagnostics_reporter_.recordVisualizerTelemetry(telemetry_publisher_->counters(), now_us());
    diagnostics_reporter_.report(st,
                                 bridge_result,
                                 loops,
                                 timing_metrics_.averageControlDtUs(loops),
                                 control_jitter_max_us_.load(),
                                 stale_intent_count_.load(),
                                 stale_estimator_count_.load(),
                                 process_resources,
                                 last_resource_sections_);
    const MotionIntent intent = resolveEffectiveIntent(est, now_us());
    if (logger_) {
        const double commanded_body_height_m = intent.twist.body_trans_m.z;
        const double measured_body_height_m =
            est.has_body_twist_state ? est.body_twist_state.body_trans_m.z : 0.0;
        const double fusion_body_position_error_m = est.fusion.residuals.body_position_error_m.z;
        const double body_height_setpoint_error_m = commanded_body_height_m - measured_body_height_m;
        LOG_INFO(logger_,
                 "body_height_snapshot cmd_body_height_m=",
                 commanded_body_height_m,
                 " measured_body_height_m=",
                 measured_body_height_m,
                 " body_height_setpoint_error_m=",
                 body_height_setpoint_error_m,
                 " fusion_body_position_error_m=",
                 fusion_body_position_error_m,
                 " fusion_max_body_position_error_m=",
                 est.fusion.residuals.max_body_position_error_m,
                 " active_mode=",
                 static_cast<int>(st.active_mode),
                 " safety_fault=",
                 static_cast<int>(safety.active_fault),
                 " inhibit_motion=",
                 (safety.inhibit_motion ? 1 : 0),
                 " est_valid=",
                 (st.estimator_valid ? 1 : 0));
    }
    if (logger_) {
        std::ostringstream contact_snapshot;
        contact_snapshot << "contact_truth_snapshot raw=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                contact_snapshot << ',';
            }
            contact_snapshot << (raw.foot_contacts[leg] ? '1' : '0');
        }
        contact_snapshot << "] fused=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                contact_snapshot << ',';
            }
            contact_snapshot << (est.foot_contacts[leg] ? '1' : '0');
        }
        contact_snapshot << "] phase=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                contact_snapshot << ',';
            }
            contact_snapshot << contactPhaseName(est.foot_contact_fusion[leg].phase);
        }
        contact_snapshot << "] confidence=[";
        for (std::size_t leg = 0; leg < kNumLegs; ++leg) {
            if (leg > 0) {
                contact_snapshot << ',';
            }
            contact_snapshot << est.foot_contact_fusion[leg].confidence;
        }
        contact_snapshot << "] mismatch_ratio=" << est.fusion.residuals.contact_mismatch_ratio
                         << " terrain_residual_m=" << est.fusion.residuals.terrain_residual_m
                         << " model_trust=" << est.fusion.model_trust
                         << " safety_fault=" << static_cast<int>(safety.active_fault)
                         << " inhibit_motion=" << (safety.inhibit_motion ? 1 : 0)
                         << " active_mode=" << static_cast<int>(st.active_mode)
                         << " bus_ok=" << (st.bus_ok ? 1 : 0)
                         << " est_valid=" << (st.estimator_valid ? 1 : 0);
        LOG_INFO(logger_, contact_snapshot.str());
    }
    if (logger_) {
        LOG_DEBUG(logger_,
                  "fusion_correction_stats hard_reset_requests=",
                  fusion_hard_reset_request_count_.load(),
                  " resync_requests=",
                  fusion_resync_request_count_.load(),
                  " emitted_soft=",
                  fusion_emit_soft_count_.load(),
                  " emitted_strong=",
                  fusion_emit_strong_count_.load(),
                  " emitted_hard_reset=",
                  fusion_emit_hard_reset_count_.load(),
                  " suppressed=",
                  fusion_suppressed_count_.load(),
                  " suppress_physics_sim_corrections=",
                  config_.fusion.emit_physics_sim_corrections ? 0 : 1,
                  " suppress_fusion_resets=",
                  config_.fusion.suppress_fusion_resets ? 1 : 0);
    }
    (void)report_scope;
}

void RobotRuntime::setMotionIntent(const MotionIntent& intent) {
    MotionIntent stamped_intent = intent;
    if (stamped_intent.timestamp_us.isZero()) {
        stamped_intent.timestamp_us = now_us();
    }
    if (stamped_intent.sample_id == 0) {
        stamped_intent.sample_id = intent_sample_seq_.fetch_add(1) + 1;
    }
    motion_intent_.write(stamped_intent);
}

void RobotRuntime::setMotionIntentForTest(const MotionIntent& intent) {
    motion_intent_.write(intent);
}

bool RobotRuntime::setSimFaultToggles(const SimHardwareFaultToggles& toggles) {
    if (auto* sim_hw = dynamic_cast<SimHardwareBridge*>(hw_.get())) {
        sim_hw->setFaultToggles(toggles);
        return true;
    }
    // Scenarios only need this hook to succeed; physics UDP uses real contacts (fault overrides N/A for now).
    if (dynamic_cast<PhysicsSimBridge*>(hw_.get()) != nullptr) {
        (void)toggles;
        return true;
    }
    return false;
}

void RobotRuntime::setSafetyLegEnabledTestMask(std::optional<std::array<bool, kNumLegs>> mask) {
    safety_leg_enabled_test_mask_ = std::move(mask);
}

void RobotRuntime::setNavigationManager(std::unique_ptr<NavigationManager> navigation_manager) {
    navigation_manager_ = std::move(navigation_manager);
    last_effective_intent_estimator_sample_id_ = 0;
}

void RobotRuntime::setCommandAuthorityTelemetry(
    const telemetry::ControlStepTelemetry::CommandAuthorityTelemetry& authority) {
    last_command_authority_ = authority;
}

RobotRuntime::FusionControlPolicy RobotRuntime::applyFusionConsistency(const RobotState& est,
                                                                      const TimePointUs now,
                                                                      const LocalMapSnapshot* terrain_snapshot) {
    const auto scope =
        resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlFusionConsistency));
    FusionControlPolicy policy{};
    if (!est.has_fusion_diagnostics) {
        last_fusion_correction_ = {};
        (void)scope;
        return policy;
    }

    policy.aggressiveness_scale = std::clamp(0.30 + 0.70 * est.fusion.model_trust, 0.20, 1.0);
    if (est.fusion.resync_requested) {
        policy.aggressiveness_scale = std::min(policy.aggressiveness_scale, 0.70);
    }

    const auto sample_id = est.sample_id != 0 ? est.sample_id : control_loop_counter_.load();
    const bool hard_reset_requested = est.fusion.hard_reset_requested;
    if (hard_reset_requested) {
        fusion_hard_reset_request_count_.fetch_add(1);
    }
    if (est.fusion.resync_requested && !hard_reset_requested) {
        fusion_resync_request_count_.fetch_add(1);
    }

    last_fusion_correction_ = {};
    PhysicsSimCorrectionPacket correction = buildPhysicsSimCorrection(
        est,
        now,
        terrain_snapshot,
        config_.fusion,
        static_cast<PhysicsSimCorrectionMode>(last_fusion_correction_mode_),
        last_fusion_correction_sample_id_);
    const bool should_emit_correction =
        correction.mode != PhysicsSimCorrectionMode::None &&
        sample_id != last_fusion_correction_sample_id_ &&
        static_cast<std::uint8_t>(correction.mode) != last_fusion_correction_mode_;
    const bool suppress_corrections = !config_.fusion.emit_physics_sim_corrections;
    const bool suppress_hard_reset = config_.fusion.suppress_fusion_resets && hard_reset_requested;
    const bool allow_emit =
        !suppress_corrections && !(suppress_hard_reset && correction.mode == PhysicsSimCorrectionMode::HardReset);
    const bool trace_feedback = config_.control_loop_trace_enabled && logger_;
    bool sent = false;
    if (should_emit_correction && allow_emit) {
        correction.packet.sequence_id = static_cast<std::uint32_t>(sample_id);
        sent = maybeSendPhysicsSimCorrection(hw_.get(), correction.packet);
        if (sent) {
            last_fusion_correction_sample_id_ = sample_id;
            last_fusion_correction_mode_ = static_cast<std::uint8_t>(correction.mode);
            if (correction.mode == PhysicsSimCorrectionMode::Soft) {
                fusion_emit_soft_count_.fetch_add(1);
            } else if (correction.mode == PhysicsSimCorrectionMode::Strong) {
                fusion_emit_strong_count_.fetch_add(1);
            } else if (correction.mode == PhysicsSimCorrectionMode::HardReset) {
                fusion_emit_hard_reset_count_.fetch_add(1);
            }
            last_fusion_correction_.has_data = true;
            last_fusion_correction_.mode = toTelemetryCorrectionMode(correction.mode);
            last_fusion_correction_.sample_id = sample_id;
            last_fusion_correction_.timestamp_us = now;
            last_fusion_correction_.correction_strength = correction.packet.correction_strength;
            last_fusion_correction_.residuals = est.fusion.residuals;
            if (logger_) {
                LOG_INFO(logger_,
                         "fusion correction emitted mode=",
                         correctionModeName(correction.mode),
                         " sample_id=",
                         sample_id,
                         " trust=",
                         est.fusion.model_trust,
                         " pos_err=",
                         est.fusion.residuals.max_body_position_error_m,
                         " yaw_err=",
                         est.fusion.residuals.max_body_orientation_error_rad,
                         " contact_mismatch=",
                         est.fusion.residuals.contact_mismatch_ratio,
                         " terrain_err=",
                         est.fusion.residuals.terrain_residual_m);
            }
        } else if (logger_ && dynamic_cast<PhysicsSimBridge*>(hw_.get()) != nullptr) {
            LOG_WARN(logger_,
                     "failed to emit physics-sim correction mode=",
                     correctionModeName(correction.mode),
                     " sample_id=",
                     sample_id,
                     " suppress_corrections=",
                     suppress_corrections ? 1 : 0,
                     " suppress_hard_reset=",
                     suppress_hard_reset ? 1 : 0);
        }
    } else if (should_emit_correction && !allow_emit) {
        fusion_suppressed_count_.fetch_add(1);
        if (logger_) {
            LOG_INFO(logger_,
                     "suppressed physics-sim correction mode=",
                     correctionModeName(correction.mode),
                     " sample_id=",
                     sample_id,
                     " suppress_corrections=",
                     suppress_corrections ? 1 : 0,
                     " suppress_hard_reset=",
                     suppress_hard_reset ? 1 : 0);
        }
    }

    if (trace_feedback) {
        const auto bridge_result = hw_ ? hw_->last_bridge_result() : std::nullopt;
        LOG_INFO(logger_,
                 "physics_sim_feedback_trace sample_id=",
                 sample_id,
                 " mode=",
                 correctionModeName(correction.mode),
                 " should_emit=",
                 should_emit_correction ? 1 : 0,
                 " allow_emit=",
                 allow_emit ? 1 : 0,
                 " sent=",
                 sent ? 1 : 0,
                 " correction_strength=",
                 correction.packet.correction_strength,
                 " hard_reset=",
                 hard_reset_requested ? 1 : 0,
                 " resync=",
                 est.fusion.resync_requested ? 1 : 0,
                 " pos_err=",
                 est.fusion.residuals.max_body_position_error_m,
                 " yaw_err=",
                 est.fusion.residuals.max_body_orientation_error_rad,
                 " contact_mismatch=",
                 est.fusion.residuals.contact_mismatch_ratio,
                 " terrain_err=",
                 est.fusion.residuals.terrain_residual_m,
                 " bridge_error=",
                 bridgeErrorName(bridge_result ? bridge_result->error : BridgeError::None),
                 " bridge_phase=",
                 bridgePhaseName(bridge_result ? bridge_result->phase : BridgeFailurePhase::None));
    }

    if (!hard_reset_requested || config_.fusion.suppress_fusion_resets) {
        (void)scope;
        return policy;
    }

    if (sample_id != 0 && sample_id == last_fusion_reset_sample_id_) {
        policy.force_stand = true;
        policy.aggressiveness_scale = std::min(policy.aggressiveness_scale, 0.20);
        return policy;
    }

    last_fusion_reset_sample_id_ = sample_id;
    policy.force_stand = true;
    policy.aggressiveness_scale = std::min(policy.aggressiveness_scale, 0.20);

    if (logger_) {
        LOG_WARN(logger_,
                 "fusion hard reset requested; resyncing estimator and navigation state (sample_id=",
                 sample_id,
                 ", trust=",
                 est.fusion.model_trust,
                 ")");
    }

    if (navigation_manager_) {
        navigation_manager_->reset();
    }
    if (estimator_) {
        estimator_->reset();
    }
    pipeline_.reset();
    freshness_gate_.reset();
    last_effective_intent_estimator_sample_id_ = 0;
    last_logged_recovery_hold_active_ = false;
    last_logged_recovery_stage_ = RecoveryStage::None;
    (void)scope;
    return policy;
}

void RobotRuntime::scaleMotionIntent(MotionIntent& intent, const double scale) {
    const double s = std::clamp(scale, 0.0, 1.0);
    intent.cmd_vx_mps = LinearRateMps{intent.cmd_vx_mps.value * s};
    intent.cmd_vy_mps = LinearRateMps{intent.cmd_vy_mps.value * s};
    intent.cmd_yaw_radps = AngularRateRadPerSec{intent.cmd_yaw_radps.value * s};
    intent.speed_mps = LinearRateMps{intent.speed_mps.value * s};
    intent.twist.body_trans_m.x *= s;
    intent.twist.body_trans_m.y *= s;
    intent.twist.twist_vel_radps.x *= s;
    intent.twist.twist_vel_radps.y *= s;
    intent.twist.twist_vel_radps.z *= s;
}

ControlStatus RobotRuntime::getStatus() const {
    return status_.read();
}

SafetyState RobotRuntime::getSafetyState() const {
    return safety_state_.read();
}

void RobotRuntime::debugRestoreTurnEntryController(const GaitState& gait,
                                                   const CommandGovernorState& governor,
                                                   const std::array<bool, kNumLegs>& anchor_valid,
                                                   const std::array<Vec3, kNumLegs>& anchor_world) {
    pipeline_.debugRestoreGaitHistory(gait);
    gait_state_.write(gait);
    command_governor_state_.write(governor);
    contact_anchor_valid_ = anchor_valid;
    contact_anchor_world_ = anchor_world;
    contact_anchor_max_drift_m_ = {};
}

MotionIntent RobotRuntime::resolveEffectiveIntent(const RobotState& est, const TimePointUs now) {
    const auto scope =
        resource_profiler_.scope(runtime_resource_monitoring::toIndex(runtime_resource_monitoring::Section::ControlResolveIntent));
    if (hw_->isReadOnlyAsyncStateSource()) {
        // An observation stream cannot authorize motion, even if another input
        // requests WALK. Driving over async Wi-Fi needs a separately reviewed path.
        const MotionIntent requested = motion_intent_.read();
        MotionIntent effective{};
        effective.requested_mode = RobotMode::SAFE_IDLE;
        effective.sample_id = requested.sample_id;
        effective.timestamp_us = requested.timestamp_us;
        effective_motion_intent_.write(effective);
        (void)scope;
        return effective;
    }
    if (!navigation_manager_) {
        const MotionIntent intent = motion_intent_.read();
        effective_motion_intent_.write(intent);
        (void)scope;
        return intent;
    }

    const MotionIntent fallback = motion_intent_.read();
    if (!navigation_manager_->active()) {
        effective_motion_intent_.write(fallback);
        last_effective_intent_estimator_sample_id_ = est.sample_id;
        (void)scope;
        return fallback;
    }

    const MotionIntent effective = navigation_manager_->mergeIntent(fallback, est, now);
    effective_motion_intent_.write(effective);
    last_effective_intent_estimator_sample_id_ = est.sample_id;
    (void)scope;
    return effective;
}

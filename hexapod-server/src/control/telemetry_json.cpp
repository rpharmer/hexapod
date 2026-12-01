#include "telemetry_json.hpp"
#include "body_imu_shadow.hpp"
#include "visualiser_telemetry.hpp"
#include "command_governor.hpp"
#include "practical_observation_contract.hpp"
#include "native_set_observation_json.hpp"
#include "probabilistic_observation_json.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace telemetry_json {
namespace {

constexpr std::array<const char*, kNumLegs> kLegOrder = {"LF", "LM", "LR", "RF", "RM", "RR"};
constexpr std::array<LegID, kNumLegs> kVisualiserLegOrder = {
    LegID::L1, LegID::L2, LegID::L3, LegID::R1, LegID::R2, LegID::R3};
constexpr double kMetersToMillimeters = 1000.0;

std::string formatNumber(const double value)
{
    std::ostringstream out;
    out << std::fixed << std::setprecision(6) << value;
    std::string text = out.str();
    const auto trailing = text.find_last_not_of('0');
    if (trailing != std::string::npos && text[trailing] == '.') {
        text.erase(trailing);
    } else if (trailing != std::string::npos) {
        text.erase(trailing + 1);
    }
    if (text.empty()) {
        return "0";
    }
    return text;
}

double averageBodyRadiusM(const HexapodGeometry& geometry)
{
    double sum = 0.0;
    for (const LegGeometry& leg : geometry.legGeometry) {
        sum += std::hypot(leg.bodyCoxaOffset.x, leg.bodyCoxaOffset.y);
    }
    return sum / static_cast<double>(kNumLegs);
}

const char* robotModeToString(const RobotMode mode)
{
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

const char* faultCodeToString(const FaultCode fault)
{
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

const char* visualiserKeyForLeg(const LegID leg_id)
{
    switch (leg_id) {
        case LegID::L1:
            return "LF";
        case LegID::L2:
            return "LM";
        case LegID::L3:
            return "LR";
        case LegID::R1:
            return "RF";
        case LegID::R2:
            return "RM";
        case LegID::R3:
            return "RR";
    }
    return "??";
}

template <typename VecLike>
void appendVec3Json(std::ostringstream& payload, const VecLike& vec) {
    payload << '[' << vec.x << ',' << vec.y << ',' << vec.z << ']';
}

template <typename LegStateArray>
void appendAnglesDegJson(std::ostringstream& payload, const LegStateArray& leg_states) {
    payload << '{';
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        const auto& leg_state = leg_states[static_cast<std::size_t>(kVisualiserLegOrder[leg])];
        payload << '\"' << kLegOrder[leg] << "\":[";
        payload << formatNumber(rad2deg(leg_state.joint_state[COXA].pos_rad)) << ',';
        payload << formatNumber(rad2deg(leg_state.joint_state[FEMUR].pos_rad)) << ',';
        payload << formatNumber(rad2deg(leg_state.joint_state[TIBIA].pos_rad));
        payload << ']';
    }
    payload << '}';
}

template <typename T, std::size_t N>
void appendScalarArrayJson(std::ostringstream& payload, const std::array<T, N>& values) {
    payload << '[';
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (index > 0) {
            payload << ',';
        }
        // Promote uint8_t/int8_t so ostream emits numbers, not raw characters.
        payload << +values[index];
    }
    payload << ']';
}

template <std::size_t N>
void appendBoolArrayJson(std::ostringstream& payload, const std::array<bool, N>& values) {
    payload << '[';
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (index > 0) {
            payload << ',';
        }
        payload << (values[index] ? "true" : "false");
    }
    payload << ']';
}

template <std::size_t N>
void appendVec3ArrayJson(std::ostringstream& payload, const std::array<Vec3, N>& values) {
    payload << '[';
    for (std::size_t index = 0; index < values.size(); ++index) {
        if (index > 0) {
            payload << ',';
        }
        appendVec3Json(payload, values[index]);
    }
    payload << ']';
}

void appendLocomotionDebugJson(std::ostringstream& payload,
                               const telemetry::LocomotionDebugSnapshot& debug) {
    payload << "\"locomotion_debug\":{"
            << "\"valid\":" << (debug.valid ? "true" : "false");
    payload << ",\"planned_stance\":";
    appendBoolArrayJson(payload, debug.planned_stance);
    payload << ",\"hold_stance\":";
    appendBoolArrayJson(payload, debug.hold_stance);
    payload << ",\"raw_contact\":";
    appendBoolArrayJson(payload, debug.raw_contact);
    payload << ",\"fused_load_bearing\":";
    appendBoolArrayJson(payload, debug.fused_load_bearing);
    payload << ",\"fusion_phase_active\":";
    appendBoolArrayJson(payload, debug.fusion_phase_active);
    payload << ",\"fused_support\":";
    appendBoolArrayJson(payload, debug.fused_support);
    payload << ",\"fused_contact_phase\":";
    appendScalarArrayJson(payload, debug.fused_contact_phase);
    payload << ",\"fused_contact_confidence\":";
    appendScalarArrayJson(payload, debug.fused_contact_confidence);
    payload << ",\"measured_foot_body_m\":";
    appendVec3ArrayJson(payload, debug.measured_foot_body_m);
    payload << ",\"measured_foot_world_m\":";
    appendVec3ArrayJson(payload, debug.measured_foot_world_m);
    payload << ",\"commanded_foot_body_m\":";
    appendVec3ArrayJson(payload, debug.commanded_foot_body_m);
    payload << ",\"commanded_foot_world_m\":";
    appendVec3ArrayJson(payload, debug.commanded_foot_world_m);
    payload << ",\"planned_leg_target_body_m\":";
    appendVec3ArrayJson(payload, debug.planned_leg_target_body_m);
    payload << ",\"pre_slew_fk_body_m\":";
    appendVec3ArrayJson(payload, debug.pre_slew_fk_body_m);
    payload << ",\"post_clamp_fk_body_m\":";
    appendVec3ArrayJson(payload, debug.post_clamp_fk_body_m);
    payload << ",\"post_clamp_fk_vel_body_mps\":";
    appendVec3ArrayJson(payload, debug.post_clamp_fk_vel_body_mps);
    payload << ",\"contact_anchor_world_m\":";
    appendVec3ArrayJson(payload, debug.contact_anchor_world_m);
    payload << ",\"contact_anchor_drift_m\":";
    appendScalarArrayJson(payload, debug.contact_anchor_drift_m);
    payload << ",\"contact_anchor_max_drift_m\":";
    appendScalarArrayJson(payload, debug.contact_anchor_max_drift_m);
    payload << ",\"commanded_tracking_error_m\":";
    appendScalarArrayJson(payload, debug.commanded_tracking_error_m);
    payload << ",\"post_clamp_distortion_m\":";
    appendScalarArrayJson(payload, debug.post_clamp_distortion_m);
    payload << ",\"post_clamp_distortion_mps\":";
    appendScalarArrayJson(payload, debug.post_clamp_distortion_mps);
    payload << ",\"contact_anchor_valid\":";
    appendBoolArrayJson(payload, debug.contact_anchor_valid);
    payload << ",\"min_measured_foot_world_z_m\":" << debug.min_measured_foot_world_z_m
            << ",\"min_commanded_foot_world_z_m\":" << debug.min_commanded_foot_world_z_m
            << ",\"max_commanded_tracking_error_m\":" << debug.max_commanded_tracking_error_m
            << ",\"max_post_clamp_distortion_m\":" << debug.max_post_clamp_distortion_m
            << ",\"max_post_clamp_distortion_mps\":" << debug.max_post_clamp_distortion_mps
            << '}';
}

void appendLegGeometryJson(std::ostringstream& payload, const HexapodGeometry& geometry) {
    payload << ",\"legs\":[";
    for (std::size_t index = 0; index < kVisualiserLegOrder.size(); ++index) {
        if (index > 0) {
            payload << ',';
        }
        const LegGeometry& leg = geometry.legGeometry[static_cast<std::size_t>(kVisualiserLegOrder[index])];
        payload << "{\"key\":\"" << visualiserKeyForLeg(leg.legID) << "\""
                << ",\"body_coxa_offset\":";
        appendVec3Json(payload, leg.bodyCoxaOffset);
        payload << ",\"mount_angle_deg\":" << rad2deg(leg.mountAngle)
                << ",\"coxa_mm\":" << leg.coxaLength.value * kMetersToMillimeters
                << ",\"femur_mm\":" << leg.femurLength.value * kMetersToMillimeters
                << ",\"tibia_mm\":" << leg.tibiaLength.value * kMetersToMillimeters
                << ",\"coxa_attach_deg\":" << rad2deg(leg.servo.coxaOffset)
                << ",\"femur_attach_deg\":" << rad2deg(leg.servo.femurOffset)
                << ",\"tibia_attach_deg\":" << rad2deg(leg.servo.tibiaOffset)
                << ",\"coxa_sign\":" << leg.servo.coxaSign
                << ",\"femur_sign\":" << leg.servo.femurSign
                << ",\"tibia_sign\":" << leg.servo.tibiaSign
                << "}";
    }
    payload << "]";
}

void appendGovernorJson(std::ostringstream& payload, const CommandGovernorState& g)
{
    payload << "\"governor\":{"
            << "\"requested_planar_speed_mps\":" << g.requested_planar_speed_mps << ','
            << "\"governed_planar_speed_mps\":" << g.governed_planar_speed_mps << ','
            << "\"severity\":" << g.severity << ','
            << "\"body_height_delta_m\":" << g.body_height_delta_m << ','
            << "\"command_scale\":" << g.command_scale << ','
            << "\"cadence_scale\":" << g.cadence_scale << ','
            << "\"support_margin_m\":" << g.support_margin_m << ','
            << "\"current_support_margin_m\":" << g.current_support_margin_m << ','
            << "\"current_support_count\":" << g.current_support_count << ','
            << "\"confirmed_support_count\":" << g.confirmed_support_count << ','
            << "\"uncertain_support_count\":" << g.uncertain_support_count << ','
            << "\"recovery_stage\":\"" << recoveryStageName(g.recovery_stage) << "\","
            << "\"recovery_release_ready\":" << (g.recovery_release_ready ? "true" : "false") << ','
            << "\"recovery_hold_active\":" << (g.recovery_hold_active ? "true" : "false") << ','
            << "\"freeze_phase\":" << (g.freeze_phase ? "true" : "false") << ','
            << "\"reasons\":\"0x" << std::hex << std::uppercase
            << static_cast<std::uint32_t>(g.reasons) << std::dec << "\"}";
}

void appendGovernorConfigJson(std::ostringstream& payload, const control_config::CommandGovernorConfig& cfg)
{
    payload << "\"governor_config\":{"
            << "\"low_speed_planar_cutoff_mps\":" << cfg.low_speed_planar_cutoff_mps << ','
            << "\"low_speed_yaw_cutoff_radps\":" << cfg.low_speed_yaw_cutoff_radps << ','
            << "\"startup_support_margin_m\":" << cfg.startup_support_margin_m << ','
            << "\"support_margin_soft_m\":" << cfg.support_margin_soft_m << ','
            << "\"support_margin_hard_m\":" << cfg.support_margin_hard_m << ','
            << "\"tilt_soft_rad\":" << cfg.tilt_soft_rad << ','
            << "\"tilt_hard_rad\":" << cfg.tilt_hard_rad << ','
            << "\"body_rate_soft_radps\":" << cfg.body_rate_soft_radps << ','
            << "\"body_rate_hard_radps\":" << cfg.body_rate_hard_radps << ','
            << "\"fusion_trust_soft\":" << cfg.fusion_trust_soft << ','
            << "\"fusion_trust_hard\":" << cfg.fusion_trust_hard << ','
            << "\"contact_mismatch_soft\":" << cfg.contact_mismatch_soft << ','
            << "\"contact_mismatch_hard\":" << cfg.contact_mismatch_hard << ','
            << "\"command_accel_soft_mps2\":" << cfg.command_accel_soft_mps2 << ','
            << "\"command_accel_hard_mps2\":" << cfg.command_accel_hard_mps2 << ','
            << "\"low_speed_min_scale\":" << cfg.low_speed_min_scale << ','
            << "\"active_min_scale\":" << cfg.active_min_scale << ','
            << "\"low_speed_cadence_min_scale\":" << cfg.low_speed_cadence_min_scale << ','
            << "\"active_cadence_min_scale\":" << cfg.active_cadence_min_scale << ','
            << "\"body_height_squat_max_m\":" << cfg.body_height_squat_max_m << ','
            << "\"body_height_squat_severity_threshold\":" << cfg.body_height_squat_severity_threshold << ','
            << "\"swing_floor_boost_m\":" << cfg.swing_floor_boost_m << ','
            << "\"body_height_delta_slew_mps\":" << cfg.body_height_delta_slew_mps << ','
            << "\"ramp_out_health_entry\":" << cfg.ramp_out_health_entry << ','
            << "\"ramp_out_health_abort\":" << cfg.ramp_out_health_abort << ','
            << "\"ramp_out_health_filter_tau_s\":" << cfg.ramp_out_health_filter_tau_s << ','
            << "\"ramp_out_min_dwell_s\":" << cfg.ramp_out_min_dwell_s << ','
            << "\"ramp_out_abort_persist_s\":" << cfg.ramp_out_abort_persist_s
            << '}';
}

void appendLocomotionFeasibilityJson(std::ostringstream& payload, const LocomotionFeasibility& f)
{
    payload << "\"locomotion_feasibility\":{"
            << "\"valid\":" << (f.valid ? "true" : "false") << ','
            << "\"enabled\":" << (f.enabled ? "true" : "false") << ','
            << "\"control_margin_source\":\"" << controlMarginSourceName(f.control_margin_source) << "\","
            << "\"nominal_margin_m\":" << f.nominal_margin_m << ','
            << "\"actual_margin_m\":" << f.actual_margin_m << ','
            << "\"control_margin_m\":" << f.control_margin_m << ','
            << "\"support_count\":" << f.support.support_count << ','
            << "\"confirmed_support_count\":" << f.support.confirmed_support_count << ','
            << "\"uncertain_support_count\":" << f.support.uncertain_support_count << ','
            << "\"body_tilt_rad\":" << f.body_tilt_rad << ','
            << "\"body_rate_radps\":" << f.body_rate_radps << ','
            << "\"high_demand\":" << (f.high_demand ? "true" : "false") << ','
            << "\"dynamic_risk\":" << (f.dynamic_risk ? "true" : "false") << ','
            << "\"sparse_support\":" << (f.sparse_support ? "true" : "false") << ','
            << "\"deadlocked\":" << (f.deadlocked ? "true" : "false") << ','
            << "\"recovery_recommended\":" << (f.recovery_recommended ? "true" : "false");
    payload << ",\"safe_to_lift\":";
    appendBoolArrayJson(payload, f.safe_to_lift);
    payload << ",\"lift_clearance_m\":";
    appendScalarArrayJson(payload, f.lift_clearance_m);
    payload << ",\"contact_mode\":[";
    for (std::size_t leg = 0; leg < f.contact.size(); ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        payload << '\"' << legContactModeName(f.contact[leg].mode) << '\"';
    }
    payload << "],\"contact_use_stance_kinematics\":[";
    for (std::size_t leg = 0; leg < f.contact.size(); ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        payload << (f.contact[leg].use_stance_kinematics ? "true" : "false");
    }
    payload << "],\"height_policy\":{"
            << "\"valid\":" << (f.height.valid ? "true" : "false") << ','
            << "\"enabled\":" << (f.height.enabled ? "true" : "false") << ','
            << "\"commanded_body_height_m\":" << f.height.commanded_body_height_m << ','
            << "\"measured_body_height_m\":" << f.height.measured_body_height_m << ','
            << "\"governor_delta_m\":" << f.height.governor_delta_m << ','
            << "\"compliance_sag_m\":" << f.height.compliance_sag_m << ','
            << "\"tilt_squat_request_m\":" << f.height.tilt_squat_request_m << ','
            << "\"swing_clearance_request_m\":" << f.height.swing_clearance_request_m << ','
            << "\"terrain_stance_request_m\":" << f.height.terrain_stance_request_m << ','
            << "\"policy_body_height_m\":" << f.height.policy_body_height_m
            << "}}";
}

const char* jointStateSourceName(const JointStateSource source)
{
    switch (source) {
        case JointStateSource::CommandEcho:
            return "command_echo";
        case JointStateSource::ObserverEstimate:
            return "observer_estimate";
        case JointStateSource::Measured:
            return "measured";
        case JointStateSource::Simulated:
            return "simulated";
        case JointStateSource::None:
        default:
            return "none";
    }
}

void appendJointQualityJson(std::ostringstream& payload,
                            const std::array<JointStateQuality, kNumLegs>& quality)
{
    payload << "\"joint_state_quality\":[";
    for (std::size_t leg = 0; leg < quality.size(); ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        const JointStateQuality& q = quality[leg];
        payload << "{\"source\":\"" << jointStateSourceName(q.source) << "\","
                << "\"position_valid\":" << (q.position_valid ? "true" : "false") << ','
                << "\"velocity_valid\":" << (q.velocity_valid ? "true" : "false") << ','
                << "\"age_us\":" << q.age_us << ','
                << "\"confidence\":" << q.confidence
                << '}';
    }
    payload << ']';
}

void appendEpochJson(std::ostringstream& payload, const telemetry::ControlStepTelemetry::EpochTelemetry& epoch)
{
    payload << "\"epoch\":{"
            << "\"control_seq_id\":" << epoch.control_seq_id << ','
            << "\"raw_seq_id\":" << epoch.raw_seq_id << ','
            << "\"est_seq_id\":" << epoch.est_seq_id << ','
            << "\"intent_seq_id\":" << epoch.intent_seq_id << ','
            << "\"raw_timestamp_us\":" << epoch.raw_timestamp_us << ','
            << "\"est_timestamp_us\":" << epoch.est_timestamp_us << ','
            << "\"intent_timestamp_us\":" << epoch.intent_timestamp_us << ','
            << "\"terrain_timestamp_us\":" << epoch.terrain_timestamp_us << ','
            << "\"raw_age_us\":" << epoch.raw_age_us << ','
            << "\"est_age_us\":" << epoch.est_age_us << ','
            << "\"intent_age_us\":" << epoch.intent_age_us << ','
            << "\"terrain_age_us\":" << epoch.terrain_age_us << ','
            << "\"raw_valid\":" << (epoch.raw_valid ? "true" : "false") << ','
            << "\"est_valid\":" << (epoch.est_valid ? "true" : "false") << ','
            << "\"intent_valid\":" << (epoch.intent_valid ? "true" : "false") << ','
            << "\"terrain_valid\":" << (epoch.terrain_valid ? "true" : "false")
            << '}';
}

void appendFusionJson(std::ostringstream& payload, const telemetry::FusionTelemetrySnapshot& fusion) {
    payload << "\"fusion\":{"
            << "\"has_data\":" << (fusion.has_data ? "true" : "false") << ","
            << "\"model_trust\":" << fusion.diagnostics.model_trust << ","
            << "\"resync_requested\":" << (fusion.diagnostics.resync_requested ? "true" : "false") << ","
            << "\"hard_reset_requested\":" << (fusion.diagnostics.hard_reset_requested ? "true" : "false") << ","
            << "\"predictive_mode\":" << (fusion.diagnostics.predictive_mode ? "true" : "false") << ","
            << "\"residuals\":{"
            << "\"body_position_error_m\":";
    appendVec3Json(payload, fusion.diagnostics.residuals.body_position_error_m);
    payload << ",\"body_velocity_error_mps\":";
    appendVec3Json(payload, fusion.diagnostics.residuals.body_velocity_error_mps);
    payload << ",\"body_orientation_error_rad\":";
    appendVec3Json(payload, fusion.diagnostics.residuals.body_orientation_error_rad);
    payload << ",\"foot_contact_error\":[";
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        payload << fusion.diagnostics.residuals.foot_contact_error[static_cast<std::size_t>(leg)];
    }
    payload << "],"
            << "\"max_body_position_error_m\":" << fusion.diagnostics.residuals.max_body_position_error_m << ","
            << "\"max_body_orientation_error_rad\":"
            << fusion.diagnostics.residuals.max_body_orientation_error_rad << ","
            << "\"contact_mismatch_ratio\":" << fusion.diagnostics.residuals.contact_mismatch_ratio << ","
            << "\"terrain_residual_m\":" << fusion.diagnostics.residuals.terrain_residual_m
            << "},\"feet\":[";
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        const FootContactFusion& foot = fusion.foot_contact_fusion[static_cast<std::size_t>(leg)];
        payload << "{\"phase\":" << static_cast<int>(foot.phase)
                << ",\"confidence\":" << foot.confidence
                << ",\"touchdown_window_start_us\":" << foot.touchdown_window_start_us.value
                << ",\"touchdown_window_end_us\":" << foot.touchdown_window_end_us.value
                << ",\"last_transition_us\":" << foot.last_transition_us.value
                << "}";
    }
    payload << "],\"correction\":{"
            << "\"has_data\":" << (fusion.correction.has_data ? "true" : "false") << ","
            << "\"mode\":" << static_cast<int>(fusion.correction.mode) << ","
            << "\"sample_id\":" << fusion.correction.sample_id << ","
            << "\"timestamp_us\":" << fusion.correction.timestamp_us.value << ","
            << "\"correction_strength\":" << fusion.correction.correction_strength << ","
            << "\"residuals\":{"
            << "\"body_position_error_m\":";
    appendVec3Json(payload, fusion.correction.residuals.body_position_error_m);
    payload << ",\"body_velocity_error_mps\":";
    appendVec3Json(payload, fusion.correction.residuals.body_velocity_error_mps);
    payload << ",\"body_orientation_error_rad\":";
    appendVec3Json(payload, fusion.correction.residuals.body_orientation_error_rad);
    payload << ",\"foot_contact_error\":[";
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg > 0) {
            payload << ',';
        }
        payload << fusion.correction.residuals.foot_contact_error[static_cast<std::size_t>(leg)];
    }
    payload << "],"
            << "\"max_body_position_error_m\":"
            << fusion.correction.residuals.max_body_position_error_m << ","
            << "\"max_body_orientation_error_rad\":"
            << fusion.correction.residuals.max_body_orientation_error_rad << ","
            << "\"contact_mismatch_ratio\":" << fusion.correction.residuals.contact_mismatch_ratio << ","
            << "\"terrain_residual_m\":" << fusion.correction.residuals.terrain_residual_m
            << "}}";
    payload << '}';
}

void appendProcessResourceJson(std::ostringstream& payload,
                              const resource_monitoring::ProcessResourceSnapshot& snapshot) {
    payload << "{\"cpu_percent\":" << snapshot.cpu_percent
            << ",\"cpu_window_us\":" << snapshot.cpu_window_us
            << ",\"rss_bytes\":" << snapshot.rss_bytes
            << ",\"vms_bytes\":" << snapshot.vms_bytes
            << '}';
}

template <std::size_t MaxSections>
void appendResourceSectionSummaryJson(std::ostringstream& payload,
                                      const resource_monitoring::ResourceSectionSummary<MaxSections>& summary) {
    payload << '[';
    const std::size_t count = std::min(summary.count, summary.sections.size());
    for (std::size_t index = 0; index < count; ++index) {
        if (index > 0) {
            payload << ',';
        }
        const resource_monitoring::ResourceSectionSnapshot& section = summary.sections[index];
        payload << "{\"label\":\"" << (section.label != nullptr ? section.label : "<unnamed>") << "\""
                << ",\"total_self_ns\":" << section.total_self_ns
                << ",\"window_self_ns\":" << section.window_self_ns
                << ",\"max_self_ns\":" << section.max_self_ns
                << ",\"call_count\":" << section.call_count
                << '}';
    }
    payload << ']';
}

} // namespace

std::string serializeGeometryPacket(const HexapodGeometry& geometry)
{
    const visualiser_telemetry::VisualiserGeometry visualiser_geometry =
        visualiser_telemetry::geometryToVisualiserUnits(geometry);

    std::ostringstream stream;
    stream << '{'
           << "\"schema_version\":" << kSchemaVersion << ','
           << "\"type\":\"geometry\","
           << "\"geometry\":{"
           << "\"coxa\":" << visualiser_geometry.coxa_mm << ','
           << "\"femur\":" << visualiser_geometry.femur_mm << ','
           << "\"tibia\":" << visualiser_geometry.tibia_mm << ','
           << "\"body_radius\":" << visualiser_geometry.body_radius_mm;
    appendLegGeometryJson(stream, geometry);
    stream << "}}";
    return stream.str();
}

std::string serializeVisualiserJointsPacket(const HexapodGeometry& geometry,
                                            const JointTargets& joints,
                                            const uint64_t timestamp_ms)
{
    std::ostringstream out;
    out << '{';
    out << "\"type\":\"joints\",";
    out << "\"schema_version\":" << kSchemaVersion << ',';
    out << "\"timestamp_ms\":" << timestamp_ms << ',';

    out << "\"geometry\":{";
    out << "\"coxa\":" << formatNumber(geometry.legGeometry[0].coxaLength.value * kMetersToMillimeters) << ',';
    out << "\"femur\":" << formatNumber(geometry.legGeometry[0].femurLength.value * kMetersToMillimeters)
        << ',';
    out << "\"tibia\":" << formatNumber(geometry.legGeometry[0].tibiaLength.value * kMetersToMillimeters)
        << ',';
    out << "\"body_radius\":" << formatNumber(averageBodyRadiusM(geometry) * kMetersToMillimeters);
    appendLegGeometryJson(out, geometry);
    out << "},";

    out << "\"angles_deg\":";
    appendAnglesDegJson(out, joints.leg_states);

    out << '}';
    return out.str();
}

std::string serializeControlStepPacket(const telemetry::ControlStepTelemetry& telemetry)
{
    std::ostringstream payload;
    payload << "{\"type\":\"joints\",\"schema_version\":" << kSchemaVersion << ','
            << "\"timestamp_ms\":" << (telemetry.timestamp_us.value / 1000ULL) << ','
            << "\"loop_counter\":" << telemetry.status.loop_counter << ','
            << "\"mode\":" << static_cast<int>(telemetry.status.active_mode) << ','
            << "\"active_mode\":\"" << robotModeToString(telemetry.status.active_mode) << "\","
            << "\"active_fault\":\"" << faultCodeToString(telemetry.status.active_fault) << "\","
            << "\"bus_ok\":" << (telemetry.status.bus_ok ? "true" : "false") << ','
            << "\"estimator_valid\":" << (telemetry.status.estimator_valid ? "true" : "false") << ','
            << "\"voltage\":" << telemetry.estimated_state.voltage << ','
            << "\"current\":" << telemetry.estimated_state.current << ','
            << "\"angles_deg\":";
    appendAnglesDegJson(payload, telemetry.joint_targets.leg_states);
    payload << ",\"commanded_angles_deg\":";
    appendAnglesDegJson(payload, telemetry.joint_targets.leg_states);
    payload << ",\"measured_angles_deg\":";
    appendAnglesDegJson(payload, telemetry.estimated_state.leg_states);
    if(telemetry.estimated_state.has_imu){
        const auto& imu=telemetry.estimated_state.imu;
        const bool interval=imu.valid&&std::isfinite(imu.integration_interval_s)&&imu.integration_interval_s>0;
        payload<<",\"imu_sampling\":{\"acceleration_operator\":\""<<imuAccelerationOperatorName(imu.acceleration_operator)
            <<"\",\"integration_interval_s\":"<<(interval?imu.integration_interval_s:0)
            <<",\"interval_duration_valid\":"<<(interval?"true":"false")
            <<",\"valid\":"<<(imu.valid?"true":"false")<<",\"acquisition_clock_qualified\":false}";
    }
    payload << ",\"raw_contacts\":[";
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg != 0) {
            payload << ",";
        }
        payload << (telemetry.estimated_state.foot_contacts[static_cast<std::size_t>(leg)] ? "true" : "false");
    }
    payload << "]";
    if (telemetry.estimated_state.has_body_twist_state) {
        payload << ",\"body_position\":";
        appendVec3Json(payload, telemetry.estimated_state.body_twist_state.body_trans_m);
        payload << ",\"body_velocity_mps\":";
        appendVec3Json(payload, telemetry.estimated_state.body_twist_state.body_trans_mps);
        payload<<",\"body_angular_velocity_radps\":";
        appendVec3Json(payload,telemetry.estimated_state.body_twist_state.twist_vel_radps);
        payload<<",\"angular_velocity_frame\":\"body_forward_left_up\"";
        payload << ",\"body_orientation_rad\":";
        appendVec3Json(payload, telemetry.estimated_state.body_twist_state.twist_pos_rad);
        payload << ",\"body_yaw_rad\":" << telemetry.estimated_state.body_twist_state.twist_pos_rad.z;
    }
    payload << ',';
    appendLocomotionDebugJson(payload, telemetry.locomotion_debug);
    payload << ',';
    appendJointQualityJson(payload, telemetry.estimated_state.joint_state_quality);
    if (telemetry.navigation.has_value()) {
        const NavigationMonitorSnapshot& nav = telemetry.navigation.value();
        payload << ",\"nav\":{"
                << "\"lifecycle\":" << static_cast<int>(nav.lifecycle) << ','
                << "\"planner_status\":" << static_cast<int>(nav.planner_status) << ','
                << "\"block_reason\":" << static_cast<int>(nav.block_reason) << ','
                << "\"map_fresh\":" << (nav.map_fresh ? "true" : "false") << ','
                << "\"replan_count\":" << nav.replan_count << ','
                << "\"active_segment_waypoint_count\":" << nav.active_segment_waypoint_count << ','
                << "\"active_segment_length_m\":" << nav.active_segment_length_m << ','
                << "\"nearest_obstacle_distance_m\":" << nav.nearest_obstacle_distance_m << ','
                << "\"active_waypoint_index\":" << nav.bridge.active_waypoint_index << ','
                << "\"distance_to_active_waypoint_m\":" << nav.bridge.distance_to_active_waypoint_m << ','
                << "\"has_goal\":" << (nav.has_goal ? "true" : "false");
        if (nav.has_goal) {
            payload << ",\"goal\":{\"x_m\":" << nav.goal.x_m
                    << ",\"y_m\":" << nav.goal.y_m
                    << ",\"yaw_rad\":" << nav.goal.yaw_rad << '}';
        }
        payload << ",\"active_segment\":[";
        constexpr std::size_t kMaxSegmentPoses = 64;
        const std::size_t count = std::min(nav.active_segment.size(), kMaxSegmentPoses);
        for (std::size_t i = 0; i < count; ++i) {
            if (i > 0) {
                payload << ',';
            }
            const NavPose2d& pose = nav.active_segment[i];
            payload << "{\"x_m\":" << pose.x_m << ",\"y_m\":" << pose.y_m
                    << ",\"yaw_rad\":" << pose.yaw_rad << '}';
        }
        payload << "]}";
    }
    if (telemetry.local_map.has_value()) {
        const LocalMapSnapshot& map = telemetry.local_map.value();
        const LocalOccupancyGrid& grid = !map.inflated.empty() ? map.inflated : map.raw;
        payload << ",\"local_map\":{"
                << "\"fresh\":" << (map.fresh ? "true" : "false") << ','
                << "\"has_observations\":" << (map.has_observations ? "true" : "false") << ','
                << "\"nearest_obstacle_distance_m\":" << map.nearest_obstacle_distance_m << ','
                << "\"width_cells\":" << grid.width_cells << ','
                << "\"height_cells\":" << grid.height_cells << ','
                << "\"resolution_m\":" << grid.resolution_m << ','
                << "\"center_pose\":{\"x_m\":" << grid.center_pose.x_m
                << ",\"y_m\":" << grid.center_pose.y_m
                << ",\"yaw_rad\":" << grid.center_pose.yaw_rad << '}'
                << ",\"cells\":[";
        // Downsample by 2 for UDP size while preserving occupancy intent.
        const int step = (grid.width_cells > 24 || grid.height_cells > 24) ? 2 : 1;
        bool first = true;
        for (int y = 0; y < grid.height_cells; y += step) {
            for (int x = 0; x < grid.width_cells; x += step) {
                if (!first) {
                    payload << ',';
                }
                first = false;
                int state = static_cast<int>(LocalMapCellState::Unknown);
                for (int dy = 0; dy < step && (y + dy) < grid.height_cells; ++dy) {
                    for (int dx = 0; dx < step && (x + dx) < grid.width_cells; ++dx) {
                        const auto cell = grid.stateAtCell(x + dx, y + dy);
                        if (cell == LocalMapCellState::Occupied) {
                            state = static_cast<int>(LocalMapCellState::Occupied);
                        } else if (state != static_cast<int>(LocalMapCellState::Occupied) &&
                                   cell == LocalMapCellState::Free) {
                            state = static_cast<int>(LocalMapCellState::Free);
                        }
                    }
                }
                payload << state;
            }
        }
        payload << "],\"cell_step\":" << step << '}';
    }
    if (telemetry.command_authority.has_data) {
        const char* level = "idle";
        if (telemetry.command_authority.level == 1) {
            level = "nav";
        } else if (telemetry.command_authority.level == 2) {
            level = "scenario";
        }
        payload << ",\"command\":{"
                << "\"authority\":\"" << level << "\","
                << "\"nav_active\":" << (telemetry.command_authority.nav_active ? "true" : "false");
        if (!telemetry.command_authority.scenario_name.empty()) {
            payload << ",\"scenario\":\"" << telemetry.command_authority.scenario_name << "\"";
        }
        payload << "}";
    }
    if (telemetry.process_resources.has_value()) {
        payload << ",\"process_resource\":";
        appendProcessResourceJson(payload, telemetry.process_resources.value());
    }
    telemetry::FusionTelemetrySnapshot fusion = telemetry.fusion;
    if (!fusion.has_data && telemetry.estimated_state.has_fusion_diagnostics) {
        fusion.has_data = true;
        fusion.diagnostics = telemetry.estimated_state.fusion;
        fusion.foot_contact_fusion = telemetry.estimated_state.foot_contact_fusion;
    }
    payload << ',';
    appendFusionJson(payload, fusion);
    payload << ',';
    appendGovernorJson(payload, telemetry.governor);
    if (telemetry.physics_peak_servo_torque_utilization.has_value()) {
        payload << ",\"physics_sim\":{\"peak_servo_torque_utilization\":"
                << *telemetry.physics_peak_servo_torque_utilization << '}';
    }
    if (telemetry.estimated_state.sonar_height_aid.enabled)
        payload << ",\"sonar_height_aid\":" << server_sonar::heightAidJson(telemetry.estimated_state.sonar_height_aid);
    if(telemetry.estimated_state.flow_velocity_aid.enabled)
        payload<<",\"flow_velocity_aid\":"<<server_flow::velocityAidJson(telemetry.estimated_state.flow_velocity_aid);
    if (telemetry.estimated_state.native_set_control.enabled) {
        const auto& d=telemetry.estimated_state.native_set_control;
        payload << ",\"native_set_control_experiment\":{\"simulation_only\":true,\"control_qualified\":false"
                << ",\"applied\":" << (d.applied?"true":"false") << ",\"reason\":\"" << d.reason << '\"'
                << ",\"consistent_samples\":" << d.consistent_samples << ",\"evaluated_us\":" << d.evaluated_us
                << ",\"mapped_at_us\":" << d.mapped_at_us << ",\"expires_at_us\":" << d.expires_at_us
                << ",\"flow_sequence\":" << d.flow_sequence
                << ",\"planar_predicted\":" << (d.planar_predicted?"true":"false")
                << ",\"planar_measurement_analysis_us\":" << d.planar_measurement_analysis_us << '}';
    }
    if(telemetry.relative_navigation_shadow)
        payload<<",\"relative_navigation_shadow\":"<<server_shadow::sessionHealthJson(*telemetry.relative_navigation_shadow);
    if(telemetry.native_set_observation){
        const auto& observation=*telemetry.native_set_observation;
        // The source validates in its registered clock domain. Do not replace
        // its acquisition/analysis time with control-loop or viewer uptime.
        if(const auto fragment=hexapod::native_set_observation::serialize(observation,observation.sampled_us))
            payload<<",\"native_set_observation\":"<<*fragment;
    }
    if(telemetry.estimated_state.probabilistic_control.enabled){
        const auto& d=telemetry.estimated_state.probabilistic_control;
        payload<<",\"probabilistic_control_experiment\":{\"simulation_only\":true,\"hardware_qualified\":false"
            <<",\"physical_control_authority\":false,\"policy\":\""<<d.policy<<'\"'
            <<",\"component_evidence\":\""<<d.component_evidence<<'\"'
            <<",\"completed_delayed_state\":"<<(d.completed_delayed_state?"true":"false")
            <<",\"software_qualified\":false,\"soak_deferred\":true,\"joint_package_admission\":false"
            <<",\"applied\":"<<(d.applied?"true":"false")<<",\"reason\":\""<<d.reason<<'\"'
            <<",\"height\":"<<(d.height?"true":"false")<<",\"velocity\":"<<(d.velocity?"true":"false")
            <<",\"tilt\":"<<(d.tilt?"true":"false")<<",\"epoch\":"<<d.epoch<<",\"estimate_us\":"<<d.estimate_us
            <<",\"mapped_at_us\":"<<d.mapped_at_us<<",\"expires_at_us\":"<<d.expires_at_us
            <<",\"consistent_samples\":"<<d.consistent_samples;
        if(d.native_timing_policy)
            payload<<",\"timing_policy\":\""<<d.native_timing_policy<<'\"'
                <<",\"native_simulation_bundle\":"<<(d.native_simulation_bundle?"true":"false");
        payload<<'}';
    }
    if(telemetry.probabilistic_observation)
        payload<<",\"probabilistic_observation\":"<<probabilistic_observation::serialize(*telemetry.probabilistic_observation,telemetry.timestamp_us.value);
    if(telemetry.practical_local_observation){
        const auto& observation=*telemetry.practical_local_observation;
        const auto previous_precision=payload.precision();
        if(observation.block_regions)payload<<std::setprecision(17);
        bool finite=std::isfinite(observation.height_m)&&std::isfinite(observation.variance_m2)&&observation.variance_m2>=0;
        const bool heading=observation.local_heading_exposure;
        const bool joint=observation.joint_ci||heading;
        const auto& velocity=heading?observation.body_heading_velocity_mps:observation.world_velocity_mps;
        bool envelope=true;
        bool fresh=observation.age_us<=50000;
        if(joint){
            const auto& c=observation.joint_covariance;
            for(double value:c)finite=finite&&std::isfinite(value);
            for(double value:velocity)finite=finite&&std::isfinite(value);
            finite=finite&&std::abs(c[1]-c[3])<1e-12&&std::abs(c[2]-c[6])<1e-12&&std::abs(c[5]-c[7])<1e-12
                &&c[0]>0&&c[0]*c[4]-c[1]*c[3]>0
                &&c[0]*(c[4]*c[8]-c[5]*c[7])-c[1]*(c[3]*c[8]-c[5]*c[6])+c[2]*(c[3]*c[7]-c[4]*c[6])>0
                &&std::abs(observation.variance_m2-c[0])<=1e-12;
        }
        if(heading){
            const hexapod::practical_observation::HeadingTiming timing{
                observation.estimate_time_us,observation.oldest_fast_time_us,observation.oldest_range_time_us,
                observation.age_us,observation.range_age_us,observation.sequence,observation.epoch,observation.exposure_us};
            finite=finite&&!observation.joint_ci&&hexapod::practical_observation::consistent(timing);
            fresh=hexapod::practical_observation::fresh(timing);
            envelope=observation.height_m>=.05&&observation.height_m<=.35&&std::hypot(velocity[0],velocity[1])<=.25&&
                observation.joint_covariance[0]<=.02*.02&&observation.joint_covariance[4]<=.06*.06&&observation.joint_covariance[8]<=.06*.06;
        }
        bool block_valid=true;
        if(observation.block_regions){
            const hexapod::practical_observation::HeadingTiming timing{
                observation.estimate_time_us,observation.oldest_fast_time_us,observation.oldest_range_time_us,
                observation.age_us,observation.range_age_us,observation.sequence,observation.epoch,observation.exposure_us};
            block_valid=heading&&!observation.joint_ci&&
                hexapod::practical_observation::validBlockRegions(*observation.block_regions,timing,observation.joint_covariance);
        }
        std::string reason=finite?observation.reason:std::string("invalid_observation");
        if(finite&&!envelope)reason="uncertainty_or_motion_envelope";
        if(finite&&!fresh)reason="stale_observation";
        if(!block_valid)reason="invalid_block_scope";
        if(reason.empty()||reason.size()>32)reason="unavailable";
        for(char c:reason)if(!((c>='a'&&c<='z')||c=='_')){reason="unavailable";break;}
        payload<<",\"practical_local_observation\":{\"role\":\"observed\",\"active\":false"
            <<",\"control_qualified\":false,\"confidence_qualified\":false,\"uncertainty_qualified\":false"
            <<",\"uncertainty_scope\":\""<<(heading?"local_heading_exposure_bound":observation.joint_ci?"local_joint_exposure_ci":"scalar_height_at_assumed_5mm")<<"\""
            <<",\"available\":"<<((finite&&envelope&&fresh&&block_valid&&observation.available)?"true":"false")
            <<",\"height_m\":"<<(finite?observation.height_m:0)
            <<",\"variance_m2\":"<<(finite?observation.variance_m2:0)
            <<",\"age_us\":"<<observation.age_us
            <<",\"sequence\":"<<observation.sequence
            <<",\"epoch\":"<<observation.epoch
            <<",\"reason\":\""<<reason<<"\"";
        if(joint){
            payload<<",\"height_frame\":\"ground_clearance\",\"velocity_frame\":\""
                <<(heading?"gravity_aligned_body_heading_at_exposure_midpoint":"world_xy")<<"\""
                <<",\"exposure_us\":"<<observation.exposure_us
                <<(heading?",\"body_heading_velocity_mps\":[":",\"world_velocity_mps\":[")<<(finite?velocity[0]:0)<<','<<(finite?velocity[1]:0)<<']'
                <<",\"joint_covariance\":[";
            for(size_t i=0;i<9;++i){if(i)payload<<',';payload<<(finite?observation.joint_covariance[i]:0);}
            payload<<']';
            if(heading)payload<<",\"estimate_time_us\":"<<observation.estimate_time_us
                <<",\"oldest_fast_time_us\":"<<observation.oldest_fast_time_us
                <<",\"oldest_range_time_us\":"<<observation.oldest_range_time_us
                <<",\"range_age_us\":"<<observation.range_age_us;
        }
        if(observation.block_regions){
            // Invalid metadata is a present, explicitly invalid object; never
            // omit it and let a receiver reinterpret this as a legacy region.
            payload<<",\"calibrated_region\":{\"valid\":"<<(block_valid?"true":"false");
            if(block_valid){const auto& b=*observation.block_regions;
                payload<<",\"version\":"<<b.version<<",\"method\":\"block_maximum_v1\""
                    <<",\"provenance\":\"declared_synthetic_contract\",\"coverage_scope\":\"independent_uniform_query_400_6000_ms\""
                    <<",\"native_qualified\":false,\"control_authority\":false"
                    <<",\"model_signature\":"<<b.model_signature<<",\"samples\":"<<b.samples<<",\"rank\":"<<b.rank
                    <<",\"groups\":"<<b.groups<<",\"episode_start_us\":"<<b.episode_start_us
                    <<",\"queue_us\":"<<b.queue_us<<",\"compute_us\":"<<b.compute_us<<",\"thresholds\":[";
                for(size_t i=0;i<3;++i){if(i)payload<<',';payload<<b.thresholds[i];}
                payload<<"],\"half_width\":[";
                for(size_t i=0;i<6;++i){if(i)payload<<',';payload<<b.half_width[i];}payload<<']';
            }
            payload<<'}';
        }
        payload<<'}';
        payload.precision(previous_precision);
    }
    if(telemetry.body_imu)payload<<",\"body_imu_observation\":"<<hexapod_bridge::body_imu::json(*telemetry.body_imu);
    if(telemetry.estimated_state.body_imu_shadow.enabled)
        payload<<",\"body_imu_shadow\":"<<server_imu::bodyShadowJson(telemetry.estimated_state.body_imu_shadow);
    payload<<",\"estimation_evidence\":"<<server_flow::estimationEvidenceJson(telemetry.estimated_state.estimation_evidence);
    if (telemetry.sonar_observation)
        payload << ",\"sonar_observation\":" << hexapod_bridge::sonar::json(*telemetry.sonar_observation);
    if (telemetry.optical_flow)
        payload << ",\"optical_flow_observation\":" << hexapod_bridge::flow::json(*telemetry.optical_flow);
    payload << ',';
    appendGovernorConfigJson(payload, telemetry.governor_config);
    payload << ',';
    appendLocomotionFeasibilityJson(payload, telemetry.locomotion_feasibility);
    payload << ',';
    appendEpochJson(payload, telemetry.epoch);
    if (telemetry.resource_sections.has_value()) {
        payload << ",\"resource_sections\":";
        appendResourceSectionSummaryJson(payload, telemetry.resource_sections.value());
    }
    payload << '}';
    return payload.str();
}

} // namespace telemetry_json

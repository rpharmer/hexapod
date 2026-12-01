#include "command_governor.hpp"
#include "telemetry_json.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

bool expect(const bool condition, const std::string& message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        return false;
    }
    return true;
}

bool containsInOrder(const std::string& text,
                     const std::string& first,
                     const std::string& second,
                     const std::string& third,
                     const std::string& fourth,
                     const std::string& fifth,
                     const std::string& sixth)
{
    const std::size_t i0 = text.find(first);
    const std::size_t i1 = text.find(second);
    const std::size_t i2 = text.find(third);
    const std::size_t i3 = text.find(fourth);
    const std::size_t i4 = text.find(fifth);
    const std::size_t i5 = text.find(sixth);
    return i0 != std::string::npos && i1 != std::string::npos && i2 != std::string::npos &&
           i3 != std::string::npos && i4 != std::string::npos && i5 != std::string::npos &&
           i0 < i1 && i1 < i2 && i2 < i3 && i3 < i4 && i4 < i5;
}

bool test_exact_keys_and_schema_version()
{
    HexapodGeometry geometry = geometry_config::buildDefaultHexapodGeometry();
    JointTargets joints{};

    const std::string payload = telemetry_json::serializeVisualiserJointsPacket(geometry, joints, 12345);

    return expect(payload.find("\"type\":\"joints\"") != std::string::npos,
                  "payload should include joints type key") &&
           expect(payload.find("\"schema_version\":1") != std::string::npos,
                  "payload should include fixed schema version") &&
           expect(payload.find("\"timestamp_ms\":12345") != std::string::npos,
                  "payload should include timestamp_ms key") &&
           expect(payload.find("\"geometry\":{") != std::string::npos,
                  "payload should include geometry key") &&
           expect(payload.find("\"angles_deg\":{") != std::string::npos,
                  "payload should include angles_deg key");
}

bool test_geometry_packet_includes_leg_metadata()
{
    HexapodGeometry geometry = geometry_config::buildDefaultHexapodGeometry();
    const std::string payload = telemetry_json::serializeGeometryPacket(geometry);

    return expect(payload.find("\"type\":\"geometry\"") != std::string::npos,
                  "geometry packet should include geometry type") &&
           expect(payload.find("\"legs\":[") != std::string::npos,
                  "geometry packet should include per-leg metadata") &&
           expect(payload.find("\"key\":\"LF\"") != std::string::npos,
                  "geometry packet should include canonical leg keys");
}

bool test_leg_order_is_stable_and_canonical()
{
    HexapodGeometry geometry = geometry_config::buildDefaultHexapodGeometry();
    JointTargets joints{};

    const std::string payload = telemetry_json::serializeVisualiserJointsPacket(geometry, joints, 100);

    return expect(containsInOrder(payload,
                                  "\"LF\":[",
                                  "\"LM\":[",
                                  "\"LR\":[",
                                  "\"RF\":[",
                                  "\"RM\":[",
                                  "\"RR\":["),
                  "angles leg key order should be LF, LM, LR, RF, RM, RR");
}

bool test_geometry_unit_conversion_meters_to_mm()
{
    HexapodGeometry geometry = geometry_config::buildDefaultHexapodGeometry();
    for (int leg = 0; leg < kNumLegs; ++leg) {
        geometry.legGeometry[leg].coxaLength = LengthM{0.035};
        geometry.legGeometry[leg].femurLength = LengthM{0.070};
        geometry.legGeometry[leg].tibiaLength = LengthM{0.110};
        geometry.legGeometry[leg].bodyCoxaOffset = PositionM3{0.06, 0.0, 0.0};
    }
    JointTargets joints{};

    const std::string payload = telemetry_json::serializeVisualiserJointsPacket(geometry, joints, 100);

    return expect(payload.find("\"coxa\":35") != std::string::npos,
                  "coxa length should be serialized in millimeters") &&
           expect(payload.find("\"femur\":70") != std::string::npos,
                  "femur length should be serialized in millimeters") &&
           expect(payload.find("\"tibia\":110") != std::string::npos,
                  "tibia length should be serialized in millimeters") &&
           expect(payload.find("\"body_radius\":60") != std::string::npos,
                  "body radius should be serialized in millimeters");
}

bool test_joint_unit_conversion_radians_to_degrees()
{
    HexapodGeometry geometry = geometry_config::buildDefaultHexapodGeometry();
    JointTargets joints{};
    // The visualiser packet reorders legs into LF, LM, LR, RF, RM, RR.
    const std::size_t lf_leg = static_cast<std::size_t>(LegID::L1);
    joints.leg_states[lf_leg].joint_state[COXA].pos_rad = AngleRad{deg2rad(15.0)};
    joints.leg_states[lf_leg].joint_state[FEMUR].pos_rad = AngleRad{deg2rad(-20.0)};
    joints.leg_states[lf_leg].joint_state[TIBIA].pos_rad = AngleRad{deg2rad(35.0)};

    const std::string payload = telemetry_json::serializeVisualiserJointsPacket(geometry, joints, 100);

    return expect(payload.find("\"LF\":[15,-20,35]") != std::string::npos,
                  "angles should be serialized in degrees");
}

bool test_control_step_packet_includes_fusion_diagnostics()
{
    telemetry::ControlStepTelemetry telemetry_sample{};
    telemetry_sample.timestamp_us = TimePointUs{123'000};
    telemetry_sample.status.loop_counter = 7;
    telemetry_sample.status.active_mode = RobotMode::WALK;
    telemetry_sample.status.active_fault = FaultCode::ESTOP;
    telemetry_sample.status.bus_ok = true;
    telemetry_sample.status.estimator_valid = true;
    telemetry_sample.estimated_state.voltage = 11.7f;
    telemetry_sample.estimated_state.current = 1.9f;
    telemetry_sample.estimated_state.foot_contacts[0] = true;
    telemetry_sample.estimated_state.foot_contacts[3] = true;
    telemetry_sample.estimated_state.has_body_twist_state = true;
    telemetry_sample.estimated_state.body_twist_state.body_trans_m = PositionM3{0.1, -0.2, 0.3};
    telemetry_sample.estimated_state.body_twist_state.twist_pos_rad = EulerAnglesRad3{0.01, -0.02, 0.03};
    telemetry_sample.estimated_state.leg_states[0].joint_state[COXA].pos_rad = AngleRad{deg2rad(6.0)};
    telemetry_sample.estimated_state.leg_states[0].joint_state[FEMUR].pos_rad = AngleRad{deg2rad(-11.0)};
    telemetry_sample.estimated_state.leg_states[0].joint_state[TIBIA].pos_rad = AngleRad{deg2rad(16.0)};
    telemetry_sample.estimated_state.joint_state_quality[0].source = JointStateSource::ObserverEstimate;
    telemetry_sample.estimated_state.joint_state_quality[0].position_valid = true;
    telemetry_sample.estimated_state.joint_state_quality[0].velocity_valid = false;
    telemetry_sample.estimated_state.joint_state_quality[0].confidence = 0.65;
    telemetry_sample.joint_targets.leg_states[0].joint_state[COXA].pos_rad = AngleRad{deg2rad(5.0)};
    telemetry_sample.joint_targets.leg_states[0].joint_state[FEMUR].pos_rad = AngleRad{deg2rad(-10.0)};
    telemetry_sample.joint_targets.leg_states[0].joint_state[TIBIA].pos_rad = AngleRad{deg2rad(15.0)};
    telemetry_sample.locomotion_debug.valid = true;
    telemetry_sample.locomotion_debug.planned_stance[0] = true;
    telemetry_sample.locomotion_debug.hold_stance[0] = true;
    telemetry_sample.locomotion_debug.raw_contact[0] = true;
    telemetry_sample.locomotion_debug.fused_load_bearing[0] = true;
    telemetry_sample.locomotion_debug.fusion_phase_active[0] = true;
    telemetry_sample.locomotion_debug.fused_support[0] = true;
    telemetry_sample.locomotion_debug.fused_contact_phase[0] = static_cast<std::uint8_t>(ContactPhase::ConfirmedStance);
    telemetry_sample.locomotion_debug.fused_contact_confidence[0] = 0.91;
    telemetry_sample.locomotion_debug.measured_foot_world_m[0] = Vec3{0.2, 0.1, 0.0};
    telemetry_sample.locomotion_debug.commanded_foot_world_m[0] = Vec3{0.21, 0.09, 0.01};
    telemetry_sample.locomotion_debug.planned_leg_target_body_m[0] = Vec3{0.12, -0.08, -0.14};
    telemetry_sample.locomotion_debug.pre_slew_fk_body_m[0] = Vec3{0.119, -0.081, -0.145};
    telemetry_sample.locomotion_debug.post_clamp_fk_body_m[0] = Vec3{0.118, -0.083, -0.151};
    telemetry_sample.locomotion_debug.post_clamp_distortion_m[0] = 0.0116;
    telemetry_sample.locomotion_debug.max_post_clamp_distortion_m = 0.0116;
    telemetry_sample.locomotion_debug.contact_anchor_world_m[0] = Vec3{0.2, 0.1, 0.0};
    telemetry_sample.locomotion_debug.contact_anchor_drift_m[0] = 0.004;
    telemetry_sample.locomotion_debug.contact_anchor_max_drift_m[0] = 0.006;
    telemetry_sample.locomotion_debug.commanded_tracking_error_m[0] = 0.012;
    telemetry_sample.locomotion_debug.contact_anchor_valid[0] = true;
    telemetry_sample.locomotion_debug.min_measured_foot_world_z_m = -0.0015;
    telemetry_sample.locomotion_debug.min_commanded_foot_world_z_m = 0.0025;
    telemetry_sample.locomotion_debug.max_commanded_tracking_error_m = 0.012;
    telemetry_sample.fusion.has_data = true;
    telemetry_sample.fusion.diagnostics.model_trust = 0.72;
    telemetry_sample.fusion.diagnostics.resync_requested = true;
    telemetry_sample.fusion.diagnostics.hard_reset_requested = false;
    telemetry_sample.fusion.diagnostics.predictive_mode = true;
    telemetry_sample.fusion.diagnostics.residuals.max_body_position_error_m = 0.04;
    telemetry_sample.fusion.diagnostics.residuals.max_body_orientation_error_rad = 0.08;
    telemetry_sample.fusion.diagnostics.residuals.contact_mismatch_ratio = 0.17;
    telemetry_sample.fusion.diagnostics.residuals.terrain_residual_m = 0.02;
    telemetry_sample.fusion.diagnostics.residuals.body_position_error_m = Vec3{0.01, -0.02, 0.03};
    telemetry_sample.fusion.diagnostics.residuals.body_velocity_error_mps = Vec3{0.1, -0.2, 0.3};
    telemetry_sample.fusion.diagnostics.residuals.body_orientation_error_rad = EulerAnglesRad3{0.01, 0.02, 0.03};
    telemetry_sample.fusion.foot_contact_fusion[0].phase = ContactPhase::ConfirmedStance;
    telemetry_sample.fusion.foot_contact_fusion[0].confidence = 0.91f;
    telemetry_sample.fusion.foot_contact_fusion[0].touchdown_window_start_us = TimePointUs{100'000};
    telemetry_sample.fusion.foot_contact_fusion[0].touchdown_window_end_us = TimePointUs{130'000};
    telemetry_sample.fusion.foot_contact_fusion[0].last_transition_us = TimePointUs{110'000};
    telemetry_sample.fusion.correction.has_data = true;
    telemetry_sample.fusion.correction.mode = telemetry::FusionCorrectionMode::Strong;
    telemetry_sample.fusion.correction.sample_id = 42;
    telemetry_sample.fusion.correction.timestamp_us = TimePointUs{121'000};
    telemetry_sample.fusion.correction.correction_strength = 0.77;
    telemetry_sample.fusion.correction.residuals.max_body_position_error_m = 0.12;
    telemetry_sample.fusion.correction.residuals.max_body_orientation_error_rad = 0.33;
    telemetry_sample.fusion.correction.residuals.contact_mismatch_ratio = 0.26;
    telemetry_sample.fusion.correction.residuals.terrain_residual_m = 0.04;
    telemetry_sample.process_resources = resource_monitoring::ProcessResourceSnapshot{
        .cpu_percent = 37.5,
        .cpu_window_us = 1'250'000,
        .rss_bytes = 9'876'543,
        .vms_bytes = 12'345'678,
    };
    telemetry::ResourceSectionSummary sections{};
    sections.count = 1;
    sections.sections[0] = resource_monitoring::ResourceSectionSnapshot{
        .label = "control.pipeline",
        .total_self_ns = 123'000,
        .window_self_ns = 45'000,
        .max_self_ns = 12'000,
        .call_count = 3,
    };
    telemetry_sample.resource_sections = sections;

    telemetry_sample.governor.severity = 0.42;
    telemetry_sample.governor.requested_planar_speed_mps = 0.12;
    telemetry_sample.governor.governed_planar_speed_mps = 0.08;
    telemetry_sample.physics_peak_servo_torque_utilization = 0.57;
    telemetry_sample.governor.body_height_delta_m = -0.008;
    telemetry_sample.governor.command_scale = 0.88;
    telemetry_sample.governor.cadence_scale = 0.91;
    telemetry_sample.governor.support_margin_m = -0.012;
    telemetry_sample.governor.current_support_margin_m = -0.024;
    telemetry_sample.governor.current_support_count = 2;
    telemetry_sample.governor.confirmed_support_count = 1;
    telemetry_sample.governor.uncertain_support_count = 1;
    telemetry_sample.governor.recovery_stage = RecoveryStage::Settling;
    telemetry_sample.governor.recovery_release_ready = true;
    telemetry_sample.governor.recovery_hold_active = true;
    telemetry_sample.governor.freeze_phase = true;
    telemetry_sample.governor.reasons =
        CommandGovernorReason::LowSpeedRegime | CommandGovernorReason::HighTilt | CommandGovernorReason::RecoveryHold;
    telemetry_sample.governor_config.support_margin_soft_m = 0.12345;
    telemetry_sample.governor_config.active_min_scale = 0.23456;
    telemetry_sample.governor_config.ramp_out_health_entry = 0.87654;
    telemetry_sample.epoch.control_seq_id = 7;
    telemetry_sample.epoch.raw_seq_id = 91;
    telemetry_sample.epoch.est_seq_id = 92;
    telemetry_sample.epoch.intent_seq_id = 93;
    telemetry_sample.epoch.raw_age_us = 1'100;
    telemetry_sample.epoch.est_age_us = 1'200;
    telemetry_sample.epoch.intent_age_us = 1'300;
    telemetry_sample.epoch.raw_valid = true;
    telemetry_sample.epoch.est_valid = true;
    telemetry_sample.epoch.intent_valid = true;

    const std::string payload = telemetry_json::serializeControlStepPacket(telemetry_sample);

    return expect(payload.find("\"type\":\"joints\"") != std::string::npos,
                  "control step payload should use the joints schema type") &&
           expect(payload.find("\"timestamp_ms\":123") != std::string::npos,
                  "control step payload should include timestamp_ms") &&
           expect(payload.find("\"loop_counter\":7") != std::string::npos,
                  "control step payload should include loop counter") &&
           expect(payload.find("\"active_mode\":\"WALK\"") != std::string::npos,
                  "control step payload should include human readable mode") &&
           expect(payload.find("\"active_fault\":\"ESTOP\"") != std::string::npos,
                  "control step payload should include human readable fault") &&
           expect(payload.find("\"raw_contacts\":[true,false,false,true,false,false]") != std::string::npos,
                  "control step payload should include raw contacts") &&
           expect(payload.find("\"voltage\":11.7") != std::string::npos,
                  "control step payload should include voltage") &&
           expect(payload.find("\"current\":1.9") != std::string::npos,
                  "control step payload should include current") &&
           expect(payload.find("\"commanded_angles_deg\":{") != std::string::npos,
                  "control step payload should include commanded joint angles in degrees") &&
           expect(payload.find("\"measured_angles_deg\":{") != std::string::npos,
                  "control step payload should include measured joint angles in degrees") &&
           expect(payload.find("\"body_orientation_rad\":[0.01,-0.02,0.03]") != std::string::npos,
                  "control step payload should include full measured body orientation") &&
           expect(payload.find("\"joint_state_quality\":[{\"source\":\"observer_estimate\"") != std::string::npos,
                  "control step payload should include joint state provenance") &&
           expect(payload.find("\"confidence\":0.65") != std::string::npos,
                  "joint state quality payload should include confidence") &&
           expect(payload.find("\"locomotion_debug\":{\"valid\":true") != std::string::npos,
                  "control step payload should include locomotion debug data") &&
           expect(payload.find("\"planned_stance\":[true,false,false,false,false,false]") != std::string::npos,
                  "locomotion debug payload should include planned stance state") &&
           expect(payload.find("\"hold_stance\":[true,false,false,false,false,false]") != std::string::npos,
                  "locomotion debug payload should include hold-stance state") &&
           expect(payload.find("\"fused_load_bearing\":[true,false,false,false,false,false]") != std::string::npos,
                  "locomotion debug payload should include fused load-bearing state") &&
           expect(payload.find("\"fusion_phase_active\":[true,false,false,false,false,false]") != std::string::npos,
                  "locomotion debug payload should include active fusion phase state") &&
           expect(payload.find("\"fused_support\":[true,false,false,false,false,false]") != std::string::npos,
                  "locomotion debug payload should preserve fused support compatibility state") &&
           expect(payload.find("\"requested_planar_speed_mps\":0.12") != std::string::npos &&
                      payload.find("\"governed_planar_speed_mps\":0.08") != std::string::npos,
                  "governor payload should identify requested and governed speed") &&
           expect(payload.find("\"physics_sim\":{\"peak_servo_torque_utilization\":0.57}") !=
                      std::string::npos,
                  "physics-sim payload should expose aggregate actuator demand") &&
           expect(payload.find("\"contact_anchor_drift_m\":[0.004") != std::string::npos,
                  "locomotion debug payload should include contact anchor drift") &&
           expect(payload.find("\"max_commanded_tracking_error_m\":0.012") != std::string::npos,
                  "locomotion debug payload should include max commanded tracking error") &&
           expect(payload.find("\"pre_slew_fk_body_m\":[[0.119,-0.081,-0.145]") != std::string::npos,
                  "locomotion debug payload should include pre-slew FK feet") &&
           expect(payload.find("\"post_clamp_fk_body_m\":[[0.118,-0.083,-0.151]") != std::string::npos,
                  "locomotion debug payload should include post-clamp FK feet") &&
           expect(payload.find("\"max_post_clamp_distortion_m\":0.0116") != std::string::npos,
                  "locomotion debug payload should include max post-clamp distortion") &&
           expect(payload.find("\"process_resource\":{") != std::string::npos,
                  "control step payload should include process resource snapshot") &&
           expect(payload.find("\"cpu_percent\":37.5") != std::string::npos,
                  "process resource payload should include cpu percent") &&
           expect(payload.find("\"resource_sections\":[") != std::string::npos,
                  "control step payload should include resource sections") &&
           expect(payload.find("\"label\":\"control.pipeline\"") != std::string::npos,
                  "resource sections should include profiler labels") &&
           expect(payload.find("\"fusion\":{") != std::string::npos,
                  "control step payload should include fusion object") &&
           expect(payload.find("\"model_trust\":0.72") != std::string::npos,
                  "fusion payload should include model trust") &&
           expect(payload.find("\"resync_requested\":true") != std::string::npos,
                  "fusion payload should include resync flag") &&
           expect(payload.find("\"predictive_mode\":true") != std::string::npos,
                  "fusion payload should include predictive mode") &&
           expect(payload.find("\"contact_mismatch_ratio\":0.17") != std::string::npos,
                  "fusion payload should include contact mismatch ratio") &&
           expect(payload.find("\"phase\":3") != std::string::npos,
                  "fusion payload should include confirmed stance phase") &&
           expect(payload.find("\"confidence\":0.91") != std::string::npos,
                  "fusion payload should include per-foot confidence") &&
           expect(payload.find("\"correction\":{\"has_data\":true,\"mode\":2") != std::string::npos,
                  "correction payload should include strong mode") &&
           expect(payload.find("\"sample_id\":42") != std::string::npos,
                  "correction payload should include sample id") &&
           expect(payload.find("\"timestamp_us\":121000") != std::string::npos,
                  "correction payload should include timestamp") &&
           expect(payload.find("\"correction_strength\":0.77") != std::string::npos,
                  "correction payload should include correction strength") &&
           expect(payload.find("\"terrain_residual_m\":0.04") != std::string::npos,
                  "correction payload should include terrain residual") &&
           expect(payload.find("\"governor\":{") != std::string::npos,
                  "control step payload should include governor object") &&
           expect(payload.find("\"severity\":0.42") != std::string::npos,
                  "governor payload should include severity") &&
           expect(payload.find("\"current_support_count\":2") != std::string::npos,
                  "governor payload should include current support count") &&
           expect(payload.find("\"confirmed_support_count\":1") != std::string::npos,
                  "governor payload should include confirmed support count") &&
           expect(payload.find("\"uncertain_support_count\":1") != std::string::npos,
                  "governor payload should include uncertain support count") &&
           expect(payload.find("\"recovery_stage\":\"settling\"") != std::string::npos,
                  "governor payload should include the explicit recovery stage") &&
           expect(payload.find("\"recovery_release_ready\":true") != std::string::npos,
                  "governor payload should include release readiness") &&
           expect(payload.find("\"recovery_hold_active\":true") != std::string::npos,
                  "governor payload should include recovery-hold state") &&
           expect(payload.find("\"freeze_phase\":true") != std::string::npos,
                  "governor payload should include freeze-phase state") &&
           expect(payload.find("\"reasons\":\"0x85\"") != std::string::npos,
                  "governor payload should include reasons bitmask") &&
           expect(payload.find("\"governor_config\":{") != std::string::npos,
                  "control step payload should include active governor config") &&
           expect(payload.find("\"support_margin_soft_m\":0.12345") != std::string::npos,
                  "governor config payload should include support margin soft threshold") &&
           expect(payload.find("\"active_min_scale\":0.23456") != std::string::npos,
                  "governor config payload should include active min scale") &&
           expect(payload.find("\"ramp_out_health_entry\":0.87654") != std::string::npos,
                  "governor config payload should include ramp-out health entry") &&
           expect(payload.find("\"epoch\":{") != std::string::npos,
                  "control step payload should include epoch metadata") &&
           expect(payload.find("\"raw_seq_id\":91") != std::string::npos,
                  "epoch payload should include raw sequence id") &&
           expect(payload.find("\"est_seq_id\":92") != std::string::npos,
                  "epoch payload should include estimator sequence id") &&
           expect(payload.find("\"intent_age_us\":1300") != std::string::npos,
                  "epoch payload should include intent age") &&
           expect(payload.find("\"intent_valid\":true") != std::string::npos,
                  "epoch payload should include intent freshness validity");
}

} // namespace

int main()
{
    {
        telemetry::ControlStepTelemetry sample;
        const auto baseline=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(baseline.find("relative_navigation_shadow")==std::string::npos,"shadow absent by default"))return EXIT_FAILURE;
        server_shadow::SessionHealth h;h.enabled=true;h.state=server_shadow::SessionState::Faulted;
        h.source=server_shadow::SessionSource::QualifiedReplay;h.fault=server_shadow::SessionFault::InputHistoryLost;
        h.manifest_id=901;h.generation=2;h.recoveries=1;h.history_complete=false;
        h.confidence_qualified=h.control_qualified=true; // Cannot grant authority on wire.
        sample.relative_navigation_shadow=h;const auto packet=telemetry_json::serializeControlStepPacket(sample);
        const auto object=server_shadow::sessionHealthJson(h);
        if(!expect(packet.find("\"relative_navigation_shadow\":"+object)!=std::string::npos&&
            object.find("\"fault\":\"input_history_lost\"")!=std::string::npos&&
            object.find("\"control_qualified\":false")!=std::string::npos&&object.find("\"confidence_qualified\":false")!=std::string::npos,
            "shadow health includes loss/provenance but cannot acquire authority"))return EXIT_FAILURE;
        sample.relative_navigation_shadow.reset();
        if(!expect(telemetry_json::serializeControlStepPacket(sample)==baseline,"shadow diagnostics do not change robot/control telemetry"))return EXIT_FAILURE;
        if(!expect(baseline.find("practical_local_observation")==std::string::npos,"practical observation absent by default"))return EXIT_FAILURE;
        telemetry::PracticalLocalObservation observed;
        observed.height_m=0.14;observed.variance_m2=2.5e-5;observed.age_us=107;observed.sequence=4;observed.epoch=1;observed.available=true;observed.reason="accepted\"control";
        sample.practical_local_observation=observed;
        const auto practical=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(practical.find("\"practical_local_observation\":{\"role\":\"observed\",\"active\":false,\"control_qualified\":false,\"confidence_qualified\":false")!=std::string::npos
            &&practical.find("\"uncertainty_scope\":\"scalar_height_at_assumed_5mm\"")!=std::string::npos
            &&practical.find("\"uncertainty_qualified\":false")!=std::string::npos
            &&practical.find("uncertainty_qualified\":true")==std::string::npos
            &&practical.find("\"reason\":\"unavailable\"")!=std::string::npos
            &&practical.find("control_qualified\":true")==std::string::npos,
            "practical observation stays observed and cannot acquire authority"))return EXIT_FAILURE;
        observed.joint_ci=true;observed.reason="observed_joint_ci";
        observed.variance_m2=.0001;observed.world_velocity_mps={.08,-.04};
        observed.joint_covariance={.0001,.00001,0,.00001,.0002,0,0,0,.0002};observed.exposure_us=20000;
        sample.practical_local_observation=observed;
        const auto joint=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(joint.find("\"uncertainty_scope\":\"local_joint_exposure_ci\"")!=std::string::npos&&
            joint.find("\"height_frame\":\"ground_clearance\"")!=std::string::npos&&
            joint.find("\"world_velocity_mps\":[0.08,-0.04]")!=std::string::npos&&
            joint.find("\"joint_covariance\":[")!=std::string::npos&&
            joint.find("uncertainty_qualified\":true")==std::string::npos,
            "joint observation carries covariance and explicit frames without authority"))return EXIT_FAILURE;
        observed.joint_covariance[0]=-1;sample.practical_local_observation=observed;
        const auto bad_joint=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(bad_joint.find("\"reason\":\"invalid_observation\"")!=std::string::npos&&
            bad_joint.find("\"joint_covariance\":[0,0,0,0,0,0,0,0,0]")!=std::string::npos,
            "invalid joint covariance cannot escape as available data"))return EXIT_FAILURE;
        sample.practical_local_observation.reset();
        if(!expect(telemetry_json::serializeControlStepPacket(sample)==baseline,"clearing the observation restores the control packet"))return EXIT_FAILURE;
    }
    {
        telemetry::ControlStepTelemetry sample;
        sample.locomotion_debug.fused_contact_phase.fill(5);
        const auto original = telemetry_json::serializeControlStepPacket(sample);
        if (!expect(original.find("\"fused_contact_phase\":[5,5,5,5,5,5]") != std::string::npos,
                    "uint8 contact phases must be JSON numbers")) return EXIT_FAILURE;
        if (!expect(original.find("sonar_observation") == std::string::npos, "disabled sonar appeared")) return EXIT_FAILURE;
        namespace sonar = hexapod_bridge::sonar;
        sonar::Snapshot snapshot; snapshot.stream[0] = 1; snapshot.sequence = 1;
        snapshot.status = sonar::Status::Plausible; snapshot.pulse_ns = 1'028'908;
        snapshot.distance_m = snapshot.pulse_ns * snapshot.sound_speed_mps / 2e9;
        sonar::ReceiverState receiver;
        receiver.accept(snapshot, 1000, 2000);
        sample.sonar_observation = receiver.view(2000);
        auto fresh = telemetry_json::serializeControlStepPacket(sample);
        if (!expect(fresh.find("\"sonar_observation\":{") != std::string::npos &&
                    fresh.find("\"health\":\"fresh_unqualified\"") != std::string::npos &&
                    fresh.find("\"qualified_for_control\":false") != std::string::npos,
                    "fresh diagnostic sonar missing/overqualified")) return EXIT_FAILURE;
        sample.sonar_observation = receiver.view(302001);
        auto stale = telemetry_json::serializeControlStepPacket(sample);
        if (!expect(stale.find("\"beam_distance_m\":null") != std::string::npos &&
                    stale.find("\"health\":\"stale\"") != std::string::npos,
                    "stale sonar range leaked")) return EXIT_FAILURE;
        sample.sonar_observation.reset();
        if (!expect(telemetry_json::serializeControlStepPacket(sample) == original,
                    "sonar mutated robot/control telemetry")) return EXIT_FAILURE;
    }
    {
        telemetry::ControlStepTelemetry sample;const auto unchanged=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(unchanged.find("imu_sampling")==std::string::npos,"absent IMU gained timing claim"))return EXIT_FAILURE;
        sample.estimated_state.has_imu=sample.estimated_state.imu.valid=true;
        sample.estimated_state.imu.acceleration_operator=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;
        sample.estimated_state.imu.integration_interval_s=.005;
        const auto named=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(named.find("\"acceleration_operator\":\"physics_world_mean_endpoint_body_at_com\"")!=std::string::npos&&
            named.find("\"integration_interval_s\":0.005")!=std::string::npos&&
            named.find("\"acquisition_clock_qualified\":false")!=std::string::npos,
            "typed interval timing missing or promoted to clock qualification"))return EXIT_FAILURE;
        sample.estimated_state.imu.integration_interval_s=std::nan("");
        const auto bad=telemetry_json::serializeControlStepPacket(sample);
        if(!expect(bad.find("\"integration_interval_s\":0")!=std::string::npos&&
            bad.find("\"interval_duration_valid\":false")!=std::string::npos,
            "invalid timing emitted nonfinite JSON or valid interval"))return EXIT_FAILURE;
    }
    if (!test_exact_keys_and_schema_version()) {
        return EXIT_FAILURE;
    }
    if (!test_geometry_packet_includes_leg_metadata()) {
        return EXIT_FAILURE;
    }
    if (!test_leg_order_is_stable_and_canonical()) {
        return EXIT_FAILURE;
    }
    if (!test_geometry_unit_conversion_meters_to_mm()) {
        return EXIT_FAILURE;
    }
    if (!test_joint_unit_conversion_radians_to_degrees()) {
        return EXIT_FAILURE;
    }
    if (!test_control_step_packet_includes_fusion_diagnostics()) {
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}

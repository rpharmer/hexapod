#include "flow_velocity_aid.hpp"
#include "sonar_height_aid.hpp"
#include "state_fusion.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
namespace f = hexapod_bridge::flow;
namespace s = hexapod_bridge::sonar;
struct Score {std::string name; double rmse{}; double p95{}; double availability{}; bool negative_detected{}; bool scored{}; };
double hypot2(double x, double y) { return std::hypot(x, y); }
void contacts(RobotState& raw) {
    raw.bus_ok = raw.valid = raw.has_valid_flag = raw.has_body_twist_state = true;
    raw.foot_contacts.fill(true);
    for (auto& c : raw.foot_contact_fusion) { c.phase = ContactPhase::ConfirmedStance; c.confidence = 1; }
}
Score sonarStationary() {
    server_sonar::HeightAidSettings settings{true, true, true, 0};
    server_sonar::HeightAid aid{settings};
    RobotState raw; contacts(raw); raw.body_twist_state.body_trans_m = {0, 0, .12};
    s::View view; view.fresh = true; view.health = "fresh_unqualified"; view.age_upper_us = 1000;
    view.sample.stream[0] = 1; view.sample.status = s::Status::Plausible;
    view.mount.configured = true; view.mount.position_m[2] = .1; view.mount.beam_axis = {0, 0, -1};
    view.sample.pulse_ns = static_cast<uint64_t>(std::llround(.24 * 2e9 / view.sample.sound_speed_mps));
    view.sample.distance_m = view.sample.pulse_ns * view.sample.sound_speed_mps / 2e9;
    uint64_t now = 1000000; double sum = 0; int n = 0; int accepted = 0; int total = 0;
    for (int i = 0; i < 200; ++i) {
        now += 10000; raw.timestamp_us = {now}; view.sample.sequence = i + 1;
        RobotState est = raw; aid.apply(raw, est, view, RobotMode::STAND, {now});
        ++total; accepted += est.sonar_height_aid.accepted;
        if (i * .01 >= 1.0) { const double e = est.body_twist_state.body_trans_m.z - .14; sum += e * e; ++n; }
    }
    return {"sonar_stationary_height", n ? std::sqrt(sum / n) : 1, 0, total ? double(accepted) / total : 0, false, true};
}
Score sonarStale() {
    server_sonar::HeightAidSettings settings{true, true, true, 0};
    server_sonar::HeightAid aid{settings};
    RobotState raw; contacts(raw); raw.body_twist_state.body_trans_m = {0, 0, .14};
    s::View view; view.fresh = false; view.health = "stale"; view.age_upper_us = 150001;
    view.sample.stream[0] = 1; view.sample.status = s::Status::Plausible;
    view.sample.pulse_ns = static_cast<uint64_t>(std::llround(.24 * 2e9 / view.sample.sound_speed_mps));
    view.sample.distance_m = view.sample.pulse_ns * view.sample.sound_speed_mps / 2e9;
    view.mount.configured = true; view.mount.position_m[2] = .1; view.mount.beam_axis = {0, 0, -1};
    bool accepted = false;
    for (int i = 0; i < 6; ++i) {
        raw.timestamp_us = {1000000 + uint64_t(i + 1) * 10000}; view.sample.sequence = i + 1;
        RobotState est = raw; aid.apply(raw, est, view, RobotMode::STAND, raw.timestamp_us);
        accepted = accepted || est.sonar_height_aid.accepted;
    }
    return {"sonar_stale_timestamp", 0, 0, accepted ? 1.0 : 0.0, !accepted, false};
}
struct FlowRun {
    server_flow::VelocityAid aid;
    RobotState raw; f::View view; Vec3 truth; Vec3 prior; Vec3 gyro; double range_bias{0}; uint64_t delay{20000};
    explicit FlowRun(Vec3 truth_in, Vec3 prior_in) : aid(enabled()), truth(truth_in), prior(prior_in) {
        contacts(raw); raw.has_imu = true; raw.imu.valid = true; raw.imu.source = ImuSourceKind::PhysicsSimulation;
        view.mount.configured = true; view.mount.position_m = {0, 0, .1}; view.simulated = true;
        view.sample.stream[0] = 7; view.sample.protocol = f::Protocol::IdealSim; view.sample.status = f::Status::Receiving;
        view.sample.quality = view.sample.range_quality = 255;
    }
    static server_flow::VelocityAidSettings enabled() {
        server_flow::VelocityAidSettings s; s.enabled = s.calibration_confirmed = s.ground_reference_set = s.rotation_model_confirmed = true;
        s.apply_to_estimate = true; return s;
    }
    Score run(const char* name, bool expect_reject) {
        uint64_t time = 1000000, last = 0, counter = 0; double sum = 0; int n = 0, accepted = 0, updates = 0;
        for (int i = 0; i < 400; ++i) {
            time += 5000; raw.timestamp_us = {time}; raw.sample_id = i + 1; raw.imu.timestamp_us = {time}; raw.imu.gyro_radps = gyro;
            raw.body_twist_state.body_trans_m = {truth.x * (time - 1000000) * 1e-6, truth.y * (time - 1000000) * 1e-6, .14};
            raw.body_twist_state.body_trans_mps = prior; raw.body_twist_state.twist_pos_rad = {};
            if (!last || time - last >= 20000) {
                last = time; view.sample.sequence = view.sample.range_sequence = view.sample.flow_sequence = ++counter;
                BodyPose pose; const auto r = pose.rotationBodyToWorld();
                const Vec3 mount{view.mount.position_m[0], view.mount.position_m[1], view.mount.position_m[2]};
                const Vec3 beam{f::beam(view.mount)[0], f::beam(view.mount)[1], f::beam(view.mount)[2]};
                const double height = (.14 + (r * mount).z) / (-(r * beam).z);
                const Vec3 velocity = r.transpose() * truth + cross(gyro, mount);
                const Vec3 image = velocity * (1 / height) + cross(gyro, beam);
                const Vec3 mx{view.mount.x[0], view.mount.x[1], view.mount.x[2]};
                const Vec3 my{view.mount.y[0], view.mount.y[1], view.mount.y[2]};
                view.sample.raw_x = int32_t(std::llround(100 * (image.x * mx.x + image.y * mx.y + image.z * mx.z)));
                view.sample.raw_y = int32_t(std::llround(100 * (image.x * my.x + image.y * my.y + image.z * my.z)));
                view.sample.distance_m = height + range_bias;
            }
            view.flow_age_upper_us = view.range_age_upper_us = delay + time - last;
            view.flow_fresh = view.range_fresh = *view.flow_age_upper_us <= f::kFreshAgeUs;
            view.health = view.flow_fresh ? "fresh_unqualified" : "stale";
            RobotState est = raw; aid.apply(raw, est, view, RobotMode::WALK, {time});
            accepted += est.flow_velocity_aid.accepted; updates += est.flow_velocity_aid.measurement_update;
            if (i * .005 >= 1.0) {
                const double ex = est.body_twist_state.body_trans_mps.x - truth.x;
                const double ey = est.body_twist_state.body_trans_mps.y - truth.y; sum += ex * ex + ey * ey; ++n;
            }
        }
        Score out{name, n ? std::sqrt(sum / n) : 1, 0, accepted / 400.0, expect_reject ? accepted == 0 : false, !expect_reject};
        if (expect_reject) out.negative_detected = accepted == 0 && updates == 0;
        return out;
    }
};
Score fusionWithoutAids() {
    state_fusion::StateFusion fusion;
    double sum = 0; int n = 0;
    for (int i = 0; i < 400; ++i) {
        RobotState raw; contacts(raw); raw.timestamp_us = {1000000 + uint64_t(i + 1) * 5000};
        raw.body_twist_state.body_trans_mps = {.02, 0, 0}; raw.body_twist_state.body_trans_m = {0, 0, .12};
        const auto est = fusion.update(raw, state_fusion::FusionSourceMode::Measured);
        if (i * .005 >= 1.0) { const double e = est.body_twist_state.body_trans_mps.x - .10; sum += e * e; ++n; }
    }
    return {"state_fusion_without_flow", n ? std::sqrt(sum / n) : 1, 0, 1, false, true};
}
std::string jsonEscape(const std::string& s) { return s; }
int main() {
    const auto height = sonarStationary();
    const auto stale = sonarStale();
    const auto flow = FlowRun{{.10, .05, 0}, {.02, 0, 0}}.run("flow_translation", false);
    FlowRun spin{{0, 0, 0}, {0, 0, 0}}; spin.gyro = {.1, .15, .2}; spin.view.mount.position_m = {.1, 0, .1};
    const auto rotation = spin.run("flow_rotation_lever_arm", false);
    FlowRun repeated{{.10, 0, 0}, {.02, 0, 0}};
    repeated.run("flow_warmup", false);
    int extra = 0;
    for (int i = 0; i < 8; ++i) {
        repeated.raw.timestamp_us = {repeated.raw.timestamp_us.value + 5000};
        repeated.raw.imu.timestamp_us = repeated.raw.timestamp_us;
        RobotState est = repeated.raw; repeated.aid.apply(repeated.raw, est, repeated.view, RobotMode::WALK, repeated.raw.timestamp_us);
        extra += est.flow_velocity_aid.measurement_update;
    }
    const bool duplicate_detected = extra == 0;
    FlowRun bad{{.10, 0, 0}, {.02, 0, 0}}; bad.range_bias = -.12; const auto obstructed = bad.run("flow_range_offset", true);
    const auto unaided = fusionWithoutAids();
    const bool height_pass = height.rmse <= .01;
    const bool unaided_fails = unaided.rmse > .03;
    std::ostringstream o;
    o << std::setprecision(8);
    o << "{\"contract\":\"practical-local-v1\",\"software_only\":true,\"production_changed\":false,"
      << "\"development_cases\":["
      << "{\"name\":\"" << height.name << "\",\"rmse_m\":" << height.rmse << ",\"target_rmse_m\":0.01,\"pass\":" << (height_pass ? "true" : "false") << "},"
      << "{\"name\":\"" << flow.name << "\",\"rmse_m_s\":" << flow.rmse << ",\"target_rmse_m_s\":0.03,\"pass\":" << (flow.rmse <= .03 ? "true" : "false") << "},"
      << "{\"name\":\"" << rotation.name << "\",\"rmse_m_s\":" << rotation.rmse << ",\"target_rmse_m_s\":0.03,\"pass\":" << (rotation.rmse <= .03 ? "true" : "false") << "},"
      << "{\"name\":\"" << unaided.name << "\",\"rmse_m_s\":" << unaided.rmse << ",\"target_rmse_m_s\":0.03,\"pass\":false,\"expected_fail\":true}"
      << "],\"negative_controls\":{\"stale_sonar\":" << (stale.negative_detected ? "true" : "false")
      << ",\"range_offset_rejected\":" << (obstructed.negative_detected ? "true" : "false")
      << ",\"duplicate_flow_not_refused\":" << (duplicate_detected ? "true" : "false")
      << ",\"unaided_fusion_misses_velocity_target\":" << (unaided_fails ? "true" : "false")
      << "},\"practical_baseline_qualified\":false,\"held_out_generated\":false,\"research_f_sealed\":true}\n";
    std::cout << o.str();
    const bool controls = stale.negative_detected && obstructed.negative_detected && duplicate_detected && unaided_fails && height.scored && flow.scored;
    return controls ? 0 : 1;
}

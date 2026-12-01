#include "sonar_height_aid.hpp"
#include "geometry_config.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
namespace s = hexapod_bridge::sonar;
int checks = 0;
void check(bool b, const char* why) { ++checks; if (!b) throw std::runtime_error(why); }
struct Walk {
    server_sonar::HeightAidSettings settings{true, true, true, 0, true};
    server_sonar::HeightAid aid{settings};
    RobotState raw, est;
    s::View view;
    uint64_t t{1000000}, elapsed{0}, sequence{0}, last_sample{0};
    double bias{.020}, amplitude{.004};
    uint64_t delay{60000};
    uint64_t accepted{0}, stale_accepted{0};
    Walk() {
        raw.bus_ok = raw.valid = raw.has_body_twist_state = true;
        raw.foot_contacts.fill(true);
        for (auto& c : raw.foot_contact_fusion) { c.phase = ContactPhase::ConfirmedStance; c.confidence = 1; }
        view.mount.configured = true; view.mount.position_m[2] = .1;
        view.sample.stream[0] = 1; view.sample.status = s::Status::Plausible;
    }
    double height(double us) const { return .14+amplitude*std::sin(2*kPi*us/800000); }
    void step(uint64_t dt = 10000, RobotMode mode = RobotMode::WALK, bool force_new = false) {
        elapsed += dt; t += dt;
        raw.timestamp_us = {t}; raw.sample_id++;
        raw.body_twist_state.body_trans_m = {.1*elapsed*1e-6, 0, height(elapsed)-bias};
        raw.body_twist_state.body_trans_mps = {.1, 0, amplitude*2*kPi/.8*std::cos(2*kPi*elapsed/800000)};
        if (!last_sample || t-last_sample >= 100000 || force_new) {
            last_sample = t; view.sample.sequence = ++sequence;
            const double range = height(static_cast<double>(elapsed)-delay)+.1;
            view.sample.pulse_ns = static_cast<uint64_t>(std::llround(range*2e9/view.sample.sound_speed_mps));
            view.sample.distance_m = view.sample.pulse_ns*view.sample.sound_speed_mps/2e9;
        }
        view.age_upper_us = delay+t-last_sample;
        view.fresh = *view.age_upper_us <= s::kFreshAgeUs;
        view.health = view.fresh ? "fresh_unqualified" : "stale";
        est = raw; aid.apply(raw, est, view, mode, {t});
        if (est.sonar_height_aid.accepted) {
            ++accepted;
            if (*view.age_upper_us > 150000) ++stale_accepted;
        }
    }
    void run(int n = 250) { for (int i = 0; i < n; ++i) step(); }
};
int main() {
 try {
    Walk w; w.run();
    check(w.accepted > 20, "walking aid never accepted delayed moving samples");
    check(w.stale_accepted == 0, "stale range used for walking");
    check(w.est.sonar_height_aid.walking && w.est.sonar_height_aid.walking_enabled, "walking telemetry missing");
    check(std::abs(w.est.sonar_height_aid.correction_m-.005) < .001, "delay interpreted as a cyclic height error");
    check(std::abs(w.est.body_twist_state.body_trans_m.x-w.raw.body_twist_state.body_trans_m.x) < 1e-12,
          "height aiding changed planar locomotion");
    check(w.est.sample_id == w.raw.sample_id && w.est.timestamp_us.value == w.raw.timestamp_us.value,
          "aiding renewed robot timestamp");
    check(w.est.sonar_height_aid.temporal_uncertainty_m <= .010, "uncertain temporal projection accepted");
    // Duplicate samples warm only on distinct IDs, while the current height
    // follows live pose plus cached innovation, not the old measured height.
    Walk duplicate; duplicate.run(80);
    const auto count = duplicate.est.sonar_height_aid.consistent_samples;
    duplicate.step();
    check(duplicate.est.sonar_height_aid.consistent_samples == count, "duplicates inflated walking warmup");
    // A short support handover does not accept a measurement during unloading.
    for (size_t leg = 0; leg < 4; ++leg) w.raw.foot_contacts[leg] = false;
    const double old_offset = w.est.sonar_height_aid.correction_m;
    w.step();
    check(!w.est.sonar_height_aid.accepted, "unloaded support accepted range");
    check(old_offset-w.est.sonar_height_aid.correction_m <= .000100001, "support handover caused a pose jump");
    w.raw.foot_contacts.fill(true); w.run(100);
    check(w.est.sonar_height_aid.accepted, "support recovery did not requalify");
    // Unsafe motion history cannot be repaired by repeating one packet.
    Walk history; history.raw.body_twist_state.twist_pos_rad.x = .6; history.run(30);
    check(history.accepted == 0, "large attitude accepted in walking history");
    history.raw.body_twist_state.twist_pos_rad.x = 0; history.run(100);
    check(history.est.sonar_height_aid.accepted, "new clear history did not recover");
    Walk fast; fast.amplitude = .030; fast.delay = 120000; fast.run(150);
    check(fast.accepted == 0, "fast/temporally ambiguous vertical motion accepted");
    Walk old; old.delay = 200000; old.run(100);
    check(old.accepted == 0, "old walking measurement accepted");
    Walk intermittently_late; intermittently_late.delay = 90000; intermittently_late.amplitude = 0;
    intermittently_late.run(200);
    check(intermittently_late.accepted > 10 && intermittently_late.stale_accepted == 0,
          "brief stale gaps either disabled useful walking aid or refreshed stale data");
    Walk obstruction;
    const auto& hip = geometry_config::activeHexapodGeometry().legGeometry[0].bodyCoxaOffset;
    obstruction.view.mount.position_m[0] = hip.x; obstruction.view.mount.position_m[1] = hip.y;
    obstruction.run(100);
    check(obstruction.accepted == 0 &&
          std::string(obstruction.est.sonar_height_aid.reason) == "predicted_leg_obstruction",
          "plausible floor range bypassed a predicted leg in the beam");
    // A pose older than the allowed timestamp envelope cannot supply history.
    Walk timestamp; timestamp.run(100);
    auto stale = timestamp.raw; stale.timestamp_us.value -= 100001;
    timestamp.est = stale;
    timestamp.aid.apply(stale, timestamp.est, timestamp.view, RobotMode::WALK, {timestamp.t});
    check(!timestamp.est.sonar_height_aid.accepted && !timestamp.est.sonar_height_aid.applied,
          "stale robot timestamp was renewed by a fresh sonar packet");
    Walk missing; missing.step(); check(!missing.est.sonar_height_aid.accepted, "missing history accepted");
    Walk disabled; disabled.settings.walking_enabled = false; disabled.aid = server_sonar::HeightAid{disabled.settings};
    disabled.run(); check(disabled.accepted == 0, "STAND opt-in silently enabled walking");
    // Walking mode transitions must warm with new IDs and retain slew bounds.
    const double before = w.est.sonar_height_aid.correction_m;
    w.raw.body_twist_state.body_trans_mps = {}; w.step(10000, RobotMode::FAULT);
    check(!w.est.sonar_height_aid.accepted &&
          before-w.est.sonar_height_aid.correction_m <= .000100001, "fault transition accepted/jumped");
    for (const uint64_t cadence : {5000ULL, 10000ULL, 20000ULL}) {
        Walk replay; replay.amplitude = 0; replay.delay = 20000;
        for (uint64_t time = 0; time < 2000000; time += cadence) replay.step(cadence);
        check(std::abs(replay.est.sonar_height_aid.correction_m-.005) < 1e-6, "walking correction depends on cadence");
    }
    // Conservative self-occlusion in body frame, including servo calibration.
    auto geometry = geometry_config::buildDefaultHexapodGeometry();
    RobotState robot;
    s::Mount mount; mount.configured = true; mount.position_m = {0, 0, .1};
    check(server_sonar::predictedLegReturn(robot, mount, geometry) < 0, "central clear beam falsely vetoed");
    geometry.legGeometry[0].bodyCoxaOffset = {0, 0, 0};
    check(server_sonar::predictedLegReturn(robot, mount, geometry) >= 0, "predicted leg in beam not vetoed");
    mount.position_m = {.9, .9, .1};
    check(server_sonar::predictedLegReturn(robot, mount, geometry) < 0, "offset clear beam falsely vetoed");
    check(server_sonar::heightAidJson(w.est.sonar_height_aid).find("stand_walk_flat_ground") != std::string::npos,
          "walking scope not serialized");
    std::cout << "walking sonar height checks: " << checks << "; accepted delayed samples=" << w.accepted << '\n';
    return 0;
 } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

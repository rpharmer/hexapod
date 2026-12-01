#include "sonar_height_aid.hpp"
#include "cli_options.hpp"
#include "telemetry_json.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace s = hexapod_bridge::sonar;
using server_sonar::HeightAid;
using server_sonar::HeightAidSettings;
int checks = 0;
void check(bool okay, const char* message) { ++checks; if (!okay) throw std::runtime_error(message); }
struct Fixture {
    HeightAidSettings settings{true, true, true, 0};
    HeightAid aid{settings};
    RobotState raw, est;
    s::View view;
    uint64_t now{1000000}, sequence{0};
    Fixture() {
        raw.bus_ok = raw.valid = raw.has_body_twist_state = true;
        raw.foot_contacts.fill(true); raw.sample_id = 5;
        for (auto& contact : raw.foot_contact_fusion) {
            contact.phase = ContactPhase::ConfirmedStance; contact.confidence = 1;
        }
        raw.body_twist_state.body_trans_m = {0, 0, .14};
        view.fresh = true; view.health = "fresh_unqualified"; view.age_upper_us = 1000;
        view.sample.stream[0] = 1; view.sample.status = s::Status::Plausible;
        view.mount.configured = true; view.mount.position_m[2] = .1;
        range(.26);
    }
    void range(double metres) {
        view.sample.pulse_ns = static_cast<uint64_t>(std::llround(metres * 2e9 / view.sample.sound_speed_mps));
        view.sample.distance_m = view.sample.pulse_ns * view.sample.sound_speed_mps / 2e9;
    }
    void step(bool new_sample = true, RobotMode mode = RobotMode::STAND, uint64_t dt = 10000) {
        now += dt; raw.timestamp_us = {now};
        if (new_sample) view.sample.sequence = ++sequence;
        est = raw; aid.apply(raw, est, view, mode, {now});
    }
    void settle() { for (int i = 0; i < 100; ++i) step(); }
};
int main() {
  try {
    Fixture f;
    f.step(); check(!f.est.sonar_height_aid.accepted, "first sample accepted");
    f.step(); f.step(false); f.step(false);
    check(f.est.sonar_height_aid.consistent_samples == 1, "duplicates counted as distinct samples");
    f.step(); check(!f.est.sonar_height_aid.accepted, "two distinct samples accepted");
    f.step(); check(f.est.sonar_height_aid.accepted, "three consistent samples not accepted");
    check(f.est.body_twist_state.body_trans_m.z > .14, "aid did not change actual estimated height");
    check(f.est.sonar_height_aid.correction_m <= .000100001, "initial slew limit exceeded");
    const auto raw = f.raw;
    f.settle();
    check(std::abs(f.est.sonar_height_aid.correction_m - .005) < 1e-6, "weighted height correction incorrect");
    check(f.est.bus_ok && f.est.valid && f.est.sample_id == raw.sample_id, "aid changed sample validity/identity");
    check(f.est.body_twist_state.body_trans_m.x == 0 && f.est.body_twist_state.body_trans_m.y == 0,
          "aid changed horizontal pose");
    check(f.est.body_twist_state.body_trans_mps.z <= .01000001, "velocity correction exceeded rate bound");
    const double before = f.est.sonar_height_aid.correction_m;
    f.view.fresh = false; f.view.health = "stale";
    f.step();
    check(!f.est.sonar_height_aid.accepted && f.est.sonar_height_aid.applied, "stale sample not rejected/faded");
    check(before - f.est.sonar_height_aid.correction_m <= .000100001, "stale release jumped");
    for (int i = 0; i < 100; ++i) f.step();
    check(!f.est.sonar_height_aid.applied && f.est.body_twist_state.body_trans_m.z == .14, "stale aid did not release");

    for (int fault = 0; fault < 10; ++fault) {
        Fixture bad;
        bad.step();
        if (fault == 0) { bad.raw.foot_contacts.fill(false); }
        if (fault == 1) bad.view.mount.configured = false;
        if (fault == 2) bad.view.mount.beam_axis = {0, 0, 1};
        if (fault == 3) bad.range(.4);
        if (fault == 4) bad.view.age_upper_us = 150001;
        if (fault == 5) bad.raw.body_twist_state.body_trans_mps.x = .03;
        if (fault == 6) bad.raw.body_twist_state.twist_pos_rad.x = .5;
        if (fault == 7) { bad.raw.bus_ok = false; bad.raw.valid = false; }
        if (fault == 8) bad.raw.body_twist_state.body_trans_m.z = std::numeric_limits<double>::quiet_NaN();
        if (fault == 9) { bad.raw.has_valid_flag = true; bad.raw.valid = false; }
        for (int i = 0; i < 6; ++i) bad.step();
        check(!bad.est.sonar_height_aid.accepted && !bad.est.sonar_height_aid.applied, "bad input influenced height");
    }
    Fixture moving; moving.settle(); moving.step(true, RobotMode::WALK);
    Fixture tentative;
    for (auto& contact : tentative.raw.foot_contact_fusion) contact.phase = ContactPhase::ContactCandidate;
    tentative.settle();
    check(!tentative.est.sonar_height_aid.accepted, "unconfirmed contact treated as reliable support");
    for (const uint64_t cadence : {5000ULL, 10000ULL, 20000ULL}) {
        Fixture replay;
        for (uint64_t elapsed = 0; elapsed < 2000000; elapsed += cadence)
            replay.step(elapsed % 100000 == 0, RobotMode::STAND, cadence);
        check(std::abs(replay.est.sonar_height_aid.correction_m - .005) < 1e-6, "aiding depends on estimator cadence");
    }
    check(!moving.est.sonar_height_aid.accepted &&
          std::string(moving.est.sonar_height_aid.reason) == "stand_only", "walk activated new range aid");
    Fixture identity; identity.settle(); identity.range(.255); identity.step(false);
    check(!identity.est.sonar_height_aid.accepted &&
          std::string(identity.est.sonar_height_aid.reason) == "identity_rejected", "mutated duplicate accepted");
    Fixture stream; stream.settle(); stream.view.sample.stream[0] = 2; stream.step();
    check(stream.est.sonar_height_aid.consistent_samples == 1 && !stream.est.sonar_height_aid.accepted, "new session skipped warmup");
    Fixture backward; backward.settle();
    backward.now -= 50000; backward.step(false, RobotMode::STAND, 0);
    check(!backward.est.sonar_height_aid.accepted, "backwards time accepted");
    Fixture off; HeightAid disabled; off.step(); auto unchanged = off.raw;
    disabled.apply(off.raw, unchanged, off.view, RobotMode::STAND, {off.now});
    check(unchanged.body_twist_state.body_trans_m.z == off.raw.body_twist_state.body_trans_m.z &&
          !unchanged.sonar_height_aid.enabled, "default changed estimator output");
    // Tilt and mount projection onto an explicitly non-zero world ground plane.
    Fixture tilted; tilted.settings.ground_z_m = .03; tilted.aid = HeightAid{tilted.settings};
    tilted.raw.body_twist_state.twist_pos_rad.x = .2;
    tilted.range((.16 - .03 + .1 * std::cos(.2)) / std::cos(.2));
    tilted.settle();
    check(std::abs(tilted.est.sonar_height_aid.measured_body_z_m - .16) < 1e-6, "tilt/ground-origin projection incorrect");
    const auto json = server_sonar::heightAidJson(tilted.est.sonar_height_aid);
    check(json.find("\"enabled\":true") != std::string::npos &&
          json.find("stationary_stand_flat_ground") != std::string::npos, "aid telemetry incomplete");
    telemetry::ControlStepTelemetry telemetry; telemetry.estimated_state = tilted.est;
    check(telemetry_json::serializeControlStepPacket(telemetry).find("\"sonar_height_aid\":") != std::string::npos,
          "aid diagnostics not published");
    std::cout << "sonar height aid checks passed: " << checks << '\n';
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

#include "visualiser/robot/locomotion_observation.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace {

bool expect(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    return false;
  }
  return true;
}

}  // namespace

bool near(double value, double expected, double tolerance = 1e-4) {
  return std::isfinite(value) && std::abs(value - expected) <= tolerance;
}

bool loadPacket(const std::string& path, std::string& payload) {
  std::ifstream in(path);
  if (!in) {
    std::cerr << "FAIL: cannot read " << path << '\n';
    return false;
  }
  std::ostringstream buffer;
  buffer << in.rdbuf();
  payload = buffer.str();
  return !payload.empty();
}

int panelErrMm(float metres) {
  return static_cast<int>(std::lround(static_cast<double>(metres) * 1000.0));
}

int main(int argc, char** argv) {
  // Saved stand→walk joints shape: the fields the observation panel displays,
  // named as hexapod-server telemetry_json emits them.
  const char* walk = R"({
    "type":"joints",
    "governor":{"requested_planar_speed_mps":0.10,"governed_planar_speed_mps":0.08},
    "physics_sim":{"peak_servo_torque_utilization":0.42},
    "locomotion_debug":{
      "valid":true,
      "planned_stance":[true,false,true,false,true,false],
      "raw_contact":[true,false,true,true,false,false],
      "fused_support":[true,false,true,true,false,false],
      "commanded_foot_world_m":[[0.1,0.2,-0.14],[0,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,-0.11]],
      "measured_foot_world_m":[[0.1,0.2,-0.13],[0,0,0],[0,0,0],[0,0,0],[0,0,0],[0,0,-0.09]],
      "planned_leg_target_body_m":[[0,0,-0.14],[0,0,-0.12],[0,0,0],[0,0,0],[0,0,0],[0,0,0]],
      "commanded_tracking_error_m":[0.001,0.002,0,0,0,0.012],
      "max_post_clamp_distortion_m":0.004
    }
  })";
  visualiser::robot::LocomotionObservation walk_obs;
  if (!expect(visualiser::robot::ParseLocomotionObservation(walk, walk_obs), "walk packet parses") ||
      !expect(walk_obs.feet.valid && walk_obs.feet.has_commanded_feet && walk_obs.feet.has_measured_feet &&
                  walk_obs.feet.has_planned_stance && walk_obs.feet.has_raw_contact &&
                  walk_obs.feet.has_fused_support && walk_obs.feet.has_tracking_error,
              "walk packet marks present fields available") ||
      !expect(walk_obs.feet.planned_stance[0] && !walk_obs.feet.planned_stance[1],
              "planned stance matches the trace") ||
      !expect(walk_obs.feet.raw_contact[0] && !walk_obs.feet.raw_contact[1] && walk_obs.feet.raw_contact[3],
              "raw contact matches the trace") ||
      !expect(walk_obs.feet.fused_support[2] && !walk_obs.feet.fused_support[5],
              "fused support matches the trace") ||
      !expect(std::abs(walk_obs.feet.commanded_foot_world_m[0].z - (-0.14f)) < 1e-5f &&
                  std::abs(walk_obs.feet.measured_foot_world_m[5].z - (-0.09f)) < 1e-5f,
              "foot heights match the trace") ||
      !expect(std::abs(walk_obs.feet.commanded_tracking_error_m[5] - 0.012f) < 1e-5f,
              "tracking error matches the trace") ||
      !expect(walk_obs.feet.max_post_clamp_distortion_m &&
                  std::abs(*walk_obs.feet.max_post_clamp_distortion_m - 0.004f) < 1e-5f,
              "clamp distortion matches the trace") ||
      !expect(walk_obs.requested_planar_speed_mps && walk_obs.governed_planar_speed_mps &&
                  std::abs(*walk_obs.requested_planar_speed_mps - 0.10) < 1e-9 &&
                  std::abs(*walk_obs.governed_planar_speed_mps - 0.08) < 1e-9,
              "requested and governed speed match the trace") ||
      !expect(walk_obs.peak_servo_torque_utilization &&
                  std::abs(*walk_obs.peak_servo_torque_utilization - 0.42) < 1e-9,
              "aggregate torque use matches the trace")) {
    return EXIT_FAILURE;
  }

  const char* stand = R"({
    "type":"joints",
    "locomotion_debug":{"valid":true,"planned_stance":[true,true,true,true,true]}
  })";
  visualiser::robot::LocomotionObservation stand_obs;
  if (!expect(!visualiser::robot::ParseLocomotionObservation(stand, stand_obs),
              "a short stance array is not a valid observation") ||
      !expect(!stand_obs.feet.valid && !stand_obs.feet.has_planned_stance && !stand_obs.feet.has_raw_contact &&
                  !stand_obs.feet.has_commanded_feet && !stand_obs.requested_planar_speed_mps &&
                  !stand_obs.peak_servo_torque_utilization,
              "a short array and missing metrics stay unavailable rather than zero")) {
    return EXIT_FAILURE;
  }
  if (!expect(!stand_obs.feet.planned_stance[0],
              "rejected stance data must not leave a true flag behind")) {
    return EXIT_FAILURE;
  }

  const char* invalid = R"({"type":"joints","locomotion_debug":{"valid":false}})";
  visualiser::robot::LocomotionObservation invalid_obs;
  invalid_obs.feet.valid = true;
  invalid_obs.feet.has_raw_contact = true;
  invalid_obs.feet.raw_contact[0] = true;
  if (!expect(!visualiser::robot::ParseLocomotionObservation(invalid, invalid_obs),
              "invalid locomotion_debug does not count as an observation") ||
      !expect(!invalid_obs.feet.valid && !invalid_obs.feet.has_raw_contact && !invalid_obs.feet.raw_contact[0],
              "a rejected packet clears a previous observation")) {
    return EXIT_FAILURE;
  }

  if (!expect(visualiser::robot::ServerTelemetryFresh(true, 0.035), "a 35 ms status gap stays on screen") ||
      !expect(visualiser::robot::ServerTelemetryFresh(true, 1.0), "a status exactly 1 s old stays on screen") ||
      !expect(!visualiser::robot::ServerTelemetryFresh(true, 1.01), "a status older than 1 s is stale") ||
      !expect(!visualiser::robot::ServerTelemetryFresh(false, 0.0), "an invalid status stays off screen")) {
    return EXIT_FAILURE;
  }

  if (argc < 2) {
    std::cerr << "FAIL: pass the stand/walk/stand fixture directory\n";
    return EXIT_FAILURE;
  }
  const std::string dir(argv[1]);
  struct LiveCase {
    const char* file;
    const char* label;
    bool swing_leg1;
    bool return_r2_contact;
    double requested_speed;
    int err_mm_leg0;
  };
  const LiveCase cases[] = {
      {"stand.json", "stand", false, true, 0.0, 8},
      {"walk.json", "walk entry", false, true, 0.04, 12},
      {"swing.json", "walk swing", true, true, 0.04, 15},
      {"return.json", "return to stand", false, false, 0.0, 28},
  };
  for (const LiveCase& item : cases) {
    std::string payload;
    if (!loadPacket(dir + "/" + item.file, payload)) {
      return EXIT_FAILURE;
    }
    visualiser::robot::LocomotionObservation obs;
    if (!expect(visualiser::robot::ParseLocomotionObservation(payload, obs), item.label) ||
        !expect(obs.feet.valid && obs.feet.has_planned_stance && obs.feet.has_raw_contact &&
                    obs.feet.has_fused_support && obs.feet.has_commanded_feet &&
                    obs.feet.has_measured_feet && obs.feet.has_tracking_error &&
                    obs.feet.max_post_clamp_distortion_m.has_value() &&
                    obs.requested_planar_speed_mps.has_value() &&
                    obs.governed_planar_speed_mps.has_value() &&
                    obs.peak_servo_torque_utilization.has_value(),
                "live packet exposes every panel field") ||
        !expect(obs.feet.planned_stance[0] && obs.feet.planned_stance[1] == !item.swing_leg1,
                "planned stance matches the live phase") ||
        !expect(obs.feet.raw_contact[2] == item.return_r2_contact &&
                    obs.feet.fused_support[2] == item.return_r2_contact,
                "R2 contact matches the live packet") ||
        !expect(near(*obs.requested_planar_speed_mps, item.requested_speed) &&
                    near(*obs.governed_planar_speed_mps, item.requested_speed),
                "panel speed matches the live governor") ||
        !expect(panelErrMm(obs.feet.commanded_tracking_error_m[0]) == item.err_mm_leg0,
                "panel tracking-error millimetres match the live sample")) {
      return EXIT_FAILURE;
    }
  }
  return EXIT_SUCCESS;
}

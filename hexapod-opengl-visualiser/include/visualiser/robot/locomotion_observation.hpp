#pragma once

#include <array>
#include <cmath>
#include <optional>
#include <string_view>

namespace visualiser::robot {

struct SampleVec3 {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

/** Fields the locomotion observation panel is allowed to display. Absent arrays stay unavailable. */
struct LocomotionOverlayState {
  bool valid = false;
  bool has_commanded_feet = false;
  bool has_measured_feet = false;
  bool has_planned_targets = false;
  bool has_planned_stance = false;
  bool has_raw_contact = false;
  bool has_fused_support = false;
  bool has_tracking_error = false;
  std::optional<float> max_post_clamp_distortion_m{};
  std::array<SampleVec3, 6> commanded_foot_world_m{};
  std::array<SampleVec3, 6> measured_foot_world_m{};
  std::array<SampleVec3, 6> planned_leg_target_body_m{};
  std::array<bool, 6> planned_stance{};
  std::array<bool, 6> raw_contact{};
  std::array<bool, 6> fused_support{};
  std::array<float, 6> commanded_tracking_error_m{};
};

struct LocomotionObservation {
  LocomotionOverlayState feet{};
  std::optional<double> requested_planar_speed_mps{};
  std::optional<double> governed_planar_speed_mps{};
  std::optional<double> peak_servo_torque_utilization{};
};

/** Parse one server `joints` payload. Missing or partial fields stay unset rather than zero. */
bool ParseLocomotionObservation(std::string_view payload, LocomotionObservation& out);

/** Panel gate: server status is present and the last new status timestamp is at most 1 s old. */
inline bool ServerTelemetryFresh(bool status_valid, double telemetry_age_s) {
  return status_valid && std::isfinite(telemetry_age_s) && telemetry_age_s <= 1.0;
}

}  // namespace visualiser::robot

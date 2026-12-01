#include "visualiser/robot/locomotion_observation.hpp"

#include "visualiser/parsing/json_extract.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>

namespace visualiser::robot {
namespace {

bool ParseVec3Array(std::string_view object, std::string_view key, std::array<SampleVec3, 6>& out) {
  using visualiser::parsing::ExtractArrayField;
  using visualiser::parsing::SkipWhitespace;
  const auto arr = ExtractArrayField(object, key);
  if (!arr) {
    return false;
  }
  std::size_t leg = 0;
  std::size_t i = 0;
  while (i < arr->size() && leg < out.size()) {
    i = SkipWhitespace(*arr, i);
    if (i >= arr->size() || (*arr)[i] != '[') {
      break;
    }
    const auto close = arr->find(']', i);
    if (close == std::string_view::npos) {
      break;
    }
    std::string triple(arr->substr(i + 1, close - i - 1));
    std::replace(triple.begin(), triple.end(), ',', ' ');
    std::istringstream in(triple);
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    std::string extra;
    if (!(in >> x >> y >> z) || (in >> extra) ||
        !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      return false;
    }
    out[leg++] = SampleVec3{x, y, z};
    i = close + 1;
    while (i < arr->size() && ((*arr)[i] == ',' || (*arr)[i] == ' ')) {
      ++i;
    }
  }
  return leg == out.size() && SkipWhitespace(*arr, i) == arr->size();
}

bool ParseBoolArray(std::string_view object, std::string_view key, std::array<bool, 6>& out) {
  using visualiser::parsing::ExtractArrayField;
  using visualiser::parsing::SkipWhitespace;
  const auto values = ExtractArrayField(object, key);
  if (!values) {
    return false;
  }
  std::size_t leg = 0;
  std::size_t i = 0;
  while (i < values->size() && leg < out.size()) {
    i = SkipWhitespace(*values, i);
    if (values->substr(i, 4) == "true") {
      out[leg++] = true;
      i += 4;
    } else if (values->substr(i, 5) == "false") {
      out[leg++] = false;
      i += 5;
    } else {
      return false;
    }
    i = SkipWhitespace(*values, i);
    if (i < values->size() && (*values)[i] == ',') {
      ++i;
    }
  }
  return leg == out.size() && SkipWhitespace(*values, i) == values->size();
}

}  // namespace

bool ParseLocomotionObservation(std::string_view payload, LocomotionObservation& out) {
  using visualiser::parsing::ExtractBoolField;
  using visualiser::parsing::ExtractDoubleField;
  using visualiser::parsing::ExtractFloatArrayField;
  using visualiser::parsing::ExtractFloatField;
  using visualiser::parsing::ExtractObjectField;
  out = {};
  if (const auto governor = ExtractObjectField(payload, "governor")) {
    if (const auto speed = ExtractDoubleField(*governor, "requested_planar_speed_mps");
        speed && std::isfinite(*speed)) {
      out.requested_planar_speed_mps = *speed;
    }
    if (const auto speed = ExtractDoubleField(*governor, "governed_planar_speed_mps");
        speed && std::isfinite(*speed)) {
      out.governed_planar_speed_mps = *speed;
    }
  }
  if (const auto physics = ExtractObjectField(payload, "physics_sim")) {
    if (const auto utilization = ExtractDoubleField(*physics, "peak_servo_torque_utilization");
        utilization && std::isfinite(*utilization)) {
      out.peak_servo_torque_utilization = *utilization;
    }
  }

  const auto debug = ExtractObjectField(payload, "locomotion_debug");
  if (!debug.has_value() || ExtractBoolField(*debug, "valid") != true) {
    return out.requested_planar_speed_mps.has_value() || out.governed_planar_speed_mps.has_value() ||
           out.peak_servo_torque_utilization.has_value();
  }
  LocomotionOverlayState next{};
  next.has_commanded_feet = ParseVec3Array(*debug, "commanded_foot_world_m", next.commanded_foot_world_m);
  next.has_measured_feet = ParseVec3Array(*debug, "measured_foot_world_m", next.measured_foot_world_m);
  next.has_planned_targets = ParseVec3Array(*debug, "planned_leg_target_body_m", next.planned_leg_target_body_m);
  next.has_planned_stance = ParseBoolArray(*debug, "planned_stance", next.planned_stance);
  next.has_raw_contact = ParseBoolArray(*debug, "raw_contact", next.raw_contact);
  next.has_fused_support = ParseBoolArray(*debug, "fused_support", next.fused_support);
  if (const auto values = ExtractFloatArrayField(*debug, "commanded_tracking_error_m");
      values && values->size() == next.commanded_tracking_error_m.size() &&
      std::all_of(values->begin(), values->end(), [](float value) { return std::isfinite(value); })) {
    std::copy(values->begin(), values->end(), next.commanded_tracking_error_m.begin());
    next.has_tracking_error = true;
  }
  if (const auto distortion = ExtractFloatField(*debug, "max_post_clamp_distortion_m");
      distortion && std::isfinite(*distortion)) {
    next.max_post_clamp_distortion_m = *distortion;
  }
  next.valid = next.has_commanded_feet || next.has_measured_feet || next.has_planned_targets ||
               next.has_planned_stance || next.has_raw_contact || next.has_fused_support ||
               next.has_tracking_error;
  if (next.valid) {
    out.feet = next;
  }
  return next.valid || out.requested_planar_speed_mps.has_value() ||
         out.governed_planar_speed_mps.has_value() || out.peak_servo_torque_utilization.has_value();
}

}  // namespace visualiser::robot

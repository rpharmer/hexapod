#include "visualiser/robot/sonar_observation.hpp"
#include "visualiser/parsing/json_extract.hpp"
#include <algorithm>
#include <cmath>

namespace visualiser::robot {
bool ParseSonarObservation(std::string_view packet, SonarObservationState& state, double now_ms) {
  using namespace visualiser::parsing;
  state = {}; // Missing/malformed observations never retain a displayed range.
  const auto object = ExtractObjectField(packet, "sonar_observation");
  if (!object || !std::isfinite(now_ms) || now_ms < 0) return false;
  const auto p = *object;
  const auto health = ExtractStringField(p, "health");
  const auto provenance = ExtractStringField(p, "provenance");
  const auto fresh = ExtractBoolField(p, "fresh");
  const auto mounted = ExtractBoolField(p, "mount_configured");
  if (ExtractDoubleField(p, "schema_version") != 1 ||
      ExtractStringField(p, "sensor") != "hcsr04" ||
      ExtractBoolField(p, "qualified_for_control") != false ||
      ExtractBoolField(p, "timing_qualified") != false || !health || !provenance || !fresh || !mounted ||
      (*provenance != "simulated" && *provenance != "physical_unqualified")) return false;
  constexpr std::array<const char*, 7> allowed{
    "waiting", "fresh_unqualified", "stale", "fault", "stopped", "disconnected", "protocol_error"};
  if (std::none_of(allowed.begin(), allowed.end(), [&](const char* s) { return *health == s; })) return false;
  SonarObservationState next;
  next.health = *health; next.simulated = *provenance == "simulated";
  next.received_ms = now_ms; next.mount_configured = *mounted;
  next.source_status = ExtractStringField(p, "source_status").value_or("unknown");
  const auto range = ExtractDoubleField(p, "beam_distance_m");
  const auto age = ExtractDoubleField(p, "age_upper_us");
  if (*fresh != (*health == "fresh_unqualified")) return false;
  if (*fresh) {
    if (!range || !age || !std::isfinite(*range) || *range < .02 || *range > 4 ||
        !std::isfinite(*age) || *age < 0 || *age > 300000) return false;
    next.range_m = *range; next.age_ms = *age / 1000;
  } else if (range) return false;
  if (*mounted) {
    const auto position = ExtractFloat3Field(p, "mount_position_m");
    const auto axis = ExtractFloat3Field(p, "beam_axis_body");
    if (ExtractStringField(p, "mount_frame") != "body_forward_left_up" || !position || !axis) return false;
    double norm = 0;
    for (size_t i = 0; i < 3; ++i) {
      if (!std::isfinite((*position)[i]) || std::abs((*position)[i]) > 1 || !std::isfinite((*axis)[i])) return false;
      norm += (*axis)[i] * (*axis)[i];
    }
    if (std::abs(norm - 1) > 1e-5) return false;
    next.position = *position; next.axis = *axis;
  }
  if (const auto aid = ExtractObjectField(packet, "sonar_height_aid")) {
    const auto accepted = ExtractBoolField(*aid, "accepted");
    const auto applied = ExtractBoolField(*aid, "applied");
    const auto reason = ExtractStringField(*aid, "reason");
    const auto correction = ExtractDoubleField(*aid, "correction_m");
    const auto scope = ExtractStringField(*aid, "scope");
    const bool walk_scope = scope == "stand_walk_flat_ground";
    if (ExtractBoolField(*aid, "enabled") != true || ExtractBoolField(*aid, "experimental") != true ||
        (!walk_scope && scope != "stationary_stand_flat_ground") ||
        !accepted || !applied || !reason || reason->size() > 40 ||
        reason->find_first_not_of("abcdefghijklmnopqrstuvwxyz_") != std::string::npos ||
        !correction || !std::isfinite(*correction) || std::abs(*correction) > .020001) return false;
    next.height_aid_enabled = true; next.height_aid_accepted = *accepted;
    next.height_aid_applied = *applied; next.height_correction_m = *correction;
    next.height_aid_reason = *reason;
    if (walk_scope) {
      if (ExtractBoolField(*aid, "walking_enabled") != true) return false;
      const auto walking = ExtractBoolField(*aid, "walking");
      if (!walking) return false;
      next.walking_aid_enabled = true; next.walking_aid_active = *walking;
      if (const auto bound = ExtractDoubleField(*aid, "temporal_uncertainty_m")) {
        if (!std::isfinite(*bound) || *bound < 0) return false;
        next.motion_uncertainty_m = *bound;
      }
    }
  }
  next.valid = true; state = next; return true;
}
} // namespace visualiser::robot

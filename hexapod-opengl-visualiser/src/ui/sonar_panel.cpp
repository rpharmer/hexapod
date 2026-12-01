#include "visualiser/ui/sonar_panel.hpp"
#include <imgui.h>
namespace visualiser::ui {
void DrawSonarPanel(const visualiser::robot::SonarObservationState& sonar, double now_ms) {
  if (!ImGui::CollapsingHeader("Sonar (observe only)")) return;
  if (sonar.height_aid_enabled) {
    ImGui::TextColored({1, .8f, .3f, 1}, "EXPERIMENTAL SERVER HEIGHT AID OPT-IN");
    const bool recent = now_ms >= sonar.received_ms && now_ms - sonar.received_ms <= 300;
    ImGui::Text("Aid: %s | correction: %.2f mm",
        !recent ? "telemetry stale" : sonar.height_aid_accepted ? "accepted" :
        sonar.height_aid_reason == "bus_unavailable" ? "held old estimate (bus fault)" :
        sonar.height_aid_applied ? "fading out" : "rejected/warming",
        sonar.height_correction_m * 1000);
    ImGui::TextWrapped("Reason: %s. %s / flat ground; not calibrated.",
                       sonar.height_aid_reason.c_str(),
                       sonar.walking_aid_enabled ? "STAND and guarded WALK" : "Stationary STAND only");
    if (sonar.walking_aid_enabled) {
      ImGui::Text("Walking aid: %s", sonar.walking_aid_active ? "WALK profile" : "enabled, not in WALK");
      if (sonar.motion_uncertainty_m) ImGui::Text("Timing/motion span: %.2f mm", *sonar.motion_uncertainty_m*1000);
    }
  } else ImGui::TextWrapped("Diagnostic only - not used for gait or body-height control.");
  if (!sonar.valid) {
    ImGui::TextUnformatted("No valid sonar observation received.");
    return;
  }
  ImGui::Text("Source: %s", sonar.simulated ? "SIMULATED geometric beam" : "Physical HC-SR04 (unqualified)");
  const bool fresh = sonar.rangeFresh(now_ms);
  ImGui::Text("Health: %s", now_ms - sonar.received_ms > 300 ? "telemetry silent/stale" : sonar.health.c_str());
  if (fresh) ImGui::Text("Beam distance: %.1f mm | age bound: %.1f ms", *sonar.range_m * 1000,
                        sonar.age_ms + now_ms - sonar.received_ms);
  else ImGui::TextUnformatted("Beam distance: unavailable (not fresh)");
  ImGui::Text("Sensor status: %s", sonar.source_status.c_str());
  if (sonar.mount_configured) {
    ImGui::Text("Origin [m]: %.3f, %.3f, %.3f", sonar.position[0], sonar.position[1], sonar.position[2]);
    ImGui::Text("Beam axis: %.3f, %.3f, %.3f", sonar.axis[0], sonar.axis[1], sonar.axis[2]);
    ImGui::TextWrapped("Configured body frame: forward / left / up. Mount is not calibrated.");
  } else ImGui::TextWrapped("Mount not configured; distance remains in sensor frame.");
}
}

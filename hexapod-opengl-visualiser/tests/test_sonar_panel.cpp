#include "visualiser/ui/sonar_panel.hpp"
#include <imgui.h>
#include <imgui_internal.h>
#include <iostream>
int main() {
  ImGui::CreateContext();
  auto& io = ImGui::GetIO(); io.DisplaySize = {800, 600}; io.DeltaTime = 1.f / 60;
  io.IniFilename = nullptr;
  unsigned char* pixels; int width, height;
  io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
  visualiser::robot::SonarObservationState state;
  state.valid = true; state.simulated = true; state.health = "fresh_unqualified";
  state.range_m = .174; state.received_ms = 1000; state.age_ms = 5;
  state.mount_configured = true; state.axis = {0, 0, -1};
  for (int frame = 0; frame < 4; ++frame) {
    if (frame == 1) {
      state.height_aid_enabled = true; state.height_aid_accepted = true;
      state.height_aid_reason = "accepted"; state.height_correction_m = .005;
      state.walking_aid_enabled = state.walking_aid_active = true; state.motion_uncertainty_m = .002;
    }
    ImGui::NewFrame();
    ImGui::SetNextWindowPos({10, 10}); ImGui::SetNextWindowSize({750, 500});
    ImGui::Begin("Sonar test");
    ImGui::SetNextItemOpen(true, ImGuiCond_Always);
    visualiser::ui::DrawSonarPanel(state, frame < 2 ? 1005 : 1400);
    ImGui::End(); ImGui::Render();
    if (!ImGui::GetDrawData() || ImGui::GetDrawData()->TotalVtxCount == 0) return 1;
    if (frame == 2) state = {}; // Absent source display also renders without a range.
  }
  ImGui::DestroyContext();
  std::cout << "sonar panel fresh, stale and missing-source rendering passed\n";
}

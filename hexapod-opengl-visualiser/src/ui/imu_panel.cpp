#include "visualiser/ui/imu_panel.hpp"

#include <imgui.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <string>

namespace visualiser::ui {
namespace {

const ImVec4 kWarning{1.0f, 0.80f, 0.30f, 1.0f};

void Row(const char* label, const char* value, bool disabled = false) {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::TextWrapped("%s", label);
  ImGui::TableSetColumnIndex(1);
  ImGui::BeginDisabled(disabled);
  ImGui::TextWrapped("%s", value);
  ImGui::EndDisabled();
}

void VectorRow(const char* label, const std::vector<float>& values,
               std::size_t offset, bool fresh) {
  char text[160];
  std::snprintf(text, sizeof(text), "X %.3f   Y %.3f   Z %.3f",
                values[offset], values[offset + 1], values[offset + 2]);
  Row(label, text, !fresh);
}

}  // namespace

void DrawImuPanel(const visualiser::robot::ImuObservationState& imu, bool& open,
                  double now_ms) {
  if (!open) return;
  const auto display = ImGui::GetIO().DisplaySize;
  const float width = std::max(120.0f, display.x - 20.0f);
  const float height = std::max(120.0f, display.y - 20.0f);
  ImGui::SetNextWindowPos(ImVec2(std::max(10.0f, display.x - 610.0f), 10.0f),
                         ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSize(ImVec2(std::min(600.0f, width), std::min(650.0f, height)),
                          ImGuiCond_FirstUseEver);
  ImGui::SetNextWindowSizeConstraints(ImVec2(std::min(320.0f, width), std::min(260.0f, height)),
                                     ImVec2(width, height));
  ImGui::SetNextWindowBgAlpha(0.96f);
  if (!ImGui::Begin("Physical IMU (observe only)", &open)) {
    ImGui::End();
    return;
  }
  // A saved layout or a smaller display must not leave the sensor window off-screen.
  const auto pos = ImGui::GetWindowPos();
  const auto size = ImGui::GetWindowSize();
  const ImVec2 bounded{std::max(10.0f, std::min(pos.x, display.x - size.x - 10.0f)),
                       std::max(10.0f, std::min(pos.y, display.y - size.y - 10.0f))};
  if (bounded.x != pos.x || bounded.y != pos.y) ImGui::SetWindowPos(bounded);
  ImGui::PushStyleColor(ImGuiCol_Text, kWarning);
  ImGui::TextWrapped("OBSERVATION ONLY - not used for robot control");
  ImGui::PopStyleColor();
  ImGui::TextWrapped("Sensor frame only. Mounting, axes and heading are unqualified.");
  if (!imu.valid) {
    ImGui::Separator();
    ImGui::TextWrapped("No sensor observer received. Start the separate IMU observer or recorded preview.");
    ImGui::End();
    return;
  }
  if (imu.provenance == "recorded") {
    ImGui::TextColored(kWarning, "RECORDED PLAYBACK");
    ImGui::TextWrapped("Not live sensor health. Ages describe this playback's host receipts.");
  } else {
    ImGui::TextWrapped("Live source - unqualified for control.");
  }
  const double elapsed = now_ms - imu.published_ms;
  const bool recent = elapsed >= 0.0 && elapsed < 1000.0;
  ImGui::Separator();
  ImGui::TextWrapped("Sensor: %s | Transport: %s", imu.sensor_id.c_str(),
                     recent ? imu.transport_state.c_str() : "observer silent");
  ImGui::TextWrapped("TLS peer: %s (observer report, local UDP is not authenticated)",
                     recent && imu.peer_authenticated ? "authenticated" : "unavailable");
  ImGui::TextWrapped("Source epoch: %llu | Request RTT: %.1f ms",
              static_cast<unsigned long long>(imu.source_epoch), imu.round_trip_ms);
  if (imu.source_reason != "none") ImGui::TextWrapped("Reader: %s", imu.source_reason.c_str());
  constexpr std::array<const char*, 4> names{{"Raw IMU", "Quaternion", "Euler", "Barometer"}};
  if (ImGui::BeginTable("IMU channel ages", 2, ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn("Channel", ImGuiTableColumnFlags_WidthStretch, 0.30f);
    ImGui::TableSetupColumn("Receipt state", ImGuiTableColumnFlags_WidthStretch, 0.70f);
    for (std::size_t i = 0; i < names.size(); ++i) {
      const std::string state = !recent ? "observer silent" : imu.channelFresh(i, now_ms)
          ? "recent host data" : imu.states[i] == "fresh" ? "stale" : imu.states[i];
      char text[160];
      if (imu.ages_ms[i] >= 0.0) {
        std::snprintf(text, sizeof(text), "%s; receipt age <= %.1f ms", state.c_str(),
                      imu.ages_ms[i] + std::max(0.0, elapsed));
      } else {
        std::snprintf(text, sizeof(text), "%s; no sample", state.c_str());
      }
      Row(names[i], text);
    }
    ImGui::EndTable();
  }
  ImGui::TextWrapped("Ages include request RTT and display delay, not sensor acquisition latency."
                     " Historical stale readings are dimmed.");
  ImGui::Separator();
  if (ImGui::BeginTable("IMU readings", 2, ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn("Metric", ImGuiTableColumnFlags_WidthStretch, 0.33f);
    ImGui::TableSetupColumn("Sensor values", ImGuiTableColumnFlags_WidthStretch, 0.67f);
    if (imu.values[0].size() == 9) {
      VectorRow("Accel (m/s^2)", imu.values[0], 0, imu.channelFresh(0, now_ms));
      VectorRow("Gyro (rad/s)", imu.values[0], 3, imu.channelFresh(0, now_ms));
      VectorRow("Mag (vendor units)", imu.values[0], 6, imu.channelFresh(0, now_ms));
    }
    if (imu.values[1].size() == 4) {
      char text[160];
      const auto& v = imu.values[1];
      std::snprintf(text, sizeof(text), "w %.5f   x %.5f\ny %.5f   z %.5f (not normalised)",
                    v[0], v[1], v[2], v[3]);
      Row("Quaternion (wxyz)", text, !imu.channelFresh(1, now_ms));
    }
    if (imu.values[2].size() == 3) {
      char text[160];
      const auto& v = imu.values[2];
      std::snprintf(text, sizeof(text), "Roll %.3f   Pitch %.3f   Yaw %.3f", v[0], v[1], v[2]);
      Row("Euler (rad)", text, !imu.channelFresh(2, now_ms));
    }
    if (imu.values[3].size() == 4) {
      char text[160];
      const auto& v = imu.values[3];
      std::snprintf(text, sizeof(text), "Relative height %.3f m\nTemperature %.2f deg C"
                    "\nPressure %.1f Pa\nStartup reference %.1f Pa", v[0], v[1], v[2], v[3]);
      Row("Barometer", text, !imu.channelFresh(3, now_ms));
    }
    ImGui::EndTable();
  }
  ImGui::End();
}

}  // namespace visualiser::ui

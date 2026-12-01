#pragma once
#include <array>
#include <chrono>
#include <optional>
#include <string>
#include <string_view>

namespace visualiser::robot {
inline double SonarNowMs() {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct SonarObservationState {
  bool valid{false}, simulated{false}, mount_configured{false};
  std::string health, source_status;
  bool height_aid_enabled{false}, height_aid_accepted{false}, height_aid_applied{false};
  bool walking_aid_enabled{false}, walking_aid_active{false};
  std::optional<double> motion_uncertainty_m;
  double height_correction_m{0};
  std::string height_aid_reason;
  double received_ms{}, age_ms{};
  std::optional<double> range_m;
  std::array<float, 3> position{}, axis{};
  bool rangeFresh(double now_ms) const {
    const double elapsed = now_ms - received_ms;
    return valid && health == "fresh_unqualified" && range_m && elapsed >= 0 &&
        age_ms + elapsed <= 300;
  }
};
bool ParseSonarObservation(std::string_view packet, SonarObservationState& state,
                           double now_ms = SonarNowMs());
} // namespace visualiser::robot

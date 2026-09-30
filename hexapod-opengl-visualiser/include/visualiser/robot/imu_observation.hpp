#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace visualiser::robot {

inline double ObservationClockMs() {
  return std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

// Independent display-only state. Never overwrites robot body pose or status.
struct ImuObservationState {
  bool valid = false;
  bool peer_authenticated = false;
  std::string observer_id, sensor_id, provenance, transport_state, stream_id;
  std::string source_reason{"none"};
  std::uint64_t sequence = 0, source_epoch = 0;
  double published_ms = 0.0, stale_after_ms = 200.0, round_trip_ms = 0.0;
  std::array<std::string, 4> states{};
  std::array<double, 4> ages_ms{{-1, -1, -1, -1}};
  std::array<std::vector<float>, 4> values{};

  bool channelFresh(std::size_t index, double now_ms = ObservationClockMs()) const {
    const double elapsed = now_ms - published_ms;
    return valid && peer_authenticated && transport_state == "connected" && index < states.size()
        && states[index] == "fresh" && ages_ms[index] >= 0.0 && elapsed >= 0.0
        && ages_ms[index] + elapsed < stale_after_ms;
  }
};

bool ParseImuObservation(std::string_view payload, ImuObservationState& state,
                         double now_ms = ObservationClockMs());

}  // namespace visualiser::robot

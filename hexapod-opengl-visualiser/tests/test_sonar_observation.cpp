#include "visualiser/robot/sonar_observation.hpp"
#include "sonar_observation.hpp"
#include <iostream>
#include <stdexcept>
void check(bool okay) { if (!okay) throw std::runtime_error("sonar display freshness"); }
int main() {
  namespace s = hexapod_bridge::sonar;
  using visualiser::robot::ParseSonarObservation;
  visualiser::robot::SonarObservationState display;
  s::Snapshot sample; sample.stream[0] = 1; sample.sequence = 1;
  sample.status = s::Status::Plausible; sample.pulse_ns = 1000000;
  sample.distance_m = sample.pulse_ns * sample.sound_speed_mps / 2e9;
  s::ReceiverState receiver; check(receiver.accept(sample, 100, 200));
  auto view = receiver.view(200); view.simulated = true; view.mount.configured = true;
  view.mount.position_m[2] = .1;
  auto packet = [&](const s::View& v) { return "{\"sonar_observation\":" + s::json(v) + "}"; };
  check(ParseSonarObservation(packet(view), display, 1000));
  check(display.simulated && display.mount_configured && display.axis[2] == -1 && display.rangeFresh(1000));
  check(!display.rangeFresh(1301) && !display.rangeFresh(999));
  view.simulated = false; check(ParseSonarObservation(packet(view), display, 1001));
  check(!display.simulated);
  check(ParseSonarObservation(packet(receiver.view(300201)), display, 1002));
  check(!display.range_m && !display.rangeFresh(1002));
  check(!ParseSonarObservation("{}", display, 1003) && !display.valid && !display.range_m);
  auto wrong = packet(view);
  auto at = wrong.find("\"qualified_for_control\":false");
  wrong.replace(at, std::string("\"qualified_for_control\":false").size(), "\"qualified_for_control\":true");
  check(!ParseSonarObservation(wrong, display, 1004));
  auto aided = packet(view);
  aided.pop_back();
  aided += ",\"sonar_height_aid\":{\"enabled\":true,\"experimental\":true,"
    "\"scope\":\"stationary_stand_flat_ground\",\"accepted\":true,\"applied\":true,"
    "\"reason\":\"accepted\",\"correction_m\":0.005}}";
  check(ParseSonarObservation(aided, display, 1004));
  check(display.height_aid_enabled && display.height_aid_accepted && display.height_correction_m == .005);
  auto walking = aided;
  const auto at_scope = walking.find("stationary_stand_flat_ground");
  walking.replace(at_scope, std::string("stationary_stand_flat_ground").size(), "stand_walk_flat_ground");
  walking.insert(walking.size()-2, ",\"walking_enabled\":true,\"walking\":true,\"temporal_uncertainty_m\":0.002");
  check(ParseSonarObservation(walking, display, 1004));
  check(display.walking_aid_enabled && display.walking_aid_active && display.motion_uncertainty_m == .002);
  check(ParseSonarObservation(packet(view), display, 1004) && !display.height_aid_enabled);
  view.mount.beam_axis = {0, 0, 0};
  check(ParseSonarObservation(packet(view), display, 1005) && !display.mount_configured);
  std::cout << "sonar display source, mount, freshness and nulling passed\n";
}

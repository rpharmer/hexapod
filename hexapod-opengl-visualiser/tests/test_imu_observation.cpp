#include "visualiser/robot/imu_observation.hpp"
#include "visualiser/parsing/packet_dispatch.hpp"

#include <cstdlib>
#include <iostream>
#include <iterator>
#include <string>

int main(int argc, char** argv) {
  using visualiser::robot::ParseImuObservation;
  visualiser::robot::ImuObservationState state;
  if (argc == 2 && std::string(argv[1]) == "--validate-stdin") {
    const std::string incoming{std::istreambuf_iterator<char>{std::cin}, std::istreambuf_iterator<char>{}};
    if (!ParseImuObservation(incoming, state)) {
      std::cerr << "Producer packet rejected by display parser\n";
      return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
  }
  const std::string packet = R"({"type":"imu_observation","schema_version":1,
"sensor_id":"imu","frame":"sensor_unmapped","qualified_for_control":false,
"observer_id":"aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa","observer_sequence":1,
"observer_send_monotonic_ms":1000,"stale_after_ms":200,"round_trip_ms":10,
"source_stream_id":"bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb","source_epoch":1,
"provenance":"recorded","transport_state":"connected","peer_authenticated":true,
"age_basis":"host_receipt_plus_round_trip","fresh_mask":7,
"imu_raw_state":"fresh","imu_raw_age_upper_ms":30,"imu_raw_values":[0,0,9.8,0,0,-1,1,2,3],
"imu_quaternion_state":"fresh","imu_quaternion_age_upper_ms":40,"imu_quaternion_values":[0.9983,0,0,0],
"imu_euler_state":"fresh","imu_euler_age_upper_ms":50,"imu_euler_values":[0.1,0.2,-0.3],
"imu_barometer_state":"missing","imu_barometer_age_upper_ms":-1})";
  bool ok = true;
  const auto check = [&](bool condition, const char* message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; ok = false; }
  };
  check(ParseImuObservation(packet, state, 1000), "valid recorded display packet");
  check(state.provenance == "recorded" && state.values[0][5] == -1, "provenance and gyro sign preserved");
  check(state.values[1][0] != 1.0f, "quaternion not normalised");
  check(state.channelFresh(0, 1169) && !state.channelFresh(0, 1170), "local expiry without new packets");
  check(!state.channelFresh(0, 999) && !state.channelFresh(9, 1000), "clock regression/index fail closed");
  check(!ParseImuObservation(packet, state, 1001), "reordered duplicate observer packet rejected");
  const auto change = [&](std::string from, std::string to) {
    auto result = packet;
    result.replace(result.find(from), from.size(), to);
    return result;
  };
  for (const auto& bad : {
      change("\"qualified_for_control\":false", "\"qualified_for_control\":true"),
      change("sensor_unmapped", "body"), change("\"schema_version\":1", "\"schema_version\":2"),
      change("\"fresh_mask\":7", "\"fresh_mask\":15"),
      change("\"imu_raw_age_upper_ms\":30", "\"imu_raw_age_upper_ms\":-2"),
      change("\"round_trip_ms\":10", "\"round_trip_ms\":nan"),
      change("[0.1,0.2,-0.3]", "[0.1,0.2]"),
      change("\"peer_authenticated\":true", "\"peer_authenticated\":false")}) {
    visualiser::robot::ImuObservationState clean;
    check(!ParseImuObservation(bad, clean, 1001) && !clean.valid, "invalid packet rejected transactionally");
  }
  const auto newer = change("\"observer_sequence\":1", "\"observer_sequence\":2");
  check(ParseImuObservation(newer, state, 1001), "new sequence accepted");
  visualiser::robot::HexapodTelemetryState control;
  control.body_pose.valid = true;
  control.body_pose.position = {1, 2, 3};
  control.status.valid = true;
  control.status.active_mode = 3;
  std::map<std::uint32_t, visualiser::scene::EntityState> entities;
  visualiser::scene::TerrainPatchState terrain;
  const auto dispatched = visualiser::parsing::ParsePacket(packet, entities, terrain, control);
  check(dispatched.accepted && dispatched.packet_kind == "imu_observation", "modular dispatch accepts sensor packet");
  check(control.body_pose.position.x == 1 && control.status.active_mode == 3,
        "sensor packet cannot replace robot pose or runtime mode");
  auto previous = newer;
  previous.replace(previous.find("\"observer_send_monotonic_ms\":1000"),
                   std::string("\"observer_send_monotonic_ms\":1000").size(),
                   "\"observer_send_monotonic_ms\":999");
  previous.replace(previous.find("aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"), 32, "cccccccccccccccccccccccccccccccc");
  check(!ParseImuObservation(previous, state, 1001), "old observer cannot replace new state");
  check(!ParseImuObservation(packet, state, 999), "future publication clock rejected");
  return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

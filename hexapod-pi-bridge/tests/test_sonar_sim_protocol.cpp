#include "sonar_sim_protocol.hpp"
#include "hcsr04.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>
namespace s = hexapod_bridge::sonar;
void check(bool b) { if (!b) throw std::runtime_error("sonar simulation/mount policy"); }
int main() {
  s::SimQuery q, decoded; q.nonce = 42;
  check(s::decode_sim_query(&q, sizeof(q), decoded));
  check(!s::decode_sim_query(&q, sizeof(q)-1, decoded));
  q.version = 2; check(!s::decode_sim_query(&q, sizeof(q), decoded)); q.version = 1;
  q.reserved = 1; check(!s::decode_sim_query(&q, sizeof(q), decoded)); q.reserved = 0;
  q.position_m[0] = std::numeric_limits<float>::quiet_NaN();
  check(!s::decode_sim_query(&q, sizeof(q), decoded)); q.position_m[0] = 0;
  q.beam_axis[2] = 0; check(!s::decode_sim_query(&q, sizeof(q), decoded));
  s::Snapshot snap; snap.stream[0] = 1; snap.sequence = 1; snap.status = s::Status::Plausible;
  snap.pulse_ns = 1000000; snap.distance_m = snap.pulse_ns * snap.sound_speed_mps / 2e9;
  s::SimReply reply; auto bytes = s::response(42, snap);
  std::copy(bytes.begin(), bytes.end(), reply.observation.begin());
  s::Snapshot out;
  check(s::decode_sim_reply(&reply, sizeof(reply), 42, out));
  check(!s::decode_sim_reply(&reply, sizeof(reply), 43, out));
  s::ReceiverState receiver; check(receiver.accept(out, 100, 200));
  auto view = receiver.view(200); view.simulated = true; view.mount.configured = true;
  view.mount.position_m[2] = .1;
  const auto json = s::json(view);
  check(json.find("\"provenance\":\"simulated\"") != std::string::npos);
  check(json.find("\"beam_axis_body\":[0,0,-1]") != std::string::npos);
  view = receiver.view(300201);
  check(s::json(view).find("\"beam_distance_m\":null") != std::string::npos);
  using hexapod_bridge::hcsr04::parse_options;
  auto args = std::vector<std::string>{"--serve", "--continuous", "--confirm-level-converter",
    "--listen", "127.0.0.1", "--ca-file", "ca", "--server-cert", "cert", "--server-key", "key"};
  check(parse_options(args).continuous);
  for (auto bad : std::vector<std::vector<std::string>>{
    {"--continuous"}, {"--capture", "--continuous", "--confirm-level-converter"}}) {
    bool rejected = false; try { parse_options(bad); } catch (...) { rejected = true; } check(rejected);
  }
  args.insert(args.end(), {"--duration-s", "30"});
  bool rejected = false; try { parse_options(args); } catch (...) { rejected = true; } check(rejected);
  std::cout << "sonar mount, simulator protocol and continuous-service policy passed\n";
}

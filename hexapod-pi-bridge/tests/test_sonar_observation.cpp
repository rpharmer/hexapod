#include "sonar_observation.hpp"
#include "hcsr04.hpp"
#include <iostream>
#include <limits>

namespace s = hexapod_bridge::sonar;
namespace {
int count = 0;
void check(bool v) { ++count; if (!v) throw std::runtime_error("sonar check " + std::to_string(count)); }
template<class F> void rejects(F f) { bool rejected = false; try { f(); } catch (...) { rejected = true; } check(rejected); }
}
int main() {
    try {
        s::Snapshot p; p.stream[0] = 7; p.sequence = 1; p.pulse_ns = 1'028'908;
        p.distance_m = p.pulse_ns * p.sound_speed_mps / 2e9; p.status = s::Status::Plausible;
        check(s::valid(p));
        const auto q = s::query(1); uint64_t n = 0;
        check(s::decode_query(q, n) && n == 1);
        auto b = s::response(1, p); s::Snapshot decoded;
        check(s::decode_response(b, 1, decoded) && decoded.distance_m == p.distance_m);
        check(!s::decode_response(b, 2, decoded));
        const auto fence = s::subscribe(17);
        check(s::decode_subscribe(fence, n) && n == 17);
        check(!s::decode_query(fence, n));
        auto pushed = s::stream_response(17, p);
        check(s::decode_stream_response(pushed, n, decoded) && n == 17 && decoded.sequence == 1);
        check(!s::decode_response(pushed, 17, decoded));
        check(!s::decode_stream_response(b, n, decoded));
        s::ReceiverState stream_state;
        check(stream_state.accept(p, 1000, 2000, true));
        check(stream_state.view(2000).push_stream && stream_state.view(2000).fence_age_us == 1000);
        check(s::json(stream_state.view(2000)).find("\"request_round_trip_us\":null") != std::string::npos);
        check(stream_state.accept(p, 302001, 303001, true) && !stream_state.view(303001).fresh);
        auto delayed_push = p; ++delayed_push.sequence;
        check(stream_state.accept(delayed_push, 400000, 750000, true) && !stream_state.view(750000).fresh);
        ++delayed_push.sequence;
        check(stream_state.accept(delayed_push, 800000, 2000000, true) && !stream_state.view(2000000).fresh);
        ++delayed_push.sequence;
        check(stream_state.accept(delayed_push, 2010000, 2020000, true) && stream_state.view(2020000).fresh);
        for (size_t at : {0U, 4U, 5U, 6U, 7U, 73U}) { auto bad = b; bad[at] ^= 8; check(!s::decode_response(bad, 1, decoded)); }
        auto short_b = b; short_b.pop_back(); check(!s::decode_response(short_b, 1, decoded));
        auto long_b = b; long_b.push_back(0); check(!s::decode_response(long_b, 1, decoded));
        for (double v : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -1.0, 5.0}) {
            auto bad = p; bad.distance_m = v; check(!s::valid(bad)); rejects([&] { s::response(1, bad); });
        }
        auto mismatch = p; mismatch.pulse_ns++; check(!s::valid(mismatch));
        auto fault = p; fault.status = s::Status::NoEcho; check(!s::valid(fault));
        fault.distance_m = 0; fault.pulse_ns = 0; check(s::valid(fault));
        s::ReceiverState state;
        check(state.view(0).health == "waiting");
        check(state.accept(p, 1000, 2000));
        check(state.view(2000).fresh && state.view(2000).age_upper_us == 1000);
        check(state.view(302001).health == "stale");
        // Duplicate replies cannot refresh an old sequence, even if source lies about age.
        check(state.accept(p, 302001, 303001));
        check(!state.view(303001).fresh);
        auto changed = p; changed.pulse_ns += 10; changed.distance_m = changed.pulse_ns * 343 / 2e9;
        check(!state.accept(changed, 303001, 304001));
        auto old = p; old.sequence = 0; check(!state.accept(old, 303001, 304001));
        auto stream = p; stream.stream[0]++; check(!state.accept(stream, 303001, 304001));
        check(!state.accept(p, 303001, 302001));
        auto slow = p; check(!state.accept(slow, 1, s::kMaxReplyUs + 2));
        s::ReceiverState delayed_state;
        check(delayed_state.accept(p, 1, 350001));
        check(delayed_state.view(350001).health == "stale" && !delayed_state.view(350001).fresh);
        check(s::json(delayed_state.view(350001)).find("\"beam_distance_m\":null") != std::string::npos);
        auto recovered = p; ++recovered.sequence;
        check(delayed_state.accept(recovered, 400001, 410001) && delayed_state.view(410001).fresh);
        ++fault.sequence; check(state.accept(fault, 304001, 305001));
        check(state.view(305001).health == "fault");
        check(s::json(state.view(305001)).find("\"beam_distance_m\":null") != std::string::npos);
        state.disconnect(); check(state.view(305001).health == "disconnected");
        check(!state.accept(p, 306001, 307001));
        check(s::json(state.view(305001)).find("\"qualified_for_control\":false") != std::string::npos);
        s::ReceiverState stop_state; fault.status = s::Status::Stopped;
        check(stop_state.accept(fault, 1, 2) && stop_state.view(2).health == "stopped");
        s::ReceiverState stale_state; p.age_us = s::kFreshAgeUs;
        check(stale_state.accept(p, 1, 2) && !stale_state.view(2).fresh);
        auto forged = stale_state.view(2); forged.fresh = true; forged.health = "fresh_unqualified";
        check(s::json(forged).find("\"beam_distance_m\":null") != std::string::npos);
        namespace hc = hexapod_bridge::hcsr04;
        rejects([] { hc::parse_options({"--serve"}); });
        rejects([] { hc::parse_options({"--serve", "--confirm-level-converter"}); });
        rejects([] { hc::parse_options({"--port", "9874"}); });
        auto opts = hc::parse_options({"--serve", "--confirm-level-converter", "--listen", "127.0.0.1",
            "--ca-file", "a", "--server-cert", "b", "--server-key", "c"});
        check(opts.mode == hc::Mode::Serve && opts.network.port == 9874);
        std::cout << count << " sonar protocol/freshness checks passed\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

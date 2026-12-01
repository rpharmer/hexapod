#include "hcsr04.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace hc = hexapod_bridge::hcsr04;
namespace {
int checks = 0;
void require(bool okay, const char* message) {
    ++checks;
    if (!okay) throw std::runtime_error(message);
}
template<typename Function> void rejects(Function function, const char* message) {
    bool rejected = false;
    try { function(); } catch (const std::exception&) { rejected = true; }
    require(rejected, message);
}
struct Delivery { int64_t receipt; std::vector<hc::Edge> events; };
struct Fake final : hc::Backend {
    int64_t time{1'000'000'000};
    std::deque<Delivery> deliveries;
    std::vector<std::pair<int64_t, bool>> trigger;
    bool high{false}, stuck_before{false}, stuck_after{false}, fail_wait{false};
    int64_t extra_trigger_delay{0}, read_lag_ns{0};
    int64_t now_ns() override { return time; }
    void wait_until(int64_t deadline) override {
        if (fail_wait && high) throw std::runtime_error("injected timer failure");
        time = std::max(time, deadline);
    }
    void set_trigger(bool level) override {
        trigger.emplace_back(time, level);
        high = level;
        if (level) time += extra_trigger_delay;
    }
    bool echo_high() override { return trigger.size() <= 1 ? stuck_before : stuck_after; }
    std::vector<hc::Edge> read_edges(int64_t deadline) override {
        if (!deliveries.empty() && deliveries.front().receipt <= deadline) {
            auto delivery = deliveries.front();
            deliveries.pop_front();
            time = std::max(time, delivery.receipt) + read_lag_ns;
            return delivery.events;
        }
        time = std::max(time, deadline);
        return {};
    }
    void pulse(int64_t width = 800'000, uint32_t seq = 1) {
        const auto rise = time + 500'000;
        deliveries.push_back({rise + width + 200'000,
                              {{rise, true, seq, seq}, {rise + width, false, seq + 1, seq + 1}}});
    }
};
hc::Result measure(Fake& io) { hc::Sampler sampler; return sampler.measure(io, [] { return false; }); }

void measurements() {
    Fake io;
    io.pulse();
    const auto result = measure(io);
    require(result.valid(), "valid pulse was rejected");
    require(std::abs(*result.beam_distance_m - 0.1372) < 1e-12, "incorrect metre conversion");
    require(*result.pulse_ns == 800'000, "used receipt interval instead of kernel edge interval");
    require(!io.high && io.trigger.size() == 3, "trigger not returned low");
    const auto json = hc::result_json(result, {}, "synthetic", 1, 1791746229356097852LL);
    require(json.find("\"qualified_for_control\":false") != std::string::npos, "result was promoted");
    require(json.find("1791746229356097852") != std::string::npos, "nanosecond timestamp was rounded");
    require(json.find("\"timing_qualified\":false") != std::string::npos, "kernel timestamp was overclaimed");
    auto nonfinite = result;
    nonfinite.beam_distance_m = std::numeric_limits<double>::infinity();
    rejects([&] { hc::result_json(nonfinite, {}, "synthetic", 1, 0); }, "non-finite JSON was emitted");

    Fake absent;
    const auto timeout = measure(absent);
    require(timeout.status == "no_echo" && !timeout.beam_distance_m &&
            absent.time == 1'030'000'000, "missing echo not bounded/null");
    Fake fall_missing;
    fall_missing.deliveries.push_back({1'001'000'000, {{1'000'500'000, true, 1, 1}}});
    require(measure(fall_missing).status == "missing_falling_edge", "missing fall was not classified");
    Fake stuck;
    stuck.stuck_before = true;
    require(measure(stuck).status == "echo_high_before_trigger" && stuck.trigger.size() == 1,
            "trigger sent to stuck-high echo");
    Fake stuck_after;
    stuck_after.stuck_after = true;
    stuck_after.pulse();
    require(measure(stuck_after).status == "echo_high_after_pulse", "stuck-high after pulse accepted");
    for (const auto width : {50'000LL, 29'000'000LL}) {
        Fake invalid;
        invalid.pulse(width);
        const auto measured = measure(invalid);
        require(measured.status == "pulse_outside_nominal_range" && !measured.beam_distance_m,
                "impossible pulse rescued or reused");
    }
    Fake delayed_trigger;
    delayed_trigger.extra_trigger_delay = 2'000'000;
    require(measure(delayed_trigger).status == "trigger_command_timing_unqualified" && !delayed_trigger.high,
            "delayed trigger command accepted or left high");
    Fake throwing;
    throwing.fail_wait = true;
    rejects([&] { measure(throwing); }, "timer exception was hidden");
    require(!throwing.high, "timer failure left trigger high");
    Fake cancelled;
    hc::Sampler cancel_sampler;
    require(cancel_sampler.measure(cancelled, [] { return true; }).status == "stopped" &&
            cancelled.trigger.empty(), "cancelled acquisition toggled GPIO");
}

void events_and_cadence() {
    Fake startup;
    hc::Sampler startup_sampler;
    startup.deliveries.push_back({1'002'000'000,
                                 {{1'000'500'000, true, 1, 1}, {1'001'300'000, false, 2, 2}}});
    const auto settling = startup_sampler.settle_startup(startup, [] { return false; });
    require(settling.status == "startup_edges_drained" && !settling.beam_distance_m &&
            settling.edges.size() == 2 && startup.time == 1'100'000'000 &&
            startup.trigger.size() == 1 && !startup.trigger[0].second,
            "startup handover pulse was lost, converted or overlapped with a requested pulse");
    startup.pulse(800'000, 3);
    require(startup_sampler.measure(startup, [] { return false; }).valid(),
            "startup drain did not preserve next event sequence");
    Fake quiet;
    hc::Sampler quiet_sampler;
    require(quiet_sampler.settle_startup(quiet, [] { return false; }).status == "startup_quiet",
            "quiet startup was incorrectly rejected");
    Fake stuck_start;
    stuck_start.stuck_before = true;
    hc::Sampler stuck_sampler;
    rejects([&] { stuck_sampler.settle_startup(stuck_start, [] { return false; }); },
            "stuck startup echo was ignored");
    // The temporary converter path must not turn startup faults into a range.
    // These are portable backend checks, not electrical or Linux cleanup proof.
    for (const auto& edges : std::vector<std::vector<hc::Edge>>{
             {{1'000'500'000, true, 2, 2}}, // Missing first event.
             {{1'000'500'000, true, 1, 2}}, // Per-line counter mismatch.
             {{1'000'500'000, true, 1, 1}, {1'000'500'000, false, 2, 2}},
             {{1'101'000'000, true, 1, 1}}}) { // Future timestamp.
        Fake invalid_start;
        hc::Sampler invalid_sampler;
        invalid_start.deliveries.push_back({1'002'000'000, edges});
        rejects([&] { invalid_sampler.settle_startup(invalid_start, [] { return false; }); },
                "invalid startup events were accepted");
        require(!invalid_start.high && invalid_start.trigger.size() == 1,
                "startup fault requested a HIGH pulse");
    }
    Fake noisy_start;
    hc::Sampler noisy_sampler;
    for (uint32_t batch = 0; batch < 3; ++batch) {
        std::vector<hc::Edge> edges;
        for (uint32_t i = 0; i < 32; ++i) {
            const auto sequence = batch * 32 + i + 1;
            edges.push_back({1'000'500'000 + sequence, sequence % 2 == 1,
                             sequence, sequence});
        }
        noisy_start.deliveries.push_back({1'002'000'000, edges});
    }
    rejects([&] { noisy_sampler.settle_startup(noisy_start, [] { return false; }); },
            "excessive startup noise was unbounded");
    require(!noisy_start.high && noisy_start.trigger.size() == 1,
            "noisy startup requested a HIGH pulse");
    for (const bool immediate : {true, false}) {
        Fake stop_start;
        hc::Sampler stop_sampler;
        const auto stopped = stop_sampler.settle_startup(stop_start, [&] {
            return immediate || stop_start.time >= 1'020'000'000;
        });
        require(stopped.status == "stopped" && !stopped.beam_distance_m,
                "cancelled startup produced a range");
        require(!stop_start.high && stop_start.trigger.size() == 1 &&
                stop_start.time <= 1'020'000'000,
                "startup cancellation was late or requested HIGH");
    }
    const std::vector<std::pair<std::vector<hc::Edge>, std::string>> cases{
        {{{1'000'500'000, false, 1, 1}}, "unexpected_edge_order"},
        {{{1'000'500'000, true, 1, 1}, {1'000'700'000, true, 2, 2}}, "unexpected_edge_order"},
        {{{1'000'500'000, true, 1, 1}, {1'000'500'000, false, 2, 2}}, "event_loss_or_order_error"},
        {{{1'000'500'000, true, 2, 2}}, "event_loss_or_order_error"},
        {{{1'000'500'000, true, 1, 2}}, "event_loss_or_order_error"},
        {{{999'000'000, true, 1, 1}}, "stale_edge_before_trigger"},
        {{{1'031'000'000, true, 1, 1}}, "late_event_or_delivery"},
        {{{1'000'500'000, true, 1, 1}, {1'001'300'000, false, 2, 2},
          {1'001'400'000, true, 3, 3}}, "unexpected_edge_order"},
    };
    for (const auto& entry : cases) {
        Fake io;
        io.deliveries.push_back({1'002'000'000, entry.first});
        const auto result = measure(io);
        require(result.status == entry.second && !result.beam_distance_m,
                "invalid edge batch produced distance");
    }
    Fake idle;
    idle.deliveries.push_back({idle.time, {{idle.time - 100, true, 1, 1}}});
    require(measure(idle).status == "unexpected_idle_edges" && idle.trigger.size() == 1,
            "idle noise was attached to a fresh trigger");
    Fake huge;
    huge.deliveries.push_back({huge.time, std::vector<hc::Edge>(33)});
    rejects([&] { measure(huge); }, "unbounded backend batch accepted");
    Fake delayed;
    delayed.pulse();
    delayed.read_lag_ns = 35'000'000;
    require(measure(delayed).status == "late_event_or_delivery", "late delivery was accepted");

    Fake recovery;
    hc::Sampler recovering_sampler;
    recovery.deliveries.push_back({1'002'000'000,
                                  {{1'000'500'000, false, 1, 1}, {1'001'300'000, true, 2, 2}}});
    require(recovering_sampler.measure(recovery, [] { return false; }).status == "unexpected_edge_order",
            "bad edge order was hidden");
    recovery.deliveries.push_back({1'102'000'000,
                                  {{1'100'500'000, true, 3, 3}, {1'101'300'000, false, 4, 4}}});
    require(recovering_sampler.measure(recovery, [] { return false; }).valid(),
            "rejected batch caused persistent sequence-gap cascade");
    Fake gap_recovery;
    hc::Sampler gap_sampler;
    gap_recovery.deliveries.push_back({1'002'000'000,
                                      {{1'000'500'000, true, 3, 3}, {1'001'300'000, false, 4, 4}}});
    require(gap_sampler.measure(gap_recovery, [] { return false; }).status == "event_loss_or_order_error",
            "lost events were accepted");
    gap_recovery.deliveries.push_back({1'102'000'000,
                                      {{1'100'500'000, true, 5, 5}, {1'101'300'000, false, 6, 6}}});
    require(gap_sampler.measure(gap_recovery, [] { return false; }).valid(), "lost-event recovery failed");

    Fake io;
    hc::Sampler sampler;
    io.pulse();
    require(sampler.measure(io, [] { return false; }).valid(), "first pulse failed");
    // Schedule relative to the next allowed start, not receipt of the first reading.
    io.deliveries.push_back({1'102'000'000,
                            {{1'100'500'000, true, 3, 3}, {1'101'300'000, false, 4, 4}}});
    require(sampler.measure(io, [] { return false; }).valid(), "second pulse failed");
    const auto highs = [&] {
        std::vector<int64_t> result;
        for (const auto& transition : io.trigger) if (transition.second) result.push_back(transition.first);
        return result;
    }();
    require(highs.size() == 2 && highs[1] - highs[0] >= 100'000'000, "ping spacing violated");
    io.time += 1'000'000'000; // A slow logger must not cause catch-up bursts.
    io.pulse(800'000, 5);
    require(sampler.measure(io, [] { return false; }).valid(), "late resumed pulse failed");
    const auto empty = sampler.measure(io, [] { return false; });
    require(empty.status == "no_echo" && !empty.beam_distance_m, "old valid distance reused");
}

void selection_and_options() {
    hc::ChipInfo rp1{"/dev/gpiochip4", "pinctrl-rp1", {{17, "GPIO17"}, {27, "GPIO27"}}};
    const std::string model = "Raspberry Pi 5 Model B Rev 1.0";
    auto selection = hc::select_pi5_gpio(model, {{"/dev/gpiochip0", "other", {}}, rp1});
    require(selection.path == "/dev/gpiochip4" && selection.trigger_offset == 17 && selection.echo_offset == 27,
            "wrong GPIO controller selected");
    rp1.path = "/dev/gpiochip0";
    require(hc::select_pi5_gpio(model, {rp1}).path == rp1.path, "controller renumbering broke selection");
    rejects([&] { hc::select_pi5_gpio("Raspberry Pi 4 Model B", {rp1}); }, "wrong platform accepted");
    rejects([&] { hc::select_pi5_gpio(model, {}); }, "missing controller accepted");
    rejects([&] { hc::select_pi5_gpio(model, {rp1, rp1}); }, "ambiguous controller accepted");
    for (int condition = 0; condition < 5; ++condition) {
        auto invalid = rp1;
        if (condition == 0) invalid.lines[0].used = true;
        if (condition == 1) invalid.lines[1].output = true;
        if (condition == 2) invalid.lines[1].active_low = true;
        if (condition == 3) invalid.lines.pop_back();
        if (condition == 4) invalid.lines.push_back(invalid.lines[0]);
        rejects([&] { hc::select_pi5_gpio(model, {invalid}); }, "unsafe line mapping accepted");
    }
    require(hc::parse_options({}).mode == hc::Mode::DryRun, "default enabled hardware");
    require(hc::parse_options({"--preflight"}).mode == hc::Mode::Preflight, "preflight mode failed");
    require(hc::parse_options({"--idle-check", "--confirm-level-converter"}).mode == hc::Mode::IdleCheck,
            "explicit idle check failed");
    const auto capture = hc::parse_options({"--capture", "--confirm-level-converter", "--duration-s", "10"});
    require(capture.mode == hc::Mode::Capture && capture.duration_s == 10, "explicit capture mode failed");
    for (const auto& arguments : std::vector<std::vector<std::string>>{
        {"--capture"}, {"--idle-check"}, {"--idle-check", "--capture", "--confirm-level-converter"},
        {"--capture", "--preflight"}, {"--duration-s", "0"},
        {"--duration-s", "301"}, {"--duration-s", "1.5"}, {"--period-ms", "60"},
        {"--period-ms", "100junk"}, {"--sound-speed-mps", "nan"},
        {"--sound-speed-mps", "500"}, {"--gpio-chip", "/dev/ttyAMA0"},
        {"--gpio-chip", "/dev/gpiochip0/../gpiochip1"}, {"--trigger-gpio", "14"},
        {"--period-ms", "100", "--period-ms", "200"}, {"--period-ms"}})
        rejects([&] { hc::parse_options(arguments); }, "unsafe CLI option accepted");
    require(hc::json_string("quote\"\n\\") == "\"quote\\\"\\u000a\\\\\"", "bad JSON string escaping");
}
}

int main() {
    try {
        measurements();
        events_and_cadence();
        selection_and_options();
        std::cout << checks << " HC-SR04 software-only checks passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "HC-SR04 test failed: " << error.what() << '\n';
        return 1;
    }
}

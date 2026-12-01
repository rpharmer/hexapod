#include "hcsr04.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace hexapod_bridge::hcsr04 {

void Settings::validate() const {
    if (period_ns < 100'000'000 || period_ns > 1'000'000'000 ||
        timeout_ns != 30'000'000 || trigger_hold_ns != 20'000 ||
        !std::isfinite(sound_speed_mps) || sound_speed_mps < 300 || sound_speed_mps > 370)
        throw std::invalid_argument("unsupported HC-SR04 timing or sound-speed settings");
}

Sampler::Sampler(Settings settings) : settings_(settings) { settings_.validate(); }

bool Sampler::check_edge(const Edge& edge) {
    const bool okay = edge.timestamp_ns >= 0 && edge.timestamp_ns > last_edge_ns_ &&
        edge.seqno == static_cast<uint32_t>(last_seq_ + 1) &&
        edge.line_seqno == static_cast<uint32_t>(last_line_seq_ + 1);
    last_seq_ = edge.seqno;
    last_line_seq_ = edge.line_seqno;
    last_edge_ns_ = edge.timestamp_ns;
    return okay;
}

Result Sampler::settle_startup(Backend& io, const std::function<bool()>& stopping) {
    Result result;
    io.set_trigger(false);
    const auto deadline = io.now_ns() + settings_.period_ns;
    while (io.now_ns() < deadline && !stopping())
        io.wait_until(std::min(deadline, io.now_ns() + 10'000'000));
    result.status = stopping() ? "stopped" : "startup_quiet";
    if (!stopping()) {
        for (;;) {
            const auto events = io.read_edges(io.now_ns());
            if (events.size() > 32) throw std::runtime_error("backend exceeded edge batch bound");
            if (events.empty()) break;
            if (result.edges.size() + events.size() > 64)
                throw std::runtime_error("excessive startup echo noise");
            for (const auto& edge : events) {
                if (!check_edge(edge) || edge.timestamp_ns > io.now_ns())
                    throw std::runtime_error("lost, unordered or future startup echo event");
                result.edges.push_back(edge);
            }
        }
        if (io.echo_high()) throw std::runtime_error("echo remains HIGH after startup settling");
        if (!result.edges.empty()) result.status = "startup_edges_drained";
    }
    result.receipt_ns = io.now_ns();
    next_attempt_ns_ = result.receipt_ns;
    return result;
}

Result Sampler::measure(Backend& io, const std::function<bool()>& stopping) {
    Result result;
    auto finish = [&](const std::string& status) {
        result.status = status;
        result.receipt_ns = io.now_ns();
        return result;
    };
    // Explicitly no catch-up bursts, even after a slow consumer or late event.
    while (io.now_ns() < next_attempt_ns_ && !stopping())
        io.wait_until(std::min(next_attempt_ns_, io.now_ns() + 10'000'000));
    if (stopping()) return finish("stopped");
    next_attempt_ns_ = io.now_ns() + settings_.period_ns;
    io.set_trigger(false);

    const auto idle = io.read_edges(io.now_ns());
    if (idle.size() > 32) throw std::runtime_error("backend exceeded edge batch bound");
    if (!idle.empty()) {
        result.edges = idle;
        bool ordered = true;
        for (const auto& edge : idle) ordered = check_edge(edge) && ordered;
        return finish(ordered ? "unexpected_idle_edges" : "event_loss_or_order_error");
    }
    if (io.echo_high()) return finish("echo_high_before_trigger");
    result.trigger_start_ns = io.now_ns();
    // The main GPIO owner also forces LOW during stack unwinding and shutdown.
    try {
        io.set_trigger(true);
        io.wait_until(io.now_ns() + settings_.trigger_hold_ns);
        io.set_trigger(false);
    } catch (...) {
        try { io.set_trigger(false); } catch (...) {}
        throw;
    }
    result.trigger_end_ns = io.now_ns();
    if (stopping()) return finish("stopped");
    const auto command_duration = result.trigger_end_ns - result.trigger_start_ns;
    if (command_duration < settings_.trigger_hold_ns || command_duration > 1'000'000)
        return finish("trigger_command_timing_unqualified");

    const int64_t deadline = result.trigger_start_ns + settings_.timeout_ns;
    while (!stopping() && io.now_ns() <= deadline) {
        const auto events = io.read_edges(deadline);
        if (events.size() > 32) throw std::runtime_error("backend exceeded edge batch bound");
        if (events.empty()) break;
        // Consume sequence state for ALL delivered events, even a rejected pulse.
        // Otherwise dropping the rest of a batch creates a permanent false-gap cascade.
        bool ordered = true, stale = false, late = io.now_ns() > deadline;
        for (const auto& edge : events) {
            ordered = check_edge(edge) && ordered;
            stale = edge.timestamp_ns < result.trigger_start_ns || stale;
            late = edge.timestamp_ns > deadline || late;
        }
        if (result.edges.size() + events.size() > 64)
            return finish("excessive_edge_noise");
        result.edges.insert(result.edges.end(), events.begin(), events.end());
        if (!ordered) return finish("event_loss_or_order_error");
        if (stale) return finish("stale_edge_before_trigger");
        if (late) return finish("late_event_or_delivery");
        // Validate the entire delivery batch before accepting a pulse.
        for (const auto& edge : events) {
            if (edge.rising) {
                if (result.rise_ns || result.fall_ns) return finish("unexpected_edge_order");
                result.rise_ns = edge.timestamp_ns;
            } else {
                if (!result.rise_ns || result.fall_ns) return finish("unexpected_edge_order");
                result.fall_ns = edge.timestamp_ns;
            }
        }
        if (result.fall_ns) {
            if (io.echo_high()) return finish("echo_high_after_pulse");
            const auto width = *result.fall_ns - *result.rise_ns;
            result.pulse_ns = width;
            const double distance = static_cast<double>(width) * settings_.sound_speed_mps / 2e9;
            if (!std::isfinite(distance) || distance < 0.02 || distance > 4.0)
                return finish("pulse_outside_nominal_range");
            result.beam_distance_m = distance;
            return finish("pulse_plausible_unqualified");
        }
    }
    return finish(stopping() ? "stopped" : result.rise_ns ? "missing_falling_edge" : "no_echo");
}

Selection select_pi5_gpio(const std::string& model, const std::vector<ChipInfo>& chips) {
    if (model.rfind("Raspberry Pi 5 ", 0) != 0)
        throw std::invalid_argument("HC-SR04 GPIO acquisition requires Raspberry Pi 5");
    std::optional<Selection> selected;
    for (const auto& chip : chips) {
        if (chip.label != "pinctrl-rp1") continue;
        if (!gpio_chip_path(chip.path)) throw std::invalid_argument("invalid RP1 chip path");
        std::optional<LineInfo> trigger, echo;
        for (const auto& line : chip.lines) {
            if (line.name == "GPIO17") {
                if (trigger) throw std::invalid_argument("ambiguous GPIO17 name");
                trigger = line;
            }
            if (line.name == "GPIO27") {
                if (echo) throw std::invalid_argument("ambiguous GPIO27 name");
                echo = line;
            }
        }
        if (!trigger || !echo) throw std::invalid_argument("RP1 header GPIO17/27 names missing");
        if (trigger->offset == echo->offset || trigger->used || echo->used ||
            trigger->output || echo->output || trigger->active_low || echo->active_low)
            throw std::invalid_argument("GPIO17/27 busy, output-configured or inverted");
        if (selected) throw std::invalid_argument("multiple RP1 GPIO controllers; select explicitly");
        selected = Selection{chip.path, trigger->offset, echo->offset};
    }
    if (!selected) throw std::invalid_argument("no accessible pinctrl-rp1 GPIO controller");
    return *selected;
}

bool gpio_chip_path(const std::string& path) {
    const std::string prefix = "/dev/gpiochip";
    if (path.rfind(prefix, 0) != 0 || path.size() <= prefix.size()) return false;
    for (size_t i = prefix.size(); i < path.size(); ++i)
        if (path[i] < '0' || path[i] > '9') return false;
    return true;
}

namespace {
double number(const std::string& value) {
    size_t consumed = 0;
    const double result = std::stod(value, &consumed);
    if (consumed != value.size() || !std::isfinite(result))
        throw std::invalid_argument("expected a finite numeric option");
    return result;
}
}

Options parse_options(const std::vector<std::string>& arguments) {
    Options options;
    bool mode_seen = false;
    bool network_seen = false;
    std::vector<std::string> seen;
    for (size_t i = 0; i < arguments.size(); ++i) {
        const auto& arg = arguments[i];
        for (const auto& earlier : seen)
            if (earlier == arg) throw std::invalid_argument("duplicate option: " + arg);
        seen.push_back(arg);
        if (arg == "--help") { options.help = true; continue; }
        if (arg == "--continuous") { options.continuous = true; continue; }
        if (arg == "--confirm-level-converter") { options.confirm_level_converter = true; continue; }
        if (arg == "--capture" || arg == "--preflight" || arg == "--idle-check" || arg == "--serve") {
            if (mode_seen) throw std::invalid_argument("capture, preflight and idle-check are mutually exclusive");
            options.mode = arg == "--capture" ? Mode::Capture :
                arg == "--preflight" ? Mode::Preflight : arg == "--serve" ? Mode::Serve : Mode::IdleCheck;
            mode_seen = true;
            continue;
        }
        if (arg != "--duration-s" && arg != "--period-ms" &&
            arg != "--sound-speed-mps" && arg != "--gpio-chip" && arg != "--listen" &&
            arg != "--port" && arg != "--ca-file" && arg != "--server-cert" && arg != "--server-key")
            throw std::invalid_argument("unknown option: " + arg);
        if (++i >= arguments.size()) throw std::invalid_argument("missing option value: " + arg);
        if (arg == "--listen" || arg == "--port" || arg == "--ca-file" ||
            arg == "--server-cert" || arg == "--server-key") network_seen = true;
        const auto& value = arguments[i];
        if (arg == "--listen") options.network.host = value;
        else if (arg == "--ca-file") options.network.ca = value;
        else if (arg == "--server-cert") options.network.cert = value;
        else if (arg == "--server-key") options.network.key = value;
        else if (arg == "--port") {
            const auto port = number(value);
            if (port < 1 || port > 65535 || std::floor(port) != port) throw std::invalid_argument("invalid sonar port");
            options.network.port = static_cast<uint16_t>(port);
        } else if (arg == "--gpio-chip") {
            if (!gpio_chip_path(value)) throw std::invalid_argument("expected /dev/gpiochipN");
            options.gpio_chip = value;
        } else {
            const double parsed = number(value);
            if (arg == "--duration-s") {
                if (parsed < 1 || parsed > 300 || std::floor(parsed) != parsed)
                    throw std::invalid_argument("duration must be an integer in 1..300 seconds");
                options.duration_s = static_cast<int>(parsed);
            } else if (arg == "--period-ms") {
                if (parsed < 100 || parsed > 1000 || std::floor(parsed) != parsed)
                    throw std::invalid_argument("period must be an integer in 100..1000 ms");
                options.settings.period_ns = static_cast<int64_t>(parsed) * 1'000'000;
            } else options.settings.sound_speed_mps = parsed;
        }
    }
    options.settings.validate();
    if (options.continuous && (options.mode != Mode::Serve ||
        std::find(seen.begin(), seen.end(), "--duration-s") != seen.end()))
        throw std::invalid_argument("--continuous requires --serve and excludes --duration-s");
    if ((options.mode == Mode::Capture || options.mode == Mode::IdleCheck || options.mode == Mode::Serve) &&
        !options.confirm_level_converter && !options.help)
        throw std::invalid_argument("GPIO request requires --confirm-level-converter (3.3 V Echo wiring)");
    if (!options.help && options.mode == Mode::Serve &&
        (options.network.host.empty() || options.network.ca.empty() ||
         options.network.cert.empty() || options.network.key.empty()))
        throw std::invalid_argument("serve requires explicit --listen, --ca-file, --server-cert and --server-key");
    if (options.mode != Mode::Serve && (network_seen || !options.network.host.empty() || !options.network.ca.empty() ||
        !options.network.cert.empty() || !options.network.key.empty() || options.network.port != 9874))
        throw std::invalid_argument("sonar TLS options require --serve");
    return options;
}

std::string json_string(const std::string& value) {
    std::ostringstream out;
    out << '"';
    for (const unsigned char character : value) {
        if (character == '"' || character == '\\') out << '\\' << character;
        else if (character < 0x20 || character >= 0x7f)
            out << "\\u00" << std::hex << std::setw(2) << std::setfill('0') << unsigned(character) << std::dec;
        else out << character;
    }
    out << '"';
    return out.str();
}

std::string result_json(const Result& r, const Settings& settings, const std::string& stream,
                        uint64_t sequence, int64_t unix_ns) {
    settings.validate();
    if (r.beam_distance_m && !std::isfinite(*r.beam_distance_m))
        throw std::invalid_argument("non-finite range cannot be serialized");
    std::ostringstream out;
    out << std::setprecision(12) << "{\"schema_version\":1,\"format\":\"hexapod_hcsr04_acquisition\","
        << "\"record\":\"sample\",\"stream_id\":" << json_string(stream)
        << ",\"sample_sequence\":" << sequence << ",\"epoch\":1,\"frame\":\"sensor_unmapped\","
        << "\"qualified_for_control\":false,\"measurement\":\"ultrasonic_beam_distance\","
        << "\"status\":" << json_string(r.status) << ",\"pulse_plausible\":" << (r.valid() ? "true" : "false")
        << ",\"receipt_monotonic_ns\":" << r.receipt_ns << ",\"receipt_unix_ns\":" << unix_ns
        << ",\"trigger_start_monotonic_ns\":" << r.trigger_start_ns
        << ",\"trigger_end_monotonic_ns\":" << r.trigger_end_ns
        << ",\"edge_clock\":\"kernel_clock_monotonic\",\"timing_qualified\":false,\"rise_monotonic_ns\":";
    if (r.rise_ns) out << *r.rise_ns; else out << "null";
    out << ",\"fall_monotonic_ns\":";
    if (r.fall_ns) out << *r.fall_ns; else out << "null";
    out << ",\"pulse_ns\":";
    if (r.pulse_ns) out << *r.pulse_ns; else out << "null";
    out << ",\"beam_distance_m\":";
    if (r.valid() && r.beam_distance_m) out << *r.beam_distance_m; else out << "null";
    out << ",\"sound_speed_mps\":" << settings.sound_speed_mps
        << ",\"sound_speed_source\":\"configured_assumption_not_air_temperature_measurement\",\"edges\":[";
    for (size_t i = 0; i < r.edges.size(); ++i) {
        const auto& e = r.edges[i];
        if (i) out << ',';
        out << "{\"timestamp_ns\":" << e.timestamp_ns << ",\"rising\":" << (e.rising ? "true" : "false")
            << ",\"seqno\":" << e.seqno << ",\"line_seqno\":" << e.line_seqno << '}';
    }
    out << "]}";
    return out.str();
}

} // namespace hexapod_bridge::hcsr04

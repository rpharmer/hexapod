#include "hcsr04.hpp"
#include "sonar_tls_service.hpp"

#include <linux/gpio.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>

namespace hc = hexapod_bridge::hcsr04;
namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }

int64_t clock_ns(clockid_t clock) {
    timespec stamp{};
    if (clock_gettime(clock, &stamp)) throw std::runtime_error("clock_gettime failed");
    return stamp.tv_sec * 1'000'000'000LL + stamp.tv_nsec;
}
std::string small_file(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    char buffer[256]{};
    in.read(buffer, sizeof(buffer));
    std::string value(buffer, static_cast<size_t>(in.gcount()));
    value = value.substr(0, value.find('\0'));
    while (!value.empty() && (value.back() == '\n' || value.back() == '\r')) value.pop_back();
    return value;
}
struct Fd {
    int value;
    explicit Fd(int descriptor) : value(descriptor) {}
    ~Fd() { if (value >= 0) close(value); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
};
void checked_ioctl(int fd, unsigned long command, void* argument, const char* operation) {
    if (ioctl(fd, command, argument))
        throw std::runtime_error(std::string(operation) + ": " + std::strerror(errno));
}
std::unique_ptr<Fd> open_chip(const std::string& path) {
    if (!hc::gpio_chip_path(path)) throw std::runtime_error("invalid GPIO chip path");
    // O_NOFOLLOW prevents a selected device path from redirecting to another device.
    auto fd = std::make_unique<Fd>(open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
    if (fd->value < 0) throw std::runtime_error("cannot open " + path + ": " + std::strerror(errno));
    struct stat info{};
    if (fstat(fd->value, &info) || !S_ISCHR(info.st_mode))
        throw std::runtime_error("GPIO chip is not a character device");
    return fd;
}
hc::ChipInfo inspect_chip(const std::string& path) {
    auto fd = open_chip(path);
    gpiochip_info chip{};
    checked_ioctl(fd->value, GPIO_GET_CHIPINFO_IOCTL, &chip, "GPIO chip metadata");
    hc::ChipInfo result{path, std::string(chip.label, strnlen(chip.label, sizeof(chip.label))), {}};
    if (result.label != "pinctrl-rp1") return result;
    if (chip.lines < 28 || chip.lines > 256) throw std::runtime_error("unexpected RP1 line count");
    for (uint32_t offset = 0; offset < chip.lines; ++offset) {
        gpio_v2_line_info line{};
        line.offset = offset;
        checked_ioctl(fd->value, GPIO_V2_GET_LINEINFO_IOCTL, &line, "GPIO v2 line metadata");
        result.lines.push_back({offset, std::string(line.name, strnlen(line.name, sizeof(line.name))),
            bool(line.flags & GPIO_V2_LINE_FLAG_USED), bool(line.flags & GPIO_V2_LINE_FLAG_OUTPUT),
            bool(line.flags & GPIO_V2_LINE_FLAG_ACTIVE_LOW)});
    }
    return result;
}
hc::Selection preflight(const hc::Options& options) {
    const auto model = small_file("/proc/device-tree/model");
    if (model.rfind("Raspberry Pi 5 ", 0) != 0)
        throw std::runtime_error("requires Raspberry Pi 5; no GPIO devices opened");
    std::vector<std::string> paths;
    if (!options.gpio_chip.empty()) paths.push_back(options.gpio_chip);
    else {
        for (const auto& entry : std::filesystem::directory_iterator("/dev")) {
            const auto path = entry.path().string();
            // Pi OS can expose gpiochip4 -> gpiochip0 for compatibility.
            // Enumerate real nodes once; explicit alias paths remain fail-closed.
            if (hc::gpio_chip_path(path) && !entry.is_symlink()) paths.push_back(path);
        }
        std::sort(paths.begin(), paths.end());
    }
    std::vector<hc::ChipInfo> chips;
    for (const auto& path : paths) chips.push_back(inspect_chip(path));
    return hc::select_pi5_gpio(model, chips);
}

class Gpio final : public hc::Backend {
    std::unique_ptr<Fd> chip_, lines_;
    hc::Selection selection_;
public:
    explicit Gpio(const hc::Selection& selection) : chip_(open_chip(selection.path)), selection_(selection) {
        // Recheck the name mapping and ownership on the same descriptor we request.
        gpiochip_info info{};
        checked_ioctl(chip_->value, GPIO_GET_CHIPINFO_IOCTL, &info, "GPIO chip identity");
        if (std::string(info.label, strnlen(info.label, sizeof(info.label))) != "pinctrl-rp1")
            throw std::runtime_error("GPIO controller changed after preflight");
        for (const auto& expected : std::vector<std::pair<uint32_t, std::string>>{
                 {selection.trigger_offset, "GPIO17"}, {selection.echo_offset, "GPIO27"}}) {
            gpio_v2_line_info line{};
            line.offset = expected.first;
            checked_ioctl(chip_->value, GPIO_V2_GET_LINEINFO_IOCTL, &line, "GPIO line identity");
            if (std::string(line.name, strnlen(line.name, sizeof(line.name))) != expected.second ||
                (line.flags & (GPIO_V2_LINE_FLAG_USED | GPIO_V2_LINE_FLAG_OUTPUT | GPIO_V2_LINE_FLAG_ACTIVE_LOW)))
                throw std::runtime_error("GPIO line changed or became busy after preflight");
        }
        gpio_v2_line_request request{};
        request.num_lines = 2;
        request.offsets[0] = selection.trigger_offset;
        request.offsets[1] = selection.echo_offset;
        std::strncpy(request.consumer, "hexapod-hcsr04-diagnostic", sizeof(request.consumer) - 1);
        request.event_buffer_size = 64;
        // Mixed request: TRIG output initially LOW, ECHO input BOTH edges.
        // No debounce, inversion, realtime clock or hardware-clock assumption.
        request.config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
                               GPIO_V2_LINE_FLAG_EDGE_FALLING | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        request.config.num_attrs = 2;
        request.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_FLAGS;
        request.config.attrs[0].attr.flags = GPIO_V2_LINE_FLAG_OUTPUT;
        request.config.attrs[0].mask = 1;
        request.config.attrs[1].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        request.config.attrs[1].attr.values = 0;
        request.config.attrs[1].mask = 1;
        checked_ioctl(chip_->value, GPIO_V2_GET_LINE_IOCTL, &request, "exclusive GPIO v2 request");
        lines_ = std::make_unique<Fd>(request.fd);
        const int flags = fcntl(lines_->value, F_GETFL);
        if (flags < 0 || fcntl(lines_->value, F_SETFL, flags | O_NONBLOCK) < 0) {
            shutdown();
            throw std::runtime_error("cannot configure bounded GPIO edge reads");
        }
    }
    ~Gpio() override {
        if (!shutdown()) std::cerr << "HC-SR04 GPIO cleanup failed; pin state unconfirmed\n";
    }
    bool shutdown() noexcept {
        if (!lines_) return true;
        // Idle probing can end with TRIG configured as INPUT. SET_VALUES alone
        // cannot drive an input LOW; reconfigure it explicitly before cleanup.
        gpio_v2_line_config drive_low{};
        drive_low.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        drive_low.num_attrs = 2;
        drive_low.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_FLAGS;
        drive_low.attrs[0].attr.flags = GPIO_V2_LINE_FLAG_OUTPUT;
        drive_low.attrs[0].mask = 1;
        drive_low.attrs[1].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        drive_low.attrs[1].attr.values = 0;
        drive_low.attrs[1].mask = 1;
        const bool drive_ok = ioctl(lines_->value, GPIO_V2_LINE_SET_CONFIG_IOCTL, &drive_low) == 0;
        gpio_v2_line_values low{};
        low.mask = 1;
        const bool low_ok = ioctl(lines_->value, GPIO_V2_LINE_SET_VALUES_IOCTL, &low) == 0;
        // Avoid leaving TRIG driven when ownership is released (RP1 can retain outputs).
        gpio_v2_line_config inputs{};
        inputs.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        const bool input_ok = ioctl(lines_->value, GPIO_V2_LINE_SET_CONFIG_IOCTL, &inputs) == 0;
        lines_.reset();
        return drive_ok && low_ok && input_ok; // Not an electrical-level measurement.
    }
    int64_t now_ns() override { return clock_ns(CLOCK_MONOTONIC); }
    void wait_until(int64_t deadline) override {
        timespec when{deadline / 1'000'000'000LL, deadline % 1'000'000'000LL};
        int error = 0;
        do { error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &when, nullptr); }
        while (error == EINTR && !stopping);
        if (error && error != EINTR) throw std::runtime_error("monotonic timer failed");
    }
    void set_trigger(bool high) override {
        gpio_v2_line_values values{};
        values.mask = 1;
        values.bits = high ? 1 : 0;
        checked_ioctl(lines_->value, GPIO_V2_LINE_SET_VALUES_IOCTL, &values, "set HC-SR04 trigger");
    }
    bool echo_high() override {
        gpio_v2_line_values values{};
        values.mask = 2;
        checked_ioctl(lines_->value, GPIO_V2_LINE_GET_VALUES_IOCTL, &values, "read HC-SR04 echo level");
        return (values.bits & 2) != 0;
    }
    bool trigger_read_high() {
        gpio_v2_line_values values{};
        values.mask = 1;
        checked_ioctl(lines_->value, GPIO_V2_LINE_GET_VALUES_IOCTL, &values, "read HC-SR04 trigger");
        return (values.bits & 1) != 0;
    }
    void trigger_mode(bool output_low) {
        gpio_v2_line_config config{};
        config.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_EDGE_RISING |
                       GPIO_V2_LINE_FLAG_EDGE_FALLING | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        config.num_attrs = output_low ? 2 : 1;
        config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_FLAGS;
        config.attrs[0].attr.flags = output_low ? GPIO_V2_LINE_FLAG_OUTPUT :
                                   GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
        config.attrs[0].mask = 1;
        if (output_low) {
            config.attrs[1].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
            config.attrs[1].attr.values = 0;
            config.attrs[1].mask = 1;
        }
        checked_ioctl(lines_->value, GPIO_V2_LINE_SET_CONFIG_IOCTL, &config, "configure trigger idle probe");
    }
    std::vector<hc::Edge> read_edges(int64_t deadline) override {
        while (!stopping) {
            const auto remaining = std::max<int64_t>(0, deadline - now_ns());
            const int timeout_ms = static_cast<int>((remaining + 999'999) / 1'000'000);
            pollfd descriptor{lines_->value, POLLIN, 0};
            const int ready = poll(&descriptor, 1, timeout_ms);
            if (ready < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("GPIO event poll failed");
            }
            if (!ready) return {};
            if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))
                throw std::runtime_error("GPIO event descriptor failed");
            gpio_v2_line_event events[32]{};
            const auto size = read(lines_->value, events, sizeof(events));
            if (size < 0 && (errno == EAGAIN || errno == EINTR)) {
                if (now_ns() >= deadline) return {};
                continue;
            }
            if (size <= 0 || size % sizeof(events[0]) != 0)
                throw std::runtime_error("malformed GPIO event read");
            std::vector<hc::Edge> result;
            for (size_t i = 0; i < static_cast<size_t>(size) / sizeof(events[0]); ++i) {
                const auto& event = events[i];
                if (event.offset != selection_.echo_offset ||
                    (event.id != GPIO_V2_LINE_EVENT_RISING_EDGE && event.id != GPIO_V2_LINE_EVENT_FALLING_EDGE) ||
                    event.timestamp_ns > static_cast<uint64_t>(INT64_MAX))
                    throw std::runtime_error("unexpected GPIO event source/type/timestamp");
                result.push_back({static_cast<int64_t>(event.timestamp_ns),
                    event.id == GPIO_V2_LINE_EVENT_RISING_EDGE, event.seqno, event.line_seqno});
            }
            return result;
        }
        return {};
    }
};

std::string stream_id() {
    std::random_device random;
    std::ostringstream out;
    for (int i = 0; i < 4; ++i) out << std::hex << std::setw(8) << std::setfill('0') << random();
    return out.str();
}
void emit(const std::string& json) {
    std::cout << json << '\n' << std::flush;
    if (!std::cout) throw std::runtime_error("capture output failed");
}
}

int main(int argc, char** argv) {
    try {
        std::vector<std::string> arguments;
        for (int i = 1; i < argc; ++i) arguments.emplace_back(argv[i]);
        const auto options = hc::parse_options(arguments);
        if (options.help) {
            std::cout << "hexapod-hcsr04 [--preflight | --capture --confirm-level-converter |\n"
                         "                 --idle-check --confirm-level-converter]\n"
                         "  [--gpio-chip /dev/gpiochipN] [--duration-s 30] [--period-ms 100]\n"
                         "  [--sound-speed-mps 343]\n"
                         "  --serve --confirm-level-converter --listen IPv4 [--port 9874]\n"
                         "    --ca-file CA.pem --server-cert CERT.pem --server-key KEY.pem\n"
                         "Serve is bounded by --duration-s (1..300), or opt-in --continuous until signal.\n"
                         "Continuous requires --serve; mutual TLS, diagnostics only.\n"
                         "Default: dry-run, no hardware opens. Fixed GPIO17 TRIG / GPIO27 ECHO.\n"
                         "Preflight reads metadata only. Capture emits local unqualified JSONL.\n"
                         "Idle-check compares LOW drive/input pulldown; never deliberately sets HIGH.\n";
            return 0;
        }
        if (options.mode == hc::Mode::DryRun) {
            std::ostringstream out;
            out << "{\"schema_version\":1,\"format\":\"hexapod_hcsr04_plan\",\"hardware_opened\":false,"
                << "\"qualified_for_control\":false,\"trigger_gpio\":17,\"trigger_header_pin\":11,"
                << "\"echo_gpio\":27,\"echo_header_pin\":13,\"gpio_chip\":" << hc::json_string(options.gpio_chip)
                << ",\"duration_s\":" << options.duration_s << ",\"period_ms\":" << options.settings.period_ns / 1'000'000
                << ",\"sound_speed_mps\":" << options.settings.sound_speed_mps << '}';
            emit(out.str());
            return 0;
        }
        const auto selection = preflight(options);
        if (options.mode == hc::Mode::Preflight) {
            emit("{\"schema_version\":1,\"format\":\"hexapod_hcsr04_preflight\",\"gpio_chip\":" +
                hc::json_string(selection.path) + ",\"trigger_offset\":" + std::to_string(selection.trigger_offset) +
                ",\"echo_offset\":" + std::to_string(selection.echo_offset) +
                ",\"gpio_request_made\":false,\"electrical_level_verified\":false,"
                "\"ready_to_request\":true,\"qualified_for_control\":false}");
            return 0;
        }
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        std::signal(SIGPIPE, SIG_IGN); // Broken output must unwind the GPIO owner.
        const auto observation_stream = stream_id();
        hexapod_bridge::sonar::Snapshot observation;
        for (size_t i = 0; i < observation.stream.size(); ++i)
            observation.stream[i] = static_cast<uint8_t>(std::stoul(observation_stream.substr(i * 2, 2), nullptr, 16));
        observation.sound_speed_mps = options.settings.sound_speed_mps;
        std::unique_ptr<hexapod_bridge::sonar::TlsService> service;
        if (options.mode == hc::Mode::Serve)
            service = std::make_unique<hexapod_bridge::sonar::TlsService>(options.network, observation);
        // Credentials and listener are checked before any GPIO request.
        Gpio io(selection);
        if (options.mode == hc::Mode::IdleCheck) {
            // Input mode can rise via external circuitry, completing an unintended
            // sonar trigger. Preserve incidental ECHO events; do not claim no ping.
            const auto stream = stream_id();
            const auto start = io.now_ns();
            uint64_t phase = 0;
            for (const bool output_low : {true, false, true, false}) {
                if (stopping) break;
                io.trigger_mode(output_low);
                io.wait_until(io.now_ns() + 100'000'000);
                const bool trigger_high = io.trigger_read_high();
                const bool echo_high = io.echo_high();
                const auto events = io.read_edges(io.now_ns());
                hc::Result event_record;
                event_record.status = output_low ? "idle_probe_output_low" : "idle_probe_input_pulldown";
                event_record.receipt_ns = io.now_ns();
                event_record.edges = events;
                ++phase;
                std::ostringstream out;
                out << "{\"schema_version\":1,\"format\":\"hexapod_hcsr04_idle_check\",\"record\":\"phase\","
                    << "\"stream_id\":" << hc::json_string(stream) << ",\"phase\":" << phase
                    << ",\"elapsed_ns\":" << io.now_ns() - start
                    << ",\"trigger_mode\":" << hc::json_string(output_low ? "output_low" : "input_pulldown")
                    << ",\"gpio_trigger_read_high\":" << (trigger_high ? "true" : "false")
                    << ",\"gpio_echo_read_high\":" << (echo_high ? "true" : "false")
                    << ",\"gpio_chip\":" << hc::json_string(selection.path)
                    << ",\"trigger_gpio\":17,\"echo_gpio\":27,\"deliberate_high_commands\":0,"
                    << "\"electrical_level_verified\":false,\"qualified_for_control\":false,\"echo_events\":"
                    << hc::result_json(event_record, options.settings, stream, phase, clock_ns(CLOCK_REALTIME)) << '}';
                emit(out.str());
            }
            const bool okay = io.shutdown();
            emit(std::string("{\"schema_version\":1,\"format\":\"hexapod_hcsr04_idle_check\",\"record\":\"summary\","
                             "\"qualified_for_control\":false,\"gpio_request_released\":true,"
                             "\"trigger_low_and_inputs_requested\":") + (okay ? "true}" : "false}"));
            return okay && !stopping ? 0 : 2;
        }
        hc::Sampler sampler(options.settings);
        const auto stream = observation_stream;
        const auto start = io.now_ns();
        const auto end = options.continuous ? std::numeric_limits<int64_t>::max() :
            start + options.duration_s * 1'000'000'000LL;
        emit("{\"schema_version\":1,\"format\":\"hexapod_hcsr04_acquisition\",\"record\":\"startup\","
             "\"stream_id\":" + hc::json_string(stream) + ",\"epoch\":1,\"qualified_for_control\":false,"
             "\"frame\":\"sensor_unmapped\",\"gpio_chip\":" + hc::json_string(selection.path) +
             ",\"boot_id\":" + hc::json_string(small_file("/proc/sys/kernel/random/boot_id")) +
             ",\"trigger_gpio\":17,\"echo_gpio\":27,\"period_ns\":" + std::to_string(options.settings.period_ns) +
             ",\"echo_timeout_ns\":" + std::to_string(options.settings.timeout_ns) +
             ",\"level_converter_operator_confirmed\":true,\"electrical_level_verified\":false}");
        const auto settled = sampler.settle_startup(io, [&] { return stopping || io.now_ns() >= end; });
        auto settling_json = hc::result_json(settled, options.settings, stream, 0, clock_ns(CLOCK_REALTIME));
        const std::string sample_kind = "\"record\":\"sample\"";
        settling_json.replace(settling_json.find(sample_kind), sample_kind.size(), "\"record\":\"settling\"");
        emit(settling_json); // Never a range sample; preserve handover ECHO events.
        uint64_t sequence = 0, plausible = 0;
        std::map<std::string, uint64_t> counts;
        std::vector<double> ranges;
        while (!stopping && io.now_ns() < end) {
            const auto result = sampler.measure(io, [&] { return stopping || io.now_ns() >= end; });
            if (result.status == "stopped") break;
            ++sequence;
            ++counts[result.status];
            plausible += result.valid() ? 1 : 0;
            if (result.valid()) {
                if (ranges.size() < 3000) ranges.push_back(*result.beam_distance_m);
                else ranges[(plausible - 1) % 3000] = *result.beam_distance_m;
            }
            if (service) {
                using Status = hexapod_bridge::sonar::Status;
                observation.sequence = sequence;
                observation.pulse_ns = result.valid() ? static_cast<uint64_t>(*result.pulse_ns) : 0;
                observation.distance_m = result.valid() ? *result.beam_distance_m : 0;
                observation.status = result.valid() ? Status::Plausible :
                    result.status == "no_echo" ? Status::NoEcho :
                    result.status == "missing_falling_edge" ? Status::MissingFall :
                    result.status.find("echo_high") == 0 ? Status::EchoHigh :
                    result.status == "trigger_command_timing_unqualified" ? Status::TriggerTiming :
                    result.status == "pulse_outside_nominal_range" ? Status::OutOfRange : Status::EventFault;
                service->update(observation, static_cast<uint64_t>(result.receipt_ns / 1000));
            }
            emit(hc::result_json(result, options.settings, stream, sequence, clock_ns(CLOCK_REALTIME)));
        }
        const bool shutdown_ok = io.shutdown();
        if (service) {
            ++observation.sequence; observation.status = hexapod_bridge::sonar::Status::Stopped;
            observation.pulse_ns = 0; observation.distance_m = 0;
            service->update(observation, static_cast<uint64_t>(io.now_ns() / 1000));
            service->stop();
        }
        std::ostringstream summary;
        summary << std::setprecision(12)
                << "{\"schema_version\":1,\"format\":\"hexapod_hcsr04_acquisition\",\"record\":\"summary\","
                << "\"stream_id\":" << hc::json_string(stream) << ",\"epoch\":1,\"qualified_for_control\":false,"
                << "\"frame\":\"sensor_unmapped\",\"samples\":" << sequence << ",\"plausible_samples\":" << plausible
                << ",\"trigger_low_and_inputs_requested\":" << (shutdown_ok ? "true" : "false")
                << ",\"gpio_request_released\":true,\"range_window_samples\":" << ranges.size()
                << ",\"beam_range_m\":";
        if (ranges.empty()) summary << "null";
        else {
            std::sort(ranges.begin(), ranges.end());
            const auto size = ranges.size();
            const double median = size % 2 ? ranges[size / 2] :
                (ranges[size / 2 - 1] + ranges[size / 2]) / 2;
            summary << "{\"min\":" << ranges.front() << ",\"median\":" << median
                    << ",\"max\":" << ranges.back() << '}';
        }
        summary << ",\"status_counts\":{";
        bool first = true;
        for (const auto& entry : counts) {
            if (!first) summary << ',';
            first = false;
            summary << hc::json_string(entry.first) << ':' << entry.second;
        }
        summary << "}}";
        emit(summary.str());
        return shutdown_ok && plausible > 0 ? 0 : 2;
    } catch (const std::exception& error) {
        std::cerr << "HC-SR04 stopped: " << error.what() << '\n';
        return 2;
    }
}

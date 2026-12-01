#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>
#include "sonar_observation.hpp"

namespace hexapod_bridge::hcsr04 {

// This is an observation-only driver. No actuator or estimator interface.
struct Settings {
    int64_t period_ns{100'000'000};
    int64_t timeout_ns{30'000'000};
    int64_t trigger_hold_ns{20'000};
    double sound_speed_mps{343.0}; // Explicit assumption, not measured air temperature.
    void validate() const;
};

struct Edge {
    int64_t timestamp_ns{0}; // Kernel CLOCK_MONOTONIC, not userspace receipt time.
    bool rising{false};
    uint32_t seqno{0};
    uint32_t line_seqno{0};
};

struct Result {
    std::string status;
    int64_t trigger_start_ns{0};
    int64_t trigger_end_ns{0};
    int64_t receipt_ns{0};
    std::optional<int64_t> rise_ns, fall_ns, pulse_ns;
    std::optional<double> beam_distance_m;
    std::vector<Edge> edges;
    bool valid() const { return status == "pulse_plausible_unqualified"; }
};

class Backend {
public:
    virtual ~Backend() = default;
    virtual int64_t now_ns() = 0;
    virtual void wait_until(int64_t deadline_ns) = 0;
    virtual void set_trigger(bool high) = 0;
    virtual bool echo_high() = 0;
    // Nonblocking when deadline == now. Must be bounded and return <=32 events.
    virtual std::vector<Edge> read_edges(int64_t deadline_ns) = 0;
};

class Sampler {
public:
    explicit Sampler(Settings settings = {});
    // Call after requesting GPIO: ownership change may itself complete a trigger.
    // Preserve/drain those ECHO events before any explicitly requested measurement.
    Result settle_startup(Backend& io, const std::function<bool()>& stopping);
    Result measure(Backend& io, const std::function<bool()>& stopping);
private:
    Settings settings_;
    uint32_t last_seq_{0}, last_line_seq_{0};
    int64_t last_edge_ns_{-1}, next_attempt_ns_{0};
    bool check_edge(const Edge& edge);
};

struct LineInfo {
    uint32_t offset{0};
    std::string name;
    bool used{false}, output{false}, active_low{false};
};
struct ChipInfo {
    std::string path, label;
    std::vector<LineInfo> lines;
};
struct Selection {
    std::string path;
    uint32_t trigger_offset{0}, echo_offset{0};
};
Selection select_pi5_gpio(const std::string& model, const std::vector<ChipInfo>& chips);

enum class Mode { DryRun, Preflight, Capture, IdleCheck, Serve };
struct Options {
    Mode mode{Mode::DryRun};
    bool confirm_level_converter{false}, help{false};
    bool continuous{false};
    int duration_s{30};
    std::string gpio_chip;
    Settings settings;
    sonar::Settings network;
};
Options parse_options(const std::vector<std::string>& arguments);
bool gpio_chip_path(const std::string& path);
std::string json_string(const std::string& value);
std::string result_json(const Result& result, const Settings& settings,
                        const std::string& stream_id, uint64_t sequence,
                        int64_t receipt_unix_ns);

} // namespace hexapod_bridge::hcsr04

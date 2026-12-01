#pragma once

// Diagnostic side channel only. No RobotState, actuator or estimator types.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace hexapod_bridge::sonar {
inline constexpr size_t kQueryBytes = 16, kResponseBytes = 80;
inline constexpr uint64_t kFreshAgeUs = 300'000;
inline constexpr uint64_t kMaxReplyUs = 1'000'000;
// Stream transport can recover from delayed valid frames. These are never
// made usable beyond kFreshAgeUs. The finite fence window bounds history.
inline constexpr uint64_t kMaxStreamFenceUs = 3'200'000;
enum class Status : uint8_t { Waiting, Plausible, NoEcho, MissingFall, EchoHigh,
    EventFault, TriggerTiming, OutOfRange, Stopped, SourceFault };
inline const char* status_name(Status s) {
    switch (s) {
    case Status::Waiting: return "waiting";
    case Status::Plausible: return "pulse_plausible_unqualified";
    case Status::NoEcho: return "no_echo";
    case Status::MissingFall: return "missing_falling_edge";
    case Status::EchoHigh: return "echo_high";
    case Status::EventFault: return "event_fault";
    case Status::TriggerTiming: return "trigger_timing_fault";
    case Status::OutOfRange: return "out_of_range";
    case Status::Stopped: return "stopped";
    case Status::SourceFault: return "source_fault";
    }
    return "unknown";
}
struct Mount {
    // Acoustic origin and unit beam axis in server body: forward, left, up.
    bool configured{false};
    std::array<double, 3> position_m{0, 0, 0};
    std::array<double, 3> beam_axis{0, 0, -1};
};
inline bool valid_mount(const Mount& m) {
    double norm = 0;
    for (size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(m.position_m[i]) || std::abs(m.position_m[i]) > 1 ||
            !std::isfinite(m.beam_axis[i])) return false;
        norm += m.beam_axis[i] * m.beam_axis[i];
    }
    return std::abs(norm - 1) <= 1e-6;
}
struct Settings {
    std::string host, ca, cert, key;
    uint16_t port{9874};
    bool push_stream{false};
    bool physics_sim{false};
    Mount mount{};
    bool enabled() const { return !host.empty(); }
};
struct Snapshot {
    std::array<uint8_t, 16> stream{};
    uint64_t sequence{}, age_us{}, pulse_ns{};
    double distance_m{}, sound_speed_mps{343};
    Status status{Status::Waiting};
};
inline bool valid(const Snapshot& s) {
    if (std::all_of(s.stream.begin(), s.stream.end(), [](uint8_t b) { return b == 0; }) ||
        static_cast<uint8_t>(s.status) > static_cast<uint8_t>(Status::SourceFault) ||
        s.age_us > 3'600'000'000ULL || !std::isfinite(s.distance_m) ||
        !std::isfinite(s.sound_speed_mps) || s.sound_speed_mps < 300 || s.sound_speed_mps > 370)
        return false;
    if (s.status == Status::Plausible)
        return s.sequence > 0 && s.pulse_ns > 0 && s.pulse_ns <= 30'000'000 &&
            s.distance_m >= .02 && s.distance_m <= 4 &&
            std::abs(s.distance_m - static_cast<double>(s.pulse_ns) * s.sound_speed_mps / 2e9) <= 1e-12;
    return s.pulse_ns == 0 && s.distance_m == 0 &&
        (s.sequence > 0 || s.status == Status::Waiting || s.status == Status::Stopped || s.status == Status::SourceFault);
}
inline void put(std::vector<uint8_t>& b, size_t at, uint64_t v, size_t n = 8) {
    for (size_t i = 0; i < n; ++i) b.at(at + i) = static_cast<uint8_t>(v >> (8 * i));
}
inline uint64_t get(const std::vector<uint8_t>& b, size_t at, size_t n = 8) {
    uint64_t v = 0;
    for (size_t i = 0; i < n; ++i) v |= uint64_t(b.at(at + i)) << (8 * i);
    return v;
}
inline std::vector<uint8_t> header(size_t size, uint8_t kind, uint64_t nonce) {
    if (!nonce) throw std::invalid_argument("zero sonar nonce");
    std::vector<uint8_t> b(size);
    b[0] = 'H'; b[1] = 'X'; b[2] = 'S'; b[3] = '1'; b[4] = 1; b[6] = kind;
    put(b, 8, nonce);
    return b;
}
inline bool check_header(const std::vector<uint8_t>& b, size_t size, uint8_t kind) {
    return b.size() == size && b[0] == 'H' && b[1] == 'X' && b[2] == 'S' && b[3] == '1' &&
        b[4] == 1 && b[5] == 0 && b[6] == kind && b[7] == 0 && get(b, 8) != 0;
}
inline std::vector<uint8_t> query(uint64_t nonce) { return header(kQueryBytes, 1, nonce); }
// A freshness fence, not a request that must complete before the next fence.
inline std::vector<uint8_t> subscribe(uint64_t nonce) { return header(kQueryBytes, 3, nonce); }
inline bool decode_query(const std::vector<uint8_t>& b, uint64_t& nonce) {
    if (!check_header(b, kQueryBytes, 1)) return false;
    nonce = get(b, 8); return true;
}
inline bool decode_subscribe(const std::vector<uint8_t>& b, uint64_t& nonce) {
    if (!check_header(b, kQueryBytes, 3)) return false;
    nonce = get(b, 8); return true;
}
inline std::vector<uint8_t> response(uint64_t nonce, const Snapshot& s) {
    static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);
    if (!valid(s)) throw std::invalid_argument("invalid sonar snapshot");
    auto b = header(kResponseBytes, 2, nonce);
    std::copy(s.stream.begin(), s.stream.end(), b.begin() + 16);
    put(b, 32, s.sequence); put(b, 40, s.age_us); put(b, 48, s.pulse_ns);
    uint64_t bits = 0;
    std::memcpy(&bits, &s.distance_m, 8); put(b, 56, bits);
    std::memcpy(&bits, &s.sound_speed_mps, 8); put(b, 64, bits);
    b[72] = static_cast<uint8_t>(s.status);
    return b;
}
inline bool decode_response(const std::vector<uint8_t>& b, uint64_t nonce, Snapshot& result) {
    if (!check_header(b, kResponseBytes, 2) || get(b, 8) != nonce ||
        !std::all_of(b.begin() + 73, b.end(), [](uint8_t v) { return v == 0; })) return false;
    Snapshot s;
    std::copy(b.begin() + 16, b.begin() + 32, s.stream.begin());
    s.sequence = get(b, 32); s.age_us = get(b, 40); s.pulse_ns = get(b, 48);
    auto bits = get(b, 56); std::memcpy(&s.distance_m, &bits, 8);
    bits = get(b, 64); std::memcpy(&s.sound_speed_mps, &bits, 8);
    s.status = static_cast<Status>(b[72]);
    if (!valid(s)) return false;
    result = s; return true;
}
inline std::vector<uint8_t> stream_response(uint64_t fence, const Snapshot& s) {
    auto b = response(fence, s); b[6] = 4; return b;
}
inline bool decode_stream_response(const std::vector<uint8_t>& b, uint64_t& fence, Snapshot& s) {
    if (!check_header(b, kResponseBytes, 4)) return false;
    auto poll = b; poll[6] = 2;
    fence = get(b, 8); return decode_response(poll, fence, s);
}
struct View {
    std::string health{"waiting"};
    Snapshot sample{};
    std::optional<uint64_t> age_upper_us;
    uint64_t round_trip_us{};
    bool fresh{false};
    bool push_stream{false};
    uint64_t fence_age_us{};
    bool simulated{false};
    Mount mount{};
};
// One server-side session. Same-sequence polls cannot renew sample freshness.
class ReceiverState {
    Snapshot sample_{};
    bool have_{false}, disconnected_{false}, protocol_error_{false};
    uint64_t received_{}, upper_{}, rtt_{};
    bool push_stream_{false};
    uint64_t fence_age_{};
public:
    bool accept(const Snapshot& s, uint64_t sent, uint64_t received, bool push_stream = false) {
        if (disconnected_ || !valid(s) || received < sent ||
            received - sent > (push_stream ? kMaxStreamFenceUs : kMaxReplyUs)) return false;
        uint64_t upper = s.age_us + received - sent;
        if (have_) {
            if (s.stream != sample_.stream || s.sequence < sample_.sequence || received < received_) return false;
            if (s.sequence == sample_.sequence) {
                if (s.status != sample_.status || s.pulse_ns != sample_.pulse_ns ||
                    s.distance_m != sample_.distance_m || s.sound_speed_mps != sample_.sound_speed_mps) return false;
                upper = std::max(upper, upper_ + received - received_);
            }
        }
        sample_ = s; upper_ = upper; received_ = received;
        push_stream_ = push_stream; fence_age_ = received - sent;
        rtt_ = push_stream ? 0 : received - sent; have_ = true;
        return true;
    }
    void disconnect(bool protocol_error = false) { disconnected_ = true; protocol_error_ = protocol_error; }
    View view(uint64_t now) const {
        View v; v.sample = sample_; v.round_trip_us = rtt_;
        v.push_stream = push_stream_; v.fence_age_us = fence_age_;
        if (disconnected_) { v.health = protocol_error_ ? "protocol_error" : "disconnected"; return v; }
        if (!have_) return v;
        if (now < received_) { v.health = "protocol_error"; return v; }
        if (sample_.sequence) v.age_upper_us = upper_ + now - received_;
        if (sample_.status == Status::Waiting) return v;
        if (sample_.status == Status::Stopped) { v.health = "stopped"; return v; }
        if (sample_.status != Status::Plausible) { v.health = "fault"; return v; }
        v.fresh = v.age_upper_us && *v.age_upper_us <= kFreshAgeUs;
        v.health = v.fresh ? "fresh_unqualified" : "stale";
        return v;
    }
};
inline std::string json(const View& v) {
    const bool usable = v.fresh && v.health == "fresh_unqualified" && valid(v.sample) &&
        v.sample.status == Status::Plausible && v.age_upper_us && *v.age_upper_us <= kFreshAgeUs;
    const bool known_health = v.health == "waiting" || v.health == "fresh_unqualified" ||
        v.health == "stale" || v.health == "fault" || v.health == "stopped" ||
        v.health == "disconnected" || v.health == "protocol_error";
    std::ostringstream o;
    o << std::setprecision(12) << "{\"schema_version\":1,\"sensor\":\"hcsr04\","
      << "\"frame\":\"sensor_unmapped\",\"qualified_for_control\":false,\"timing_qualified\":false,"
      << "\"provenance\":\"" << (v.simulated ? "simulated" : "physical_unqualified") << "\","
      << "\"mount_configured\":" << (v.mount.configured && valid_mount(v.mount) ? "true" : "false") << ',';
    if (v.mount.configured && valid_mount(v.mount)) {
        o << "\"mount_frame\":\"body_forward_left_up\",\"mount_position_m\":[";
        for (size_t i = 0; i < 3; ++i) o << (i ? "," : "") << v.mount.position_m[i];
        o << "],\"beam_axis_body\":[";
        for (size_t i = 0; i < 3; ++i) o << (i ? "," : "") << v.mount.beam_axis[i];
        o << "],";
    }
    o
      << "\"health\":\"" << (known_health ? v.health : "protocol_error") << "\",\"source_status\":\"" << status_name(v.sample.status)
      << "\",\"sample_sequence\":" << v.sample.sequence << ",\"source_stream\":\"";
    for (auto b : v.sample.stream) o << std::hex << std::setw(2) << std::setfill('0') << unsigned(b);
    o << std::dec << "\",\"age_upper_us\":";
    if (v.age_upper_us) o << *v.age_upper_us; else o << "null";
    o << ",\"transport\":\"" << (v.push_stream ? "push_stream" : "poll")
      << "\",\"request_round_trip_us\":";
    if (v.push_stream) o << "null"; else o << v.round_trip_us;
    o << ",\"freshness_fence_age_us\":";
    if (v.push_stream) o << v.fence_age_us; else o << "null";
    o << ",\"source_receipt_age_us\":" << v.sample.age_us
      << ",\"fresh\":" << (usable ? "true" : "false")
      << ",\"beam_distance_m\":";
    if (usable) o << v.sample.distance_m; else o << "null";
    o << ",\"pulse_ns\":";
    if (usable) o << v.sample.pulse_ns; else o << "null";
    o << ",\"assumed_sound_speed_mps\":";
    if (valid(v.sample)) o << v.sample.sound_speed_mps; else o << "null";
    o << '}'; return o.str();
}
} // namespace hexapod_bridge::sonar

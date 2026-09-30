#pragma once

#include <cstdint>
#include <vector>

#include "framing.hpp"

namespace hexapod_bridge {

enum class Destination : uint8_t { None, Uart, Network };

struct Action {
    Destination destination{Destination::None};
    std::vector<uint8_t> frame{};
    bool close_connection{false};
};

struct Counters {
    uint64_t accepted_sessions{0};
    uint64_t forwarded_requests{0};
    uint64_t forwarded_responses{0};
    uint64_t discarded_uart_frames{0};
    uint64_t rejected_connections{0};
    uint64_t response_timeouts{0};
};

// Authenticated TLS ingress only: a 16-bit frame length followed by a 64-bit
// Unix-millisecond send time and one unchanged Pico protocol frame. No frame
// is exposed to the UART until the whole record passes the age check.
class TlsRecordDecoder {
public:
    static constexpr uint64_t kMaxAgeMs = 100;
    static constexpr uint64_t kFutureSkewMs = 20;
    enum class Result : uint8_t { Incomplete, Complete, Reject };

    Result byte(uint8_t value, uint64_t now_unix_ms,
                std::vector<uint8_t>& frame);
    void reset() { record_.clear(); }

private:
    std::vector<uint8_t> record_{};
};

// Shared ESP UART / Linux USB session policy. One request at a time, matching
// the host's command/ACK protocol. The bridge
// neither creates host heartbeats nor synthesizes Pico ACKs or motion commands.
class BridgeSession {
public:
    static constexpr int64_t kOwnerReleaseQuarantineMs = 2200;
    static constexpr int64_t kResponseDeadlineMs = 150;

    explicit BridgeSession(bool allow_actuation = false)
        : allow_actuation_(allow_actuation) {}

    bool connect(int64_t now_ms);
    void disconnect(int64_t now_ms);
    Action network_byte(uint8_t byte, int64_t now_ms);
    Action uart_byte(uint8_t byte, int64_t now_ms);
    Action tick(int64_t now_ms);

    [[nodiscard]] bool connected() const { return connected_; }
    [[nodiscard]] bool paired() const { return paired_; }
    [[nodiscard]] uint64_t epoch() const { return epoch_; }
    [[nodiscard]] const Counters& counters() const { return counters_; }

private:
    void clear_buffers();

    bool connected_{false};
    bool allow_actuation_{false};
    bool paired_{false};
    bool awaiting_response_{false};
    uint16_t pending_sequence_{0};
    uint8_t pending_command_{0};
    int64_t response_deadline_ms_{0};
    int64_t next_connect_ms_{0};
    uint64_t epoch_{0};
    Counters counters_{};
    std::vector<uint8_t> network_rx_{};
    std::vector<uint8_t> uart_rx_{};
};

}  // namespace hexapod_bridge

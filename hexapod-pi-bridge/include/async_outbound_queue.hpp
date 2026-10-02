#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace hexapod_bridge {

// TLS writer handoff: one immutable in-flight frame plus one replaceable
// newest state. OpenSSL WANT_WRITE retries must keep the in-flight bytes.
class AsyncOutboundQueue {
public:
    struct Frame {
        std::vector<uint8_t> bytes{};
        int64_t deadline_ms{};
        std::size_t offset{};
        bool attempted{false};
        bool state{false};
    };

    bool enqueue_hello(std::vector<uint8_t> bytes, int64_t deadline_ms);
    bool enqueue_state(std::vector<uint8_t> bytes, int64_t deadline_ms);
    // Control receipts are never coalesced. They precede unsent state frames.
    bool enqueue_control(std::vector<uint8_t> bytes, int64_t deadline_ms);
    [[nodiscard]] const Frame* front() const;
    void mark_attempted();
    void advance(std::size_t written);
    // An in-flight expired frame is a link fault; an unsent pending state is
    // dropped. Never transmit a state after its own validity deadline.
    bool prune(int64_t now_ms);
    void clear();
    [[nodiscard]] uint64_t replaced_states() const { return replaced_states_; }

private:
    std::optional<Frame> active_{};
    std::deque<Frame> pending_controls_{};
    std::optional<Frame> pending_state_{};
    uint64_t replaced_states_{};
};

}  // namespace hexapod_bridge

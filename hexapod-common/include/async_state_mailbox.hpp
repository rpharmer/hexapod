#pragma once

#include <cstdint>
#include <mutex>
#include <optional>

#include "async_link_protocol.hpp"

namespace hexapod_bridge::async_link {

struct StateSample {
    Message message{};
    int64_t received_monotonic_us{};
    int64_t expires_monotonic_us{};
};

enum class StatePublishResult : uint8_t {
    Accepted, WrongEpoch, Replay, Stale, Invalid, Faulted
};

// Server-side latest-only handoff for an independent state receiver. A bus
// consumer may take each sample once; no cached sample becomes a new bus read.
// A mailbox is not a substitute for the runtime's safety/freshness policy.
class AsyncStateMailbox {
public:
    void begin_epoch(uint64_t epoch);
    void disconnect();
    StatePublishResult publish(const Message& state, uint64_t now_unix_us,
                               int64_t now_monotonic_us,
                               uint32_t clock_uncertainty_us);
    std::optional<StateSample> consume(int64_t now_monotonic_us);
    [[nodiscard]] bool faulted() const;

private:
    mutable std::mutex mutex_{};
    uint64_t epoch_{};
    uint64_t last_sequence_{};
    uint64_t last_acquired_unix_us_{};
    int64_t last_received_monotonic_us_{};
    bool faulted_{false};
    std::optional<StateSample> pending_{};
};

}  // namespace hexapod_bridge::async_link

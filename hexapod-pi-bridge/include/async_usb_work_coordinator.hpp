#pragma once

#include <cstdint>
#include <optional>

#include "async_target_scheduler.hpp"

namespace hexapod_bridge {

// Deterministic policy for a future Pi-owned USB worker. No I/O or threads:
// the caller must serialize ingress into this worker and validate Pico frames.
enum class AsyncUsbWorkKind : uint8_t { ReadState, ApplyTarget };

struct AsyncUsbWork {
    AsyncUsbWorkKind kind{AsyncUsbWorkKind::ReadState};
    uint64_t id{};  // Never reused across epochs in this coordinator instance.
    int64_t started_monotonic_us{};
    int64_t deadline_monotonic_us{};
    std::optional<TimedJointTarget> target{};
};

struct AsyncUsbCompletion {
    AsyncUsbWorkKind kind{AsyncUsbWorkKind::ReadState};
    uint64_t state_sequence{};
    int64_t state_acquired_not_before_us{};  // USB request start.
    uint64_t applied_target_sequence{};
};

class AsyncUsbWorkCoordinator {
public:
    AsyncUsbWorkCoordinator(int64_t state_period_us,
                            int64_t maximum_state_gap_us,
                            int64_t usb_reply_timeout_us,
                            int64_t state_validity_us,
                            int64_t target_dispatch_interval_us,
                            int64_t maximum_target_lease_us);

    void begin_epoch(uint64_t epoch, int64_t now_us);
    bool authorize_epoch(uint64_t epoch, TargetAuthorizationEvidence evidence);
    TargetOfferResult offer_target(uint64_t epoch, uint64_t sequence,
                                   const std::array<float, kProtocolJointCount>& positions_rad,
                                   int64_t lease_us, int64_t now_us);
    void disconnect();
    bool check_deadlines(int64_t now_us);
    std::optional<AsyncUsbWork> next(int64_t now_us);
    std::optional<AsyncUsbCompletion> complete(uint64_t work_id,
                                               bool valid_pico_reply,
                                               int64_t now_us);

    [[nodiscard]] bool faulted() const { return faulted_; }
    [[nodiscard]] bool authorized() const { return targets_.authorized(); }
    [[nodiscard]] uint64_t last_applied_target_sequence() const {
        return targets_.last_applied_sequence();
    }
    [[nodiscard]] uint64_t state_sequence() const { return state_sequence_; }
    [[nodiscard]] bool state_sample_fresh(int64_t now_us) const {
        return !faulted_ && state_sequence_ != 0 &&
               now_us >= last_state_acquired_us_ &&
               now_us - last_state_acquired_us_ < state_validity_us_;
    }
    [[nodiscard]] uint64_t expired_target_count() const { return targets_.expired_count(); }

private:
    int64_t state_period_us_{};
    int64_t maximum_state_gap_us_{};
    int64_t usb_reply_timeout_us_{};
    int64_t state_validity_us_{};
    int64_t next_state_due_us_{};
    int64_t last_state_completed_us_{};
    int64_t last_state_acquired_us_{};
    uint64_t next_work_id_{1};
    uint64_t state_sequence_{};
    AsyncTargetScheduler targets_;
    std::optional<AsyncUsbWork> in_flight_{};
    bool faulted_{true};
};

}  // namespace hexapod_bridge

#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "async_link_protocol.hpp"
#include "protocol_layout.hpp"

namespace hexapod_bridge {

// Pi-local scheduling policy for a future asynchronous wire mode. This class
// never writes to the Pico, acknowledges a network request, or arms a servo.
// The caller must separately validate/authenticate ingress and gate actuation.
struct TimedJointTarget {
    uint64_t epoch{};
    uint64_t sequence{};
    int64_t expires_at_us{};  // Pi monotonic time, assigned at authenticated ingress.
    std::array<float, kProtocolJointCount> positions_rad{};
};

enum class TargetOfferResult : uint8_t {
    Accepted,
    ReplacedPending,
    Invalid,
    Stale,
    WrongEpoch,
    NotAuthorized,
    Replay,
    Faulted,
};

struct TargetAuthorizationEvidence {
    uint8_t pico_granted_capabilities{};
    bool all_outputs_disabled{false};
    bool explicit_operator_rearm{false};
};

class AsyncTargetScheduler;

// Authenticated ingress adapter. The caller must establish the clock-error
// bound; arrival never resets a delayed command's full original lease.
TargetOfferResult offer_target_message(AsyncTargetScheduler& scheduler,
                                       const async_link::Message& message,
                                       uint64_t now_unix_us, int64_t now_monotonic_us,
                                       uint32_t clock_uncertainty_us);

class AsyncTargetScheduler {
public:
    AsyncTargetScheduler(int64_t minimum_dispatch_interval_us,
                         int64_t maximum_target_lease_us);

    // A distinct, nonzero TLS/USB ownership epoch starts disarmed with no
    // cached target. Reusing the current epoch leaves the scheduler faulted.
    void begin_epoch(uint64_t epoch);
    // Require a real Pico HELLO capability ACK, disabled-output readback, and
    // a distinct operator decision. The scheduler cannot infer these itself.
    bool authorize_epoch(uint64_t epoch, TargetAuthorizationEvidence evidence);
    void disconnect();

    TargetOfferResult offer(uint64_t epoch, uint64_t sequence,
                            const std::array<float, kProtocolJointCount>& positions_rad,
                            int64_t lease_us, int64_t now_us);
    // At most one Pico command may be in flight. The caller must send the
    // returned target and report the matching real Pico ACK via complete().
    std::optional<TimedJointTarget> dispatch(int64_t now_us);
    bool complete(uint64_t epoch, uint64_t sequence, bool pico_ack, int64_t now_us);
    // The local worker must call this even when no network packet arrives.
    // An expired in-flight or previously applied target latches a fault.
    bool check_deadlines(int64_t now_us);

    [[nodiscard]] bool last_applied_target_fresh(int64_t now_us) const;
    [[nodiscard]] bool faulted() const { return faulted_; }
    [[nodiscard]] bool authorized() const { return authorized_; }
    [[nodiscard]] uint64_t last_applied_sequence() const { return last_applied_sequence_; }
    [[nodiscard]] uint64_t replaced_count() const { return replaced_count_; }
    [[nodiscard]] uint64_t expired_count() const { return expired_count_; }

private:
    int64_t minimum_dispatch_interval_us_{};
    int64_t maximum_target_lease_us_{};
    int64_t next_dispatch_us_{};
    uint64_t epoch_{};
    uint64_t last_offered_sequence_{};
    uint64_t last_applied_sequence_{};
    uint64_t replaced_count_{};
    uint64_t expired_count_{};
    bool authorized_{false};
    bool faulted_{false};
    std::optional<TimedJointTarget> pending_{};
    std::optional<TimedJointTarget> in_flight_{};
    std::optional<TimedJointTarget> last_applied_{};
};

}  // namespace hexapod_bridge

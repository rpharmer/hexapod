#include "async_target_scheduler.hpp"
#include "protocol_ids.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace hexapod_bridge {

TargetOfferResult offer_target_message(AsyncTargetScheduler& scheduler,
                                       const async_link::Message& message,
                                       uint64_t now_unix_us, int64_t now_monotonic_us,
                                       uint32_t clock_uncertainty_us) {
    if (message.kind != async_link::Kind::Target ||
        !async_link::valid_message(message)) return TargetOfferResult::Invalid;
    const auto remaining = async_link::remaining_validity_us(
        message, now_unix_us, clock_uncertainty_us);
    if (!remaining) return TargetOfferResult::Stale;
    std::array<float, kProtocolJointCount> positions{};
    if (!async_link::decode_target_payload(message.payload, positions))
        return TargetOfferResult::Invalid;
    return scheduler.offer(message.epoch, message.sequence, positions,
                           *remaining, now_monotonic_us);
}

AsyncTargetScheduler::AsyncTargetScheduler(int64_t minimum_dispatch_interval_us,
                                           int64_t maximum_target_lease_us)
    : minimum_dispatch_interval_us_(minimum_dispatch_interval_us),
      maximum_target_lease_us_(maximum_target_lease_us) {
    if (minimum_dispatch_interval_us < 0 || maximum_target_lease_us <= 0)
        throw std::invalid_argument("invalid asynchronous target timing bounds");
}

void AsyncTargetScheduler::begin_epoch(uint64_t epoch) {
    // Reusing an owner token would make a delayed target/ACK indistinguishable
    // from one belonging to the new connection.
    if (epoch == 0 || epoch == epoch_) {
        disconnect();
        return;
    }
    epoch_ = epoch;
    authorized_ = false;
    faulted_ = false;
    next_dispatch_us_ = 0;
    last_offered_sequence_ = 0;
    last_applied_sequence_ = 0;
    pending_.reset();
    in_flight_.reset();
    last_applied_.reset();
}

bool AsyncTargetScheduler::authorize_epoch(uint64_t epoch,
                                           TargetAuthorizationEvidence evidence) {
    if (epoch == 0 || epoch != epoch_ || faulted_ || authorized_ ||
        (evidence.pico_granted_capabilities &
         (CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)) !=
            (CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF) ||
        !evidence.all_outputs_disabled || !evidence.explicit_operator_rearm)
        return false;
    authorized_ = true;
    return true;
}

void AsyncTargetScheduler::disconnect() {
    authorized_ = false;
    faulted_ = true;
    pending_.reset();
    in_flight_.reset();
    last_applied_.reset();
}

TargetOfferResult AsyncTargetScheduler::offer(
    uint64_t epoch, uint64_t sequence,
    const std::array<float, kProtocolJointCount>& positions_rad,
    int64_t lease_us, int64_t now_us) {
    if (epoch == 0 || epoch != epoch_) return TargetOfferResult::WrongEpoch;
    if (faulted_) return TargetOfferResult::Faulted;
    if (!authorized_) return TargetOfferResult::NotAuthorized;
    if (sequence == 0 || sequence <= last_offered_sequence_)
        return TargetOfferResult::Replay;
    if (now_us < 0 || lease_us <= 0 || lease_us > maximum_target_lease_us_ ||
        now_us > std::numeric_limits<int64_t>::max() - lease_us)
        return TargetOfferResult::Invalid;
    for (float angle : positions_rad) {
        if (!std::isfinite(angle)) return TargetOfferResult::Invalid;
    }

    TimedJointTarget target{epoch, sequence, now_us + lease_us, positions_rad};
    const bool replaced = pending_.has_value();
    pending_ = target;
    last_offered_sequence_ = sequence;
    if (replaced) ++replaced_count_;
    return replaced ? TargetOfferResult::ReplacedPending : TargetOfferResult::Accepted;
}

std::optional<TimedJointTarget> AsyncTargetScheduler::dispatch(int64_t now_us) {
    if (!check_deadlines(now_us)) return std::nullopt;
    if (!authorized_ || faulted_ || in_flight_ || !pending_) return std::nullopt;
    if (now_us < 0 || now_us >= pending_->expires_at_us) {
        pending_.reset();
        ++expired_count_;
        return std::nullopt;
    }
    if (now_us < next_dispatch_us_) return std::nullopt;
    if (now_us > std::numeric_limits<int64_t>::max() - minimum_dispatch_interval_us_) {
        disconnect();
        return std::nullopt;
    }
    in_flight_ = *pending_;
    pending_.reset();
    next_dispatch_us_ = now_us + minimum_dispatch_interval_us_;
    return in_flight_;
}

bool AsyncTargetScheduler::complete(uint64_t epoch, uint64_t sequence,
                                    bool pico_ack, int64_t now_us) {
    // A late ACK from a previous ownership epoch must not affect this one.
    if (epoch == 0 || epoch != epoch_) return false;
    if (!check_deadlines(now_us)) return false;
    if (!in_flight_ || in_flight_->sequence != sequence || !pico_ack ||
        now_us < 0 || now_us >= in_flight_->expires_at_us) {
        disconnect();
        return false;
    }
    last_applied_ = *in_flight_;
    last_applied_sequence_ = sequence;
    in_flight_.reset();
    return true;
}

bool AsyncTargetScheduler::check_deadlines(int64_t now_us) {
    if (faulted_) return false;
    if (now_us < 0 || (in_flight_ && now_us >= in_flight_->expires_at_us) ||
        (last_applied_ && now_us >= last_applied_->expires_at_us)) {
        disconnect();
        return false;
    }
    return true;
}

bool AsyncTargetScheduler::last_applied_target_fresh(int64_t now_us) const {
    return authorized_ && !faulted_ && last_applied_ && now_us >= 0 &&
           now_us < last_applied_->expires_at_us;
}

}  // namespace hexapod_bridge

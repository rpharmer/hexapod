#include "async_usb_work_coordinator.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

#include "async_state_timing.hpp"

namespace hexapod_bridge {

AsyncUsbWorkCoordinator::AsyncUsbWorkCoordinator(
    int64_t state_period_us, int64_t maximum_state_gap_us,
    int64_t usb_reply_timeout_us, int64_t state_validity_us,
    int64_t target_dispatch_interval_us, int64_t maximum_target_lease_us)
    : state_period_us_(state_period_us),
      maximum_state_gap_us_(maximum_state_gap_us),
      usb_reply_timeout_us_(usb_reply_timeout_us),
      state_validity_us_(state_validity_us),
      targets_(target_dispatch_interval_us, maximum_target_lease_us) {
    if (state_period_us <= 0 || maximum_state_gap_us <= state_period_us ||
        usb_reply_timeout_us <= 0 || state_validity_us <= 0 ||
        state_validity_us > std::numeric_limits<uint32_t>::max() ||
        state_validity_us > maximum_state_gap_us)
        throw std::invalid_argument("invalid async USB work timing bounds");
}

void AsyncUsbWorkCoordinator::begin_epoch(uint64_t epoch, int64_t now_us) {
    targets_.begin_epoch(epoch);
    in_flight_.reset();
    state_sequence_ = 0;
    if (targets_.faulted() || now_us < 0 ||
        now_us > std::numeric_limits<int64_t>::max() - maximum_state_gap_us_) {
        disconnect();
        return;
    }
    next_state_due_us_ = now_us;
    last_state_completed_us_ = now_us;
    last_state_acquired_us_ = 0;
    faulted_ = false;
}

bool AsyncUsbWorkCoordinator::authorize_epoch(
    uint64_t epoch, TargetAuthorizationEvidence evidence) {
    return !faulted_ && targets_.authorize_epoch(epoch, evidence);
}

TargetOfferResult AsyncUsbWorkCoordinator::offer_target(
    uint64_t epoch, uint64_t sequence,
    const std::array<float, kProtocolJointCount>& positions_rad,
    int64_t lease_us, int64_t now_us) {
    if (faulted_) return TargetOfferResult::Faulted;
    return targets_.offer(epoch, sequence, positions_rad, lease_us, now_us);
}

void AsyncUsbWorkCoordinator::disconnect() {
    faulted_ = true;
    in_flight_.reset();
    targets_.disconnect();
}

bool AsyncUsbWorkCoordinator::check_deadlines(int64_t now_us) {
    if (faulted_) return false;
    if (now_us < 0 || now_us < last_state_completed_us_ ||
        now_us - last_state_completed_us_ >= maximum_state_gap_us_ ||
        (in_flight_ && now_us >= in_flight_->deadline_monotonic_us) ||
        !targets_.check_deadlines(now_us)) {
        disconnect();
        return false;
    }
    return true;
}

std::optional<AsyncUsbWork> AsyncUsbWorkCoordinator::next(int64_t now_us) {
    if (!check_deadlines(now_us) || in_flight_) return std::nullopt;
    if (next_work_id_ == std::numeric_limits<uint64_t>::max() ||
        now_us > std::numeric_limits<int64_t>::max() - usb_reply_timeout_us_) {
        disconnect();
        return std::nullopt;
    }

    // A due state read wins over target traffic. Otherwise a stream of fresh
    // targets could starve feedback until the previous sample nearly expires.
    // A USB state reply is timestamped at request start; also refresh before
    // sending a target against an acquisition outside its lease.
    if (now_us >= next_state_due_us_ || !state_sample_fresh(now_us)) {
        if (now_us > std::numeric_limits<int64_t>::max() - state_validity_us_) {
            disconnect();
            return std::nullopt;
        }
        const int64_t deadline = now_us +
            std::min(usb_reply_timeout_us_, state_validity_us_);
        in_flight_ = AsyncUsbWork{AsyncUsbWorkKind::ReadState,
                                  next_work_id_++, now_us, deadline, std::nullopt};
        return in_flight_;
    }
    if (state_sample_fresh(now_us)) {
        const auto target = targets_.dispatch(now_us);
        if (targets_.faulted()) {
            disconnect();
            return std::nullopt;
        }
        if (target) {
            const int64_t deadline = std::min(now_us + usb_reply_timeout_us_,
                                              target->expires_at_us);
            in_flight_ = AsyncUsbWork{AsyncUsbWorkKind::ApplyTarget,
                                      next_work_id_++, now_us, deadline, *target};
            return in_flight_;
        }
    }
    return std::nullopt;
}

std::optional<AsyncUsbCompletion> AsyncUsbWorkCoordinator::complete(
    uint64_t work_id, bool valid_pico_reply, int64_t now_us) {
    if (!check_deadlines(now_us)) return std::nullopt;
    if (!in_flight_ || work_id != in_flight_->id || !valid_pico_reply ||
        now_us < in_flight_->started_monotonic_us) {
        disconnect();
        return std::nullopt;
    }
    const AsyncUsbWork work = *in_flight_;
    in_flight_.reset();
    if (work.kind == AsyncUsbWorkKind::ApplyTarget) {
        if (!work.target || !targets_.complete(work.target->epoch,
                                               work.target->sequence, true, now_us)) {
            disconnect();
            return std::nullopt;
        }
        return AsyncUsbCompletion{work.kind, 0, 0, work.target->sequence};
    }
    if (!state_reply_within_lease(work.started_monotonic_us, now_us,
                                  static_cast<uint32_t>(state_validity_us_)) ||
        state_sequence_ == std::numeric_limits<uint64_t>::max() ||
        now_us > std::numeric_limits<int64_t>::max() - state_period_us_) {
        disconnect();
        return std::nullopt;
    }
    last_state_completed_us_ = now_us;
    last_state_acquired_us_ = work.started_monotonic_us;
    next_state_due_us_ = now_us + state_period_us_;
    return AsyncUsbCompletion{work.kind, ++state_sequence_,
                              work.started_monotonic_us, 0};
}

}  // namespace hexapod_bridge

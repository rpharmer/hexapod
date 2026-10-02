#include "async_state_mailbox.hpp"

#include <limits>
#include <utility>

namespace hexapod_bridge::async_link {

void AsyncStateMailbox::begin_epoch(uint64_t epoch) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (epoch == 0 || epoch == epoch_) {
        faulted_ = true;
        pending_.reset();
        return;
    }
    epoch_ = epoch;
    last_sequence_ = 0;
    last_acquired_unix_us_ = 0;
    last_received_monotonic_us_ = 0;
    faulted_ = false;
    pending_.reset();
}

void AsyncStateMailbox::disconnect() {
    std::lock_guard<std::mutex> lock(mutex_);
    faulted_ = true;
    pending_.reset();
}

StatePublishResult AsyncStateMailbox::publish(const Message& state,
                                             uint64_t now_unix_us,
                                             int64_t now_monotonic_us,
                                             uint32_t clock_uncertainty_us) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state.epoch == 0 || state.epoch != epoch_) return StatePublishResult::WrongEpoch;
    if (faulted_) return StatePublishResult::Faulted;
    if (state.kind != Kind::State || !valid_message(state) || now_monotonic_us < 0 ||
        now_monotonic_us < last_received_monotonic_us_ ||
        state.created_unix_us < last_acquired_unix_us_)
        return StatePublishResult::Invalid;
    if (state.sequence <= last_sequence_) return StatePublishResult::Replay;
    const auto remaining = remaining_validity_us(state, now_unix_us,
                                                  clock_uncertainty_us);
    if (!remaining) return StatePublishResult::Stale;
    if (now_monotonic_us > std::numeric_limits<int64_t>::max() - *remaining)
        return StatePublishResult::Invalid;
    pending_ = StateSample{state, now_monotonic_us,
                           now_monotonic_us + *remaining};
    last_sequence_ = state.sequence;
    last_acquired_unix_us_ = state.created_unix_us;
    last_received_monotonic_us_ = now_monotonic_us;
    return StatePublishResult::Accepted;
}

std::optional<StateSample> AsyncStateMailbox::consume(int64_t now_monotonic_us) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (faulted_ || !pending_) return std::nullopt;
    if (now_monotonic_us < pending_->received_monotonic_us ||
        now_monotonic_us >= pending_->expires_monotonic_us) {
        pending_.reset();
        return std::nullopt;
    }
    auto sample = std::move(pending_);
    pending_.reset();
    return sample;
}

bool AsyncStateMailbox::faulted() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return faulted_;
}

}  // namespace hexapod_bridge::async_link

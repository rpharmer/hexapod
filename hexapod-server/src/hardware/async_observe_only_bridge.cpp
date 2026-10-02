#include "async_observe_only_bridge.hpp"

#include "hardware_state_codec.hpp"

AsyncObserveOnlyBridge::AsyncObserveOnlyBridge(
    std::unique_ptr<AsyncStateObserver> observer)
    : observer_(std::move(observer)) {}

bool AsyncObserveOnlyBridge::init() {
    started_ = observer_ && observer_->start();
    return started_;
}

AsyncStatePollResult AsyncObserveOnlyBridge::decodeSample(
    const hexapod_bridge::async_link::StateSample& sample) {
    AsyncStatePollResult result{};
    const int64_t remaining_us = sample.expires_monotonic_us -
                                 sample.received_monotonic_us;
    const uint64_t lease_us = sample.message.valid_for_us;
    if (sample.message.kind != hexapod_bridge::async_link::Kind::State ||
        !hexapod_bridge::async_link::valid_message(sample.message) ||
        sample.received_monotonic_us <= 0 ||
        remaining_us <= 0 || static_cast<uint64_t>(remaining_us) > lease_us ||
        sample.received_monotonic_us <=
            static_cast<int64_t>(lease_us - static_cast<uint64_t>(remaining_us))) {
        return result;
    }

    HardwareStateCodec codec;
    RobotState state{};
    if (!codec.decode_full_hardware_state(sample.message.payload, state)) {
        return result;
    }
    // The Pi wall clock is not the server's monotonic clock. The mailbox has
    // already subtracted transport age and clock uncertainty from the lease;
    // invert that remaining lease to get a conservative acquisition bound.
    const uint64_t age_upper_us = lease_us - static_cast<uint64_t>(remaining_us);
    state.timestamp_us = TimePointUs{
        static_cast<uint64_t>(sample.received_monotonic_us) - age_upper_us};
    state.sample_id = sample.message.sequence;
    state.bus_ok = true;
    for (auto& quality : state.joint_state_quality) {
        quality.age_us = age_upper_us;
    }
    result.status = AsyncStatePollStatus::NewSample;
    result.state = state;
    result.expires_at_us = TimePointUs{
        static_cast<uint64_t>(sample.expires_monotonic_us)};
    return result;
}

AsyncStatePollResult AsyncObserveOnlyBridge::pollReadOnlyAsyncState() {
    if (!started_ || !observer_ || !observer_->poll_once(0)) return {};
    if (observer_->faulted()) return {};
    const auto sample = observer_->take_fresh();
    if (!sample) {
        return {AsyncStatePollStatus::Waiting, {}, {}};
    }
    return decodeSample(*sample);
}

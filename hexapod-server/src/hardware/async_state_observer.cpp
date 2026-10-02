#include "async_state_observer.hpp"

#include <openssl/rand.h>

#include <chrono>

namespace async_wire = hexapod_bridge::async_link;

AsyncStateObserver::AsyncStateObserver(std::unique_ptr<TcpPacketEndpoint> endpoint,
                                       uint32_t clock_uncertainty_us)
    : endpoint_(std::move(endpoint)), clock_uncertainty_us_(clock_uncertainty_us) {}

uint64_t AsyncStateObserver::unix_us() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
}

int64_t AsyncStateObserver::monotonic_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool AsyncStateObserver::start() {
    if (started_ || !endpoint_ || unix_us() < 1'704'067'200'000'000ULL ||
        RAND_bytes(reinterpret_cast<unsigned char*>(&epoch_), sizeof(epoch_)) != 1) {
        faulted_ = true;
        return false;
    }
    if (epoch_ == 0) epoch_ = 1;
    mailbox_.begin_epoch(epoch_);
    const async_wire::Message hello{async_wire::Kind::Hello, epoch_, 0, unix_us(), 0, {}};
    if (!endpoint_->send_raw_tls(async_wire::encode(hello))) {
        faulted_ = true;
        mailbox_.disconnect();
        return false;
    }
    started_ = true;
    return true;
}

bool AsyncStateObserver::receive(const async_wire::Message& message) {
    if (message.epoch != epoch_) return false;
    if (!ready_) {
        const uint64_t now_us = unix_us();
        if (message.kind != async_wire::Kind::Hello ||
            message.created_unix_us > now_us + 20'000 ||
            (now_us > message.created_unix_us &&
             now_us - message.created_unix_us > 100'000)) return false;
        ready_ = true;
        return true;
    }
    if (message.kind != async_wire::Kind::State) return false;
    const auto result = mailbox_.publish(message, unix_us(), monotonic_us(),
                                         clock_uncertainty_us_);
    if (result == async_wire::StatePublishResult::Stale) {
        ++stale_samples_;
        return true;
    }
    if (result != async_wire::StatePublishResult::Accepted) return false;
    ++accepted_samples_;
    return true;
}

bool AsyncStateObserver::poll_once(int timeout_ms) {
    if (!started_ || faulted_ || timeout_ms < 0) return false;
    const auto bytes = endpoint_->recv_raw_tls(timeout_ms);
    if (!bytes) {
        faulted_ = true;
        mailbox_.disconnect();
        return false;
    }
    for (uint8_t byte : *bytes) {
        async_wire::Message message{};
        const auto result = decoder_.byte(byte, message);
        if (result == async_wire::Decoder::Result::Reject ||
            (result == async_wire::Decoder::Result::Complete && !receive(message))) {
            faulted_ = true;
            mailbox_.disconnect();
            return false;
        }
    }
    return true;
}

std::optional<async_wire::StateSample> AsyncStateObserver::take_fresh() {
    if (!ready_ || faulted_) return std::nullopt;
    return mailbox_.consume(monotonic_us());
}

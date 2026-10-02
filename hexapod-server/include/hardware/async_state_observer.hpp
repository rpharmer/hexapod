#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include "async_link_protocol.hpp"
#include "async_state_mailbox.hpp"
#include "tcp_packet_endpoint.hpp"

// Off-robot, observe-only async-v1 receiver. It is deliberately not an
// IHardwareBridge: no target/enable/relay command or RobotRuntime bus_ok path.
class AsyncStateObserver {
public:
    explicit AsyncStateObserver(std::unique_ptr<TcpPacketEndpoint> endpoint,
                                uint32_t clock_uncertainty_us = 20'000);
    bool start();
    bool poll_once(int timeout_ms);
    std::optional<hexapod_bridge::async_link::StateSample> take_fresh();
    [[nodiscard]] bool ready() const { return ready_; }
    [[nodiscard]] bool faulted() const { return faulted_; }
    [[nodiscard]] uint64_t epoch() const { return epoch_; }
    [[nodiscard]] uint64_t accepted_samples() const { return accepted_samples_; }
    [[nodiscard]] uint64_t stale_samples() const { return stale_samples_; }

private:
    static uint64_t unix_us();
    static int64_t monotonic_us();
    bool receive(const hexapod_bridge::async_link::Message& message);

    std::unique_ptr<TcpPacketEndpoint> endpoint_;
    hexapod_bridge::async_link::AsyncStateMailbox mailbox_{};
    hexapod_bridge::async_link::Decoder decoder_{};
    uint32_t clock_uncertainty_us_{};
    uint64_t epoch_{};
    uint64_t accepted_samples_{};
    uint64_t stale_samples_{};
    bool started_{false};
    bool ready_{false};
    bool faulted_{false};
};

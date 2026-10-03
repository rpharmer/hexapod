#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "async_link_protocol.hpp"
#include "async_state_mailbox.hpp"
#include "hardware_bridge.hpp"
#include "tcp_packet_endpoint.hpp"

// A single, opt-in async-v1 TLS owner. Network I/O runs off the 2 ms bus
// thread. No reconnect or automatic re-arm is permitted after any fault.
class AsyncDriveBridge final : public IHardwareBridge {
public:
    explicit AsyncDriveBridge(std::unique_ptr<TcpPacketEndpoint> endpoint,
                              uint32_t clock_uncertainty_us = 20'000);
    ~AsyncDriveBridge() override;
    bool init() override;
    bool read(RobotState&) override { return false; }
    bool write(const JointTargets&) override { return false; }
    [[nodiscard]] bool isAsyncDrivingStateSource() const override { return true; }
    AsyncStatePollResult pollAsyncDrivingState() override;
    bool submitAsyncJointTargets(const JointTargets& target) override;
    void stopAsyncDriving() override;

    [[nodiscard]] uint64_t lastAppliedSequence() const;
    [[nodiscard]] bool faulted() const;

private:
    struct PendingTarget {
        JointTargets value{};
        uint64_t created_unix_us{};
        int64_t expires_monotonic_us{};
    };
    static uint64_t unixUs();
    static int64_t monotonicUs();
    void run();
    bool receive(const hexapod_bridge::async_link::Message& message,
                 int64_t now_us);
    void fault(const char* reason);

    std::unique_ptr<TcpPacketEndpoint> endpoint_;
    hexapod_bridge::async_link::AsyncStateMailbox mailbox_{};
    hexapod_bridge::async_link::Decoder decoder_{};
    uint32_t clock_uncertainty_us_{};
    uint64_t epoch_{};
    uint64_t hello_sent_unix_us_{};
    uint64_t pending_ack_sent_unix_us_{};
    int64_t pending_ack_sent_monotonic_us_{};
    uint64_t measured_clock_bound_us_{};
    int64_t last_clock_probe_monotonic_us_{};
    int64_t last_health_log_monotonic_us_{};
    uint64_t last_state_age_upper_us_{};
    uint64_t last_state_lease_left_us_{};
    uint64_t last_target_queue_age_us_{};
    uint64_t last_ack_rtt_us_{};
    uint64_t state_count_{};
    uint64_t target_count_{};
    uint64_t accepted_ack_count_{};
    uint64_t applied_ack_count_{};
    uint64_t last_clock_wall_us_{};
    int64_t last_clock_monotonic_us_{};
    std::thread worker_{};
    std::atomic<bool> stopping_{false};
    mutable std::mutex mutex_{};
    std::optional<AsyncStatePollResult> pending_sample_{};
    std::optional<PendingTarget> pending_target_{};
    uint64_t last_applied_sequence_{};
    uint64_t next_target_sequence_{1};
    uint64_t pending_ack_sequence_{};
    int64_t ack_deadline_us_{};
    int64_t next_target_send_us_{};
    int64_t last_state_expires_us_{};
    bool accepted_by_pi_{false};
    bool ready_{false};
    bool faulted_{false};
};

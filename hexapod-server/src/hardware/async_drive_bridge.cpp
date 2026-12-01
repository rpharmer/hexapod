#include "async_drive_bridge.hpp"

#include <openssl/rand.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <utility>

#include "async_observe_only_bridge.hpp"
#include "async_clock_health.hpp"
#include "hardware_state_codec.hpp"
#include "protocol_ids.hpp"

namespace wire = hexapod_bridge::async_link;
namespace clock_health = hexapod_bridge::async_clock_health;

namespace {
constexpr uint32_t kTargetLeaseUs = 100'000;
constexpr int64_t kTargetCadenceUs = 20'000;
constexpr int64_t kHelloDeadlineUs = 1'000'000;
constexpr int64_t kClockProbeMaxAgeUs = 1'000'000;
}  // namespace

AsyncDriveBridge::AsyncDriveBridge(std::unique_ptr<TcpPacketEndpoint> endpoint,
                                   uint32_t clock_uncertainty_us)
    : endpoint_(std::move(endpoint)), clock_uncertainty_us_(clock_uncertainty_us) {}

AsyncDriveBridge::~AsyncDriveBridge() {
    stopping_ = true;
    if (worker_.joinable()) worker_.join();
}

uint64_t AsyncDriveBridge::unixUs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count());
}

int64_t AsyncDriveBridge::monotonicUs() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool AsyncDriveBridge::init() {
    if (!endpoint_ || worker_.joinable() || clock_uncertainty_us_ == 0 ||
        clock_uncertainty_us_ > 50'000 ||
        RAND_bytes(reinterpret_cast<unsigned char*>(&epoch_), sizeof(epoch_)) != 1)
        return false;
    if (epoch_ == 0) epoch_ = 1;
    mailbox_.begin_epoch(epoch_);
    worker_ = std::thread(&AsyncDriveBridge::run, this);
    return true;
}

void AsyncDriveBridge::fault(const char* reason) {
    std::cerr << "async-drive-server fault=" << reason
              << " states=" << state_count_ << " targets=" << target_count_
              << " accepted-acks=" << accepted_ack_count_ << " applied-acks=" << applied_ack_count_ << '\n';
    // The worker is the sole endpoint owner; destruction closes TLS promptly.
    endpoint_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    faulted_ = true;
    ready_ = false;
    pending_target_.reset();
    pending_sample_.reset();
    last_state_expires_us_ = 0;
    mailbox_.disconnect();
}

bool AsyncDriveBridge::receive(const wire::Message& message, int64_t now_us) {
    if (message.epoch != epoch_) return false;
    if (!ready_) {
        const uint64_t wall = unixUs();
        const auto measured_bound = clock_health::round_trip_offset_bound_us(
            hello_sent_unix_us_, message.created_unix_us, wall);
        if (message.kind != wire::Kind::DriveHello ||
            message.payload != std::vector<uint8_t>{uint8_t(
                CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF)} ||
            !measured_bound || *measured_bound > clock_uncertainty_us_ ||
            message.created_unix_us > wall + clock_uncertainty_us_ ||
            (wall > message.created_unix_us &&
             wall - message.created_unix_us > 100'000)) {
            std::cerr << "async-drive-server clock-preflight rejected bound-us="
                      << (measured_bound ? std::to_string(*measured_bound) : "invalid")
                      << " budget-us=" << clock_uncertainty_us_
                      << " hello-round-trip-us=" << (wall >= hello_sent_unix_us_ ? wall-hello_sent_unix_us_ : 0)
                      << " peer-reply-minus-send-us=" << static_cast<int64_t>(message.created_unix_us)-static_cast<int64_t>(hello_sent_unix_us_)
                      << " receive-minus-peer-reply-us=" << static_cast<int64_t>(wall)-static_cast<int64_t>(message.created_unix_us) << '\n';
            return false;
        }
        std::cerr << "async-drive-server clock-preflight bound-us="
                  << *measured_bound << " budget-us=" << clock_uncertainty_us_
                  << " hello-round-trip-us=" << wall-hello_sent_unix_us_
                  << " peer-reply-minus-send-us=" << static_cast<int64_t>(message.created_unix_us)-static_cast<int64_t>(hello_sent_unix_us_)
                  << " receive-minus-peer-reply-us=" << static_cast<int64_t>(wall)-static_cast<int64_t>(message.created_unix_us) << '\n';
        measured_clock_bound_us_ = *measured_bound;
        last_clock_probe_monotonic_us_ = now_us;
        std::lock_guard<std::mutex> lock(mutex_);
        ready_ = true;
        return true;
    }
    if (message.kind == wire::Kind::State) {
        const auto published = mailbox_.publish(message, unixUs(), now_us,
                                                clock_uncertainty_us_);
        if (published == wire::StatePublishResult::Stale) return true;
        if (published != wire::StatePublishResult::Accepted) return false;
        const auto sample = mailbox_.consume(now_us);
        if (!sample) return false;
        const auto decoded = AsyncObserveOnlyBridge::decodeSample(*sample);
        if (decoded.status != AsyncStatePollStatus::NewSample) return false;
        last_state_age_upper_us_ = now_us >= static_cast<int64_t>(decoded.state.timestamp_us.value)
            ? static_cast<uint64_t>(now_us - static_cast<int64_t>(decoded.state.timestamp_us.value))
            : 0;
        last_state_lease_left_us_ =
            static_cast<uint64_t>(static_cast<int64_t>(decoded.expires_at_us.value) - now_us);
        ++state_count_;
        std::lock_guard<std::mutex> lock(mutex_);
        pending_sample_ = decoded;
        last_state_expires_us_ = static_cast<int64_t>(decoded.expires_at_us.value);
        return true;
    }
    if (message.kind == wire::Kind::TargetAck &&
        message.sequence == pending_ack_sequence_ && pending_ack_sequence_ != 0 &&
        now_us < ack_deadline_us_) {
        const auto code = static_cast<wire::TargetAckCode>(message.payload[0]);
        if (code == wire::TargetAckCode::Accepted && !accepted_by_pi_) {
            const auto measured_bound = clock_health::round_trip_offset_bound_us(
                pending_ack_sent_unix_us_, message.created_unix_us, unixUs());
            if (!measured_bound || *measured_bound > clock_uncertainty_us_) {
                std::cerr << "async-drive-server clock-ack rejected bound-us="
                          << (measured_bound ? std::to_string(*measured_bound) : "invalid")
                          << " budget-us=" << clock_uncertainty_us_ << '\n';
                return false;
            }
            measured_clock_bound_us_ = *measured_bound;
            last_clock_probe_monotonic_us_ = now_us;
            last_ack_rtt_us_ = now_us >= pending_ack_sent_monotonic_us_
                ? static_cast<uint64_t>(now_us - pending_ack_sent_monotonic_us_) : 0;
            ++accepted_ack_count_;
            accepted_by_pi_ = true;
            return true;
        }
        if (code == wire::TargetAckCode::AppliedByPico && accepted_by_pi_) {
            std::lock_guard<std::mutex> lock(mutex_);
            last_applied_sequence_ = pending_ack_sequence_;
            ++applied_ack_count_;
            pending_ack_sequence_ = 0;
            accepted_by_pi_ = false;
            return true;
        }
    }
    return false;
}

void AsyncDriveBridge::run() {
    try {
        hello_sent_unix_us_ = unixUs();
        const wire::Message hello{wire::Kind::DriveHello, epoch_, 0,
                                  hello_sent_unix_us_, 0, {}};
        if (!endpoint_->send_raw_tls(wire::encode(hello))) {
            fault("hello-send");
            return;
        }
        const int64_t hello_deadline = monotonicUs() + kHelloDeadlineUs;
        HardwareStateCodec codec;
        while (!stopping_) {
            const int64_t now = monotonicUs();
            const uint64_t wall = unixUs();
            if (last_clock_monotonic_us_ != 0 &&
                !clock_health::wall_clock_continuous(
                    last_clock_wall_us_, last_clock_monotonic_us_, wall, now,
                    clock_uncertainty_us_)) {
                fault("local-clock-step");
                return;
            }
            last_clock_wall_us_ = wall;
            last_clock_monotonic_us_ = now;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (faulted_) return;
                if ((!ready_ && now >= hello_deadline) ||
                    (ready_ && last_state_expires_us_ != 0 &&
                     now >= last_state_expires_us_)) {
                    faulted_ = true;
                    break;
                }
            }
            if (pending_ack_sequence_ != 0 && now >= ack_deadline_us_) {
                fault("ack-timeout");
                return;
            }
            const auto bytes = endpoint_->recv_raw_tls(5);
            if (!bytes) {
                fault("tls-read");
                return;
            }
            for (uint8_t byte : *bytes) {
                wire::Message message{};
                const auto result = decoder_.byte(byte, message);
                if (result == wire::Decoder::Result::Reject ||
                    (result == wire::Decoder::Result::Complete &&
                     !receive(message, monotonicUs()))) {
                    fault("message-decode-or-order");
                    return;
                }
            }
            std::optional<PendingTarget> target;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (ready_ && pending_target_ && pending_ack_sequence_ == 0 &&
                    last_state_expires_us_ > monotonicUs() &&
                    monotonicUs() >= next_target_send_us_) {
                    target = std::move(pending_target_);
                    pending_target_.reset();
                }
            }
            if (target) {
                // A safety stop may arrive after the queue was drained. Never
                // start another network write after observing that stop.
                if (stopping_) {
                    fault("operator-or-safety-stop");
                    return;
                }
                if (!clock_health::probe_fresh(last_clock_probe_monotonic_us_,
                                               monotonicUs(), kClockProbeMaxAgeUs)) {
                    fault("clock-bound-expired");
                    return;
                }
                const int64_t deadline = target->expires_monotonic_us;
                if (monotonicUs() >= deadline ||
                    deadline - monotonicUs() < kTargetLeaseUs - kTargetCadenceUs) {
                    fault("target-queued-too-long");
                    return;
                }
                const uint64_t sequence = next_target_sequence_++;
                // The Pi may have been configured with a smaller uncertainty
                // than the measured host-to-host bound. Subtract the entire
                // measured bound from the wire lease, independently of the
                // Pi's own subtraction, so it cannot apply a stale target.
                const auto wire_lease_us = clock_health::conservative_target_lease_us(
                    kTargetLeaseUs, measured_clock_bound_us_);
                if (!wire_lease_us) {
                    fault("clock-bound-consumed-lease");
                    return;
                }
                const wire::Message command{wire::Kind::Target, epoch_, sequence,
                                            target->created_unix_us, *wire_lease_us,
                                            codec.encode_joint_targets(target->value)};
                pending_ack_sent_unix_us_ = unixUs();
                pending_ack_sent_monotonic_us_ = monotonicUs();
                if (!wire::valid_message(command) ||
                    !endpoint_->send_raw_tls(wire::encode(command)) ||
                    monotonicUs() >= deadline) {
                    fault("target-send-or-expiry");
                    return;
                }
                pending_ack_sequence_ = sequence;
                last_target_queue_age_us_ = static_cast<uint64_t>(
                    kTargetLeaseUs - (deadline - monotonicUs()));
                ++target_count_;
                ack_deadline_us_ = deadline;
                accepted_by_pi_ = false;
                next_target_send_us_ = monotonicUs() + kTargetCadenceUs;
            }
            if (ready_ && (last_health_log_monotonic_us_ == 0 ||
                           now - last_health_log_monotonic_us_ >= 1'000'000)) {
                last_health_log_monotonic_us_ = now;
                std::cerr << "async-drive-server health clock-bound-us="
                          << measured_clock_bound_us_ << " clock-probe-age-us="
                          << std::max<int64_t>(0, now - last_clock_probe_monotonic_us_)
                          << " state-age-upper-us="
                          << last_state_age_upper_us_ << " state-lease-left-us="
                          << last_state_lease_left_us_ << " target-queue-age-us="
                          << last_target_queue_age_us_ << " accepted-ack-rtt-us="
                          << last_ack_rtt_us_ << " states=" << state_count_
                          << " targets=" << target_count_ << " accepted-acks="
                          << accepted_ack_count_ << " applied-acks="
                          << applied_ack_count_ << '\n';
            }
        }
    } catch (...) {
        fault("exception");
    }
    fault(stopping_ ? "operator-or-safety-stop" : "hello-or-state-lease");
}

AsyncStatePollResult AsyncDriveBridge::pollAsyncDrivingState() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (faulted_ || (last_state_expires_us_ != 0 &&
                     monotonicUs() >= last_state_expires_us_)) return {};
    if (!pending_sample_) return {AsyncStatePollStatus::Waiting, {}, {}};
    const auto sample = *pending_sample_;
    pending_sample_.reset();
    return sample;
}

bool AsyncDriveBridge::submitAsyncJointTargets(const JointTargets& target) {
    for (const auto& leg : target.leg_states)
        for (const auto& joint : leg.joint_state)
            if (!std::isfinite(joint.pos_rad.value)) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || faulted_ || stopping_ ||
        last_state_expires_us_ <= monotonicUs()) return false;
    pending_target_ = PendingTarget{target, unixUs(), monotonicUs() + kTargetLeaseUs};
    return true;
}

void AsyncDriveBridge::stopAsyncDriving() {
    stopping_ = true;
    std::lock_guard<std::mutex> lock(mutex_);
    pending_target_.reset();
}

uint64_t AsyncDriveBridge::lastAppliedSequence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_applied_sequence_;
}

bool AsyncDriveBridge::faulted() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return faulted_;
}

#include "async_target_scheduler.hpp"
#include "protocol_ids.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>

using hexapod_bridge::AsyncTargetScheduler;
using hexapod_bridge::TargetOfferResult;
using hexapod_bridge::TargetAuthorizationEvidence;

constexpr TargetAuthorizationEvidence kReadyEvidence{
    uint8_t(CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF), true, true};

namespace {

bool expect(bool condition, const char* description) {
    if (!condition) std::cerr << "FAIL: " << description << '\n';
    return condition;
}

std::array<float, kProtocolJointCount> angles(float value = 0.0f) {
    std::array<float, kProtocolJointCount> result{};
    result.fill(value);
    return result;
}

bool latest_only_and_ack() {
    AsyncTargetScheduler scheduler(10'000, 50'000);
    bool ok = true;
    scheduler.begin_epoch(1);
    ok &= expect(!scheduler.authorized(), "new epoch must start disarmed");
    ok &= expect(scheduler.offer(1, 1, angles(), 40'000, 1'000) ==
                     TargetOfferResult::NotAuthorized, "target cannot arm epoch");
    ok &= expect(!scheduler.authorize_epoch(1, {0, true, true}),
                 "old Pico without watchdog capability cannot authorize targets");
    ok &= expect(!scheduler.authorize_epoch(1, {CAPABILITY_TARGET_WATCHDOG, true, true}),
                 "watchdog alone cannot prove outputs stayed off at boot");
    ok &= expect(!scheduler.authorize_epoch(1, {
                     kReadyEvidence.pico_granted_capabilities, false, true}),
                 "enabled outputs cannot authorize a new epoch");
    ok &= expect(!scheduler.authorize_epoch(1, {
                     kReadyEvidence.pico_granted_capabilities, true, false}),
                 "Pico evidence is not an operator re-arm decision");
    ok &= expect(scheduler.authorize_epoch(1, kReadyEvidence),
                 "complete authorization evidence succeeds");
    ok &= expect(!scheduler.authorize_epoch(1, kReadyEvidence),
                 "authorization is not repeatable");
    ok &= expect(scheduler.offer(1, 1, angles(0.1f), 40'000, 1'000) ==
                     TargetOfferResult::Accepted, "first target accepted");
    ok &= expect(scheduler.offer(1, 2, angles(0.2f), 40'000, 1'001) ==
                     TargetOfferResult::ReplacedPending, "newer target replaces pending");
    ok &= expect(scheduler.replaced_count() == 1, "replacement counted");
    const auto first = scheduler.dispatch(1'001);
    ok &= expect(first && first->sequence == 2 && first->positions_rad[0] == 0.2f,
                 "only latest target dispatched");
    ok &= expect(!scheduler.last_applied_target_fresh(1'001),
                 "dispatch is not a Pico acknowledgement");
    ok &= expect(!scheduler.dispatch(1'002), "only one target in flight");
    ok &= expect(scheduler.offer(1, 3, angles(0.3f), 40'000, 2'000) ==
                     TargetOfferResult::Accepted, "new target may wait behind in-flight");
    ok &= expect(scheduler.complete(1, 2, true, 3'000), "matching Pico ACK accepted");
    ok &= expect(scheduler.last_applied_sequence() == 2 &&
                     scheduler.last_applied_target_fresh(3'000),
                 "only acknowledged target becomes applied");
    ok &= expect(!scheduler.dispatch(9'999), "minimum local dispatch interval enforced");
    const auto second = scheduler.dispatch(11'001);
    ok &= expect(second && second->sequence == 3, "pending target dispatched when due");
    ok &= expect(scheduler.complete(1, 3, true, 12'000), "second ACK accepted");
    ok &= expect(!scheduler.last_applied_target_fresh(42'000),
                 "applied target freshness expires independently of link activity");
    ok &= expect(!scheduler.check_deadlines(42'000) && scheduler.faulted(),
                 "local timer faults on stale applied target without network activity");
    return ok;
}

bool rejects_bad_targets() {
    AsyncTargetScheduler scheduler(0, 100);
    scheduler.begin_epoch(7);
    scheduler.authorize_epoch(7, kReadyEvidence);
    bool ok = true;
    auto bad = angles();
    bad[17] = std::numeric_limits<float>::quiet_NaN();
    ok &= expect(scheduler.offer(7, 1, bad, 50, 1) == TargetOfferResult::Invalid,
                 "non-finite joint rejected");
    bad[17] = std::numeric_limits<float>::infinity();
    ok &= expect(scheduler.offer(7, 1, bad, 50, 1) == TargetOfferResult::Invalid,
                 "infinite joint rejected");
    ok &= expect(scheduler.offer(7, 1, angles(), 0, 1) == TargetOfferResult::Invalid,
                 "zero lease rejected");
    ok &= expect(scheduler.offer(7, 1, angles(), 101, 1) == TargetOfferResult::Invalid,
                 "oversized lease rejected");
    ok &= expect(scheduler.offer(7, 1, angles(), 50,
                                 std::numeric_limits<int64_t>::max() - 49) ==
                     TargetOfferResult::Invalid, "expiry overflow rejected");
    ok &= expect(scheduler.offer(8, 1, angles(), 50, 1) == TargetOfferResult::WrongEpoch,
                 "wrong epoch rejected");
    ok &= expect(scheduler.offer(7, 1, angles(), 50, 1) == TargetOfferResult::Accepted,
                 "invalid offer did not consume sequence");
    ok &= expect(scheduler.offer(7, 1, angles(), 50, 2) == TargetOfferResult::Replay,
                 "duplicate sequence rejected");
    ok &= expect(scheduler.offer(7, 0, angles(), 50, 2) == TargetOfferResult::Replay,
                 "zero sequence rejected");
    return ok;
}

bool expiry_and_reconnect() {
    AsyncTargetScheduler scheduler(100, 1'000);
    bool ok = true;
    scheduler.begin_epoch(10);
    scheduler.authorize_epoch(10, kReadyEvidence);
    scheduler.offer(10, 1, angles(), 100, 0);
    ok &= expect(!scheduler.dispatch(100) && scheduler.expired_count() == 1,
                 "expired pending target never dispatched");
    scheduler.offer(10, 2, angles(), 100, 200);
    ok &= expect(scheduler.dispatch(200).has_value(), "fresh target dispatched");
    ok &= expect(!scheduler.complete(10, 2, true, 300) && scheduler.faulted(),
                 "late Pico ACK faults rather than reporting applied");
    ok &= expect(scheduler.offer(10, 3, angles(), 100, 300) ==
                     TargetOfferResult::Faulted, "fault rejects subsequent targets");

    scheduler.begin_epoch(11);
    ok &= expect(!scheduler.faulted() && !scheduler.authorized() &&
                     !scheduler.last_applied_target_fresh(301),
                 "new epoch clears fault and cached application but remains disarmed");
    ok &= expect(!scheduler.complete(10, 2, true, 301),
                 "old-epoch ACK cannot affect new epoch");
    ok &= expect(scheduler.authorize_epoch(11, kReadyEvidence), "new epoch needs explicit authorization");
    ok &= expect(scheduler.offer(10, 4, angles(), 100, 301) ==
                     TargetOfferResult::WrongEpoch, "old-epoch target rejected");
    scheduler.offer(11, 1, angles(), 100, 301);
    scheduler.disconnect();
    ok &= expect(!scheduler.dispatch(302) && scheduler.faulted() &&
                     !scheduler.authorized(), "disconnect discards queued work");
    scheduler.begin_epoch(11);
    ok &= expect(scheduler.faulted() && !scheduler.authorize_epoch(11, kReadyEvidence),
                 "reused ownership epoch cannot clear a fault");
    scheduler.begin_epoch(12);
    ok &= expect(!scheduler.faulted() && scheduler.authorize_epoch(12, kReadyEvidence),
                 "distinct ownership epoch can be explicitly authorized");
    return ok;
}

bool jitter_and_missing_ack() {
    AsyncTargetScheduler scheduler(2'000, 10'000);
    scheduler.begin_epoch(20);
    scheduler.authorize_epoch(20, kReadyEvidence);
    bool ok = true;
    for (uint64_t sequence = 1; sequence <= 1'000; ++sequence) {
        const auto result = scheduler.offer(20, sequence, angles(), 5'000,
                                            static_cast<int64_t>(sequence));
        ok &= expect(result == (sequence == 1 ? TargetOfferResult::Accepted
                                                 : TargetOfferResult::ReplacedPending),
                     "burst coalesces into one pending target");
    }
    ok &= expect(scheduler.replaced_count() == 999,
                 "burst replacement count matches dropped targets");
    const auto newest = scheduler.dispatch(1'001);
    ok &= expect(newest && newest->sequence == 1'000,
                 "burst never replays intermediate targets");
    ok &= expect(!scheduler.complete(20, 1'000, false, 1'002) && scheduler.faulted(),
                 "Pico NACK faults without claiming application");
    ok &= expect(!scheduler.last_applied_target_fresh(1'002),
                 "NACK cannot become a fresh applied target");

    scheduler.begin_epoch(21);
    scheduler.authorize_epoch(21, kReadyEvidence);
    scheduler.offer(21, 1, angles(), 5'000, 2'000);
    ok &= expect(scheduler.dispatch(2'000).has_value(), "new epoch dispatches");
    ok &= expect(!scheduler.complete(21, 2, true, 2'001) && scheduler.faulted(),
                 "wrong Pico sequence faults");

    scheduler.begin_epoch(22);
    scheduler.authorize_epoch(22, kReadyEvidence);
    scheduler.offer(22, 1, angles(), 100, 3'000);
    ok &= expect(scheduler.dispatch(3'000).has_value(), "target enters USB flight");
    ok &= expect(!scheduler.check_deadlines(3'100) && scheduler.faulted(),
                 "missing Pico ACK faults on local timer without network activity");
    return ok;
}

bool rejects_invalid_settings() {
    bool ok = true;
    try {
        AsyncTargetScheduler invalid(-1, 100);
        ok &= expect(false, "negative dispatch interval must throw");
    } catch (const std::invalid_argument&) {
    }
    try {
        AsyncTargetScheduler invalid(1, 0);
        ok &= expect(false, "zero maximum lease must throw");
    } catch (const std::invalid_argument&) {
    }
    return ok;
}

}  // namespace

int main() {
    bool ok = true;
    ok &= latest_only_and_ack();
    ok &= rejects_bad_targets();
    ok &= expiry_and_reconnect();
    ok &= jitter_and_missing_ack();
    ok &= rejects_invalid_settings();
    return ok ? 0 : 1;
}

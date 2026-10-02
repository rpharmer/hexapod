#include "async_usb_work_coordinator.hpp"
#include "protocol_ids.hpp"

#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>

using hexapod_bridge::AsyncUsbWorkCoordinator;
using hexapod_bridge::AsyncUsbWorkKind;
using hexapod_bridge::TargetOfferResult;

namespace {

constexpr hexapod_bridge::TargetAuthorizationEvidence kReady{
    uint8_t(CAPABILITY_TARGET_WATCHDOG | CAPABILITY_SAFE_BOOT_OUTPUTS_OFF), true, true};

bool expect(bool condition, const char* label) {
    if (!condition) std::cerr << "FAIL: " << label << '\n';
    return condition;
}

std::array<float, kProtocolJointCount> angles() { return {}; }

AsyncUsbWorkCoordinator coordinator() {
    return AsyncUsbWorkCoordinator(20'000, 100'000, 60'000, 80'000,
                                   5'000, 80'000);
}

bool state_then_fresh_target() {
    auto worker = coordinator();
    bool ok = true;
    worker.begin_epoch(1, 0);
    ok &= expect(!worker.faulted() && !worker.authorized(),
                 "epoch starts healthy but disarmed");
    ok &= expect(worker.offer_target(1, 1, angles(), 40'000, 1'000) ==
                     TargetOfferResult::NotAuthorized,
                 "target cannot authorize itself");
    const auto state = worker.next(0);
    ok &= expect(state && state->kind == AsyncUsbWorkKind::ReadState &&
                     state->started_monotonic_us == 0, "first work reads state");
    ok &= expect(!worker.authorize_epoch(1, {0, true, true}),
                 "missing watchdog capability cannot arm");
    ok &= expect(worker.authorize_epoch(1, kReady),
                 "complete evidence authorizes current epoch");
    ok &= expect(worker.offer_target(1, 1, angles(), 40'000, 1'000) ==
                     TargetOfferResult::Accepted, "fresh target accepted");
    ok &= expect(!worker.next(2'000), "one Pico request at a time");
    if (!state) return false;
    const auto sample = worker.complete(state->id, true, 5'000);
    ok &= expect(sample && sample->kind == AsyncUsbWorkKind::ReadState &&
                     sample->state_sequence == 1 &&
                     sample->state_acquired_not_before_us == 0,
                 "state acquisition is USB request start, not reply time");
    const auto target = worker.next(5'000);
    ok &= expect(target && target->kind == AsyncUsbWorkKind::ApplyTarget &&
                     target->target && target->target->sequence == 1,
                 "pending fresh target has priority after state ACK");
    ok &= expect(worker.last_applied_target_sequence() == 0,
                 "dispatch alone is not application");
    if (!target) return false;
    const auto applied = worker.complete(target->id, true, 6'000);
    ok &= expect(applied && applied->applied_target_sequence == 1 &&
                     worker.last_applied_target_sequence() == 1,
                 "only matching Pico ACK marks target applied");
    ok &= expect(!worker.next(6'001), "state read respects period");
    const auto next_state = worker.next(25'000);
    ok &= expect(next_state && next_state->kind == AsyncUsbWorkKind::ReadState &&
                     next_state->id != state->id, "state acquisition resumes");
    return ok;
}

bool expired_target_never_dispatches() {
    auto worker = coordinator();
    worker.begin_epoch(2, 0);
    worker.authorize_epoch(2, kReady);
    const auto state = worker.next(0);
    if (!state) return false;
    bool ok = true;
    ok &= expect(worker.offer_target(2, 1, angles(), 5'000, 1'000) ==
                     TargetOfferResult::Accepted, "target queued behind state read");
    ok &= expect(worker.complete(state->id, true, 10'000).has_value(),
                 "state ACK still within its own lease");
    ok &= expect(!worker.next(10'000) && worker.expired_target_count() == 1 &&
                     worker.last_applied_target_sequence() == 0,
                 "expired queued target never reaches Pico");
    ok &= expect(worker.next(30'000).has_value(),
                 "expired target does not block later state reads");
    return ok;
}

bool late_or_mismatched_replies_fault() {
    bool ok = true;
    auto missing = coordinator();
    missing.begin_epoch(3, 0);
    const auto state = missing.next(0);
    ok &= expect(state && !missing.check_deadlines(60'000) && missing.faulted(),
                 "missing Pico reply faults at its deadline");
    if (state) {
        ok &= expect(!missing.complete(state->id, true, 60'001),
                     "late ACK cannot revive fault");
    }

    auto wrong = coordinator();
    wrong.begin_epoch(4, 0);
    const auto first = wrong.next(0);
    if (!first) return false;
    ok &= expect(!wrong.complete(first->id + 1, true, 1'000) && wrong.faulted(),
                 "wrong work ID faults");

    auto invalid = coordinator();
    invalid.begin_epoch(5, 0);
    const auto read = invalid.next(0);
    if (!read) return false;
    ok &= expect(!invalid.complete(read->id, false, 1'000) && invalid.faulted(),
                 "malformed or rejected Pico reply faults");

    auto target = coordinator();
    target.begin_epoch(6, 0);
    target.authorize_epoch(6, kReady);
    target.offer_target(6, 1, angles(), 10'000, 0);
    const auto first_state = target.next(0);
    if (!first_state || !target.complete(first_state->id, true, 1'000)) return false;
    const auto work = target.next(1'000);
    ok &= expect(work && work->kind == AsyncUsbWorkKind::ApplyTarget,
                 "target is eligible before state read");
    if (work) {
        ok &= expect(!target.complete(work->id, true, 10'000) && target.faulted(),
                     "target ACK at original lease expiry is rejected");
    }

    AsyncUsbWorkCoordinator stale_state(20'000, 200'000, 100'000, 80'000,
                                        5'000, 80'000);
    stale_state.begin_epoch(9, 0);
    const auto slow_read = stale_state.next(0);
    if (!slow_read) return false;
    ok &= expect(!stale_state.complete(slow_read->id, true, 80'000) &&
                     stale_state.faulted(),
                 "state reply at original acquisition lease is rejected");
    return ok;
}

bool state_starvation_and_epoch_reset() {
    auto worker = coordinator();
    worker.begin_epoch(7, 0);
    worker.authorize_epoch(7, kReady);
    bool ok = true;
    const auto first_state = worker.next(0);
    if (!first_state || !worker.complete(first_state->id, true, 1'000)) return false;
    for (uint64_t seq = 1; seq <= 7; ++seq) {
        const int64_t now = static_cast<int64_t>(seq) * 10'000;
        ok &= expect(worker.offer_target(7, seq, angles(), 80'000, now) ==
                         TargetOfferResult::Accepted,
                     "new target accepted under continuous load");
        auto work = worker.next(now);
        if (!work) return false;
        if (work->kind == AsyncUsbWorkKind::ReadState) {
            ok &= expect(now >= 21'000,
                         "only a due state read preempts a fresh target");
            ok &= expect(worker.complete(work->id, true, now + 1'000).has_value(),
                         "due state read completes under target traffic");
            work = worker.next(now + 1'000);
            if (!work) return false;
        }
        ok &= expect(work->kind == AsyncUsbWorkKind::ApplyTarget,
                     "target follows any due state read");
        ok &= expect(worker.complete(work->id, true, now + 2'000).has_value(),
                     "target ACK handled");
    }
    const auto refresh = worker.next(81'000);
    ok &= expect(refresh && refresh->kind == AsyncUsbWorkKind::ReadState,
                 "feedback keeps its cadence under sustained target traffic");
    ok &= expect(!worker.check_deadlines(141'000) && worker.faulted(),
                 "unanswered state refresh faults at its reply deadline");

    worker.begin_epoch(8, 101'000);
    ok &= expect(!worker.faulted() && !worker.authorized() &&
                     worker.state_sequence() == 0 &&
                     worker.last_applied_target_sequence() == 0,
                 "distinct epoch clears work and starts disarmed");
    const auto next_state = worker.next(101'000);
    if (!next_state) return false;
    ok &= expect(!worker.complete(1, true, 101'001) && worker.faulted(),
                 "old work ID cannot complete new epoch");
    worker.begin_epoch(8, 102'000);
    ok &= expect(worker.faulted(), "reused ownership epoch cannot clear fault");
    return ok;
}

bool acquisition_age_preempts_target() {
    auto worker = coordinator();
    worker.begin_epoch(10, 0);
    worker.authorize_epoch(10, kReady);
    const auto first = worker.next(0);
    if (!first || !worker.complete(first->id, true, 30'000)) return false;
    bool ok = true;
    ok &= expect(worker.offer_target(10, 1, angles(), 40'000, 70'000) ==
                     TargetOfferResult::Accepted, "fresh target offered");
    const auto refresh = worker.next(80'000);
    ok &= expect(refresh && refresh->kind == AsyncUsbWorkKind::ReadState &&
                     !worker.state_sample_fresh(80'000),
                 "USB request-start age, not reply time, controls target dispatch");
    if (!refresh) return false;
    ok &= expect(worker.complete(refresh->id, true, 85'000).has_value(),
                 "new state refresh completes");
    const auto target = worker.next(85'000);
    ok &= expect(target && target->kind == AsyncUsbWorkKind::ApplyTarget &&
                     target->target && target->target->sequence == 1,
                 "target dispatches only after fresh state");
    return ok;
}

bool rejects_invalid_settings() {
    bool ok = true;
    const auto must_throw = [&ok](int64_t period, int64_t gap, int64_t reply,
                                  int64_t validity) {
        try {
            AsyncUsbWorkCoordinator bad(period, gap, reply, validity, 0, 100);
            ok &= expect(false, "invalid timing must throw");
        } catch (const std::invalid_argument&) {
        }
    };
    must_throw(0, 100, 10, 20);
    must_throw(20, 20, 10, 20);
    must_throw(20, 100, 0, 20);
    must_throw(20, 100, 10, 0);
    must_throw(20, 100, 10, 101);
    must_throw(20, 5'000'000'000LL, 10, 4'294'967'296LL);
    return ok;
}

}  // namespace

int main() {
    bool ok = true;
    ok &= state_then_fresh_target();
    ok &= expired_target_never_dispatches();
    ok &= late_or_mismatched_replies_fault();
    ok &= state_starvation_and_epoch_reset();
    ok &= acquisition_age_preempts_target();
    ok &= rejects_invalid_settings();
    return ok ? 0 : 1;
}

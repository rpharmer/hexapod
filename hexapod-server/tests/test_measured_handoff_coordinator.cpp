#include "measured_handoff_coordinator.hpp"
#include "measured_handoff_path.hpp"
#include "requested_motion_change.hpp"
#include "wave_step_executor.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {

using Handoff = MeasuredHandoffCoordinator;
using State = Handoff::State;
using Reason = Handoff::Reason;
using Action = Handoff::Action;

constexpr unsigned kSupport = (1u << 0) | (1u << 3) | (1u << 4);
constexpr std::uint64_t kStart = 1'000'000;
constexpr std::uint64_t kSlotEnd = kStart + 300'000;

void check(bool condition, const char* message) {
    if (condition) return;
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

Handoff::Request request() {
    return {2, kSupport, {kStart, kStart + 10'000, kSlotEnd, .080}, 5'000,
            {/*vx*/ 0.20, /*vy*/ 0.0, /*yaw*/ 0.0, /*valid*/ true}};
}

void testPreSlewRequestedMotionChange() {
    check(classifyRequestedMotionChange(0.20, 0.0, 0.0, -0.20, 0.0, 0.0, true, true) ==
              RequestedMotionChange::Reverse,
        "pre-slew planar opposite travel is a reverse");
    check(classifyRequestedMotionChange(0.20, 0.0, 0.0, 0.19, 0.0, 0.0, true, true) ==
              RequestedMotionChange::None,
        "a one-tick slew-sized nudge is not a reverse");
    check(classifyRequestedMotionChange(0.20, 0.0, 0.0, 0.0, 0.0, 0.0, true, true) ==
              RequestedMotionChange::Stop,
        "travel collapsing below the live threshold is a stop");
    check(classifyRequestedMotionChange(0.20, 0.0, 0.0, 0.0, 0.0, 0.0, true, false) ==
              RequestedMotionChange::Stop,
        "leaving WALK is a stop");
    check(classifyRequestedMotionChange(0.0, 0.0, 0.40, 0.0, 0.0, -0.40, true, true) ==
              RequestedMotionChange::Heading,
        "frame-consistent yaw sign flip is a heading change");
    check(requestedMotionContinues(0.20, 0.0, 0.0, 0.18, 0.02, 0.0, true, true),
        "small heading-preserving change continues the booked demand");
}

Handoff::Feedback sample(std::uint64_t id, std::uint64_t elapsed_us) {
    return {id, kStart + elapsed_us, kSupport, true, true,
        Handoff::SupportProof{kSupport, {.250, WaveSupportForecast::Limit::None}}, .120};
}

Handoff::Decision observe(Handoff& handoff, const Handoff::Feedback& feedback) {
    return handoff.update(feedback.measured_us, true, feedback);
}

void release(Handoff& handoff) {
    check(handoff.book(request()), "can book the support exchange");
    check(observe(handoff, sample(10, 10'000)).state == State::Preparing,
        "one measured sample does not release");
    check(observe(handoff, sample(11, 15'000)).action == Action::Release,
        "two consecutive proved samples release");
    check(handoff.awaitingCommit() && handoff.acknowledgeCommit(kStart + 15'000) &&
          !handoff.awaitingCommit(),
        "release stays provisional until the executor commit is acknowledged");
}

void testDelayedReleaseAndLanding() {
    Handoff handoff;
    check(handoff.book(request()), "valid request books");
    check(!handoff.book(request()), "second proposal cannot overwrite active request");
    check(observe(handoff, sample(10, 5'000)).reason == Reason::Early,
        "booked support cannot release before its slot");
    check(handoff.update(kStart + 10'000, true, std::nullopt).reason == Reason::MissingFeedback,
        "missing feedback delays the original request");
    auto feedback = sample(12, 15'000);
    feedback.loaded_support_mask = kSupport & ~(1u << 4);
    check(observe(handoff, feedback).reason == Reason::SupportNotProven,
        "missing receiver load blocks the departure");
    feedback = sample(13, 20'000);
    feedback.donor_ready_to_release = false;
    check(observe(handoff, feedback).reason == Reason::DonorNotReady,
        "supporting load is insufficient while the donor still carries load");
    feedback = sample(14, 25'000);
    feedback.measured_support->forecast.duration_s = .199;
    check(observe(handoff, feedback).reason == Reason::SupportHorizon,
        "remaining support includes the landing grace");
    feedback = sample(15, 30'000);
    check(observe(handoff, feedback).state == State::Preparing, "new proof begins");
    check(handoff.update(kStart + 32'000, true, feedback).action == Action::None,
        "repeated sample cannot release");
    check(handoff.activeRequest() && handoff.activeRequest()->donor == 2 &&
          handoff.activeRequest()->support_mask == kSupport,
        "the pending donor and its support survive delayed evidence");
    check(observe(handoff, sample(16, 35'000)).action == Action::Release,
        "pending donor releases on fresh proof");

    check(handoff.acknowledgeCommit(kStart + 35'000), "executor acknowledges the release");
    using StepOutcome = WaveStepExecutor::Outcome;
    const RateFeasibleSwing swing{.lift_s = .050, .arrival_s = .100, .duration_s = .120};
    WaveStepExecutor step;
    check(step.commit(2, kStart + 35'000, 16, true, swing, 0.0, true, 0.0, .050),
        "executor commits the booked flight");
    // These two fresh loaded samples still belong to the starting plant.
    check(step.observe(kStart + 40'000, 17, true, true, 0.0, true) == StepOutcome::Running &&
          observe(handoff, sample(17, 40'000)).state == State::InFlight &&
          step.observe(kStart + 45'000, 18, true, true, 0.0, true) == StepOutcome::Running &&
          observe(handoff, sample(18, 45'000)).state == State::InFlight &&
          handoff.inhibitsNewDeparture(), "grounded preload cannot return ownership");
    check(step.observe(kStart + 155'000, 40, true, true, 0.0, true) == StepOutcome::Running &&
          step.observe(kStart + 160'000, 41, true, true, 0.0, true) == StepOutcome::MissedLift &&
          step.takeLastOutcome() == StepOutcome::MissedLift,
        "executor distinguishes an unlifted donor from a touchdown");
    check(handoff.finish(Handoff::Terminal::MissedLift).state == State::Cancelled &&
          !handoff.inhibitsNewDeparture(), "missed lift releases ownership exactly once");
}

void testFeedbackAndExpiry() {
    Handoff handoff;
    auto booking = request();
    booking.support_mask |= 1u << booking.donor;
    check(!handoff.book(booking), "donor cannot be its own support");
    check(handoff.book(request()), "valid replacement books");
    auto feedback = sample(10, 10'000);
    check(handoff.update(kStart + 16'000, true, feedback).reason == Reason::InvalidFeedback,
        "old observation cannot confer release");
    feedback = sample(11, 17'000);
    feedback.fitted_swing_s = std::numeric_limits<double>::infinity();
    check(observe(handoff, feedback).reason == Reason::SwingNotReady,
        "non-finite fit cannot confer release");
    check(observe(handoff, sample(12, 20'000)).action == Action::None, "collect first valid sample");
    check(observe(handoff, sample(14, 25'000)).reason == Reason::FeedbackGap,
        "skipped observation breaks the proof streak");
    check(handoff.update(kStart + 27'000, true, sample(13, 24'000)).reason == Reason::InvalidFeedback,
        "older sample cannot advance proof");
    check(observe(handoff, sample(15, 30'000)).reason == Reason::AwaitingSecondProof,
        "out-of-order evidence reset the streak");
    feedback = sample(16, 35'000);
    feedback.measured_support->mask = (1u << 0) | (1u << 3) | (1u << 5);
    check(observe(handoff, feedback).reason == Reason::SupportNotProven,
        "a forecast for another triangle cannot release the booked donor");
    check(observe(handoff, sample(17, 40'000)).reason == Reason::AwaitingSecondProof,
        "a new proof streak starts on the booked triangle");
    check(observe(handoff, sample(18, 50'000)).reason == Reason::FeedbackGap,
        "adjacent sample IDs across a timing gap do not prove continuous support");
    const auto decision = handoff.update(kSlotEnd, true, std::nullopt);
    check(decision.state == State::Cancelled && decision.reason == Reason::Expired,
        "expiry cancels a pending request");

    Handoff stopped;
    check(stopped.book(request()), "can start another exchange");
    const auto cancelled = stopped.update(kStart + 10'000, false, sample(10, 10'000));
    check(cancelled.state == State::Cancelled && cancelled.reason == Reason::CommandChanged,
        "stop before release cancels the request");
}

void testRecovery() {
    Handoff handoff;
    release(handoff);
    check(handoff.ownsBoundedReturn() && handoff.inhibitsNewDeparture() &&
          handoff.state() == State::InFlight,
        "release starts owned flight that inhibits competing departures");
    check(handoff.boundedReturnBudgetS(kStart + 15'000) > 0.0,
        "in-flight ownership exposes a bounded return budget");
    auto feedback = sample(12, 20'000);
    feedback.body_within_path = false;
    const auto decision = observe(handoff, feedback);
    check(decision.state == State::Returning && decision.action == Action::Return &&
          decision.reason == Reason::BodyPath, "body excursion calls for a return");
    check(handoff.ownsBoundedReturn() && handoff.inhibitsNewDeparture() &&
          handoff.returnDeadlineUs() > kStart + 20'000 &&
          handoff.boundedReturnBudgetS(kStart + 20'000) > 0.0,
        "Action::Return keeps planted-support ownership and a finite replan budget");
    check(handoff.activeRequest() && !handoff.book(request()), "recovering foot keeps ownership");
    check(handoff.update(kSlotEnd + 1, false, std::nullopt).reason == Reason::BodyPath,
        "recovery retains the cause through a stop or timeout");

    feedback = sample(68, 305'000);
    feedback.loaded_support_mask = 0;
    feedback.body_within_path = false;
    check(observe(handoff, feedback).state == State::Returning,
        "support updates cannot finish the bounded return");
    check(handoff.finish(Handoff::Terminal::Landed).state == State::Landed,
        "executor terminal finishes recovery");
    check(!handoff.ownsBoundedReturn() && !handoff.inhibitsNewDeparture() &&
          handoff.boundedReturnBudgetS(kStart + 320'000) == 0.0,
        "landing clears bounded-return ownership and departure inhibit");

    Handoff lost_support;
    release(lost_support);
    feedback = sample(12, 20'000);
    feedback.loaded_support_mask = 0;
    check(observe(lost_support, feedback).reason == Reason::SupportNotProven,
        "lost measured support triggers recovery");

    Handoff timeout;
    release(timeout);
    const auto expired = observe(timeout, sample(51, 220'000));
    check(expired.state == State::Returning && expired.reason == Reason::Expired,
        "late landing requests a return even while the booked slot remains open");
}

void testRecordedApproachHorizon() {
    // Four successful 2 mm approach fits from the staged R1 observe replay
    // (server clock). Even the best loaded triangle cannot support the fit.
    // See PLAN_WAVE_SWING_EXECUTION.md for the source tape and digest.
    struct RecordedFit {
        std::uint64_t time_us;
        double fit_s;
        double max_measured_support_s;
        double max_braked_support_s;
    };
    constexpr RecordedFit fits[]{
        {57'242'000, .211550, .080, .355},
        {57'247'000, .206315, .100, .350},
        {57'252'000, .206957, .100, .345},
        {57'257'000, .207792, .100, .340},
    };
    // The trace records the eligible feet and the best horizon across their
    // triangles. Supply any eligible triangle with that optimistic bound.
    // This replay can prove rejection, not a particular triangle's viability.
    constexpr unsigned kEligible = 46;
    constexpr unsigned kCandidate = (1u << 1) | (1u << 2) | (1u << 3);
    constexpr auto kReady = fits[0].time_us;
    const auto window = WaveExchangeWindow::book(kReady, 0.0, fits[0].fit_s, .080, .355);
    Handoff handoff;
    check(window && handoff.book({4, kCandidate, *window, 5'000}),
        "recorded approach has time in the booked window");
    std::uint64_t id = 0;
    for (const auto& fit : fits) {
        check(fit.fit_s + .080 < fit.max_braked_support_s,
            "braking counterfactual would appear to have adequate time");
        const Handoff::Feedback feedback{++id, fit.time_us, kEligible, true, true,
            Handoff::SupportProof{kCandidate, {fit.max_measured_support_s, WaveSupportForecast::Limit::None}},
            fit.fit_s};
        const auto decision = observe(handoff, feedback);
        check(decision.state == State::Preparing && decision.action == Action::None &&
              decision.reason == Reason::SupportHorizon,
            "each recorded approach remains blocked by the measured support horizon");
    }
}

// H4 retain-gate / noninterference: paired target books the R1 window and the
// measured-support retain gate holds every departure; the passing comparison
// sees the same samples without ever booking, so the handoff never triggers.
void testPairedRetainGateNoninterferenceComparison() {
    struct RecordedFit {
        std::uint64_t time_us;
        double fit_s;
        double max_measured_support_s;
    };
    constexpr RecordedFit fits[]{
        {57'242'000, .211550, .080},
        {57'247'000, .206315, .100},
        {57'252'000, .206957, .100},
        {57'257'000, .207792, .100},
    };
    constexpr unsigned kEligible = 46;
    constexpr unsigned kCandidate = (1u << 1) | (1u << 2) | (1u << 3);
    constexpr auto kReady = fits[0].time_us;
    const auto window = WaveExchangeWindow::book(kReady, 0.0, fits[0].fit_s, .080, .355);
    check(static_cast<bool>(window), "paired retain-gate comparison needs the R1 window");

    Handoff target;
    Handoff comparison;
    check(target.book({4, kCandidate, *window, 5'000}),
        "paired target books the named observation window");
    check(!comparison.activeRequest(),
        "passing comparison never books, so the handoff never triggers");

    std::uint64_t id = 0;
    for (const auto& fit : fits) {
        const Handoff::Feedback feedback{++id, fit.time_us, kEligible, true, true,
            Handoff::SupportProof{kCandidate, {fit.max_measured_support_s, WaveSupportForecast::Limit::None}},
            fit.fit_s};
        const auto held = observe(target, feedback);
        const auto idle = observe(comparison, feedback);
        check(held.state == State::Preparing && held.action == Action::None &&
              held.reason == Reason::SupportHorizon,
            "paired target retain gate holds release on insufficient measured horizon");
        check(target.activeRequest() && target.activeRequest()->donor == 4,
            "paired target keeps the booked donor while the retain gate holds");
        check(idle.state == State::Idle && idle.action == Action::None && idle.reason == Reason::None &&
              !comparison.activeRequest(),
            "passing comparison stays Idle with no release or return actions");
    }

    // Adequate horizon would open the retain gate only on the booked target.
    Handoff open_target;
    Handoff open_comparison;
    check(open_target.book({4, kCandidate, *window, 5'000}),
        "opening retain-gate fork needs the same booked window");
    const Handoff::Feedback first{100, kReady + 10'000, kEligible, true, true,
        Handoff::SupportProof{kCandidate, {.400, WaveSupportForecast::Limit::None}}, .200};
    const Handoff::Feedback second{101, kReady + 15'000, kEligible, true, true,
        Handoff::SupportProof{kCandidate, {.400, WaveSupportForecast::Limit::None}}, .200};
    check(observe(open_target, first).state == State::Preparing &&
          observe(open_target, second).action == Action::Release,
        "paired target releases once consecutive measured proof clears the retain gate");
    check(observe(open_comparison, first).state == State::Idle &&
          observe(open_comparison, second).state == State::Idle &&
          !open_comparison.activeRequest(),
        "identical proof cannot invent a handoff on the unbooked comparison");
}

void testOwnershipClockAndTerminalHandback() {
    using Terminal = Handoff::Terminal;

    // Failed commit clears ownership once so a later reservation can book.
    Handoff failed_commit;
    check(failed_commit.book(request()), "commit-fail case books");
    check(observe(failed_commit, sample(10, 10'000)).state == State::Preparing, "first proof");
    check(observe(failed_commit, sample(11, 15'000)).action == Action::Release, "release requested");
    check(failed_commit.awaitingCommit(), "commit is still outstanding");
    check(failed_commit.finish(Terminal::CommitFailed).state == State::Cancelled &&
          !failed_commit.activeRequest() && !failed_commit.awaitingCommit(),
        "failed commit clears ownership once");
    auto next = request();
    next.window = {kStart + 20'000, kStart + 30'000, kStart + 320'000, .080};
    check(failed_commit.book(next), "a second reservation can book after terminal handback");

    // Successful landing terminal also clears for a follow-on book.
    Handoff landed;
    release(landed);
    check(landed.finish(Terminal::Landed).state == State::Landed && !landed.activeRequest(),
        "executor landing finishes ownership");
    next.window = {kStart + 40'000, kStart + 50'000, kStart + 340'000, .080};
    check(landed.book(next), "landing handback allows a new book");

    // Missed lift / hard expiry each clear once.
    Handoff missed;
    release(missed);
    check(missed.finish(Terminal::MissedLift).state == State::Cancelled && !missed.activeRequest(),
        "missed lift clears ownership");
    Handoff expired;
    release(expired);
    check(expired.finish(Terminal::Expired).state == State::Cancelled && !expired.activeRequest(),
        "hard expiry clears ownership");

    Handoff interrupted;
    WaveStepExecutor stopped_step;
    release(interrupted);
    const RateFeasibleSwing swing{.lift_s = .050, .arrival_s = .100, .duration_s = .120};
    check(stopped_step.commit(2, kStart + 15'000, 11, true, swing, 0.0),
        "interruption case commits an owned executor");
    stopped_step.interrupt();
    stopped_step.interrupt();
    check(stopped_step.leg() == 2 && !stopped_step.active() &&
          stopped_step.takeLastOutcome() == WaveStepExecutor::Outcome::Interrupted &&
          !stopped_step.takeLastOutcome(), "interruption preserves the donor and emits one terminal");
    check(interrupted.finish(Terminal::Interrupted).state == State::Cancelled &&
          !interrupted.ownsBoundedReturn(), "interruption returns ownership");

    // Stale acknowledge is refused; only the outstanding commit is accepted.
    Handoff pending;
    check(pending.book(request()), "pending-ack case books");
    check(observe(pending, sample(10, 10'000)).state == State::Preparing, "pending first proof");
    check(observe(pending, sample(11, 15'000)).action == Action::Release, "pending release");
    check(!pending.acknowledgeCommit(kStart + 14'000), "acknowledge before release time is refused");
    check(pending.acknowledgeCommit(kStart + 16'000) && !pending.awaitingCommit(),
        "fresh acknowledge accepts the outstanding commit");
    check(!pending.acknowledgeCommit(kStart + 17'000), "duplicate acknowledge is refused");
}

// Batches 2–3 compact positive fixture: one committed return lands with fresh
// load inside the absolute deadline, competing books stay inhibited while the
// owner is live, and a second book is allowed only after terminal handback.
void testCompactPositiveHandoffFixture() {
    using Terminal = Handoff::Terminal;
    using StepOutcome = WaveStepExecutor::Outcome;
    const RateFeasibleSwing outbound{.lift_s = .05, .arrival_s = .12, .duration_s = .15};
    const RateFeasibleSwing recovery{.lift_s = .04, .arrival_s = .08, .duration_s = .10};

    Handoff handoff;
    WaveStepExecutor step;
    check(handoff.book(request()), "compact fixture books the exchange");
    check(observe(handoff, sample(10, 10'000)).state == State::Preparing, "first proof");
    check(observe(handoff, sample(11, 15'000)).action == Action::Release, "release");
    check(handoff.awaitingCommit() && handoff.acknowledgeCommit(kStart + 15'000),
        "commit acknowledgement opens the owned flight");
    check(handoff.inhibitsNewDeparture() && handoff.ownsBoundedReturn(),
        "live ownership blocks competing departures");
    auto competing = request();
    competing.window = {kStart + 20'000, kStart + 30'000, kStart + 320'000, .080};
    check(!handoff.book(competing), "competing book refused while owning the return");

    check(step.commit(2, kStart + 15'000, 11, true, outbound, 0.0, true, 0.0, .05),
        "executor commits the outbound swing");
    check(step.observe(kStart + 20'000, 12, true, false, .004) == StepOutcome::Running &&
          step.observe(kStart + 25'000, 13, true, false, .004) == StepOutcome::Running,
        "outbound clears before the bounded return");
    const double budget = handoff.boundedReturnBudgetS(kStart + 25'000);
    check(budget > recovery.duration_s + .05,
        "absolute return budget still covers motion plus confirmation");
    check(step.replanBoundedReturn(kStart + 25'000, 13, recovery, 0.0, .05, budget),
        "same-tick return replan fits the absolute deadline");
    check(step.startUs() == kStart + 25'000 && step.committedUs() == kStart + 15'000,
        "recovery replaces the trajectory clock and preserves the original release identity");
    // Recovery: lift 40 ms, arrival 80 ms, confirm with two loaded samples.
    check(step.observe(kStart + 30'000, 14, true, false, .004) == StepOutcome::Running &&
          step.observe(kStart + 35'000, 15, true, false, .004) == StepOutcome::Running &&
          step.observe(kStart + 105'000, 29, true, true, 0.0, true) == StepOutcome::Running &&
          step.observe(kStart + 110'000, 30, true, true, 0.0, true) == StepOutcome::Landed,
        "committed return proves two fresh loaded samples inside the deadline");
    const auto ended = step.takeLastOutcome();
    check(ended && *ended == StepOutcome::Landed && !step.active() &&
              step.committedUs() == kStart + 15'000,
        "executor terminal remains paired with the original release");
    check(handoff.finish(Terminal::Landed).state == State::Landed && !handoff.activeRequest() &&
          !handoff.inhibitsNewDeparture(),
        "terminal handback clears ownership and the departure inhibit");
    competing.window = {kStart + 140'000, kStart + 150'000, kStart + 440'000, .080};
    check(handoff.book(competing), "restart book proceeds after loaded terminal handback");
}

// Batch 2: pre-slew reverse / stop against the booked demand keeps an owned
// return (Return action + inhibit) instead of wiping; Preparing still cancels.
void testCommandChangeRetainAgainstBookedDemand() {
    Handoff preparing;
    auto booked = request();
    check(preparing.book(booked), "preparing case books with forward demand");
    check(preparing.update(kStart + 10'000, false, sample(10, 10'000)).state == State::Cancelled &&
          preparing.reason() == Reason::CommandChanged,
        "stop before release still cancels the pending book");

    Handoff airborne;
    release(airborne);
    check(airborne.ownsBoundedReturn() && airborne.inhibitsNewDeparture(),
        "released donor owns the return");
    // Pre-slew reverse relative to booked +0.20 m/s → same_command false.
    auto feedback = sample(12, 20'000);
    feedback.body_within_path = true;
    const auto reversed = airborne.update(kStart + 20'000, false, feedback);
    check(reversed.state == State::Returning && reversed.action == Action::Return &&
          airborne.ownsBoundedReturn() && airborne.inhibitsNewDeparture(),
        "pre-slew reverse while airborne requests bounded return and keeps ownership");
    auto competing = request();
    competing.window = {kStart + 25'000, kStart + 35'000, kStart + 325'000, .080};
    check(!airborne.book(competing), "competing departure stays refused while settling");

    check(observe(airborne, sample(13, 25'000)).state == State::Returning,
        "reverse-owned flight stays active until the executor terminal");
    check(airborne.finish(Handoff::Terminal::Landed).state == State::Landed &&
          !airborne.ownsBoundedReturn(), "executor touchdown closes the reverse-owned return");
}

Handoff::Request::BookedSupportPath trianglePath() {
    Handoff::Request::BookedSupportPath path{};
    path.receiver_world[0] = Vec3{0.10, 0.05, 0.0};
    path.receiver_world[3] = Vec3{-0.05, 0.12, 0.0};
    path.receiver_world[4] = Vec3{-0.05, -0.12, 0.0};
    path.acquisition_sample_id = 10;
    path.acquisition_us = kStart + 10'000;
    path.anchor_drift_m = 0.020;
    path.valid = true;
    return path;
}

Handoff::Feedback pathSample(std::uint64_t id, std::uint64_t elapsed_us, bool drift = false,
                             bool unload = false) {
    auto feedback = sample(id, elapsed_us);
    feedback.has_measured_receivers = true;
    feedback.measured_receiver_world[0] = Vec3{0.10, 0.05 + (drift ? 0.05 : 0.0), 0.0};
    feedback.measured_receiver_world[3] = Vec3{-0.05, 0.12, 0.0};
    feedback.measured_receiver_world[4] = Vec3{-0.05, -0.12, 0.0};
    if (unload) feedback.loaded_support_mask = kSupport & ~(1u << 4);
    return feedback;
}

// Batch 3: booked anchors + envelope — hold path through release/landing; drifted
// or unloaded receivers open a support gap and request Return.
void testBookedSupportPathEnvelope() {
    const auto assessment = assessBookedSupportPath(
        trianglePath(), kSupport, kSupport, pathSample(1, 0).measured_receiver_world, true);
    check(assessment.ok() && assessment.worst_anchor_drift_m < 1e-9,
        "identical measured anchors stay inside the envelope");
    const auto drifted = assessBookedSupportPath(
        trianglePath(), kSupport, kSupport, pathSample(1, 0, true).measured_receiver_world, true);
    check(!drifted.anchors_held && std::abs(drifted.worst_anchor_drift_m - 0.050) < 1e-9,
        "server-world Y drift beyond the booked limit fails the path");
    auto raised = pathSample(1, 0).measured_receiver_world;
    raised[0]->z += 0.050;
    const auto vertical = assessBookedSupportPath(trianglePath(), kSupport, kSupport, raised, true);
    check(vertical.ok() && vertical.worst_anchor_drift_m < 1e-9,
        "height changes do not count as horizontal drift of a loaded receiver");

    Handoff held;
    auto req = request();
    req.booked_path = trianglePath();
    check(held.book(req), "path reservation books");
    check(observe(held, pathSample(10, 10'000)).state == State::Preparing, "path first proof");
    check(observe(held, pathSample(11, 15'000)).action == Action::Release, "path release");
    check(held.acknowledgeCommit(kStart + 15'000), "path commit");
    check(held.supportGapSamples() == 0, "held anchors record no support gaps");
    check(observe(held, pathSample(12, 20'000)).state == State::InFlight,
        "owner monitors the booked support path during flight");
    check(held.finish(Handoff::Terminal::Landed).state == State::Landed && held.supportGapSamples() == 0,
        "committed return lands inside the original envelope with zero gaps");

    Handoff drifted_owner;
    req = request();
    req.booked_path = trianglePath();
    check(drifted_owner.book(req), "drift case books");
    check(observe(drifted_owner, pathSample(10, 10'000)).state == State::Preparing, "drift proof");
    check(observe(drifted_owner, pathSample(11, 15'000)).action == Action::Release, "drift release");
    check(drifted_owner.acknowledgeCommit(kStart + 15'000), "drift commit");
    const auto lost = observe(drifted_owner, pathSample(12, 20'000, true));
    check(lost.state == State::Returning && lost.action == Action::Return &&
          drifted_owner.supportGapSamples() >= 1,
        "moved booked anchor requests Return and counts a support gap");

    Handoff unloaded;
    req = request();
    req.booked_path = trianglePath();
    check(unloaded.book(req), "unload case books");
    check(observe(unloaded, pathSample(10, 10'000)).state == State::Preparing, "unload proof");
    check(observe(unloaded, pathSample(11, 15'000)).action == Action::Release, "unload release");
    check(unloaded.acknowledgeCommit(kStart + 15'000), "unload commit");
    const auto gap = observe(unloaded, pathSample(12, 20'000, false, true));
    check(gap.state == State::Returning && unloaded.supportGapSamples() >= 1,
        "unloaded booked receiver counts a support gap and recovers");
}

// Phase 2: cadence-derived confirmation fits a 40 ms absolute budget that the
// full 80 ms landing grace cannot. Recovery commits descent, proves two fresh
// loaded samples, blocks competing books, and restarts after handback.
void testCadenceConfirmShortBudgetRecovery() {
    using StepOutcome = WaveStepExecutor::Outcome;
    constexpr double kDt = 0.005;
    const double confirm = WaveStepExecutor::landingConfirmationReserveS(kDt);
    check(std::abs(confirm - 0.010) < 1e-12,
          "two fresh samples at 5 ms cadence reserve 10 ms");
    check(confirm < WaveStepExecutor::kLandingGraceS,
          "cadence confirm is shorter than the full landing grace");

    const RateFeasibleSwing outbound{.lift_s = .05, .arrival_s = .12, .duration_s = .15};
    // Motion 25 ms + confirm 10 ms = 35 ms inside a 40 ms absolute budget.
    const RateFeasibleSwing recovery{.lift_s = .010, .arrival_s = .020, .duration_s = .025};

    Handoff handoff;
    WaveStepExecutor step;
    check(handoff.book(request()), "short-budget fixture books");
    check(observe(handoff, sample(10, 10'000)).state == State::Preparing, "short-budget proof");
    check(observe(handoff, sample(11, 15'000)).action == Action::Release, "short-budget release");
    check(handoff.acknowledgeCommit(kStart + 15'000), "short-budget commit");
    check(step.commit(2, kStart + 15'000, 11, true, outbound, 0.0, true),
          "outbound commits before the short return");
    check(step.observe(kStart + 20'000, 12, true, false, .004) == StepOutcome::Running,
          "outbound is airborne before the return request");

    // Reproduce the recorded failure shape: 40 ms remaining. Full grace (80 ms)
    // cannot reserve confirmation; cadence confirm can.
    constexpr double kBudget = 0.040;
    check(!(recovery.duration_s + WaveStepExecutor::kLandingGraceS <= kBudget + 1e-12),
          "full 80 ms grace still overruns a 40 ms budget");
    check(recovery.duration_s + confirm <= kBudget + 1e-12,
          "cadence confirm leaves motion room inside 40 ms");
    check(step.replanBoundedReturn(kStart + 25'000, 13, recovery, 0.0, confirm, kBudget),
          "same-tick replan accepts cadence confirm inside the original deadline");
    check(!step.replanBoundedReturn(kStart + 26'000, 14, recovery, 0.0,
                                    WaveStepExecutor::kLandingGraceS, kBudget),
          "full grace still refuses the same absolute budget");

    // Competing departure stays inhibited through recovery.
    auto competing = request();
    competing.window = {kStart + 30'000, kStart + 40'000, kStart + 340'000, .080};
    check(!handoff.book(competing), "competing book refused during short-budget recovery");

    // Committed descent + two fresh loaded samples → Landed; clean restart.
    check(step.observe(kStart + 30'000, 14, true, false, .004) == StepOutcome::Running &&
              step.observe(kStart + 35'000, 15, true, false, .004) == StepOutcome::Running &&
              step.observe(kStart + 50'000, 18, true, true, 0.0, true) == StepOutcome::Running &&
              step.observe(kStart + 55'000, 19, true, true, 0.0, true) == StepOutcome::Landed,
          "committed return proves two fresh loaded samples inside the deadline");
    const auto ended = step.takeLastOutcome();
    check(ended && *ended == StepOutcome::Landed && !step.active(),
          "executor exposes landed once after cadence-confirm recovery");
    check(handoff.finish(Handoff::Terminal::Landed).state == State::Landed &&
              !handoff.inhibitsNewDeparture(),
          "terminal handback clears ownership after recovery");
    competing.window = {kStart + 60'000, kStart + 70'000, kStart + 360'000, .080};
    check(handoff.book(competing), "restart book proceeds after clean handback");
}

// Phase 2: reverse while the donor executor is actually airborne — not only
// after a coordinator Return with no active swing.
void testAirborneDonorReversalRecovery() {
    using StepOutcome = WaveStepExecutor::Outcome;
    constexpr double kDt = 0.005;
    const double confirm = WaveStepExecutor::landingConfirmationReserveS(kDt);
    const RateFeasibleSwing outbound{.lift_s = .05, .arrival_s = .12, .duration_s = .20};
    const RateFeasibleSwing recovery{.lift_s = .020, .arrival_s = .040, .duration_s = .050};

    Handoff handoff;
    WaveStepExecutor step;
    check(handoff.book(request()), "airborne reverse books");
    check(observe(handoff, sample(10, 10'000)).state == State::Preparing, "airborne reverse proof");
    check(observe(handoff, sample(11, 15'000)).action == Action::Release, "airborne reverse release");
    check(handoff.acknowledgeCommit(kStart + 15'000), "airborne reverse commit ack");
    check(step.commit(2, kStart + 15'000, 11, true, outbound, 0.0, true),
          "airborne reverse commits outbound");
    check(step.observe(kStart + 20'000, 12, true, false, .004) == StepOutcome::Running &&
              step.observe(kStart + 25'000, 13, true, false, .004) == StepOutcome::Running,
          "donor is airborne before the reverse");
    check(step.active() && handoff.ownsBoundedReturn(),
          "executor and owner are both live for the reverse");

    auto feedback = sample(14, 30'000);
    feedback.body_within_path = true;
    const auto reversed = handoff.update(kStart + 30'000, false, feedback);
    check(reversed.state == State::Returning && reversed.action == Action::Return &&
              handoff.ownsBoundedReturn() && handoff.inhibitsNewDeparture(),
          "pre-slew reverse while airborne requests Return and keeps ownership");
    const double budget = handoff.boundedReturnBudgetS(kStart + 30'000);
    check(budget > recovery.duration_s + confirm,
          "absolute return budget still covers recovery plus cadence confirm");
    check(step.replanBoundedReturn(kStart + 30'000, 14, recovery, 0.0, confirm, budget),
          "airborne reverse replans from the current sample inside the deadline");

    auto competing = request();
    competing.window = {kStart + 35'000, kStart + 45'000, kStart + 345'000, .080};
    check(!handoff.book(competing), "competing departure refused while airborne reverse settles");

    check(step.observe(kStart + 35'000, 15, true, false, .004) == StepOutcome::Running &&
              step.observe(kStart + 40'000, 16, true, false, .004) == StepOutcome::Running &&
              step.observe(kStart + 85'000, 25, true, true, 0.0, true) == StepOutcome::Running &&
              step.observe(kStart + 90'000, 26, true, true, 0.0, true) == StepOutcome::Landed,
          "airborne reverse proves committed descent and fresh loaded touchdown");
    check(handoff.finish(Handoff::Terminal::Landed).state == State::Landed &&
              !handoff.inhibitsNewDeparture(),
          "airborne reverse handback clears ownership for restart");
    competing.window = {kStart + 100'000, kStart + 110'000, kStart + 400'000, .080};
    check(handoff.book(competing), "restart after airborne reverse needs a fresh book");
}

// Batch 4: planner-published foothold references ride on the booked path and
// do not disturb the envelope assessment when unset/default fields stay empty.
void testBackupExecutorOwnsInFlightSupport() {
    using StepOutcome = WaveStepExecutor::Outcome;
    constexpr unsigned backup_mask = (kSupport & ~(1u << 4)) | (1u << 5);
    constexpr auto primary = std::uint64_t{1} << kSupport;
    constexpr auto backup = std::uint64_t{1} << backup_mask;
    WaveStepExecutor::SupportReservation reserve{};
    reserve.primary_mask = kSupport;
    reserve.standby_mask = 1u << 5;
    reserve.initial_triangles = primary | backup;

    Handoff owner;
    auto booked = request();
    booked.booked_path = trianglePath();
    check(owner.book(booked), "backup case books with the primary support path");
    auto feedback = pathSample(10, 10'000, false, true);
    feedback.reserved_support_observed = true;
    check(observe(owner, feedback).reason == Reason::SupportNotProven,
        "an executor observation cannot authorize release ahead of primary proof");
    check(observe(owner, pathSample(11, 15'000)).state == State::Preparing &&
          observe(owner, pathSample(12, 20'000)).action == Action::Release &&
          owner.acknowledgeCommit(kStart + 20'000), "primary proof authorizes the grant");

    const RateFeasibleSwing flight{.lift_s = .05, .arrival_s = .11, .duration_s = .15};
    WaveStepExecutor step;
    check(step.commit(2, kStart + 20'000, 12, true, flight, 0.0, true, 0.0, .05, reserve),
        "executor accepts a backup-capable reservation");
    check(!step.observedReservedSupport(kStart + 20'000, 12), "commit alone has no support observation");
    check(step.observe(kStart + 25'000, 13, true, false, .003, false, false,
        WaveStepExecutor::SupportSample{false, 0, backup}) == StepOutcome::Running &&
        step.currentSupportMask() == backup_mask, "fresh proof confirms the preobserved backup");
    auto observed = pathSample(13, 25'000, false, true);
    observed.loaded_support_mask = backup_mask;
    observed.body_within_path = false;
    observed.reserved_support_observed = step.observedReservedSupport(kStart + 25'000, 13);
    check(observed.reserved_support_observed &&
          !step.observedReservedSupport(kStart + 30'000, 14), "support proof binds to its own tick");
    check(observe(owner, observed).state == State::InFlight &&
          owner.reason() == Reason::None, "the old triangle cannot veto a confirmed backup");
    check(owner.update(kStart + 30'000, false, sample(14, 30'000)).action == Action::Return,
        "the measured owner still handles intent invalidation");
    step.interrupt();
    check(!step.observedReservedSupport(kStart + 25'000, 13), "terminated flight cannot prove support");
}

void testPlannerPublishFieldsRoundTrip() {
    Handoff owner;
    auto req = request();
    req.booked_path = trianglePath();
    req.booked_path.planner_published = true;
    req.booked_path.planner_feasible = true;
    req.booked_path.planner_binding = 0;
    req.booked_path.planner_body_path = 2;  // Hold
    req.booked_path.planner_sample_id = 42;
    req.booked_path.donor_touchdown_world = Vec3{0.12, -0.10, 0.0};
    req.booked_path.planner_fitted_arrival_s = 0.18;
    req.booked_path.planner_fitted_duration_s = 0.22;
    req.booked_path.planner_support_reserve_s = 0.05;
    req.booked_path.planner_reach_reserve_m = 0.01;
    check(owner.book(req), "planner-published path books");
    const auto* active = owner.activeRequest();
    check(active && active->booked_path.planner_published && active->booked_path.planner_feasible,
          "active request carries planner publish flags");
    check(active->booked_path.planner_sample_id == 42 && active->booked_path.planner_body_path == 2,
          "active request carries planner identity and body path");
    check(active->booked_path.donor_touchdown_world &&
              active->booked_path.donor_touchdown_world->x == 0.12,
          "active request carries donor touchdown");
    const auto assessment = assessBookedSupportPath(
        active->booked_path, kSupport, kSupport, pathSample(1, 0).measured_receiver_world, true);
    check(assessment.ok(), "planner publish fields do not break envelope assessment");
}

} // namespace

int main() {
    testPreSlewRequestedMotionChange();
    testDelayedReleaseAndLanding();
    testFeedbackAndExpiry();
    testRecovery();
    testRecordedApproachHorizon();
    testPairedRetainGateNoninterferenceComparison();
    testOwnershipClockAndTerminalHandback();
    testCompactPositiveHandoffFixture();
    testCommandChangeRetainAgainstBookedDemand();
    testBookedSupportPathEnvelope();
    testCadenceConfirmShortBudgetRecovery();
    testAirborneDonorReversalRecovery();
    testBackupExecutorOwnsInFlightSupport();
    testPlannerPublishFieldsRoundTrip();
}

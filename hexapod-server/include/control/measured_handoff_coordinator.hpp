#pragma once

#include "support_exchange_preview.hpp"
#include "types.hpp"
#include "wave_swing_reservation.hpp"

#include <array>
#include <cstdint>
#include <optional>

/** A single, measured support exchange. Gait phase may propose a request,
 * but is deliberately absent from the feedback that advances it. */
class MeasuredHandoffCoordinator {
public:
    struct Request {
        int donor{-1};
        unsigned support_mask{};
        WaveExchangeWindow window;
        // Bounds both evidence age and the gap between consecutive measurements.
        std::uint64_t max_feedback_gap_us{};
        /** Pre-slew planar+yaw demand captured at book time for stop/reversal. */
        struct BookedDemand {
            double vx_mps{};
            double vy_mps{};
            double yaw_rate_radps{};
            bool valid{false};
        } booked_demand{};
        /** Booked receiver world anchors and envelope limits (batch 3). */
        struct BookedSupportPath {
            std::array<std::optional<Vec3>, kNumLegs> receiver_world{};
            std::uint64_t acquisition_sample_id{};
            std::uint64_t acquisition_us{};
            double margin_m{0.008};
            double inset_m{0.002};
            /** Max horizontal (XZ) drift of a booked receiver before path fails. */
            double anchor_drift_m{0.020};
            bool valid{false};
            /** Opt-in body/foothold planner publish (batch 4). Defaults inactive. */
            bool planner_published{false};
            bool planner_feasible{false};
            int planner_binding{};
            int planner_body_path{};
            std::uint64_t planner_sample_id{};
            std::optional<Vec3> donor_touchdown_world{};
            double planner_fitted_arrival_s{};
            double planner_fitted_duration_s{};
            double planner_support_reserve_s{};
            double planner_reach_reserve_m{};
        } booked_path{};
    };

    struct SupportProof {
        unsigned mask{};
        WaveSupportForecast forecast;
    };

    struct Feedback {
        std::uint64_t sample_id{};
        std::uint64_t measured_us{};
        unsigned loaded_support_mask{};
        // Existing liftoff safety and measured donor unload both pass.
        bool donor_ready_to_release{};
        bool body_within_path{};
        // Forecast from measured motion. A commanded braking path is not proof.
        std::optional<SupportProof> measured_support;
        std::optional<double> fitted_swing_s;
        // Per-sample contact and load evidence after a verified return.
        bool donor_return_loaded{};
        /** Measured receiver world points matching the booked support path. */
        std::array<std::optional<Vec3>, kNumLegs> measured_receiver_world{};
        bool has_measured_receivers{false};
    };

    enum class State { Idle, Preparing, InFlight, Returning, Landed, Cancelled };
    enum class Reason {
        None, Early, MissingFeedback, InvalidFeedback, FeedbackGap,
        SupportNotProven, AwaitingSecondProof, DonorNotReady, BodyPath,
        SwingNotReady, SupportHorizon, Expired, CommandChanged
    };
    enum class Action { None, Release, Return };
    /** Executor / exchange terminal that clears ownership once. */
    enum class Terminal {
        Landed, CommitFailed, MissedLift, Expired, Interrupted, SupportLost
    };

    struct Decision {
        State state;
        Reason reason;
        Action action{Action::None};
    };

    bool book(const Request& request);
    [[nodiscard]] const Request* activeRequest() const;
    [[nodiscard]] Decision update(std::uint64_t now_us, bool same_command,
                                  const std::optional<Feedback>& feedback);
    /** Release stays provisional until the WAVE executor accepts the commit. */
    bool acknowledgeCommit(std::uint64_t now_us);
    /** Clear the active request from a single terminal executor/exchange result. */
    Decision finish(Terminal terminal);

    [[nodiscard]] State state() const { return state_; }
    [[nodiscard]] Reason reason() const { return reason_; }
    [[nodiscard]] std::uint64_t returnDeadlineUs() const { return return_deadline_us_; }
    [[nodiscard]] bool awaitingCommit() const { return awaiting_commit_; }
    /** Preparing / in-flight / returning: do not open a competing WAVE departure. */
    [[nodiscard]] bool inhibitsNewDeparture() const {
        return state_ == State::Preparing || state_ == State::InFlight ||
            state_ == State::Returning;
    }
    /** Released donor still owned through loaded return (including recovery). */
    [[nodiscard]] bool ownsBoundedReturn() const {
        return state_ == State::InFlight || state_ == State::Returning;
    }
    /** Remaining time for a bounded return or one recovery replan. */
    [[nodiscard]] double boundedReturnBudgetS(std::uint64_t now_us) const {
        if (!ownsBoundedReturn() || !return_deadline_us_ || now_us >= return_deadline_us_) {
            return 0.0;
        }
        return (return_deadline_us_ - now_us) * 1e-6;
    }
    /** Samples where a booked receiver unloaded or drifted while owned. */
    [[nodiscard]] unsigned supportGapSamples() const { return support_gap_samples_; }

private:
    Decision block(Reason reason);
    void clearProof();

    Request request_{};
    State state_{State::Idle};
    Reason reason_{Reason::None};
    std::uint64_t last_update_us_{};
    std::uint64_t last_sample_id_{};
    std::uint64_t last_measurement_us_{};
    std::uint64_t released_us_{};
    std::uint64_t return_deadline_us_{};
    unsigned ready_samples_{};
    unsigned landing_samples_{};
    unsigned support_gap_samples_{};
    bool awaiting_commit_{};
};

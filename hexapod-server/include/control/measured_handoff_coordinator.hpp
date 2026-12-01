#pragma once

#include "support_exchange_preview.hpp"
#include "wave_swing_reservation.hpp"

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
    };

    enum class State { Idle, Preparing, InFlight, Returning, Landed, Cancelled };
    enum class Reason {
        None, Early, MissingFeedback, InvalidFeedback, FeedbackGap,
        SupportNotProven, AwaitingSecondProof, DonorNotReady, BodyPath,
        SwingNotReady, SupportHorizon, Expired, CommandChanged
    };
    enum class Action { None, Release, Return };

    struct Decision {
        State state;
        Reason reason;
        Action action{Action::None};
    };

    bool book(const Request& request);
    [[nodiscard]] const Request* activeRequest() const;
    [[nodiscard]] Decision update(std::uint64_t now_us, bool same_command,
                                  const std::optional<Feedback>& feedback);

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
};

#include "measured_handoff_coordinator.hpp"
#include "measured_handoff_path.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

bool MeasuredHandoffCoordinator::book(const Request& request) {
    constexpr unsigned valid_legs = (1u << kNumLegs) - 1;
    const auto& window = request.window;
    if (activeRequest() || request.donor < 0 || request.donor >= kNumLegs ||
        (request.support_mask & ~valid_legs) != 0 || std::popcount(request.support_mask) != 3 ||
        (request.support_mask & (1u << request.donor)) != 0 || !request.max_feedback_gap_us ||
        !window.booked_us || window.booked_us < last_update_us_ ||
        window.release_us < window.booked_us || window.deadline_us <= window.release_us ||
        window.deadline_us - window.booked_us > 1'000'000 ||
        !(std::isfinite(window.landing_grace_s) && window.landing_grace_s >= 0.0) ||
        window.swingBudget(window.release_us) <= 0.0) return false;

    request_ = request;
    state_ = State::Preparing;
    reason_ = Reason::None;
    last_update_us_ = window.booked_us;
    last_sample_id_ = last_measurement_us_ = released_us_ = return_deadline_us_ = 0;
    support_gap_samples_ = 0;
    awaiting_commit_ = false;
    clearProof();
    return true;
}

const MeasuredHandoffCoordinator::Request* MeasuredHandoffCoordinator::activeRequest() const {
    return state_ == State::Preparing || state_ == State::InFlight || state_ == State::Returning
        ? &request_ : nullptr;
}

void MeasuredHandoffCoordinator::clearProof() {
    ready_samples_ = 0;
}

MeasuredHandoffCoordinator::Decision MeasuredHandoffCoordinator::block(Reason reason) {
    clearProof();
    if (state_ == State::Returning) return {state_, reason_};
    reason_ = reason;
    if (state_ == State::InFlight) {
        state_ = State::Returning;
        return {state_, reason_, Action::Return};
    }
    return {state_, reason_};
}

MeasuredHandoffCoordinator::Decision MeasuredHandoffCoordinator::update(
    std::uint64_t now_us, bool same_command, const std::optional<Feedback>& feedback) {
    if (!activeRequest()) return {state_, reason_};
    if (now_us < last_update_us_) return block(Reason::InvalidFeedback);
    last_update_us_ = now_us;

    if (state_ == State::Preparing && (!same_command || now_us >= request_.window.deadline_us)) {
        state_ = State::Cancelled;
        return block(same_command ? Reason::Expired : Reason::CommandChanged);
    }
    if (state_ == State::InFlight && (!same_command || now_us > return_deadline_us_)) {
        return block(same_command ? Reason::Expired : Reason::CommandChanged);
    }
    if (!feedback) return block(Reason::MissingFeedback);
    const auto& sample = *feedback;
    if (!sample.sample_id || sample.measured_us < request_.window.booked_us ||
        sample.measured_us > now_us || now_us - sample.measured_us > request_.max_feedback_gap_us ||
        sample.sample_id < last_sample_id_) return block(Reason::InvalidFeedback);
    if (sample.sample_id == last_sample_id_) {
        if (sample.measured_us != last_measurement_us_) return block(Reason::InvalidFeedback);
        return {state_, reason_};
    }
    if (sample.measured_us <= last_measurement_us_) return block(Reason::InvalidFeedback);

    const bool gap = last_sample_id_ &&
        (sample.sample_id - last_sample_id_ != 1 ||
         sample.measured_us - last_measurement_us_ > request_.max_feedback_gap_us);
    last_sample_id_ = sample.sample_id;
    last_measurement_us_ = sample.measured_us;
    if (gap) {
        if (state_ == State::InFlight) return block(Reason::FeedbackGap);
        clearProof();
    }

    // After commit the backup allocator owns the per-sample support decision.
    // The booking's triangle is still the authority before release.
    const bool executor_checks_support = state_ == State::InFlight && !awaiting_commit_ &&
        sample.reserved_support_observed;
    if (state_ != State::Returning && !executor_checks_support) {
        if (request_.booked_path.valid) {
            const auto path = assessBookedSupportPath(
                request_.booked_path, request_.support_mask, sample.loaded_support_mask,
                sample.measured_receiver_world, sample.has_measured_receivers);
            if (path.unloaded_receivers) ++support_gap_samples_;
            if (sample.has_measured_receivers && !path.anchors_held) {
                ++support_gap_samples_;
                return block(Reason::BodyPath);
            }
        }
        if ((sample.loaded_support_mask & request_.support_mask) != request_.support_mask) {
            if (!request_.booked_path.valid) ++support_gap_samples_;
            return block(Reason::SupportNotProven);
        }
        if (!sample.body_within_path) return block(Reason::BodyPath);
    }
    if (state_ == State::InFlight || state_ == State::Returning) {
        // Support feedback can request a bounded return. The executor alone
        // proves flight and touchdown and finishes an acknowledged release.
        return {state_, reason_};
    }

    if (now_us < request_.window.release_us) return block(Reason::Early);
    if (!sample.donor_ready_to_release) return block(Reason::DonorNotReady);
    if (!sample.fitted_swing_s || !std::isfinite(*sample.fitted_swing_s) ||
        *sample.fitted_swing_s <= 0.0) return block(Reason::SwingNotReady);
    const double required_s = *sample.fitted_swing_s + request_.window.landing_grace_s;
    const double remaining_s = (request_.window.deadline_us - now_us) * 1e-6;
    const double age_s = (now_us - sample.measured_us) * 1e-6;
    const auto& support = sample.measured_support;
    if (!support || support->mask != request_.support_mask ||
        support->forecast.limit == WaveSupportForecast::Limit::MissingGeometry) {
        return block(Reason::SupportNotProven);
    }
    if (!std::isfinite(support->forecast.duration_s) ||
        support->forecast.duration_s - age_s < required_s || required_s > remaining_s) {
        return block(Reason::SupportHorizon);
    }

    if (++ready_samples_ < 2) {
        reason_ = gap ? Reason::FeedbackGap : Reason::AwaitingSecondProof;
        return {state_, reason_};
    }
    released_us_ = now_us;
    const auto return_us = static_cast<std::uint64_t>(std::ceil(required_s * 1e6));
    return_deadline_us_ = now_us + std::min(return_us, request_.window.deadline_us - now_us);
    state_ = State::InFlight;
    reason_ = Reason::None;
    awaiting_commit_ = true;
    return {state_, reason_, Action::Release};
}

bool MeasuredHandoffCoordinator::acknowledgeCommit(std::uint64_t now_us) {
    if (!awaiting_commit_ || state_ != State::InFlight || now_us < released_us_) return false;
    awaiting_commit_ = false;
    last_update_us_ = std::max(last_update_us_, now_us);
    return true;
}

MeasuredHandoffCoordinator::Decision MeasuredHandoffCoordinator::finish(Terminal terminal) {
    if (state_ == State::Idle || state_ == State::Landed || state_ == State::Cancelled) {
        return {state_, reason_};
    }
    clearProof();
    awaiting_commit_ = false;
    last_update_us_ = std::max(last_update_us_, released_us_);
    if (terminal == Terminal::Landed) {
        state_ = State::Landed;
        reason_ = Reason::None;
        return {state_, reason_};
    }
    state_ = State::Cancelled;
    switch (terminal) {
        case Terminal::CommitFailed: reason_ = Reason::SwingNotReady; break;
        case Terminal::MissedLift: reason_ = Reason::DonorNotReady; break;
        case Terminal::Expired: reason_ = Reason::Expired; break;
        case Terminal::SupportLost: reason_ = Reason::SupportNotProven; break;
        case Terminal::Interrupted:
        default: reason_ = Reason::CommandChanged; break;
    }
    return {state_, reason_};
}

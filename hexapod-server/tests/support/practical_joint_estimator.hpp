#pragma once
#include "practical_joint_geometry.hpp"

namespace practical_local::joint {
struct Estimate {
    Vector mean{};
    Covariance covariance{};
    uint64_t estimate_time_us{}, evidence_time_us{}, sequence{}, epoch{};
    size_t retained{}, replay_count{};
    bool available{}, control_authority{false}, uncertainty_qualified{false};
    const char* reason{"uninitialized"};
};

// Test-local three-output conservative comparator. Unknown cross-observation
// correlations are handled by CI, not silently assumed absent. It is NOT an
// IMU attitude estimator, arbitrary-fault detector or complete body-state EKF.
class Estimator {
public:
    static constexpr size_t kCapacity = 16;
    static constexpr uint64_t kLagUs = 100000, kFreshUs = 50000;
    explicit Estimator(Vector density = {.0036, .0001, .0001}) : density_(density) {}
    Estimate update(const Bundle& bundle, uint64_t now, uint64_t oldest_input_us) {
        for (double value : density_) if (!std::isfinite(value) || value < 0) return fail(now, "invalid_process_model");
        if (have_ && now < current_.estimate_time_us) return fail(now, "time_reversed");
        if (!oldest_input_us || oldest_input_us > bundle.exposure_end_us || bundle.exposure_end_us > now)
            return fail(now, "invalid_evidence_time");
        // A fresh flow timestamp cannot renew an old range/IMU input used in
        // the same transform. Reject before it can modify the joint estimate.
        if (now - oldest_input_us > kFreshUs) return fail(now, "stale_supporting_input");
        const auto measurement = project(bundle);
        if (!measurement.valid) return fail(now, measurement.reason);
        if (oldest_input_us > bundle.exposure_end_us - measurement.exposure_us)
            return fail(now, "exposure_age_not_preserved");
        if (oldest_input_us > measurement.time_us || now - measurement.time_us > kLagUs)
            return fail(now, "stale_or_missing");
        if (epoch_seen_ && bundle.epoch < epoch_) return fail(now, "old_epoch");
        if (epoch_seen_ && bundle.epoch > epoch_) reset();
        epoch_ = bundle.epoch; epoch_seen_ = true;
        if (bundle.sequence <= retired_sequence_) return fail(now, "duplicate_or_old_sequence");
        for (size_t i = 0; i < count_; ++i)
            if (entries_[i].observation.sequence == bundle.sequence) return fail(now, "duplicate_or_old_sequence");

        auto next = *this;
        // A source can go silent without delivering an explicit invalid packet.
        // Snapshot expiry alone must not leave its old recovery count armed.
        // Use arrival gaps, not the oldest point of an ordinary finite exposure.
        if (next.have_ && now >= next.last_bundle_host_us_ && now - next.last_bundle_host_us_ > kFreshUs)
            next.recovery_ = 0;
        if (!next.have_) {
            next.base_.estimate_time_us = measurement.time_us;
            next.base_.epoch = bundle.epoch;
        } else if (measurement.time_us < next.base_.estimate_time_us) return fail(now, "history_unavailable");
        const uint64_t cutoff = now > kLagUs ? now - kLagUs : 0;
        while (next.count_ && next.entries_[0].observation.time_us < cutoff) next.retire();
        if (measurement.time_us < next.base_.estimate_time_us) return fail(now, "history_unavailable");
        if (next.count_ == kCapacity) {
            if (measurement.time_us <= next.entries_[0].observation.time_us) return fail(now, "history_capacity");
            next.retire();
        }
        next.entries_[next.count_++] = {measurement, oldest_input_us, {}};
        std::sort(next.entries_.begin(), next.entries_.begin() + next.count_, [](const Entry& a, const Entry& b) {
            return a.observation.time_us < b.observation.time_us ||
                (a.observation.time_us == b.observation.time_us && a.observation.sequence < b.observation.sequence);
        });
        auto state = next.base_;
        bool initialized = next.base_valid_;
        for (size_t i = 0; i < next.count_; ++i) {
            const auto& e = next.entries_[i];
            if (!initialized) {
                state.mean = e.observation.mean; state.covariance = e.observation.covariance;
                state.estimate_time_us = e.observation.time_us; initialized = true;
            } else {
                if (!propagate(state, e.observation.time_us) ||
                    !intersect(state.mean, state.covariance, e.observation.mean, e.observation.covariance,
                               state.mean, state.covariance)) return fail(now, "replay_invalid");
            }
            state.evidence_time_us = std::max(state.evidence_time_us, e.oldest_input_us);
            state.sequence = std::max(state.sequence, e.observation.sequence);
            state.epoch = bundle.epoch;
            next.entries_[i].posterior = state;
        }
        if (!propagate(state, now)) return fail(now, "prediction_invalid");
        next.have_ = true;
        next.recovery_ = std::min<unsigned>(3, next.recovery_ + 1);
        state.retained = next.count_; state.replay_count = next.count_;
        const bool fresh = state.evidence_time_us <= now && now - state.evidence_time_us <= kFreshUs;
        const bool envelope = state.mean[0] >= .05 && state.mean[0] <= .35 &&
                              std::hypot(state.mean[1], state.mean[2]) <= .25;
        const bool uncertainty = state.covariance[0][0] <= .02 * .02 &&
                                 state.covariance[1][1] <= .06 * .06 && state.covariance[2][2] <= .06 * .06;
        state.available = next.recovery_ == 3 && fresh && envelope && uncertainty;
        state.reason = !fresh ? "stale_evidence" : !envelope ? "outside_envelope" :
                       !uncertainty ? "uncertainty_envelope" : next.recovery_ < 3 ? "startup" : "observed_joint_ci";
        if (!fresh || !envelope || !uncertainty) next.recovery_ = 0;
        next.current_ = state;
        next.last_bundle_host_us_ = now;
        *this = next;
        return current_;
    }
    void reset() { *this = Estimator(density_); }
    Estimate invalidate(uint64_t now, const char* reason) { return fail(now, reason); }
    Estimate snapshot(uint64_t now) const {
        auto view = current_;
        if (!have_ || now < view.estimate_time_us || now < view.evidence_time_us) {
            view.available = false; view.reason = "invalid_snapshot_time"; return view;
        }
        if (!propagate(view, now)) { view.available = false; view.reason = "prediction_invalid"; return view; }
        if (now - view.evidence_time_us > kFreshUs || view.covariance[0][0] > .02 * .02 ||
            view.covariance[1][1] > .06 * .06 || view.covariance[2][2] > .06 * .06) {
            view.available = false; view.reason = "stale_or_uncertain_snapshot";
        }
        return view;
    }

private:
    struct Entry { Observation observation{}; uint64_t oldest_input_us{}; Estimate posterior{}; };
    bool propagate(Estimate& state, uint64_t now) const {
        if (now < state.estimate_time_us) return false;
        const double dt = double(now - state.estimate_time_us) * 1e-6;
        for (size_t i = 0; i < 3; ++i) state.covariance[i][i] += density_[i] * dt;
        state.estimate_time_us = now;
        Covariance unused{};
        return inverse(state.covariance, unused);
    }
    void retire() {
        base_ = entries_[0].posterior; base_valid_ = true;
        retired_sequence_ = std::max(retired_sequence_, entries_[0].observation.sequence);
        for (size_t i = 1; i < count_; ++i) entries_[i-1] = entries_[i];
        --count_;
    }
    Estimate fail(uint64_t now, const char* reason) {
        recovery_ = 0;
        if (have_ && now >= current_.estimate_time_us) {
            auto predicted = current_;
            if (propagate(predicted, now)) current_ = predicted;
        }
        auto result = current_; result.available = false; result.reason = reason;
        result.replay_count = 0;
        // Preserve state covariance, but never leave an old successful view
        // available through snapshot() after a failed update.
        current_ = result;
        return result;
    }
    std::array<Entry, kCapacity> entries_{};
    size_t count_{};
    Estimate base_{}, current_{};
    unsigned recovery_{};
    uint64_t retired_sequence_{}, epoch_{}, last_bundle_host_us_{};
    bool have_{}, base_valid_{}, epoch_seen_{};
    Vector density_;
};
} // namespace practical_local::joint

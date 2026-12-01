#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace practical_local {

// Test-local random-walk filter. Native measurement times, not delivery times,
// determine the Gaussian updates. Old measurements are summarized once into a
// checkpoint; retained measurements can be replayed after an out-of-order arrival.
// This is scalar conditional inference, not shared-input/full-body uncertainty.
class FixedLagScalar {
public:
    static constexpr size_t kCapacity = 16;
    static constexpr uint64_t kLagUs = 100000;
    struct State {
        double mean{}, variance{}; uint64_t time_us{}; bool valid{};
        // Response to one frozen persistent offset, not white measurement noise.
        double offset_sensitivity{};
    };
    struct Result { bool accepted{}; const char* reason{"uninitialized"}; State state{}; size_t replays{}; };

    explicit FixedLagScalar(double process_density, double initial_variance)
        : density_(process_density), initial_variance_(initial_variance) {}

    Result observe(uint64_t now, uint64_t acquired, uint64_t sequence,
                   double measurement, double measurement_variance, double initial_mean,
                   double offset_sensitivity = 0) {
        if (!validSettings() || !std::isfinite(initial_mean) || !std::isfinite(measurement) ||
            !std::isfinite(measurement_variance) || !(measurement_variance > 0) ||
            !std::isfinite(offset_sensitivity))
            return rejected("invalid_measurement");
        if (!sequence) return rejected("invalid_sequence");
        if (acquired > now) return rejected("future_measurement");
        if (now - acquired > kLagUs) return rejected("stale_or_missing");
        if (initialized_ && now < last_now_) return rejected("time_reversed");
        if (sequence <= retired_sequence_ ||
            std::any_of(entries_.begin(), entries_.begin() + count_,
                        [=](const Entry& e) { return e.sequence == sequence; }))
            return rejected("duplicate_or_old_sequence");

        auto candidate = *this; // Invalid/replay failure never commits partial state.
        if (!candidate.initialized_) {
            candidate.base_ = {initial_mean, initial_variance_, acquired, true};
            candidate.initialized_ = true;
        }
        if (acquired < candidate.base_.time_us) return rejected("history_unavailable");
        const uint64_t cutoff = now > kLagUs ? now - kLagUs : 0;
        while (candidate.count_ && candidate.entries_[0].time_us < cutoff)
            if (!candidate.retireFirst()) return rejected("replay_invalid");
        if (acquired < candidate.base_.time_us) return rejected("history_unavailable");

        if (candidate.count_ == kCapacity) {
            // Do not insert a packet before a checkpoint made to satisfy capacity.
            if (acquired <= candidate.entries_[0].time_us) return rejected("history_capacity");
            if (!candidate.retireFirst()) return rejected("replay_invalid");
        }
        candidate.entries_[candidate.count_++] = {acquired, sequence, measurement, measurement_variance, offset_sensitivity};
        std::sort(candidate.entries_.begin(), candidate.entries_.begin() + candidate.count_,
            [](const Entry& a, const Entry& b) {
                return a.time_us < b.time_us || (a.time_us == b.time_us && a.sequence < b.sequence);
            });
        auto state = candidate.base_;
        for (size_t i = 0; i < candidate.count_; ++i) {
            if (!candidate.correct(state, candidate.entries_[i])) return rejected("replay_invalid");
            candidate.entries_[i].posterior = state;
        }
        if (!candidate.propagate(state, now)) return rejected("replay_invalid");
        candidate.current_ = state;
        candidate.last_now_ = now;
        candidate.last_replays_ = candidate.count_;
        *this = candidate;
        return {true, "accepted", current_, last_replays_};
    }

    bool predict(uint64_t now) {
        if (!initialized_ || now < last_now_) return false;
        auto state = current_;
        if (!propagate(state, now)) return false;
        current_ = state;
        last_now_ = now;
        last_replays_ = 0;
        return true;
    }
    State state() const { return current_; }
    size_t count() const { return count_; }
    size_t lastReplays() const { return last_replays_; }
    uint64_t checkpointTime() const { return base_.time_us; }
    void reset() { *this = FixedLagScalar(density_, initial_variance_); }

private:
    struct Entry {
        uint64_t time_us{}, sequence{}; double value{}, variance{}, offset_sensitivity{};
        State posterior{};
    };
    bool validSettings() const {
        return std::isfinite(density_) && density_ >= 0 &&
               std::isfinite(initial_variance_) && initial_variance_ > 0;
    }
    bool propagate(State& state, uint64_t time) const {
        if (!state.valid || time < state.time_us) return false;
        state.variance += density_ * (static_cast<double>(time - state.time_us) * 1e-6);
        state.time_us = time;
        return std::isfinite(state.mean) && std::isfinite(state.variance) && state.variance > 0;
    }
    bool correct(State& state, const Entry& e) const {
        if (!propagate(state, e.time_us)) return false;
        const double total = state.variance + e.variance;
        if (!std::isfinite(total) || !(total > 0)) return false;
        const double gain = state.variance / total;
        const double mean = state.mean + gain * (e.value - state.mean);
        // Joseph form avoids cancellation as gain approaches one.
        const double variance = (1 - gain) * (1 - gain) * state.variance + gain * gain * e.variance;
        const double response = (1 - gain) * state.offset_sensitivity + gain * e.offset_sensitivity;
        if (!std::isfinite(mean) || !std::isfinite(variance) || !(variance > 0) || !std::isfinite(response)) return false;
        state.mean = mean;
        state.variance = variance;
        state.offset_sensitivity = response;
        return true;
    }
    bool retireFirst() {
        // Reuse its already-computed chronological posterior. Retiring records
        // must not introduce a seventeenth Gaussian correction in this update.
        if (!entries_[0].posterior.valid) return false;
        base_ = entries_[0].posterior;
        retired_sequence_ = std::max(retired_sequence_, entries_[0].sequence);
        for (size_t i = 1; i < count_; ++i) entries_[i - 1] = entries_[i];
        --count_;
        return true;
    }
    Result rejected(const char* reason) const { return {false, reason, current_, 0}; }
    double density_{}, initial_variance_{};
    State base_{}, current_{};
    std::array<Entry, kCapacity> entries_{};
    size_t count_{}, last_replays_{};
    uint64_t last_now_{}, retired_sequence_{};
    bool initialized_{};
};

} // namespace practical_local

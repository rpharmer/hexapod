#pragma once
#include "practical_fixed_lag_scalar.hpp"
#include "utils/observation_worker.hpp"
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <thread>
// Test-local practical height estimator. Not selected by RobotRuntime.
namespace practical_local {
struct SonarSample {uint64_t sequence{}; uint64_t age_us{}; double distance_m{}; bool fresh{}; };
struct Mount {std::array<double, 3> position_m{}; std::array<double, 3> beam_axis{0, 0, -1}; };
inline double tiltedClearance(double ground_z, double mount_z, double distance_m, double roll_rad) {
    return ground_z + (distance_m - mount_z) * std::cos(roll_rad);
}
struct Estimate {
    double height_m{}; double variance_m2{}; bool available{}; const char* reason{"uninitialized"};
    uint64_t sequence{}; size_t buffer_count{};
    uint64_t estimate_time_us{}, evidence_time_us{}; size_t replay_count{};
    double conditional_variance_m2{}, persistent_offset_variance_m2{};
};
struct HeightNoiseSettings {
    // Explicit test-local assumptions, not a hardware calibration certificate.
    // measurement_std_m is independent native slant-range noise; offset is one
    // fixed, zero-mean random range calibration offset across the entire stream.
    double measurement_std_m{0.005}, persistent_offset_std_m{};
    bool valid() const {
        return std::isfinite(measurement_std_m) && measurement_std_m > 0 &&
               std::isfinite(persistent_offset_std_m) && persistent_offset_std_m >= 0 &&
               std::isfinite(measurement_std_m * measurement_std_m) && measurement_std_m * measurement_std_m > 0 &&
               std::isfinite(persistent_offset_std_m * persistent_offset_std_m);
    }
};
class BoundedHeightEstimator {
public:
    static constexpr size_t kMaxDelayed = 16;
    static constexpr uint64_t kMaxLagUs = 100000;
    static constexpr double kMeasurementStdM = 0.005;
    explicit BoundedHeightEstimator(HeightNoiseSettings noise = {}) : noise_(noise) {}
    Estimate update(double predicted_height_m, uint64_t time_us, const SonarSample& sample, const Mount& mount, double ground_z_m, double roll_rad = 0) {
        Estimate out;
        const auto reject = [&](const char* reason) {
            since_fault_ = 0; filter_.predict(time_us); out.reason = reason;
            publish(out, false); return out;
        };
        if (!noise_.valid()) return reject("invalid_noise_model");
        if (!std::isfinite(predicted_height_m)) return reject("nonfinite_prediction");
        if (filter_.state().valid && time_us < filter_.state().time_us) return reject("time_reversed");
        if (!sample.fresh || sample.age_us > kMaxLagUs || !std::isfinite(sample.distance_m)) {
            return reject("stale_or_missing");
        }
        if (sample.age_us > time_us) return reject("invalid_acquisition_time");
        for (double coordinate : mount.position_m)
            if (!std::isfinite(coordinate)) return reject("nonfinite_measurement");
        // This scalar geometry supports a body-nadir beam and roll only. Reject
        // unsupported mount orientations instead of quietly ignoring X/Y axes.
        if (!std::isfinite(mount.beam_axis[0]) || !std::isfinite(mount.beam_axis[1]) ||
            std::abs(mount.beam_axis[0]) > 1e-12 || std::abs(mount.beam_axis[1]) > 1e-12 ||
            !std::isfinite(mount.beam_axis[2]) || std::abs(mount.beam_axis[2] + 1) > 1e-12)
            return reject("beam_not_downward");
        const double axis_z = mount.beam_axis[2] * std::cos(roll_rad);
        if (!(axis_z < -std::cos(0.35))) return reject("beam_not_downward");
        const double measured = tiltedClearance(ground_z_m, mount.position_m[2], sample.distance_m, roll_rad);
        if (!std::isfinite(measured)) return reject("nonfinite_measurement");
        const double cos_roll = std::cos(roll_rad);
        const double r = noise_.measurement_std_m * noise_.measurement_std_m * cos_roll * cos_roll;
        const uint64_t acquired = time_us - sample.age_us;
        const auto result = filter_.observe(time_us, acquired, sample.sequence, measured, r, predicted_height_m, cos_roll);
        if (!result.accepted) return reject(result.reason);
        last_sequence_ = std::max(last_sequence_, sample.sequence);
        last_evidence_ = std::max(last_evidence_, acquired);
        since_fault_ = std::min<uint32_t>(3, since_fault_ + 1);
        out.reason = since_fault_ >= 3 ? "accepted" : "startup";
        const bool within_envelope = std::sqrt(totalVariance()) <= 0.02;
        const bool clearance = result.state.mean >= 0.05 && result.state.mean <= 0.35;
        if (!within_envelope) out.reason = "uncertainty_envelope";
        else if (!clearance) out.reason = "outside_envelope";
        const bool available = since_fault_ >= 3 && within_envelope && clearance;
        if (!within_envelope || !clearance) since_fault_ = 0;
        publish(out, available);
        return out;
    }
    size_t bufferCount() const { return filter_.count(); }
    void reset() { filter_.reset(); last_sequence_ = last_evidence_ = 0; since_fault_ = 0; }
private:
    void publish(Estimate& out, bool available) const {
        out.height_m = filter_.state().mean; out.variance_m2 = totalVariance(); out.available = available;
        out.conditional_variance_m2 = filter_.state().variance;
        out.persistent_offset_variance_m2 = out.variance_m2 - out.conditional_variance_m2;
        out.sequence = last_sequence_; out.buffer_count = filter_.count();
        out.estimate_time_us = filter_.state().time_us; out.evidence_time_us = last_evidence_;
        out.replay_count = filter_.lastReplays();
    }
    double totalVariance() const {
        if (!noise_.valid()) return filter_.state().variance;
        const double contribution = filter_.state().offset_sensitivity * noise_.persistent_offset_std_m;
        return filter_.state().variance + contribution * contribution;
    }
    // Same random-walk law as the original candidate, now propagated at actual
    // acquisition times and through the measurement's age to the output time.
    FixedLagScalar filter_{3.6e-3, 0.0025};
    HeightNoiseSettings noise_;
    uint64_t last_sequence_{}, last_evidence_{}; uint32_t since_fault_{};
};
struct FlowSample {uint64_t sequence{}; uint64_t age_us{}; bool fresh{}; double raw_x{}; double raw_y{}; double gyro_x{}; double gyro_y{}; double gyro_z{}; };
struct FlowMount {std::array<double, 3> position_m{}; std::array<double, 3> x{1, 0, 0}; std::array<double, 3> y{0, -1, 0}; };
struct VelocityEstimate {
    double vx{}; double vy{}; double variance{}; bool available{}; const char* reason{"uninitialized"}; size_t buffer_count{};
    uint64_t estimate_time_us{}, evidence_time_us{}; size_t replay_count{};
};
inline bool nadirFlowVelocity(const FlowSample& sample, const FlowMount& mount, double height_m, double& vx, double& vy) {
    if (!(height_m > 0.08 && height_m < 6) || !sample.fresh) return false;
    const double nx = sample.raw_x / 100.0, ny = sample.raw_y / 100.0;
    const double bx = mount.x[1] * mount.y[2] - mount.x[2] * mount.y[1];
    const double by = mount.x[2] * mount.y[0] - mount.x[0] * mount.y[2];
    const double bz = mount.x[0] * mount.y[1] - mount.x[1] * mount.y[0];
    if (!(bz < -std::cos(0.35))) return false;
    const double ix = sample.gyro_y * bz - sample.gyro_z * by;
    const double iy = sample.gyro_z * bx - sample.gyro_x * bz;
    const double iz = sample.gyro_x * by - sample.gyro_y * bx;
    const double lx = sample.gyro_y * mount.position_m[2] - sample.gyro_z * mount.position_m[1];
    const double ly = sample.gyro_z * mount.position_m[0] - sample.gyro_x * mount.position_m[2];
    const double lz = sample.gyro_x * mount.position_m[1] - sample.gyro_y * mount.position_m[0];
    const double sx = height_m * (nx - (ix * mount.x[0] + iy * mount.x[1] + iz * mount.x[2])) - (lx * mount.x[0] + ly * mount.x[1] + lz * mount.x[2]);
    const double sy = height_m * (ny - (ix * mount.y[0] + iy * mount.y[1] + iz * mount.y[2])) - (lx * mount.y[0] + ly * mount.y[1] + lz * mount.y[2]);
    const double det = mount.x[0] * mount.y[1] - mount.x[1] * mount.y[0];
    if (!(std::abs(det) >= 0.8)) return false;
    vx = (mount.y[1] * sx - mount.x[1] * sy) / det;
    vy = (-mount.y[0] * sx + mount.x[0] * sy) / det;
    return std::isfinite(vx) && std::isfinite(vy);
}
class BoundedVelocityEstimator {
public:
    static constexpr size_t kMaxDelayed = 16;
    static constexpr uint64_t kMaxLagUs = 100000;
    VelocityEstimate update(uint64_t time_us, const FlowSample& sample, const FlowMount& mount, double height_m) {
        VelocityEstimate out;
        const auto reject = [&](const char* reason) {
            since_fault_ = 0; x_.predict(time_us); y_.predict(time_us);
            out.reason = reason; publish(out, false); return out;
        };
        if (x_.state().valid && time_us < x_.state().time_us) return reject("time_reversed");
        if (!sample.fresh || sample.age_us > kMaxLagUs) return reject("stale_or_missing");
        if (sample.age_us > time_us) return reject("invalid_acquisition_time");
        double mx = 0, my = 0;
        if (!nadirFlowVelocity(sample, mount, height_m, mx, my)) return reject("flow_geometry_rejected");
        const double gyro_norm = std::sqrt(sample.gyro_x * sample.gyro_x + sample.gyro_y * sample.gyro_y + sample.gyro_z * sample.gyro_z);
        const double measured_speed = std::hypot(mx, my);
        if (gyro_norm > 0.5 || measured_speed > 0.5) {
            return reject(gyro_norm > 0.5 ? "gyro_hard_reject" : "speed_hard_reject");
        }
        const double r = 2.5e-5;
        const uint64_t acquired = time_us - sample.age_us;
        auto next_x = x_, next_y = y_;
        const auto rx = next_x.observe(time_us, acquired, sample.sequence, mx, r, 0);
        const auto ry = next_y.observe(time_us, acquired, sample.sequence, my, r, 0);
        if (!rx.accepted || !ry.accepted) return reject(!rx.accepted ? rx.reason : ry.reason);
        x_ = next_x; y_ = next_y;
        last_evidence_ = std::max(last_evidence_, acquired);
        since_fault_ = std::min<uint32_t>(3, since_fault_ + 1);
        out.reason = since_fault_ >= 3 ? "accepted" : "startup";
        const bool within_envelope = std::sqrt(rx.state.variance) <= 0.06;
        const bool inside = std::hypot(rx.state.mean, ry.state.mean) <= 0.25;
        if (!within_envelope) out.reason = "uncertainty_envelope";
        else if (!inside) out.reason = "outside_envelope";
        const bool available = since_fault_ >= 3 && within_envelope && inside;
        if (!within_envelope || !inside) since_fault_ = 0;
        publish(out, available); return out;
    }
    void reset() { x_.reset(); y_.reset(); last_evidence_ = 0; since_fault_ = 0; }
private:
    void publish(VelocityEstimate& out, bool available) const {
        out.vx = x_.state().mean; out.vy = y_.state().mean; out.variance = x_.state().variance;
        out.available = available; out.buffer_count = x_.count();
        out.estimate_time_us = x_.state().time_us; out.evidence_time_us = last_evidence_;
        out.replay_count = x_.lastReplays();
    }
    FixedLagScalar x_{1e-4, 0.01}, y_{1e-4, 0.01};
    uint64_t last_evidence_{}; uint32_t since_fault_{};
};
struct ObservationOnlyResult {
    Estimate height{}; bool fresh{}; bool control_authority{false}; const char* reason{"uninitialized"}; uint64_t duration_us{};
};
inline ObservationOnlyResult considerObservation(const Estimate& height, uint64_t duration_us) {
    ObservationOnlyResult out; out.height = height; out.duration_us = duration_us; out.control_authority = false;
    if (!height.available) { out.reason = height.reason; return out; }
    if (duration_us > 50000) { out.reason = "worker_deadline_miss"; out.height.available = false; return out; }
    out.fresh = true; out.reason = "fresh_observation_only"; return out;
}
struct PracticalHeightEvent {
    double ground_m{}; double mount_z_m{}; double distance_m{}; double roll_rad{}; double beam_z{-1};
    uint64_t sequence{}; uint64_t time_us{}; uint64_t age_us{}; uint64_t admitted_hint_us{}; uint64_t epoch{};
    uint8_t fresh{1};
};
struct PracticalHeightPayload {
    double height_m{}; double variance_m2{}; uint64_t sequence{}; uint64_t queue_delay_us{}; uint64_t compute_us{};
    uint8_t available{}; uint8_t control_authority{}; char reason[32]{};
};
static_assert(std::is_trivially_copyable_v<PracticalHeightEvent>);
static_assert(std::is_trivially_copyable_v<PracticalHeightPayload>);
struct PracticalWorkerGate {std::atomic<bool> hold{false}; std::atomic<bool> entered{false}; std::atomic<bool> block_until_stop{false}; };
class PracticalHeightProcessor final : public server_shadow::ObservationWorker<PracticalHeightEvent, PracticalHeightPayload, 16>::Processor {
public:
    using Processed = server_shadow::ObservationWorker<PracticalHeightEvent, PracticalHeightPayload, 16>::Processed;
    explicit PracticalHeightProcessor(server_shadow::WorkerClock clock, PracticalWorkerGate* gate = nullptr) : clock_(clock), gate_(gate) {}
    Processed process(const PracticalHeightEvent& event, uint64_t host_us, std::stop_token stop) override {
        Processed out;
        if (stop.stop_requested()) return out;
        // time_us is the source-host time at delivery; age_us reaches back to
        // acquisition in that same domain. Invalid time is never renewed to now.
        if (!event.time_us || event.time_us > host_us || event.age_us >= event.time_us) {
            out.accepted = false; return out;
        }
        if (gate_ && gate_->block_until_stop.load()) {
            gate_->entered.store(true);
            while (!stop.stop_requested()) std::this_thread::yield();
            return out;
        }
        if (gate_ && gate_->hold.exchange(false)) {
            gate_->entered.store(true);
            const uint64_t until = clock_.now() + 5000;
            while (clock_.now() < until) { if (stop.stop_requested()) return out; std::this_thread::yield(); }
        }
        const uint64_t start = clock_.now();
        bool epoch_changed = false;
        if (!epoch_seen_) { epoch_ = event.epoch; epoch_seen_ = true; }
        else if (event.epoch != epoch_) { estimator_.reset(); epoch_ = event.epoch; epoch_changed = true; }
        SonarSample sample; sample.sequence = event.sequence; sample.age_us = event.age_us; sample.distance_m = event.distance_m; sample.fresh = event.fresh != 0;
        Mount mount; mount.position_m = {0, 0, event.mount_z_m}; mount.beam_axis = {0, 0, event.beam_z};
        const auto estimate = estimator_.update(0.12, event.time_us, sample, mount, event.ground_m, event.roll_rad);
        const uint64_t end = clock_.now();
        if (stop.stop_requested()) return out;
        if (std::strcmp(estimate.reason, "time_reversed") == 0) { out.accepted = false; return out; }
        auto& value = out.value;
        value.height_m = estimate.height_m; value.variance_m2 = estimate.variance_m2; value.sequence = estimate.sequence;
        value.queue_delay_us = event.admitted_hint_us && start >= event.admitted_hint_us ? start - event.admitted_hint_us : 0;
        value.compute_us = end >= start ? end - start : 0;
        value.available = estimate.available && value.compute_us <= 50000 ? 1 : 0;
        value.control_authority = 0;
        const char* reason = value.available ? estimate.reason : (value.compute_us > 50000 ? "worker_deadline_miss" : estimate.reason);
        if (epoch_changed && !value.available) reason = "epoch_changed";
        std::snprintf(value.reason, sizeof(value.reason), "%s", reason);
        out.computed = estimate.evidence_time_us != 0;
        out.last_evidence_us = estimate.evidence_time_us;
        out.accepted = true;
        return out;
    }
private:
    BoundedHeightEstimator estimator_; server_shadow::WorkerClock clock_; PracticalWorkerGate* gate_{}; uint64_t epoch_{}; bool epoch_seen_{};
};
inline bool scalarKalmanMatchesDense(double p, double r, double prior, double measurement, double& updated, double& posterior) {
    if (!(p > 0) || !(r > 0)) return false;
    const double gain = p / (p + r);
    updated = prior + gain * (measurement - prior);
    posterior = (1.0 - gain) * p;
    const double information = 1.0 / p + 1.0 / r;
    const double dense_mean = (prior / p + measurement / r) / information;
    const double dense_var = 1.0 / information;
    return std::abs(updated - dense_mean) < 1e-12 && std::abs(posterior - dense_var) < 1e-12 && posterior > 0;
}
}

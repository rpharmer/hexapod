#include "support/practical_local_estimator.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace {
unsigned checks{};
void check(bool ok, const char* why) { ++checks; if (!ok) throw std::runtime_error(why); }
void near(double a, double b, double tol, const char* why) {
    check(std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tol, why);
}

// Independent batch Gaussian conditioning: covariance of random-walk positions
// is P0 + q min(t_i-t0,t_j-t0). Dense elimination, not recursive Kalman updates.
std::array<double, 2> denseOracle(const std::array<uint64_t, 6>& times,
                                  const std::array<double, 6>& values, uint64_t now) {
    constexpr double q = 0.0036, prior = 0.12, p0 = 0.0025, r = 0.000025;
    double matrix[6][8]{};
    for (size_t i = 0; i < 6; ++i) {
        for (size_t j = 0; j < 6; ++j)
            matrix[i][j] = p0 + q * double(std::min(times[i], times[j]) - times[0]) * 1e-6 + (i == j ? r : 0);
        matrix[i][6] = values[i] - prior;
        matrix[i][7] = p0 + q * double(times[i] - times[0]) * 1e-6;
    }
    for (size_t k = 0; k < 6; ++k) {
        const double pivot = matrix[k][k];
        check(pivot > 0, "dense oracle singular");
        for (size_t j = k; j < 8; ++j) matrix[k][j] /= pivot;
        for (size_t i = 0; i < 6; ++i) if (i != k) {
            const double factor = matrix[i][k];
            for (size_t j = k; j < 8; ++j) matrix[i][j] -= factor * matrix[k][j];
        }
    }
    double mean = prior, variance = p0 + q * double(now - times[0]) * 1e-6;
    for (size_t i = 0; i < 6; ++i) {
        const double cross = p0 + q * double(times[i] - times[0]) * 1e-6;
        mean += cross * matrix[i][6];
        variance -= cross * matrix[i][7];
    }
    return {mean, variance};
}

void replay() {
    using practical_local::FixedLagScalar;
    const std::array<uint64_t, 6> t{1000000, 1010000, 1020000, 1040000, 1060000, 1080000};
    const std::array<double, 6> z{0.14, 0.16, 0.12, 0.17, 0.15, 0.13};
    constexpr uint64_t now = 1090000;
    const auto expected = denseOracle(t, z, now);
    std::array<size_t, 5> order{1, 2, 3, 4, 5};
    unsigned permutations = 0;
    do {
        FixedLagScalar filter(0.0036, 0.0025);
        check(filter.observe(now, t[0], 1, z[0], 0.000025, 0.12).accepted, "anchor rejected");
        for (size_t i : order) {
            const auto result = filter.observe(now, t[i], i + 1, z[i], 0.000025, 0.12);
            check(result.accepted && result.replays <= 16, "out-of-order packet rejected or unbounded replay");
        }
        near(filter.state().mean, expected[0], 1e-12, "delayed mean differs from dense batch");
        near(filter.state().variance, expected[1], 1e-12, "delayed variance differs from dense batch");
        const auto before = filter.state();
        check(!filter.observe(now, t[2], 3, 9, 0.000025, 0.12).accepted, "duplicate reapplied evidence");
        near(filter.state().mean, before.mean, 0, "duplicate changed state");
        check(!filter.observe(now, now + 1, 90, .14, .000025, .12).accepted, "future acquisition accepted");
        check(!filter.observe(now - 1, t[2], 90, .14, .000025, .12).accepted, "backwards clock accepted");
        check(!filter.observe(now, t[2], 90, std::numeric_limits<double>::quiet_NaN(), .000025, .12).accepted, "NaN accepted");
        near(filter.state().variance, before.variance, 0, "invalid update changed covariance");
        ++permutations;
    } while (std::next_permutation(order.begin(), order.end()));
    check(permutations == 120, "permutation census incomplete");

    FixedLagScalar recent(.0036, .0025), delayed(.0036, .0025);
    auto a = recent.observe(1000000, 999000, 1, .14, .000025, .12);
    auto b = delayed.observe(1089000, 999000, 1, .14, .000025, .12);
    near(a.state.mean, b.state.mean, 0, "prediction invented motion");
    near(b.state.variance - a.state.variance, .0036 * .089, 1e-15, "acquisition age lost in uncertainty");

    FixedLagScalar bounded(.0036, .0025);
    double mean = .12, variance = .0025;
    for (uint64_t i = 0; i < 1000; ++i) {
        const uint64_t time = 2000000 + i * 1000;
        const double measurement = .14 + .01 * std::sin(double(i) * .1);
        if (i) variance += .0036 * .001;
        const double gain = variance / (variance + .000025);
        mean += gain * (measurement - mean);
        variance = variance * .000025 / (variance + .000025);
        const auto row = bounded.observe(time, time, i + 1, measurement, .000025, .12);
        check(row.accepted && row.replays <= 16 && bounded.count() <= 16, "capacity/work bound failed");
        near(row.state.mean, mean, 1e-13, "checkpoint double-counted evidence");
        near(row.state.variance, variance, 1e-14, "checkpoint covariance differs");
    }
    const auto before = bounded.state();
    check(!bounded.observe(before.time_us, bounded.checkpointTime() - 1, 9999, .14, .000025, .12).accepted,
          "retired history resurrected");
    near(bounded.state().mean, before.mean, 0, "old packet changed checkpoint");
}

void recovery() {
    using namespace practical_local;
    const Mount mount{{0, 0, .1}, {0, 0, -1}};
    for (unsigned fault = 0; fault < 6; ++fault) {
        BoundedHeightEstimator estimator;
        for (uint64_t i = 1; i <= 3; ++i)
            check(estimator.update(.12, 1000000 + i * 10000, {i, 1000, .24, true}, mount, 0).available == (i == 3), "height startup");
        auto bad = mount;
        SonarSample sample{4, 1000, .24, true};
        double predicted = .12;
        uint64_t time = 1040000;
        if (fault == 0) bad.position_m[2] = std::numeric_limits<double>::quiet_NaN();
        if (fault == 1) bad.beam_axis[2] = 1;
        if (fault == 2) sample.fresh = false;
        if (fault == 3) predicted = std::numeric_limits<double>::infinity();
        if (fault == 4) sample.sequence = 0;
        if (fault == 5) time = 1000000;
        check(!estimator.update(predicted, time, sample, bad, 0).available, "height fault stayed available");
        for (uint64_t i = 0; i < 3; ++i)
            check(estimator.update(.12, 1050000 + i * 10000, {5 + i, 1000, .24, true}, mount, 0).available == (i == 2), "height recovery bypass");
    }
    for (unsigned fault = 0; fault < 4; ++fault) {
        BoundedVelocityEstimator estimator;
        FlowMount mount_flow;
        FlowSample sample{1, 1000, true, 50, 0, 0, 0, 0};
        for (uint64_t i = 1; i <= 3; ++i) {
            sample.sequence = i;
            check(estimator.update(2000000 + i * 10000, sample, mount_flow, .2).available == (i == 3), "velocity startup");
        }
        sample.sequence = 4;
        if (fault == 1) sample.fresh = false;
        if (fault == 2) sample.raw_x = std::numeric_limits<double>::quiet_NaN();
        if (fault == 3) sample.gyro_x = 1;
        check(!estimator.update(2040000, sample, mount_flow, fault == 0 ? -1 : .2).available, "flow fault accepted");
        for (uint64_t i = 0; i < 3; ++i) {
            sample = {5 + i, 1000, true, 50, 0, 0, 0, 0};
            check(estimator.update(2050000 + i * 10000, sample, mount_flow, .2).available == (i == 2), "flow recovery bypass");
        }
    }
}

void workerTime() {
    using namespace practical_local;
    uint64_t fake_now = 1000000;
    server_shadow::WorkerClock clock{&fake_now, [](void* p) noexcept { return *static_cast<uint64_t*>(p); }};
    PracticalHeightProcessor processor(clock);
    PracticalHeightEvent e;
    e.sequence = 1; e.time_us = 1000000; e.age_us = 90000;
    e.distance_m = .24; e.mount_z_m = .1;
    const auto out = processor.process(e, e.time_us, {});
    check(out.accepted && out.computed && out.last_evidence_us == 910000, "worker renewed evidence age");
    e.sequence = 2; e.time_us = 1000001;
    check(!processor.process(e, 1000000, {}).accepted, "worker repaired a future time");
    e.time_us = 100; e.age_us = 101;
    check(!processor.process(e, 100, {}).accepted, "worker underflowed acquisition time");
}

void noiseModel() {
    using namespace practical_local;
    const Mount mount{{0, 0, .1}, {0, 0, -1}};
    // This prospectively frozen synthetic envelope is not inferred from the
    // already-exposed held-out miss and is not claimed to calibrate the sonar.
    for (unsigned regime = 0; regime < 3; ++regime) {
        const double actual_std = std::array<double, 3>{.003, .006, .01}[regime];
        unsigned covered = 0, available = 0;
        double squared_error = 0;
        std::vector<double> errors;
        for (unsigned trial = 0; trial < 200; ++trial) {
            std::mt19937_64 rng(218103808ULL + regime * 10000 + trial);
            std::normal_distribution<double> normal;
            const double offset = normal(rng) * .003; // same offset for every packet in this trial
            BoundedHeightEstimator estimator({.01, .003});
            Estimate out;
            for (uint64_t i = 1; i <= 200; ++i) {
                const double range = .1 + .19 / std::cos(.15) + offset + actual_std * normal(rng);
                out = estimator.update(.17, 1000000 + i * 20000, {i, 1000, range, true}, mount, 0, .15);
            }
            const double error = std::abs(out.height_m - .19);
            squared_error += error * error;
            errors.push_back(error);
            if (out.available) ++available;
            if (out.available && error <= 1.959963984540054 * std::sqrt(out.variance_m2)) ++covered;
            check(out.persistent_offset_variance_m2 > 8e-6, "persistent calibration uncertainty averaged away");
        }
        const double n = 200, z = 1.6448536269514722, p = covered / n;
        const double lower = (p + z * z / (2 * n) - z * std::sqrt(p * (1 - p) / n + z * z / (4 * n * n))) / (1 + z * z / n);
        std::sort(errors.begin(), errors.end());
        const double rmse = std::sqrt(squared_error / n), p95 = errors[189];
        check(lower >= .90, "declared synthetic range envelope misses coverage");
        check(rmse <= .01 && p95 <= .02 && available >= 190, "range envelope accuracy or availability failed");
        std::cout << "{\"role\":\"height_noise_development\",\"actual_range_std_m\":" << actual_std
                  << ",\"rmse_m\":" << rmse << ",\"p95_m\":" << p95 << ",\"coverage_lower\":" << lower
                  << ",\"software_admission_passed\":false}\n";
    }
    BoundedHeightEstimator invalid({std::numeric_limits<double>::quiet_NaN(), .003});
    const auto invalid_out = invalid.update(.12, 1000000, {1, 1000, .24, true}, mount, 0);
    check(!invalid_out.available && std::isfinite(invalid_out.variance_m2), "invalid noise escaped as a usable estimate");

    // Independent shifted-input control: response retained through checkpoint
    // retirement equals the actual derivative of the algorithm's output.
    FixedLagScalar a(.0036, .0025), b(.0036, .0025);
    for (uint64_t i = 1; i <= 100; ++i) {
        const double coefficient = .5 + .2 * std::sin(double(i));
        const auto x = a.observe(2000000 + i * 1000, 2000000 + i * 1000, i, .14, .000025, .12, coefficient);
        const auto y = b.observe(2000000 + i * 1000, 2000000 + i * 1000, i, .14 + 1e-4 * coefficient, .000025, .12, coefficient);
        check(x.accepted && y.accepted, "offset-response control rejected");
        near((y.state.mean - x.state.mean) / 1e-4, x.state.offset_sensitivity, 1e-10, "offset response differs from independent shifted inputs");
    }
}
} // namespace

int main() {
    try {
        replay(); recovery(); workerTime(); noiseModel();
        std::cout << "{\"test_contracts_passed\":true,\"software_admission_passed\":false,"
                     "\"control_authority\":false,\"delivery_permutations\":120,\"checks\":" << checks << "}\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

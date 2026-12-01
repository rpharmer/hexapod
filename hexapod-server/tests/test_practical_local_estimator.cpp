#include "support/practical_local_estimator.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>
struct SplitMix {
    uint64_t state;
    explicit SplitMix(uint64_t seed) : state(seed) {}
    uint64_t next() {
        uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    double unit() { return (next() >> 11) * 0x1p-53; }
    double normal() {
        const double u1 = std::max(unit(), 0x1p-53);
        const double u2 = unit();
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(6.283185307179586 * u2);
    }
};
// Frozen before the trial run: one-sided 95% Wilson lower bound, z = Phi^{-1}(0.95).
double wilsonLower95(int covered, int n) {
    const double z = 1.6448536269514722;
    const double p = double(covered) / double(n);
    const double z2 = z * z;
    const double denom = 1.0 + z2 / double(n);
    const double centre = p + z2 / (2.0 * double(n));
    const double margin = z * std::sqrt(p * (1.0 - p) / double(n) + z2 / (4.0 * double(n) * double(n)));
    return (centre - margin) / denom;
}
uint64_t coverageSeed(int regime, int trial) {
    return 0x5a17e0c0a1eULL + uint64_t(regime) * 0x100000001ULL + uint64_t(trial + 1) * 0x9e3779b97f4a7c15ULL;
}
static int checks = 0;
static void check(bool ok, const char* why) { ++checks; if (!ok) throw std::runtime_error(why); }
int main() {
    try {
        double mean = 0, var = 0;
        check(practical_local::scalarKalmanMatchesDense(0.0025, 2.5e-5, 0.12, 0.14, mean, var), "scalar update disagrees with the dense Gaussian");
        check(!practical_local::scalarKalmanMatchesDense(-1, 1, 0, 0, mean, var), "negative variance accepted");
        practical_local::BoundedHeightEstimator est;
        practical_local::Mount mount; mount.position_m = {0, 0, 0.1}; mount.beam_axis = {0, 0, -1};
        practical_local::SonarSample sample; sample.fresh = true; sample.age_us = 1000; sample.distance_m = 0.24;
        double sum = 0; int n = 0; bool startup_hidden = true;
        for (int i = 0; i < 200; ++i) {
            sample.sequence = static_cast<uint64_t>(i + 1);
            const auto out = est.update(0.12, 1000000 + static_cast<uint64_t>(i + 1) * 10000, sample, mount, 0);
            check(out.buffer_count <= practical_local::BoundedHeightEstimator::kMaxDelayed, "history grew past the frozen lag");
            check(std::isfinite(out.height_m) && out.variance_m2 > 0, "nonfinite or nonpositive variance");
            if (i < 2) check(!out.available, "startup published as available");
            else startup_hidden = startup_hidden && (i >= 2 ? out.available || i < 2 : true);
            if (i * 0.01 >= 1.0) { const double e = out.height_m - 0.14; sum += e * e; ++n; check(out.available, "scored sample unavailable"); }
        }
        const double rmse = std::sqrt(sum / n);
        check(rmse <= 0.01, "bounded height misses the 10 mm target");
        sample.sequence = 201; sample.fresh = false; sample.age_us = 100001;
        const auto stale = est.update(0.14, 1000000 + 201 * 10000, sample, mount, 0);
        check(!stale.available && std::string(stale.reason) == "stale_or_missing", "stale sonar remained available");
        sample.fresh = true; sample.age_us = 1000; sample.sequence = 200;
        const auto duplicate = est.update(0.14, 1000000 + 202 * 10000, sample, mount, 0);
        check(!duplicate.available && std::string(duplicate.reason) == "duplicate_or_old_sequence", "old sequence applied");
        const double roll = 0.2, ground = 0.03, truth_z = 0.16, mount_z = 0.1;
        const double distance = mount_z + (truth_z - ground) / std::cos(roll);
        practical_local::BoundedHeightEstimator tilted;
        practical_local::SonarSample tilt_sample; tilt_sample.fresh = true; tilt_sample.age_us = 1000; tilt_sample.distance_m = distance;
        double tilt_sum = 0; int tilt_n = 0;
        for (int i = 0; i < 200; ++i) {
            tilt_sample.sequence = static_cast<uint64_t>(i + 1);
            const double predicted = practical_local::tiltedClearance(ground, mount_z, distance, roll);
            const auto out = tilted.update(0.12, 2000000 + static_cast<uint64_t>(i + 1) * 10000, tilt_sample, mount, ground, roll);
            if (i * 0.01 >= 1.0) { const double e = out.height_m - truth_z; tilt_sum += e * e; ++tilt_n; check(out.available, "tilted sample unavailable"); }
        }
        const double tilt_rmse = std::sqrt(tilt_sum / tilt_n);
        check(tilt_rmse <= 0.01, "tilted range misses the height target");
        practical_local::BoundedVelocityEstimator velocity;
        practical_local::FlowMount flow_mount; flow_mount.position_m = {0, 0, 0.1};
        practical_local::FlowSample flow; flow.fresh = true; flow.age_us = 1000;
        const double height = 0.24; double vsum = 0; int vn = 0;
        for (int i = 0; i < 400; ++i) {
            flow.sequence = static_cast<uint64_t>(i + 1);
            flow.raw_x = 100.0 * (0.10 / height); flow.raw_y = 100.0 * (-0.05 / height);
            const auto out = velocity.update(3000000 + static_cast<uint64_t>(i + 1) * 5000, flow, flow_mount, height);
            check(out.buffer_count <= 16, "velocity history exceeded the lag");
            if (i * 0.005 >= 1.0) {
                const double ex = out.vx - 0.10, ey = out.vy - 0.05; vsum += ex * ex + ey * ey; ++vn; check(out.available, "velocity sample unavailable");
            }
        }
        const double velocity_rmse = std::sqrt(vsum / vn);
        check(velocity_rmse <= 0.03, "planar velocity misses the 0.03 m/s target");
        practical_local::BoundedVelocityEstimator spin;
        practical_local::FlowMount lever = flow_mount; lever.position_m = {0.1, 0, 0.1};
        practical_local::FlowSample rotating; rotating.fresh = true; rotating.age_us = 1000; rotating.gyro_x = 0.1; rotating.gyro_y = 0.15; rotating.gyro_z = 0.2;
        const double nx = -0.15 + 0.015 / height, ny = -0.1 - 0.01 / height;
        rotating.raw_x = 100.0 * nx; rotating.raw_y = 100.0 * ny;
        double recovered_x = 1, recovered_y = 1;
        check(practical_local::nadirFlowVelocity(rotating, lever, height, recovered_x, recovered_y), "rotation geometry rejected");
        check(std::hypot(recovered_x, recovered_y) < 1e-9, "zero body velocity did not invert to zero");
        double ssum = 0; int sn = 0;
        for (int i = 0; i < 400; ++i) {
            rotating.sequence = static_cast<uint64_t>(i + 1);
            const auto out = spin.update(5000000 + static_cast<uint64_t>(i + 1) * 5000, rotating, lever, height);
            if (i * 0.005 >= 1.0) { ssum += out.vx * out.vx + out.vy * out.vy; ++sn; check(out.available, "rotation sample unavailable"); }
        }
        const double spin_rmse = std::sqrt(ssum / sn);
        check(spin_rmse <= 0.03, "lever-arm rotation became translation");
        practical_local::BoundedHeightEstimator gap;
        practical_local::SonarSample gap_sample = sample; gap_sample.fresh = true; gap_sample.age_us = 1000; gap_sample.distance_m = 0.24;
        double before_gap = 0;
        for (int i = 0; i < 5; ++i) { gap_sample.sequence = static_cast<uint64_t>(i + 1); before_gap = gap.update(0.14, 6000000 + static_cast<uint64_t>(i + 1) * 10000, gap_sample, mount, 0).variance_m2; }
        gap_sample.fresh = false; gap_sample.age_us = 150000; gap_sample.sequence = 6;
        const auto withheld = gap.update(0.14, 6000000 + 6 * 10000, gap_sample, mount, 0);
        check(!withheld.available && withheld.variance_m2 > before_gap, "a gap did not withhold the output and grow uncertainty");
        gap_sample.fresh = true; gap_sample.age_us = 1000;
        int recovered = -1;
        for (int i = 0; i < 3; ++i) {
            gap_sample.sequence = static_cast<uint64_t>(7 + i);
            const auto out = gap.update(0.14, 6000000 + static_cast<uint64_t>(7 + i) * 10000, gap_sample, mount, 0);
            if (out.available) { recovered = i; break; }
        }
        check(recovered == 2, "recovery published before three fresh samples");
        practical_local::BoundedHeightEstimator step;
        double step_sum = 0; int step_n = 0;
        for (int i = 0; i < 200; ++i) {
            gap_sample.sequence = static_cast<uint64_t>(100 + i);
            gap_sample.distance_m = i < 100 ? 0.24 : 0.26;
            const double truth = i < 100 ? 0.14 : 0.16;
            const auto out = step.update(0.14, 7000000 + static_cast<uint64_t>(i + 1) * 10000, gap_sample, mount, 0);
            if (i >= 150) { const double e = out.height_m - truth; step_sum += e * e; ++step_n; check(out.available, "height step unavailable"); }
        }
        const double step_rmse = std::sqrt(step_sum / step_n);
        check(step_rmse <= 0.01, "height step misses the 10 mm target");
        practical_local::BoundedHeightEstimator gait;
        practical_local::SonarSample gait_sample = sample; gait_sample.fresh = true; gait_sample.age_us = 1000;
        std::vector<double> gait_abs; int gait_seen = 0, gait_avail = 0;
        for (int i = 0; i < 400; ++i) {
            const double t = (i + 1) * 0.01;
            const double truth = 0.16 + 0.015 * std::sin(2.0 * M_PI * 2.0 * t);
            gait_sample.sequence = static_cast<uint64_t>(i + 1);
            gait_sample.distance_m = 0.1 + truth;
            const auto out = gait.update(0.16, 12000000 + static_cast<uint64_t>(i + 1) * 10000, gait_sample, mount, 0);
            if (t < 1.0) continue;
            ++gait_seen; if (out.available) ++gait_avail;
            gait_abs.push_back(std::abs(out.height_m - truth));
        }
        double gait_sum = 0; for (double e : gait_abs) gait_sum += e * e;
        const double gait_rmse = std::sqrt(gait_sum / gait_abs.size());
        std::sort(gait_abs.begin(), gait_abs.end());
        const double gait_p95 = gait_abs[static_cast<size_t>(std::ceil(0.95 * gait_abs.size())) - 1];
        const double gait_availability = double(gait_avail) / double(gait_seen);
        check(gait_rmse <= 0.01 && gait_p95 <= 0.02 && gait_availability >= 0.95, "gait bob misses the height contract");
        practical_local::SonarSample high = sample; high.sequence = 50; high.fresh = true; high.age_us = 1000; high.distance_m = 0.50;
        practical_local::BoundedHeightEstimator clearance;
        practical_local::Estimate high_out;
        for (int i = 0; i < 5; ++i) {
            high.sequence = static_cast<uint64_t>(i + 1);
            high_out = clearance.update(0.40, 13000000 + static_cast<uint64_t>(i + 1) * 10000, high, mount, 0);
        }
        check(!high_out.available && std::string(high_out.reason) == "outside_envelope", "clearance above 0.35 m stayed available");
        practical_local::Mount upward = mount; upward.beam_axis = {0, 0, 1};
        practical_local::SonarSample up = sample; up.sequence = 1000; up.fresh = true; up.age_us = 1000;
        const auto beam = est.update(0.14, 1000000 + 300 * 10000, up, upward, 0);
        check(!beam.available && std::string(beam.reason) == "beam_not_downward", "upward beam stayed available");
        const auto reversed = est.update(0.14, 1000000 + 100 * 10000, sample, mount, 0);
        check(!reversed.available && std::string(reversed.reason) == "time_reversed", "backward clock stayed available");
        practical_local::BoundedVelocityEstimator reversal;
        double rev_sum = 0; int rev_n = 0;
        for (int i = 0; i < 400; ++i) {
            flow.sequence = static_cast<uint64_t>(1000 + i);
            const double speed = i < 200 ? 0.10 : -0.10;
            flow.raw_x = 100.0 * (speed / height); flow.raw_y = 0;
            const auto out = reversal.update(8000000 + static_cast<uint64_t>(i + 1) * 5000, flow, flow_mount, height);
            if (i >= 300) { const double e = out.vx - speed; rev_sum += e * e; ++rev_n; check(out.available, "velocity reversal unavailable"); }
        }
        const double reversal_rmse = std::sqrt(rev_sum / rev_n);
        check(reversal_rmse <= 0.03, "velocity reversal misses the 0.03 m/s target");
        practical_local::BoundedVelocityEstimator slip;
        practical_local::FlowSample slip_flow = flow; slip_flow.fresh = true; slip_flow.age_us = 1000; slip_flow.raw_y = 0;
        practical_local::VelocityEstimate before_spike;
        for (int i = 0; i < 200; ++i) {
            slip_flow.sequence = static_cast<uint64_t>(i + 1);
            slip_flow.raw_x = 100.0 * (0.10 / height);
            before_spike = slip.update(14000000 + static_cast<uint64_t>(i + 1) * 5000, slip_flow, flow_mount, height);
        }
        check(before_spike.available, "pre-slip velocity unavailable");
        slip_flow.sequence = 201; slip_flow.raw_x = 100.0 * (2.0 / height);
        const auto spike = slip.update(14000000 + 201 * 5000, slip_flow, flow_mount, height);
        check(!spike.available && std::string(spike.reason) == "speed_hard_reject" && std::abs(spike.vx - 0.10) <= 0.03, "a 2 m/s slip spike was applied");
        int slip_recovered = -1;
        for (int i = 0; i < 3; ++i) {
            slip_flow.sequence = static_cast<uint64_t>(202 + i);
            slip_flow.raw_x = 100.0 * (0.10 / height);
            const auto out = slip.update(14000000 + static_cast<uint64_t>(202 + i) * 5000, slip_flow, flow_mount, height);
            if (out.available) { slip_recovered = i; break; }
        }
        check(slip_recovered == 2, "slip recovery published before three fresh samples");
        practical_local::BoundedVelocityEstimator fast;
        practical_local::VelocityEstimate outside;
        for (int i = 0; i < 200; ++i) {
            slip_flow.sequence = static_cast<uint64_t>(300 + i);
            slip_flow.raw_x = 100.0 * (0.40 / height);
            outside = fast.update(15000000 + static_cast<uint64_t>(i + 1) * 5000, slip_flow, flow_mount, height);
        }
        check(!outside.available && std::string(outside.reason) == "outside_envelope", "0.40 m/s stayed inside the 0.25 m/s envelope");
        practical_local::BoundedVelocityEstimator bias;
        practical_local::VelocityEstimate biased;
        for (int i = 0; i < 200; ++i) {
            slip_flow.sequence = static_cast<uint64_t>(i + 1);
            slip_flow.raw_x = 100.0 * (0.15 / height);
            biased = bias.update(16000000 + static_cast<uint64_t>(i + 1) * 5000, slip_flow, flow_mount, height);
        }
        check(biased.available && std::abs(biased.vx - 0.15) <= 0.03, "a flow bias indistinguishable from motion was dropped");
        practical_local::BoundedHeightEstimator worker;
        practical_local::SonarSample timed = sample; timed.fresh = true; timed.age_us = 1000; timed.distance_m = 0.24;
        practical_local::Estimate ready;
        for (int i = 0; i < 3; ++i) {
            timed.sequence = static_cast<uint64_t>(i + 1);
            ready = worker.update(0.14, 9000000 + static_cast<uint64_t>(i + 1) * 10000, timed, mount, 0);
        }
        const auto fresh = practical_local::considerObservation(ready, 1000);
        check(fresh.fresh && !fresh.control_authority && std::string(fresh.reason) == "fresh_observation_only", "timely observation was not fresh");
        timed.sequence = 4;
        const auto late = practical_local::considerObservation(worker.update(0.14, 9000000 + 4 * 10000, timed, mount, 0), 60000);
        check(!late.fresh && !late.height.available && !late.control_authority && std::string(late.reason) == "worker_deadline_miss", "late worker result stayed fresh");
        practical_local::PracticalWorkerGate gate;
        server_shadow::WorkerSettings settings;
        gate.hold = true;
        server_shadow::ObservationWorker<practical_local::PracticalHeightEvent, practical_local::PracticalHeightPayload, 16> observation(
            std::make_unique<practical_local::PracticalHeightProcessor>(settings.clock, &gate), settings);
        uint64_t host = settings.clock.now();
        const auto submit = [&](uint64_t sequence) {
            if (settings.clock.now() > host) host = settings.clock.now();
            ++host;
            practical_local::PracticalHeightEvent event;
            event.ground_m = 0; event.mount_z_m = 0.1; event.distance_m = 0.24; event.beam_z = -1;
            event.sequence = sequence; event.time_us = host; event.age_us = 1000; event.fresh = 1; event.admitted_hint_us = settings.clock.now();
            return observation.submit(event, host);
        };
        check(submit(1) == server_shadow::Submission::Accepted, "observation worker rejected the first sample");
        const auto entered_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        while (!gate.entered.load() && std::chrono::steady_clock::now() < entered_deadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        check(gate.entered.load(), "observation worker never started");
        check(submit(2) == server_shadow::Submission::Accepted, "queued sample rejected");
        check(submit(3) == server_shadow::Submission::Accepted, "queued sample rejected");
        check(submit(4) == server_shadow::Submission::Accepted, "queued sample rejected");
        server_shadow::ObservationWorker<practical_local::PracticalHeightEvent, practical_local::PracticalHeightPayload, 16>::View observed;
        const auto fresh_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        do {
            observed = observation.trySnapshot();
            if (observed.computed && observed.value.available) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::chrono::steady_clock::now() < fresh_deadline);
        const auto worker_stats = observation.statistics();
        check(observed.computed && observed.reason == server_shadow::WorkerReason::Ready, "observation worker did not publish a fresh result");
        check(!observed.control_qualified && !observed.confidence_qualified && observed.value.control_authority == 0, "observation result gained control authority");
        check(observed.value.queue_delay_us > observed.value.compute_us && worker_stats.max_processing_us > observed.value.compute_us, "queue delay was not separate from compute");
        check(std::abs(observed.value.height_m - 0.14) <= 0.01, "worker height missed the stationary target");
        observation.join();
        practical_local::PracticalWorkerGate blocked;
        blocked.block_until_stop = true;
        server_shadow::ObservationWorker<practical_local::PracticalHeightEvent, practical_local::PracticalHeightPayload, 16> saturated(
            std::make_unique<practical_local::PracticalHeightProcessor>(settings.clock, &blocked), settings);
        uint64_t sat_host = settings.clock.now();
        int retained = 0, lost = 0, admitted = 0;
        for (int i = 0; i < 20; ++i) {
            if (settings.clock.now() > sat_host) sat_host = settings.clock.now();
            ++sat_host;
            practical_local::PracticalHeightEvent event;
            event.sequence = static_cast<uint64_t>(i + 1); event.time_us = sat_host; event.age_us = 1000; event.fresh = 1;
            event.distance_m = 0.24; event.mount_z_m = 0.1; event.beam_z = -1; event.admitted_hint_us = settings.clock.now();
            const auto result = saturated.submit(event, sat_host);
            if (result == server_shadow::Submission::Accepted) ++admitted;
            else if (result == server_shadow::Submission::RetainedUnderPressure) ++retained;
            else if (result == server_shadow::Submission::InputLost) ++lost;
        }
        check(admitted >= 16 && retained == 1 && lost >= 1, "full observation queue did not fail closed");
        const auto pressured = saturated.trySnapshot();
        check(pressured.reason == server_shadow::WorkerReason::InputLost && !pressured.control_qualified, "saturated worker stayed fresh");
        saturated.join();
        constexpr int kTrials = 200;
        constexpr double kInterval = 1.959963984540054;
        // Two independent components. The 95% disk radius is the chi-square
        // quantile with 2 degrees of freedom, not the marginal 1.96 half-width.
        constexpr double kVectorInterval = 2.447746830680816;
        struct Row { const char* name; int covered; int unavailable; double lower; };
        Row rows[7]{};
        const auto scoreHeight = [&](int regime, const char* name, int steps, double score_t, double predicted, double ground, double roll, auto truth_at) {
            int covered = 0, unavailable = 0;
            for (int trial = 0; trial < kTrials; ++trial) {
                SplitMix rng(coverageSeed(regime, trial));
                practical_local::BoundedHeightEstimator est;
                practical_local::Estimate out;
                for (int i = 0; i < steps; ++i) {
                    const double t = (i + 1) * 0.01;
                    const double truth = truth_at(t);
                    const double noise = rng.normal() * 0.005;
                    const double cosr = std::cos(roll);
                    practical_local::SonarSample s;
                    s.sequence = static_cast<uint64_t>(i + 1); s.fresh = true; s.age_us = 1000;
                    s.distance_m = mount.position_m[2] + (truth - ground) / cosr + noise / cosr;
                    out = est.update(predicted, 20000000 + static_cast<uint64_t>(i + 1) * 10000, s, mount, ground, roll);
                }
                const double half = kInterval * std::sqrt(out.variance_m2);
                if (!out.available) ++unavailable;
                else if (std::abs(out.height_m - truth_at(score_t)) <= half) ++covered;
            }
            rows[regime] = {name, covered, unavailable, wilsonLower95(covered, kTrials)};
        };
        scoreHeight(0, "stationary_height", 112, 1.12, 0.12, 0, 0, [](double) { return 0.14; });
        scoreHeight(1, "tilted_height", 112, 1.12, 0.12, 0.03, 0.2, [](double) { return 0.16; });
        scoreHeight(2, "gait_height", 112, 1.12, 0.16, 0, 0, [](double t) { return 0.16 + 0.015 * std::sin(6.283185307179586 * 2.0 * t); });
        scoreHeight(3, "height_step", 150, 1.50, 0.14, 0, 0, [](double t) { return t < 1.0 ? 0.14 : 0.16; });
        const auto scoreFlow = [&](int regime, const char* name, int steps, const practical_local::FlowMount& used, const practical_local::FlowSample& gyro, auto truth_at) {
            practical_local::FlowSample probe = gyro; probe.fresh = true; probe.age_us = 1000; probe.raw_x = 0; probe.raw_y = 0;
            double vx0 = 0, vy0 = 0, vx1 = 0, vy1 = 0, vx2 = 0, vy2 = 0;
            check(practical_local::nadirFlowVelocity(probe, used, height, vx0, vy0), "flow map base rejected");
            probe.raw_x = 1; check(practical_local::nadirFlowVelocity(probe, used, height, vx1, vy1), "flow map raw-x rejected");
            probe.raw_x = 0; probe.raw_y = 1; check(practical_local::nadirFlowVelocity(probe, used, height, vx2, vy2), "flow map raw-y rejected");
            const double a = vx1 - vx0, b = vx2 - vx0, c = vy1 - vy0, d = vy2 - vy0, det = a * d - b * c;
            check(std::abs(det) > 1e-9, "flow map is singular");
            int covered = 0, unavailable = 0;
            for (int trial = 0; trial < kTrials; ++trial) {
                SplitMix rng(coverageSeed(regime, trial));
                practical_local::BoundedVelocityEstimator est;
                practical_local::VelocityEstimate out;
                double tvx = 0, tvy = 0;
                for (int i = 0; i < steps; ++i) {
                    truth_at((i + 1) * 0.005, tvx, tvy);
                    const double mx = tvx + rng.normal() * 0.005, my = tvy + rng.normal() * 0.005;
                    const double tx = mx - vx0, ty = my - vy0;
                    practical_local::FlowSample s = gyro; s.fresh = true; s.age_us = 1000; s.sequence = static_cast<uint64_t>(i + 1);
                    s.raw_x = (d * tx - b * ty) / det; s.raw_y = (-c * tx + a * ty) / det;
                    out = est.update(30000000 + static_cast<uint64_t>(i + 1) * 5000, s, used, height);
                }
                truth_at(steps * 0.005, tvx, tvy);
                const double half = kVectorInterval * std::sqrt(out.variance);
                if (!out.available) ++unavailable;
                else if (std::hypot(out.vx - tvx, out.vy - tvy) <= half) ++covered;
            }
            rows[regime] = {name, covered, unavailable, wilsonLower95(covered, kTrials)};
        };
        practical_local::FlowSample no_gyro; no_gyro.fresh = true;
        scoreFlow(4, "translation_velocity", 224, flow_mount, no_gyro, [](double, double& vx, double& vy) { vx = 0.10; vy = 0.05; });
        scoreFlow(5, "rotation_velocity", 224, lever, rotating, [](double, double& vx, double& vy) { vx = 0; vy = 0; });
        scoreFlow(6, "velocity_reversal", 300, flow_mount, no_gyro, [](double t, double& vx, double& vy) { vx = t < 1.0 ? 0.10 : -0.10; vy = 0; });
        practical_local::BoundedHeightEstimator long_run;
        practical_local::SonarSample long_sample = sample; long_sample.fresh = true; long_sample.age_us = 1000; long_sample.distance_m = 0.24;
        const auto long_begin = std::chrono::steady_clock::now();
        practical_local::Estimate long_out; int history_overruns = 0;
        for (int i = 0; i < 100000; ++i) {
            long_sample.sequence = static_cast<uint64_t>(i + 1);
            long_out = long_run.update(0.14, 40000000ULL + static_cast<uint64_t>(i + 1) * 10000, long_sample, mount, 0);
            if (long_out.buffer_count > practical_local::BoundedHeightEstimator::kMaxDelayed) ++history_overruns;
        }
        const auto long_us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - long_begin).count();
        check(history_overruns == 0 && long_out.available && std::abs(long_out.height_m - 0.14) <= 0.01, "a long session grew history or left the height target");
        server_shadow::ObservationWorker<practical_local::PracticalHeightEvent, practical_local::PracticalHeightPayload, 16> paced(
            std::make_unique<practical_local::PracticalHeightProcessor>(settings.clock), settings);
        uint64_t paced_host = settings.clock.now(); int paced_ok = 0;
        for (int i = 0; i < 200; ++i) {
            if (settings.clock.now() > paced_host) paced_host = settings.clock.now();
            ++paced_host;
            practical_local::PracticalHeightEvent event;
            event.sequence = static_cast<uint64_t>(i + 1); event.time_us = paced_host; event.age_us = 1000; event.fresh = 1;
            event.distance_m = 0.24; event.mount_z_m = 0.1; event.beam_z = -1; event.admitted_hint_us = settings.clock.now();
            if (paced.submit(event, paced_host) != server_shadow::Submission::Accepted) break;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            while (paced.statistics().processed < static_cast<uint64_t>(i + 1) && std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            if (paced.statistics().processed == static_cast<uint64_t>(i + 1)) ++paced_ok;
        }
        const auto paced_stats = paced.statistics();
        const auto paced_view = paced.trySnapshot();
        check(paced_ok == 200 && paced_stats.lost == 0 && paced_stats.exceptions == 0 && paced_view.value.control_authority == 0, "paced observation session lost input or gained authority");
        paced.join();
        practical_local::PracticalHeightProcessor epoch_processor(settings.clock);
        practical_local::PracticalHeightEvent epoch_event;
        epoch_event.epoch = 1; epoch_event.fresh = 1; epoch_event.age_us = 1000; epoch_event.distance_m = 0.24;
        epoch_event.mount_z_m = 0.1; epoch_event.beam_z = -1; epoch_event.ground_m = 0;
        practical_local::PracticalHeightProcessor::Processed epoch_out;
        for (int i = 0; i < 3; ++i) {
            epoch_event.sequence = static_cast<uint64_t>(i + 1); epoch_event.time_us = static_cast<uint64_t>(i + 1) * 10000;
            epoch_out = epoch_processor.process(epoch_event, epoch_event.time_us, {});
        }
        check(epoch_out.value.available && epoch_out.value.control_authority == 0, "first epoch did not become available");
        epoch_event.epoch = 2; epoch_event.sequence = 4; epoch_event.time_us = 40000;
        const auto changed_epoch = epoch_processor.process(epoch_event, epoch_event.time_us, {});
        check(!changed_epoch.value.available && std::string(changed_epoch.value.reason) == "epoch_changed", "a new source epoch stayed available");
        epoch_event.sequence = 5; epoch_event.time_us = 50000;
        check(!epoch_processor.process(epoch_event, epoch_event.time_us, {}).value.available, "epoch recovery published on the second sample");
        epoch_event.sequence = 6; epoch_event.time_us = 60000;
        const auto recovered_epoch = epoch_processor.process(epoch_event, epoch_event.time_us, {});
        check(recovered_epoch.value.available && std::abs(recovered_epoch.value.height_m - 0.14) <= 0.01 && recovered_epoch.value.control_authority == 0, "third sample of the new epoch did not recover");
        bool coverage_pass = true;
        for (const auto& row : rows) if (!(row.lower >= 0.90)) coverage_pass = false;
        constexpr uint64_t kHeldSeed = 0x6e1d0a11e001ULL;
        struct HeldScore { const char* name; double rmse; double p95; double availability; double lower; };
        HeldScore held[4]{};
        const auto finishHeld = [](std::vector<double> err, int covered, int available_n, int n) {
            double sum = 0; for (double e : err) sum += e * e;
            std::vector<double> abs_err; abs_err.reserve(err.size());
            for (double e : err) abs_err.push_back(std::abs(e));
            std::sort(abs_err.begin(), abs_err.end());
            const double p95 = abs_err[static_cast<size_t>(std::ceil(0.95 * abs_err.size())) - 1];
            return std::tuple<double, double, double, double>{std::sqrt(sum / n), p95, double(available_n) / n, wilsonLower95(covered, n)};
        };
        const auto heldHeight = [&](int regime, const char* name, double predicted, double ground, double roll, double noise_std, auto truth_at) -> HeldScore {
            constexpr int n = 200, steps = 200;
            std::vector<double> err; int covered = 0, available_n = 0;
            for (int trial = 0; trial < n; ++trial) {
                SplitMix rng(kHeldSeed + uint64_t(regime) * 0x100000001ULL + uint64_t(trial + 1) * 0x9e3779b97f4a7c15ULL);
                practical_local::BoundedHeightEstimator est; practical_local::Estimate out;
                for (int i = 0; i < steps; ++i) {
                    const double t = (i + 1) * 0.02;
                    const double truth = truth_at(t);
                    const double cosr = std::cos(roll);
                    practical_local::SonarSample s;
                    s.sequence = static_cast<uint64_t>(i + 1); s.fresh = true; s.age_us = 1000;
                    s.distance_m = mount.position_m[2] + (truth - ground) / cosr + rng.normal() * noise_std / cosr;
                    out = est.update(predicted, 50000000ULL + static_cast<uint64_t>(i + 1) * 20000, s, mount, ground, roll);
                }
                const double e = out.height_m - truth_at(steps * 0.02);
                err.push_back(e);
                if (out.available) ++available_n;
                if (out.available && std::abs(e) <= kInterval * std::sqrt(out.variance_m2)) ++covered;
            }
            const auto [rmse_v, p95, availability, lower] = finishHeld(std::move(err), covered, available_n, n);
            return {name, rmse_v, p95, availability, lower};
        };
        held[0] = heldHeight(0, "held_stationary_height", 0.20, 0, 0, 0.005, [](double) { return 0.22; });
        held[1] = heldHeight(1, "held_tilted_height", 0.16, 0.01, 0.1, 0.005, [](double) { return 0.18; });
        held[2] = heldHeight(2, "held_gait_height", 0.20, 0, 0, 0.005, [](double t) { return 0.20 + 0.008 * std::sin(6.283185307179586 * 1.2 * t); });
        const HeldScore independent = heldHeight(4, "independent_noise_height", 0.17, 0, 0, 0.007071067811865475, [](double) { return 0.19; });
        const bool independent_bound = independent.lower >= 0.90 && independent.rmse <= 0.01 && independent.p95 <= 0.02;
        {
            practical_local::FlowSample probe; probe.fresh = true; probe.age_us = 1000;
            double vx0 = 0, vy0 = 0, vx1 = 0, vy1 = 0, vx2 = 0, vy2 = 0;
            check(practical_local::nadirFlowVelocity(probe, flow_mount, height, vx0, vy0), "held-out flow map base rejected");
            probe.raw_x = 1; check(practical_local::nadirFlowVelocity(probe, flow_mount, height, vx1, vy1), "held-out flow map raw-x rejected");
            probe.raw_x = 0; probe.raw_y = 1; check(practical_local::nadirFlowVelocity(probe, flow_mount, height, vx2, vy2), "held-out flow map raw-y rejected");
            const double a = vx1 - vx0, b = vx2 - vx0, c = vy1 - vy0, d = vy2 - vy0, det = a * d - b * c;
            check(std::abs(det) > 1e-9, "held-out flow map is singular");
            constexpr int n = 200, steps = 200;
            std::vector<double> err; int covered = 0, available_n = 0;
            for (int trial = 0; trial < n; ++trial) {
                SplitMix rng(kHeldSeed + 3ULL * 0x100000001ULL + uint64_t(trial + 1) * 0x9e3779b97f4a7c15ULL);
                practical_local::BoundedVelocityEstimator est; practical_local::VelocityEstimate out;
                for (int i = 0; i < steps; ++i) {
                    const double mx = 0.06 + rng.normal() * 0.005, my = -0.04 + rng.normal() * 0.005;
                    const double tx = mx - vx0, ty = my - vy0;
                    practical_local::FlowSample s; s.fresh = true; s.age_us = 1000; s.sequence = static_cast<uint64_t>(i + 1);
                    s.raw_x = (d * tx - b * ty) / det; s.raw_y = (-c * tx + a * ty) / det;
                    out = est.update(60000000ULL + static_cast<uint64_t>(i + 1) * 20000, s, flow_mount, height);
                }
                err.push_back(std::hypot(out.vx - 0.06, out.vy + 0.04));
                if (out.available) ++available_n;
                if (out.available && err.back() <= kVectorInterval * std::sqrt(out.variance)) ++covered;
            }
            const auto [rmse_v, p95, availability, lower] = finishHeld(std::move(err), covered, available_n, n);
            held[3] = {"held_translation_velocity", rmse_v, p95, availability, lower};
        }
        bool held_pass = true;
        for (int i = 0; i < 3; ++i) if (!(held[i].rmse <= 0.01 && held[i].p95 <= 0.02 && held[i].availability >= 0.95 && held[i].lower >= 0.90)) held_pass = false;
        if (!(held[3].rmse <= 0.03 && held[3].p95 <= 0.06 && held[3].availability >= 0.95 && held[3].lower >= 0.90)) held_pass = false;
        std::cout << "{\"estimator\":\"practical_local_bounded_v2_replay\",\"software_only\":true,\"production_changed\":false,"
                  << "\"stationary_height_rmse_m\":" << rmse << ",\"tilted_height_rmse_m\":" << tilt_rmse
                  << ",\"translation_velocity_rmse_m_s\":" << velocity_rmse << ",\"rotation_velocity_rmse_m_s\":" << spin_rmse
                  << ",\"height_step_rmse_m\":" << step_rmse << ",\"gait_rmse_m\":" << gait_rmse
                  << ",\"gait_p95_m\":" << gait_p95 << ",\"gait_availability\":" << gait_availability
                  << ",\"velocity_reversal_rmse_m_s\":" << reversal_rmse
                  << ",\"queue_delay_us\":" << observed.value.queue_delay_us << ",\"compute_us\":" << observed.value.compute_us
                  << ",\"max_processing_us\":" << worker_stats.max_processing_us
                  << ",\"coverage_trials\":" << kTrials
                  << ",\"coverage_score_rule\":\"one_predeclared_time_per_trial\""
                  << ",\"coverage_bound\":\"wilson_one_sided_95\""
                  << ",\"height_interval_scale\":" << kInterval
                  << ",\"velocity_region_scale\":" << kVectorInterval
                  << ",\"long_run_updates\":100000,\"long_run_us\":" << long_us
                  << ",\"paced_observations\":" << paced_ok << ",\"paced_lost\":" << paced_stats.lost;
        for (const auto& row : rows) {
            std::cout << ",\"" << row.name << "_covered\":" << row.covered
                      << ",\"" << row.name << "_unavailable\":" << row.unavailable
                      << ",\"" << row.name << "_lower\":" << row.lower;
        }
        std::cout << ",\"independent_noise_std_m\":0.007071067811865475"
                  << ",\"independent_noise_height_rmse\":" << independent.rmse
                  << ",\"independent_noise_height_p95\":" << independent.p95
                  << ",\"independent_noise_height_availability\":" << independent.availability
                  << ",\"independent_noise_height_lower\":" << independent.lower
                  << ",\"independent_noise_bound_met\":" << (independent_bound ? "true" : "false");
        for (const auto& row : held) {
            std::cout << ",\"" << row.name << "_rmse\":" << row.rmse
                      << ",\"" << row.name << "_p95\":" << row.p95
                      << ",\"" << row.name << "_availability\":" << row.availability
                      << ",\"" << row.name << "_lower\":" << row.lower;
        }
        // These inputs are now exposed regression data, not a fresh held-out admission.
        // A passing test of mechanics is distinct from a candidate's qualification.
        std::cout << ",\"evaluation_role\":\"exposed_regression_not_new_admission\""
                  << ",\"test_contracts_passed\":" << ((coverage_pass && held_pass) ? "true" : "false")
                  << ",\"all_reported_scenario_gates_passed\":" << ((coverage_pass && held_pass && independent_bound) ? "true" : "false")
                  << ",\"software_admission_passed\":false,\"control_authority\":false,\"pass\":false"
                  << ",\"checks\":" << checks << "}\n";
        check(coverage_pass, "a regime missed the 0.90 one-sided coverage lower bound");
        check(held_pass, "held-out set missed a frozen accuracy or coverage target");
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

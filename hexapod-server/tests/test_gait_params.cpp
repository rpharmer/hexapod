#include "control_config.hpp"
#include "gait_scheduler.hpp"
#include "gait_params.hpp"
#include "types.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool nearlyEq(double a, double b, double eps = 1e-6) {
    return std::abs(a - b) <= eps;
}

bool testWalkEntryBeginsInStance() {
    control_config::GaitConfig cfg{};
    GaitScheduler scheduler(cfg);
    RobotState estimated{};
    SafetyState safety{};
    safety.inhibit_motion = false;
    BodyTwist stopped{};

    MotionIntent stand{};
    stand.requested_mode = RobotMode::STAND;
    stand.timestamp_us = TimePointUs{1'000'000};
    (void)scheduler.update(estimated, stand, safety, stopped);

    MotionIntent walk = stand;
    walk.requested_mode = RobotMode::WALK;
    walk.timestamp_us = TimePointUs{1'004'000};
    BodyTwist forward{};
    forward.linear_mps.x = 0.04;
    const GaitState entry = scheduler.update(estimated, walk, safety, forward);

    if (!(entry.duty_factor > 0.9) || !(entry.step_length_m < 1e-9)) {
        std::cerr << "FAIL: walk entry should begin from an all-stance, zero-stride gait\n";
        return false;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!entry.in_stance[static_cast<std::size_t>(leg)]) {
            std::cerr << "FAIL: walk entry should not put a tripod directly into swing\n";
            return false;
        }
    }

    GaitState settled{};
    for (int i = 1; i <= 50; ++i) {
        walk.timestamp_us = TimePointUs{static_cast<uint64_t>(1'004'000 + i * 4'000)};
        settled = scheduler.update(estimated, walk, safety, forward);
    }
    const bool has_swing_leg = std::any_of(
        settled.in_stance.begin(), settled.in_stance.end(), [](const bool stance) { return !stance; });
    if (!has_swing_leg || !(settled.step_length_m > 0.01) || !(settled.duty_factor < 0.55)) {
        std::cerr << "FAIL: walk-entry blend should reach the commanded walking gait by 0.20 s\n";
        return false;
    }
    return true;
}

bool testWalkEntryCoversBothTripodGroups() {
    control_config::GaitConfig cfg{};
    GaitScheduler scheduler(cfg);
    RobotState estimated{};
    SafetyState safety{};
    safety.inhibit_motion = false;
    BodyTwist stopped{};

    MotionIntent stand{};
    stand.requested_mode = RobotMode::STAND;
    stand.timestamp_us = TimePointUs{1'000'000};
    (void)scheduler.update(estimated, stand, safety, stopped);

    MotionIntent walk = stand;
    walk.requested_mode = RobotMode::WALK;
    BodyTwist forward{};
    forward.linear_mps.x = 0.12;

    bool saw_group_a_swing = false;
    bool saw_group_b_swing = false;
    GaitState gait{};
    for (int frame = 0; frame < 72; ++frame) {
        walk.timestamp_us = TimePointUs{static_cast<uint64_t>(1'005'000 + frame * 5'000)};
        gait = scheduler.update(estimated, walk, safety, forward);
        if (frame == 0) {
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (!gait.in_stance[static_cast<std::size_t>(leg)]) {
                    std::cerr << "FAIL: first-stride coverage must keep the first walking frame all-stance\n";
                    return false;
                }
            }
        }
        constexpr std::array<int, 3> kGroupA{0, 3, 4};
        constexpr std::array<int, 3> kGroupB{1, 2, 5};
        for (const int leg : kGroupA) {
            if (!gait.in_stance[static_cast<std::size_t>(leg)]) {
                saw_group_a_swing = true;
            }
        }
        for (const int leg : kGroupB) {
            if (!gait.in_stance[static_cast<std::size_t>(leg)]) {
                saw_group_b_swing = true;
            }
        }
    }
    if (!saw_group_a_swing || !saw_group_b_swing) {
        std::cerr << "FAIL: a 0.36 s STAND→WALK burst should swing both tripod groups\n";
        return false;
    }
    if (gait.stride_phase_rate_hz.value > 1.6) {
        std::cerr << "FAIL: first-stride coverage should keep adaptive cadence, not a 2 Hz floor\n";
        return false;
    }
    return true;
}

bool testYawWalkEntryKeepsZeroPhaseSeed() {
    control_config::GaitConfig cfg{};
    GaitScheduler scheduler(cfg);
    RobotState estimated{};
    SafetyState safety{};
    safety.inhibit_motion = false;
    BodyTwist stopped{};

    MotionIntent stand{};
    stand.requested_mode = RobotMode::STAND;
    stand.timestamp_us = TimePointUs{1'000'000};
    (void)scheduler.update(estimated, stand, safety, stopped);

    MotionIntent walk = stand;
    walk.requested_mode = RobotMode::WALK;
    walk.timestamp_us = TimePointUs{1'005'000};
    walk.cmd_yaw_radps = AngularRateRadPerSec{0.45};
    BodyTwist turn{};
    turn.angular_radps.z = 0.45;
    const GaitState entry = scheduler.update(estimated, walk, safety, turn);
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!entry.in_stance[static_cast<std::size_t>(leg)]) {
            std::cerr << "FAIL: yaw walk-entry should begin all-stance\n";
            return false;
        }
        if (entry.phase[static_cast<std::size_t>(leg)] > 0.12) {
            std::cerr << "FAIL: yaw-dominant walk-entry should not seed stride phase\n";
            return false;
        }
    }
    return true;
}

bool testTripodPhaseGroupsSpanBothSides() {
    const GaitPresetTemplate tripod = gaitPresetTemplate(GaitType::TRIPOD);
    constexpr std::array<double, kNumLegs> kExpectedOffsets = {0.0, 0.5, 0.5, 0.0, 0.0, 0.5};
    if (tripod.phase_offset != kExpectedOffsets) {
        std::cerr << "FAIL: tripod phase groups must be {rear-left, middle-right, front-left} "
                     "and {rear-right, middle-left, front-right}\n";
        return false;
    }
    return true;
}

bool testTripodTouchdownResumesFromStance() {
    GaitScheduler scheduler;
    RobotState estimated{};
    SafetyState safety{};
    safety.inhibit_motion = false;
    MotionIntent walk{};
    walk.requested_mode = RobotMode::WALK;
    walk.gait = GaitType::TRIPOD;
    BodyTwist forward{};
    forward.linear_mps.x = 0.06;

    GaitState scheduled{};
    constexpr int landed_leg = 2;
    constexpr int opposite_leg = 0;
    for (std::uint64_t frame = 0; frame < 400; ++frame) {
        walk.timestamp_us = TimePointUs{1'000'000 + frame * 5'000};
        scheduled = scheduler.update(estimated, walk, safety, forward);
        if (frame >= 100 && !scheduled.in_stance[landed_leg] && scheduled.in_stance[opposite_leg]) break;
    }
    auto stale = scheduled;
    stale.timestamp_us = TimePointUs{};
    if (scheduler.adoptTripodTouchdown(stale, landed_leg) ||
        scheduler.adoptTripodTouchdown(scheduled, opposite_leg) ||
        !scheduler.adoptTripodTouchdown(scheduled, landed_leg)) {
        std::cerr << "FAIL: only the current scheduled tripod swing can adopt touchdown\n";
        return false;
    }

    walk.timestamp_us = TimePointUs{walk.timestamp_us.value + 5'000};
    const auto resumed = scheduler.update(estimated, walk, safety, forward);
    constexpr std::array<int, 3> kLanded{1, 2, 5};
    constexpr std::array<int, 3> kOpposite{0, 3, 4};
    const bool stance_starts = std::all_of(kLanded.begin(), kLanded.end(), [&](int leg) {
        return resumed.in_stance[leg] && resumed.phase[leg] < 0.02;
    });
    const bool opposite_at_half_cycle = std::all_of(kOpposite.begin(), kOpposite.end(), [&](int leg) {
        return nearlyEq(resumed.phase[leg], resumed.phase[landed_leg] + 0.5);
    });
    if (!stance_starts || !opposite_at_half_cycle) {
        std::cerr << "FAIL: the tripod schedule must resume at the measured group's stance start\n";
        return false;
    }
    return true;
}

bool testNativeWaveReturnDoesNotLaunchOnBackwardWrap() {
    control_config::GaitConfig config{};
    control_config::GaitConfig reference_config = config;
    reference_config.transition_blend_s *= 1.45;
    RobotState native{};
    native.probabilistic_control.native_simulation_bundle = true;
    RobotState regular{};
    SafetyState safety{};
    safety.inhibit_motion = false;
    MotionIntent intent{};
    intent.requested_mode = RobotMode::WALK;
    intent.cmd_vx_mps = decltype(intent.cmd_vx_mps){0.04};
    BodyTwist command{};
    command.linear_mps.x = 0.04;
    // Vary the return point along a settled WAVE cycle. The reference
    // uses the same blend duration without the native handback policy.
    bool saw_backward_wrap = false;
    bool saw_next_departure = false;
    for (unsigned return_tick = 80; return_tick < 260; return_tick += 5) {
        GaitScheduler scheduler(config), reference(reference_config);
        GaitState previous{};
        std::array<bool, kNumLegs> held{};
        std::array<bool, kNumLegs> waiting_for_next_departure{};
        for (unsigned tick = 0; tick < return_tick + 550; ++tick) {
            intent.gait = tick < return_tick ? GaitType::WAVE : GaitType::TRIPOD;
            intent.timestamp_us = TimePointUs{1'000'000 + tick * 5'000};
            const auto raw = reference.update(regular, intent, safety, command);
            const auto preview = scheduler.preview(native, intent, safety, command);
            const auto gait = scheduler.update(native, intent, safety, command);
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (tick >= return_tick && previous.in_stance[leg] && !raw.in_stance[leg] &&
                    raw.phase[leg] - previous.phase[leg] > 0.5) {
                    held[leg] = true;
                    waiting_for_next_departure[leg] = true;
                    saw_backward_wrap = true;
                }
                if (held[leg] && raw.in_stance[leg]) held[leg] = false;
                if (held[leg] && !gait.in_stance[leg]) {
                    std::cerr << "FAIL: backward phase wrap must retain stance during handback\n";
                    return false;
                }
                if (waiting_for_next_departure[leg] && !held[leg] && previous.in_stance[leg] &&
                    !gait.in_stance[leg] && raw.phase[leg] >= raw.duty_factor) {
                    saw_next_departure = true;
                    waiting_for_next_departure[leg] = false;
                }
                if (preview.phase[leg] != gait.phase[leg] || preview.in_stance[leg] != gait.in_stance[leg]) {
                    std::cerr << "FAIL: preview must agree with update at the native handback\n";
                    return false;
                }
            }
            previous = raw;
        }
    }
    if (!saw_backward_wrap || !saw_next_departure) {
        std::cerr << "FAIL: native handback test must exercise a backward wrap and subsequent departures\n";
        return false;
    }
    return true;
}

bool testGovernedCadenceUpdatesDurations() {
    control_config::GaitConfig cfg{};
    cfg.transition_blend_s = 0.01;
    GaitScheduler scheduler(cfg);
    RobotState estimated{};
    SafetyState safety{};
    safety.inhibit_motion = false;

    MotionIntent walk{};
    walk.requested_mode = RobotMode::WALK;
    walk.gait = GaitType::TRIPOD;
    walk.timestamp_us = TimePointUs{1'000'000};
    BodyTwist forward{};
    forward.linear_mps.x = 0.06;
    CommandGovernorState governor{};
    governor.cadence_scale = 0.6;

    (void)scheduler.update(estimated, walk, safety, forward, governor);
    walk.timestamp_us = TimePointUs{1'020'000};
    const GaitState gait = scheduler.update(estimated, walk, safety, forward, governor);
    if (!nearlyEq(gait.stance_duration_s,
                  gait.duty_factor / gait.stride_phase_rate_hz.value) ||
        !nearlyEq(gait.swing_duration_s,
                  (1.0 - gait.duty_factor) / gait.stride_phase_rate_hz.value)) {
        std::cerr << "FAIL: governor-scaled cadence should update exported stance/swing durations\n";
        return false;
    }
    return true;
}

// §3 substitute for an independent plant cadence sweep: force cadence_scale at a
// fixed requested body speed. This is not a live plant envelope admit — production
// has no independent Hz knob, and live governor severity also scales command.
bool testIndependentCadenceScaleAtFixedSpeed() {
    constexpr double kFixedSpeedMps = 0.20;
    constexpr double kScales[] = {1.0, 0.85, 0.60};
    double previous_hz = -1.0;
    std::cout << "independent_cadence_host_sweep fixed_requested_speed_mps=" << kFixedSpeedMps;
    for (const double scale : kScales) {
        control_config::GaitConfig cfg{};
        cfg.transition_blend_s = 0.01;
        GaitScheduler scheduler(cfg);
        RobotState estimated{};
        SafetyState safety{};
        safety.inhibit_motion = false;

        MotionIntent walk{};
        walk.requested_mode = RobotMode::WALK;
        walk.gait = GaitType::TRIPOD;
        walk.timestamp_us = TimePointUs{1'000'000};
        BodyTwist forward{};
        forward.linear_mps.x = kFixedSpeedMps;
        CommandGovernorState governor{};
        governor.cadence_scale = scale;
        governor.command_scale = 1.0;

        (void)scheduler.update(estimated, walk, safety, forward, governor);
        walk.timestamp_us = TimePointUs{1'020'000};
        const GaitState gait = scheduler.update(estimated, walk, safety, forward, governor);
        const double hz = gait.stride_phase_rate_hz.value;
        if (!(hz > 0.0) || !std::isfinite(hz)) {
            std::cerr << "FAIL: cadence_scale=" << scale << " produced non-positive Hz\n";
            return false;
        }
        if (previous_hz > 0.0 && !(hz < previous_hz - 1e-9)) {
            std::cerr << "FAIL: cadence_scale decrease should reduce stride Hz "
                      << "(prev=" << previous_hz << " now=" << hz << ")\n";
            return false;
        }
        if (!nearlyEq(gait.stance_duration_s, gait.duty_factor / hz) ||
            !nearlyEq(gait.swing_duration_s, (1.0 - gait.duty_factor) / hz)) {
            std::cerr << "FAIL: durations must track forced cadence_scale\n";
            return false;
        }
        std::cout << " scale=" << scale << " stride_phase_rate_hz=" << hz
                  << " requested_vx_mps=" << forward.linear_mps.x;
        previous_hz = hz;
    }
    std::cout << '\n';
    return true;
}

bool testNativeOpeningSwing() {
    GaitScheduler scheduler;
    RobotState estimated{};
    estimated.probabilistic_control.native_simulation_bundle = true;
    SafetyState safety{};
    safety.inhibit_motion = false;
    MotionIntent intent{};
    BodyTwist command{};
    command.linear_mps.x = 0.06;
    intent.cmd_vx_mps = decltype(intent.cmd_vx_mps){0.06};

    constexpr std::array<int, 3> first{1, 2, 5};
    constexpr std::array<int, 3> second{0, 3, 4};
    for (std::uint64_t start_us : {1'000'000ULL, 1'800'000ULL}) {
        intent.requested_mode = RobotMode::STAND;
        intent.timestamp_us = TimePointUs{start_us - 5'000};
        (void)scheduler.update(estimated, intent, safety, {});

        intent.requested_mode = RobotMode::WALK;
        intent.timestamp_us = TimePointUs{start_us};
        const auto planted = scheduler.update(estimated, intent, safety, command);
        if (!std::all_of(planted.in_stance.begin(), planted.in_stance.end(), [](bool stance) { return stance; })) {
            std::cerr << "FAIL: first native WALK command must keep six-foot stance\n";
            return false;
        }

        bool first_seen = false;
        bool second_seen = false;
        for (std::uint64_t elapsed_us = 5'000; elapsed_us < 360'000; elapsed_us += 5'000) {
            intent.timestamp_us = TimePointUs{start_us + elapsed_us};
            const auto predicted = scheduler.preview(estimated, intent, safety, command);
            const auto issued = scheduler.update(estimated, intent, safety, command);
            if (predicted.phase != issued.phase) {
                std::cerr << "FAIL: preview must leave the opening swing clock untouched\n";
                return false;
            }
            if (elapsed_us == 5'000 && !nearlyEq(issued.swing_duration_s, 0.300)) {
                std::cerr << "FAIL: the native opening swing should use the tested 300 ms timing\n";
                return false;
            }
            first_seen = first_seen || std::all_of(first.begin(), first.end(),
                [&](int leg) { return !issued.in_stance[leg]; });
            second_seen = second_seen || std::all_of(second.begin(), second.end(),
                [&](int leg) { return !issued.in_stance[leg]; });
        }
        if (!first_seen || !second_seen) {
            std::cerr << "FAIL: both tripods must be scheduled during each 360 ms burst\n";
            return false;
        }
    }
    return true;
}

bool testMeasuredLiftClockScale() {
    using gait_scheduler_detail::measuredLiftClockScale;
    const bool off = nearlyEq(measuredLiftClockScale(false, true, 0.1, 0.005, 0.0), 1.0);
    const bool not_wave = nearlyEq(measuredLiftClockScale(true, false, 0.1, 0.005, 0.0), 1.0);
    const bool late = nearlyEq(measuredLiftClockScale(true, true, 0.40, 0.005, 0.0), 1.0);
    const bool clear = nearlyEq(measuredLiftClockScale(true, true, 0.1, 0.010, 0.0), 1.0);
    const bool expired = nearlyEq(measuredLiftClockScale(true, true, 0.1, 0.005, 0.150), 1.0);
    const bool slow = nearlyEq(measuredLiftClockScale(true, true, 0.1, 0.005, 0.0), 0.5);
    if (!off || !not_wave || !late || !clear || !expired || !slow) {
        std::cerr << "FAIL: measured lift clock scale\n";
        return false;
    }
    return true;
}

} // namespace

int main() {
    if ((nativeGaitHandoffScreenEnabled() && !testNativeOpeningSwing()) ||
        !testMeasuredLiftClockScale() ||
        !testWalkEntryBeginsInStance() ||
        !testWalkEntryCoversBothTripodGroups() ||
        !testYawWalkEntryKeepsZeroPhaseSeed() ||
        !testTripodPhaseGroupsSpanBothSides() ||
        !testTripodTouchdownResumesFromStance() ||
        !testGovernedCadenceUpdatesDurations() ||
        !testIndependentCadenceScaleAtFixedSpeed()) {
        return EXIT_FAILURE;
    }

    control_config::GaitConfig gait{};
    constexpr double kMinSwingHeightM = 0.014;
    constexpr double kTripodSwingFloorM = 0.021;
    constexpr double kRippleSwingFloorM = 0.019;
    constexpr double kWaveSwingFloorM = 0.018;

    const UnifiedGaitDescription crawl_ref =
        buildTargetUnifiedGait(GaitType::CRAWL, 0.0, 0.0, 0.0, gait, 0.0, 0.0);
    const UnifiedGaitDescription wave_ref =
        buildTargetUnifiedGait(GaitType::WAVE, 0.6, 0.0, 0.0, gait, 0.0, 0.0);
    const UnifiedGaitDescription tripod_low =
        buildAdaptiveTripodCrawlGait(0.06, 0.0, 0.0, 0.0, 0.0, gait);

    const UnifiedGaitDescription adaptive_low =
        buildAdaptiveWaveCrawlGait(0.0, 0.0, 0.0, 0.0, 0.0, gait);
    const UnifiedGaitDescription adaptive_high =
        buildAdaptiveWaveCrawlGait(0.6, 0.0, 0.0, 0.0, 0.0, gait);
    const UnifiedGaitDescription turn_like =
        buildAdaptiveTripodCrawlGait(0.0, 0.0, 0.45, 0.0, 0.0, gait);

    if (!nearlyEq(adaptive_low.duty_factor, wave_ref.duty_factor)) {
        std::cerr << "FAIL: low-speed adaptive WAVE should match WAVE duty\n";
        return EXIT_FAILURE;
    }
    if (!nearlyEq(adaptive_high.duty_factor, wave_ref.duty_factor)) {
        std::cerr << "FAIL: high-speed adaptive WAVE should match WAVE-only duty\n";
        return EXIT_FAILURE;
    }
    if (!(adaptive_high.step_length_m > adaptive_low.step_length_m)) {
        std::cerr << "FAIL: higher-speed adaptive WAVE should increase step length\n";
        return EXIT_FAILURE;
    }
    if (!(adaptive_high.swing_height_m >= adaptive_low.swing_height_m)) {
        std::cerr << "FAIL: higher-speed adaptive WAVE should not reduce swing clearance\n";
        return EXIT_FAILURE;
    }
    if (!(adaptive_low.swing_height_m >= kMinSwingHeightM - 1e-9)) {
        std::cerr << "FAIL: low-speed adaptive WAVE should preserve swing clearance floor\n";
        return EXIT_FAILURE;
    }
    if (!(tripod_low.swing_height_m >= kTripodSwingFloorM - 1e-9)) {
        std::cerr << "FAIL: low-speed adaptive TRIPOD should preserve swing clearance floor\n";
        return EXIT_FAILURE;
    }
    if (!(crawl_ref.swing_height_m >= 0.015 - 1e-9)) {
        std::cerr << "FAIL: crawl nominal swing height should keep a modest clearance floor\n";
        return EXIT_FAILURE;
    }
    if (!(turn_like.swing_height_m >= 0.018 - 1e-9)) {
        std::cerr << "FAIL: yaw-heavy low-speed gait should lift higher to avoid turn drag\n";
        return EXIT_FAILURE;
    }
    if (!(turn_like.swing_height_m > adaptive_low.swing_height_m)) {
        std::cerr << "FAIL: yaw-heavy low-speed gait should gain more lift than still low-speed motion\n";
        return EXIT_FAILURE;
    }

    // Lateral (crabbing) walk should get more swing clearance than straight forward walking at
    // the same total planar speed. vy=0.06 m/s → lat_frac=1.0 → full oblique boost applies;
    // vx=0.06 m/s → lat_frac=0 → only the base half-boost applies.
    const UnifiedGaitDescription lateral_like =
        buildAdaptiveTripodCrawlGait(0.0, 0.06, 0.0, 0.0, 0.0, gait);
    const UnifiedGaitDescription fwd_same_speed =
        buildAdaptiveTripodCrawlGait(0.06, 0.0, 0.0, 0.0, 0.0, gait);
    if (!(lateral_like.swing_height_m > fwd_same_speed.swing_height_m)) {
        std::cerr << "FAIL: lateral low-speed gait should have higher swing floor than straight forward at same speed\n";
        return EXIT_FAILURE;
    }
    if (!(wave_ref.swing_height_m >= kWaveSwingFloorM - 1e-9)) {
        std::cerr << "FAIL: fast WAVE should retain its swing floor\n";
        return EXIT_FAILURE;
    }
    if (!(buildAdaptiveRippleCrawlGait(0.0, 0.0, 0.0, 0.0, 0.0, gait).swing_height_m >=
          kRippleSwingFloorM - 1e-9)) {
        std::cerr << "FAIL: low-speed adaptive RIPPLE should preserve swing clearance floor\n";
        return EXIT_FAILURE;
    }

    // Scenario 05 slow-phase swing heights: assert every phase's floor sits above the physics
    // foot sphere radius (0.018 m) so the sphere bottom always clears the ground at peak swing.
    // Computed against nominal_planar_speed_mps = 0.32 m/s (default GaitConfig).
    constexpr double kPhysicsFootRadiusM = 0.018;  // kHexapodFootRadiusM in physics_sim_protocol.hpp

    struct Scenario05Case {
        GaitType gait;
        double vx_mps;
        double yaw_rate_radps;
        const char* label;
    };
    const Scenario05Case scenario05_phases[] = {
        {GaitType::TRIPOD, 0.06, 0.0, "scenario05_tripod_0.06mps"},
        {GaitType::RIPPLE, 0.07, 0.0, "scenario05_ripple_0.07mps"},
        {GaitType::WAVE,   0.05, 0.0, "scenario05_wave_0.05mps"},
        {GaitType::TRIPOD, 0.05, 0.0, "scenario05_tripod_0.05mps"},
        {GaitType::RIPPLE, 0.04, 0.0, "scenario05_ripple_0.04mps"},
    };
    for (const auto& c : scenario05_phases) {
        const UnifiedGaitDescription desc =
            buildTargetUnifiedGait(c.gait, c.vx_mps, 0.0, c.yaw_rate_radps, gait, 0.0, 0.0);
        std::cout << c.label << " swing_height_m=" << desc.swing_height_m << '\n';
        if (!(desc.swing_height_m >= kPhysicsFootRadiusM - 1e-9)) {
            std::cerr << "FAIL: " << c.label << " swing_height_m=" << desc.swing_height_m
                      << " must be >= physics foot radius " << kPhysicsFootRadiusM << '\n';
            return EXIT_FAILURE;
        }
    }

    struct Scenario05HeadingCase {
        GaitType gait;
        double speed_mps;
        double heading_rad;
        bool expect_more_than_forward;
        const char* label;
    };
    const Scenario05HeadingCase scenario05_heading_cases[] = {
        {GaitType::RIPPLE, 0.07, 1.57, true, "scenario05_ripple_lateral_heading"},
        {GaitType::WAVE, 0.05, 3.14, false, "scenario05_wave_backward_heading"},
        {GaitType::TRIPOD, 0.05, -1.57, true, "scenario05_tripod_lateral_heading"},
    };
    for (const auto& c : scenario05_heading_cases) {
        const double vx = c.speed_mps * std::cos(c.heading_rad);
        const double vy = c.speed_mps * std::sin(c.heading_rad);
        const UnifiedGaitDescription desc =
            buildTargetUnifiedGait(c.gait, vx, vy, 0.0, gait, 0.0, 0.0);
        const UnifiedGaitDescription forward_ref =
            buildTargetUnifiedGait(c.gait, c.speed_mps, 0.0, 0.0, gait, 0.0, 0.0);
        std::cout << c.label << " vx_mps=" << vx
                  << " vy_mps=" << vy
                  << " swing_height_m=" << desc.swing_height_m
                  << " forward_ref_m=" << forward_ref.swing_height_m << '\n';
        if (!(desc.swing_height_m >= kPhysicsFootRadiusM - 1e-9)) {
            std::cerr << "FAIL: " << c.label << " swing_height_m=" << desc.swing_height_m
                      << " must remain above the physics foot radius " << kPhysicsFootRadiusM << '\n';
            return EXIT_FAILURE;
        }
        if (c.expect_more_than_forward) {
            if (!(desc.swing_height_m > forward_ref.swing_height_m)) {
                std::cerr << "FAIL: " << c.label
                          << " should gain extra oblique/lateral clearance over forward motion at the same speed\n";
                return EXIT_FAILURE;
            }
        } else if (!(desc.swing_height_m + 1e-6 >= forward_ref.swing_height_m)) {
            std::cerr << "FAIL: " << c.label
                      << " should not lose swing clearance relative to same-speed forward motion\n";
            return EXIT_FAILURE;
        }
    }

    if (nativeGaitHandoffScreenEnabled() && !testNativeWaveReturnDoesNotLaunchOnBackwardWrap()) {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

#include "rate_feasible_swing.hpp"

#include "hexapod_dynamics_constants.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "support_exchange_preview.hpp"
#include "wave_step_executor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace {

constexpr double kEarliestLiftFraction = 0.35;
constexpr double kLatestLiftFraction = 0.55;
constexpr double kSmoothstepPeakSlope = 1.5;
constexpr double kTrapezoidRampFraction = 0.18;
constexpr double kTrapezoidMinLiftS = 0.040;
constexpr double kTrapezoidMinDescentS = 0.045;

struct SwingTiming {
    double lift_s{};
    double descent_s{};
    double earliest_lift_fraction{};

    double minimumSlot(double dt_s) const {
        const double arrival_overhead = descent_s + dt_s;
        return std::max({3.0 * dt_s, lift_s / kLatestLiftFraction,
            arrival_overhead / (1.0 - earliest_lift_fraction), lift_s + arrival_overhead});
    }
};

std::optional<SwingTiming> swingTiming(
    const LegState& issued, const LegState& lift, const LegState& landing,
    const LegGeometry& leg, double dt_s, double rate_scale, SwingJointProfile profile) {
    if (!std::isfinite(dt_s) || dt_s <= 0.0) {
        return std::nullopt;
    }
    const auto up = swingJointTravelTime(issued, lift, leg, rate_scale);
    const auto down = swingJointTravelTime(lift, landing, leg, rate_scale);
    if (!up || !down) {
        return std::nullopt;
    }
    if (profile == SwingJointProfile::TrapezoidalVelocity) {
        constexpr double peak_slope = 1.0 / (1.0 - kTrapezoidRampFraction);
        return SwingTiming{std::max(kTrapezoidMinLiftS, peak_slope * *up),
            std::max({dt_s, kTrapezoidMinDescentS, peak_slope * *down}), 0.0};
    }
    return SwingTiming{kSmoothstepPeakSlope * *up,
        std::max(dt_s, kSmoothstepPeakSlope * *down), kEarliestLiftFraction};
}

double along(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

double profilePosition(double fraction, SwingJointProfile profile) {
    const double u = std::clamp(fraction, 0.0, 1.0);
    if (profile == SwingJointProfile::Smoothstep) {
        return u * u * (3.0 - 2.0 * u);
    }
    constexpr double ramp = kTrapezoidRampFraction;
    constexpr double scale = 1.0 - ramp;
    if (u < ramp) {
        return 0.5 * u * u / (ramp * scale);
    }
    if (u > scale) {
        const double remaining = 1.0 - u;
        return 1.0 - 0.5 * remaining * remaining / (ramp * scale);
    }
    return (u - 0.5 * ramp) / scale;
}

LegState sampleSegment(const LegState& from, const LegState& to, double fraction, SwingJointProfile profile) {
    const double progress = profilePosition(fraction, profile);
    LegState result{};
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        result.joint_state[joint].pos_rad = AngleRad{
            std::lerp(from.joint_state[joint].pos_rad.value, to.joint_state[joint].pos_rad.value, progress)};
    }
    return result;
}

void advanceFreeSwingJoints(LegState& measured, const LegState& command, double dt_s) {
    constexpr int kSubsteps = 3;
    constexpr double omega = hexapod_dynamics::kServoOmegaN;
    const double dt = dt_s / kSubsteps;
    for (int substep = 0; substep < kSubsteps; ++substep) {
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            auto& state = measured.joint_state[joint];
            const double error = command.joint_state[joint].pos_rad.value - state.pos_rad.value;
            state.vel_radps.value += dt * (omega * omega * error - 2.0 * omega * state.vel_radps.value);
            state.pos_rad.value += dt * state.vel_radps.value;
        }
    }
}

struct SwingPrediction {
    double peak_clearance_m{};
    double landing_error_m{};
    Vec3 landing_body{};
    bool consistent{true};
};

SwingPrediction predictSwing(const RateFeasibleSwing& plan, const RateFeasibleSwingRequest& request,
                             const LegGeometry& leg) {
    // Free-joint screen. Joint interactions and contact forces are assessed in
    // the simulator, which retains the complete actuator and safety models.
    LegState measured = request.measured;
    LegFK fk;
    SwingPrediction prediction{};
    const int ticks = static_cast<int>(std::ceil(plan.duration_s / request.dt_s));
    for (int tick = 1; tick <= ticks; ++tick) {
        const double elapsed_s = tick * request.dt_s;
        const LegState command = plan.sample(elapsed_s);
        const auto decoded = LegIK::solveReachableFoot(fk.footInBodyFrame(command, leg), leg);
        if (!decoded) {
            prediction.consistent = false;
            return prediction;
        }
        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
            if (std::abs(decoded->joint_state[joint].pos_rad.value -
                         command.joint_state[joint].pos_rad.value) > 1e-8) {
                prediction.consistent = false;
                return prediction;
            }
        }
        advanceFreeSwingJoints(measured, command, request.dt_s);
        if (elapsed_s >= 0.25 * plan.duration_s && elapsed_s <= 0.75 * plan.duration_s) {
            const Vec3 toe = fk.footInBodyFrame(measured, leg).pos_body_m;
            prediction.peak_clearance_m = std::max(prediction.peak_clearance_m,
                along(request.world_up_body, toe) - request.ground_projection_m);
        }
    }
    const Vec3 landing = fk.footInBodyFrame(plan.landing, leg).pos_body_m;
    prediction.landing_body = fk.footInBodyFrame(measured, leg).pos_body_m;
    prediction.landing_error_m = vecNorm(landing - prediction.landing_body);
    return prediction;
}

} // namespace

Vec3 WaveWorldDeparture::point(double elapsed_s, double lift_s, double departure_s,
                               double arrival_s, bool horizontal_authorized, SwingJointProfile profile) const {
    if (elapsed_s <= 0.0) return start_world;
    if (elapsed_s <= lift_s) {
        const double u = profilePosition(elapsed_s / lift_s, SwingJointProfile::Smoothstep);
        return start_world + (apex_world - start_world) * u;
    }
    const double u = profilePosition((elapsed_s - departure_s) / (arrival_s - departure_s), profile);
    const Vec3 finish = horizontal_authorized ? landing_world
        : Vec3{apex_world.x, apex_world.y, landing_world.z};
    return apex_world + (finish - apex_world) * u;
}

NativeSwingFeasibility nativeSwingFeasibilityMode() {
    static const auto mode = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_SWING_FEASIBILITY");
        if (value && (value[0] == '1' || value[0] == '2') && value[1] == '\0') {
            return value[0] == '2' ? NativeSwingFeasibility::Execute : NativeSwingFeasibility::Audit;
        }
        return NativeSwingFeasibility::Off;
    }();
    return mode;
}

LegState RateFeasibleSwing::sample(double elapsed_s) const {
    if (elapsed_s <= 0.0 && lift_s == 0.0) return start;
    if (elapsed_s >= arrival_s) {
        return landing;
    }
    if (elapsed_s <= lift_s) {
        return sampleSegment(start, lift, elapsed_s / lift_s, profile);
    }
    const double descent_s = profile == SwingJointProfile::Smoothstep ? lift_s : descent_start_s;
    return sampleSegment(lift, landing, (elapsed_s - descent_s) / (arrival_s - descent_s), profile);
}

std::optional<double> swingJointTravelTime(
    const LegState& from, const LegState& to, const LegGeometry& leg, double rate_scale) {
    if (!(rate_scale > 0.0 && rate_scale <= 1.0)) {
        return std::nullopt;
    }
    double duration = 0.0;
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        const double delta = to.joint_state[joint].pos_rad.value - from.joint_state[joint].pos_rad.value;
        const auto& limits = leg.servoDynamics[joint];
        const double rate = (delta < 0.0 ? limits.negative_direction.vmax_radps
                                        : limits.positive_direction.vmax_radps) * rate_scale;
        if (!std::isfinite(delta) || !std::isfinite(rate) || rate <= 0.0) {
            return std::nullopt;
        }
        duration = std::max(duration, std::abs(delta) / rate);
    }
    return duration;
}

std::optional<double> minimumSwingSlot(
    const LegState& issued, const LegState& lift, const LegState& landing,
    const LegGeometry& leg, double dt_s, double rate_scale, SwingJointProfile profile) {
    const auto timing = swingTiming(issued, lift, landing, leg, dt_s, rate_scale, profile);
    if (!timing) {
        return std::nullopt;
    }
    const double duration = timing->minimumSlot(dt_s);
    return std::isfinite(duration) ? std::optional{duration} : std::nullopt;
}

std::optional<RateFeasibleSwing> fitRateFeasibleSwing(
    const LegState& issued, const LegState& lift, const LegState& landing,
    const LegGeometry& leg, double available_s, double dt_s, double rate_scale,
    SwingJointProfile profile, bool settle_before_end) {
    if (!std::isfinite(available_s) || available_s <= 3.0 * dt_s) {
        return std::nullopt;
    }
    const auto timing = swingTiming(issued, lift, landing, leg, dt_s, rate_scale, profile);
    if (!timing) {
        return std::nullopt;
    }
    const double lift_s = std::max(timing->earliest_lift_fraction * available_s, timing->lift_s);
    const double arrival_s = settle_before_end ? lift_s + timing->descent_s : available_s - dt_s;
    if (settle_before_end && arrival_s > available_s - dt_s) {
        return std::nullopt;
    }
    if (lift_s > kLatestLiftFraction * available_s) {
        return std::nullopt;
    }
    if (profile == SwingJointProfile::TrapezoidalVelocity) {
        const double descent_start_s = settle_before_end ? lift_s : arrival_s - timing->descent_s;
        if (lift_s > descent_start_s) {
            return std::nullopt;
        }
        return RateFeasibleSwing{issued, lift, landing, lift_s, arrival_s, available_s, descent_start_s, profile};
    }
    if (!settle_before_end && arrival_s - lift_s < timing->descent_s) {
        return std::nullopt;
    }
    return RateFeasibleSwing{issued, lift, landing, lift_s, arrival_s, available_s};
}

RateFeasibleSwingResult selectRateFeasibleSwing(
    const RateFeasibleSwingRequest& request, const LegGeometry& leg, bool require_fit,
    const std::function<double(const RateFeasibleSwing&, const Vec3&)>& followingSupport) {
    RateFeasibleSwingResult result{};
    if (!(request.dt_s >= 0.001 && request.available_s <= 0.5 &&
          request.available_s > 3.0 * request.dt_s && request.world_up_body.z > 0.5) ||
        !std::isfinite(request.ground_projection_m)) {
        return result;
    }
    for (const auto& joint : request.measured.joint_state) {
        if (!std::isfinite(joint.pos_rad.value) || !std::isfinite(joint.vel_radps.value)) {
            return result;
        }
    }
    const auto nominal_lift = LegIK::solveReachableFoot(FootTarget{request.nominal_lift}, leg);
    const auto nominal_landing = LegIK::solveReachableFoot(FootTarget{request.nominal_landing}, leg);
    if (nominal_lift && nominal_landing) {
        const auto up = swingJointTravelTime(request.issued, *nominal_lift, leg, request.rate_scale);
        const auto down = swingJointTravelTime(*nominal_lift, *nominal_landing, leg, request.rate_scale);
        if (!up || !down) return result;
        result.nominal_minimum_s = *up + *down;
        result.nominal_lift_travel_s = up;
        result.measured_lift_travel_s = swingJointTravelTime(request.measured, *nominal_lift, leg, request.rate_scale);
        result.measured_nominal_trapezoid_slot_s = minimumSwingSlot(
            request.measured, *nominal_lift, *nominal_landing, leg, request.dt_s, request.rate_scale,
            SwingJointProfile::TrapezoidalVelocity);
        result.nominal_smoothstep_slot_s = minimumSwingSlot(
            request.issued, *nominal_lift, *nominal_landing, leg, request.dt_s, request.rate_scale);
        result.nominal_trapezoid_slot_s = minimumSwingSlot(
            request.issued, *nominal_lift, *nominal_landing, leg, request.dt_s, request.rate_scale,
            SwingJointProfile::TrapezoidalVelocity);
    } else if (!require_fit) {
        return result;
    }
    LegFK fk;
    const Vec3 start = fk.footInBodyFrame(request.issued, leg).pos_body_m;
    const double start_height = along(request.world_up_body, start);
    double best_ground_gap_m = 0.0;
    const auto try_fit = [&](const LegState& lift, const LegState& landing, SwingJointProfile profile,
                             double shift) {
        if (request.minimum_issued_rise_m > 0.0 &&
            along(request.world_up_body, fk.footInBodyFrame(lift, leg).pos_body_m) -
                start_height < request.minimum_issued_rise_m) {
            return false;
        }
        const auto fit = fitRateFeasibleSwing(request.issued, lift, landing, leg,
            request.available_s, request.dt_s, request.rate_scale, profile, request.prefer_touchdown);
        if (!fit) return false;
        const auto prediction = predictSwing(*fit, request, leg);
        const double minimum_clearance_m = request.prefer_touchdown ? 0.002 : 0.001;
        if (!(prediction.consistent && prediction.peak_clearance_m >= minimum_clearance_m &&
              std::isfinite(prediction.landing_error_m))) return false;
        const double support_s = followingSupport ? followingSupport(*fit, prediction.landing_body) : 0.0;
        const double gap_m = std::max(0.0, along(request.world_up_body, prediction.landing_body) -
            request.ground_projection_m);
        if (followingSupport && !result.first_fit_following_support_s)
            result.first_fit_following_support_s = support_s;
        const bool improves_landing = request.prefer_touchdown && result.plan && gap_m < best_ground_gap_m &&
            (!followingSupport || support_s == *result.following_support_s);
        if (!result.plan || (followingSupport && support_s > *result.following_support_s) || improves_landing) {
            result.plan = fit;
            result.predicted_clearance_m = prediction.peak_clearance_m;
            result.predicted_landing_error_m = prediction.landing_error_m;
            result.predicted_landing_body = prediction.landing_body;
            result.landing_shift_m = shift;
            best_ground_gap_m = gap_m;
            if (followingSupport) result.following_support_s = support_s;
        }
        return true;
    };
    if (require_fit && nominal_lift && nominal_landing &&
        try_fit(*nominal_lift, *nominal_landing, SwingJointProfile::TrapezoidalVelocity, 0.0) &&
        !followingSupport && !request.prefer_touchdown) {
        return result;
    }
    const bool consider_replacement = require_fit || *result.nominal_minimum_s > request.available_s;
    const double dx = request.nominal_landing.x - start.x;
    const double dy = request.nominal_landing.y - start.y;
    const double distance = std::hypot(dx, dy);
    // Keep the legacy search intact. A booked exchange can also offer shorter
    // steps along the same horizontal stroke while keeping its landing grounded.
    const std::array shifts{0.0, std::min(0.006, distance * 0.5), std::min(0.012, distance * 0.5),
                           distance * 0.25, distance * 0.5, distance * 0.75};
    double last_shift = -1.0;
    const auto try_landing = [&](Vec3 landing, double shift) {
        if (require_fit) {
            landing.z += (request.ground_projection_m - along(request.world_up_body, landing)) /
                request.world_up_body.z;
        }
        const auto landing_joints = LegIK::solveReachableFoot(FootTarget{landing}, leg);
        if (!landing_joints) {
            return;
        }
        for (const double height : {0.018, 0.012, 0.008}) {
            Vec3 lift{std::lerp(start.x, landing.x, 0.2), std::lerp(start.y, landing.y, 0.2), start.z};
            lift.z += (request.ground_projection_m + height - along(request.world_up_body, lift)) /
                request.world_up_body.z;
            const auto lift_joints = LegIK::solveReachableFoot(FootTarget{lift}, leg);
            if (!lift_joints) {
                continue;
            }
            const auto minimum_slot_s = minimumSwingSlot(
                request.issued, *lift_joints, *landing_joints, leg, request.dt_s, request.rate_scale);
            if (!minimum_slot_s) {
                continue;
            }
            if (!result.shortest_candidate_slot_s || *minimum_slot_s < *result.shortest_candidate_slot_s) {
                result.shortest_candidate_slot_s = minimum_slot_s;
            }
            if (!consider_replacement || (result.plan && !followingSupport && !request.prefer_touchdown)) {
                continue;
            }
            const bool smooth = try_fit(*lift_joints, *landing_joints, SwingJointProfile::Smoothstep, shift);
            const bool trapezoid = require_fit && (!smooth || request.prefer_touchdown) &&
                try_fit(*lift_joints, *landing_joints, SwingJointProfile::TrapezoidalVelocity, shift);
            if ((smooth || trapezoid) && !followingSupport && !request.prefer_touchdown) break;
        }
    };
    for (std::size_t index = 0; index < (require_fit ? shifts.size() : 3); ++index) {
        const double shift = shifts[index];
        if (shift <= last_shift) continue;
        last_shift = shift;
        const double scale = distance > 0.0 ? 1.0 - shift / distance : 1.0;
        try_landing({start.x + dx * scale, start.y + dy * scale, request.nominal_landing.z}, shift);
    }
    if (request.minimum_issued_rise_m > 0.0 && !result.plan) {
        const Vec3 up = request.world_up_body;
        const Vec3 plant = start + up * (request.ground_projection_m - start_height);
        const Vec3 radial = plant - leg.bodyCoxaOffset;
        const Vec3 tangent = radial - up * along(up, radial);
        const double length = vecNorm(tangent);
        if (length > 0.0) {
            const auto landing = LegIK::solveReachableFoot(FootTarget{plant}, leg);
            if (landing) {
                for (const double rise : {0.018, 0.012, 0.008}) {
                    for (const double outward : {0.0, 0.006, 0.012, 0.018, 0.024, 0.030}) {
                        const Vec3 point = start + up * rise + tangent * (outward / length);
                        const auto apex = LegIK::solveReachableFoot(FootTarget{point}, leg);
                        if (apex) try_fit(*apex, *landing, SwingJointProfile::TrapezoidalVelocity, distance);
                    }
                    if (result.plan) break;
                }
            }
        }
    }
    if (followingSupport) {
        Vec3 inward = leg.bodyCoxaOffset - request.nominal_landing;
        inward.z = 0.0;
        const double length = vecNorm(inward);
        for (const double shift : {0.006, 0.012, 0.018, 0.024}) {
            if (shift < length) try_landing(request.nominal_landing + inward * (shift / length), shift);
        }
    }
    return result;
}

std::optional<SwingContactForecast> forecastSwingContact(const RateFeasibleSwing& plan,
    const LegState& measured, const LegGeometry& leg, const Vec3& world_up_body,
    double ground_projection_m, double dt_s, double ascent_wait_s, double landing_window_s) {
    if (!(dt_s >= .001 && dt_s < .05 && plan.lift_s > 0.0 &&
          plan.lift_s <= plan.arrival_s && plan.arrival_s <= plan.duration_s && plan.duration_s <= .5 &&
          ascent_wait_s >= 0.0 && ascent_wait_s <= plan.duration_s - plan.arrival_s &&
          landing_window_s >= dt_s && landing_window_s <= .080 &&
          std::abs(vecNorm(world_up_body) - 1.0) <= 1e-6 &&
          std::isfinite(ground_projection_m))) return std::nullopt;

    constexpr double kClearanceM = .002;
    const double descent_start_s = plan.profile == SwingJointProfile::Smoothstep ? plan.lift_s : plan.descent_start_s;
    if (!(descent_start_s >= plan.lift_s && descent_start_s <= plan.arrival_s)) return std::nullopt;
    const double deadline_s = plan.duration_s + landing_window_s;
    const auto clearance = [&](const LegState& state) {
        return along(world_up_body, LegFK{}.footInBodyFrame(state, leg).pos_body_m) - ground_projection_m;
    };

    LegState actual = measured;
    SwingContactForecast result{};
    result.peak_clearance_m = clearance(actual);
    if (!std::isfinite(result.peak_clearance_m)) return std::nullopt;
    unsigned clear_ticks = 0;
    double confirmed_delay_s = 0.0;
    for (int tick = 1; tick * dt_s <= deadline_s + 1e-9; ++tick) {
        const double elapsed_s = tick * dt_s;
        // The command at the preceding boundary produces this sample.
        const double command_s = elapsed_s - dt_s;
        const double delay_s = result.clearance_s ? confirmed_delay_s :
            std::clamp(command_s - descent_start_s, 0.0, ascent_wait_s);
        advanceFreeSwingJoints(actual, plan.sample(command_s - delay_s), dt_s);
        const double height = clearance(actual);
        if (!std::isfinite(height)) return std::nullopt;
        result.peak_clearance_m = std::max(result.peak_clearance_m, height);
        if (!result.clearance_s) {
            clear_ticks = height >= kClearanceM ? clear_ticks + 1 : 0;
            if (clear_ticks == 2) {
                result.clearance_s = elapsed_s;
                confirmed_delay_s = std::clamp(elapsed_s - descent_start_s, 0.0, ascent_wait_s);
            }
        } else if (command_s - delay_s >= descent_start_s && height < kClearanceM) {
            result.return_to_plane_band_s = elapsed_s;
            break;
        }
    }
    return result;
}

WavePlantTimingMode wavePlantTimingMode() {
    static const auto mode = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_PLANT_TIMING");
        if (value && value[0] == '1' && value[1] == '\0') return WavePlantTimingMode::Audit;
        if (value && value[0] == '2' && value[1] == '\0') return WavePlantTimingMode::Gate;
        return WavePlantTimingMode::Off;
    }();
    return mode;
}

std::optional<WorldSwingTiming> forecastWorldSwingTiming(const RateFeasibleSwing& plan,
    const SupportExchangePose& body_path, const LegGeometry& leg, const LegState& measured,
    double ground_world_z, double dt_s, double landing_window_s, bool inherited_flight) {
    const auto& path = plan.world_departure;
    if (!path || !(dt_s >= .001 && dt_s < .05) || !std::isfinite(ground_world_z) ||
        !(plan.duration_s > 0.0 && plan.duration_s <= WaveStepExecutor::kMaximumSwingS) ||
        !(plan.descent_start_s >= plan.lift_s && plan.lift_s >= 0.0 &&
          plan.arrival_s > plan.descent_start_s && plan.arrival_s <= plan.duration_s) ||
        !(landing_window_s > 0.0 && landing_window_s <= WaveStepExecutor::kLandingGraceS)) {
        return std::nullopt;
    }
    for (const auto& joint : measured.joint_state) {
        if (!std::isfinite(joint.pos_rad.value) || !std::isfinite(joint.vel_radps.value)) return std::nullopt;
    }

    constexpr double kClearanceM = .002;
    constexpr double kPlaneBandM = .001;
    const double deadline_s = plan.duration_s + landing_window_s;
    const double confirm_s = WaveStepExecutor::landingConfirmationReserveS(dt_s);
    const bool vertical = path->apex_world.x == path->landing_world.x &&
        path->apex_world.y == path->landing_world.y;
    LegFK fk;
    const auto clearance = [&](const LegState& state, double at_s) {
        return body_path.toWorld(fk.footInBodyFrame(state, leg).pos_body_m, at_s).z - ground_world_z;
    };

    LegState actual = measured;
    WorldSwingTiming result{};
    result.peak_clearance_m = clearance(actual, 0.0);
    if (!std::isfinite(result.peak_clearance_m)) return std::nullopt;
    bool flight_confirmed = inherited_flight;
    if (inherited_flight) result.clear_s = 0.0;
    unsigned clear_ticks = 0;
    for (int tick = 1; tick * dt_s <= deadline_s + 1e-9; ++tick) {
        const double observed_s = tick * dt_s;
        const double issued_s = (tick - 1) * dt_s;
        const auto target = path->point(issued_s, plan.lift_s, plan.descent_start_s,
                                        plan.arrival_s, flight_confirmed, plan.profile);
        const auto command = LegIK::solveReachableFoot(FootTarget{body_path.toBody(target, issued_s)}, leg);
        if (!command) return std::nullopt;
        advanceFreeSwingJoints(actual, *command, dt_s);
        const double height = clearance(actual, observed_s);
        if (!std::isfinite(height)) return std::nullopt;

        result.peak_clearance_m = std::max(result.peak_clearance_m, height);
        clear_ticks = height >= kClearanceM ? std::min(2u, clear_ticks + 1) : 0u;
        if (!inherited_flight && issued_s < plan.descent_start_s - 1e-9 &&
            observed_s >= plan.descent_start_s - 1e-9) {
            flight_confirmed = clear_ticks == 2;
            if (flight_confirmed) result.clear_s = observed_s;
        }
        const double landing_opens_s = vertical ? plan.descent_start_s : plan.arrival_s;
        if (flight_confirmed && observed_s > landing_opens_s && height <= kPlaneBandM) {
            result.plane_band_s = observed_s;
            result.confirmation_slack_s = deadline_s - observed_s - confirm_s;
            break;
        }
    }
    return result;
}

std::optional<SampledWaveSwingFit> fitSampledWaveSwing(
    const RateFeasibleSwingRequest& request, const LegGeometry& leg,
    EulerAnglesRad3 body_attitude, AngularVelocityRadPerSec3 body_angular_rate,
    double world_vertical_mps, double landing_grace_s) {
    constexpr double kAscentS = 1.0 / hexapod_dynamics::kServoOmegaN;
    constexpr double kDescentS = .060;
    constexpr double kFlightClearanceM = .002;
    if (!(request.dt_s >= .001 && request.dt_s < .05 && request.available_s <= .5 &&
          request.available_s >= kAscentS + kDescentS + request.dt_s &&
          request.rate_scale > 0.0 && request.rate_scale <= 1.0 &&
          request.world_up_body.z > .5 && landing_grace_s >= 2.0 * request.dt_s &&
          landing_grace_s <= .080) || !std::isfinite(request.ground_projection_m) ||
        !std::isfinite(vecNorm(request.world_up_body)) || !std::isfinite(world_vertical_mps) ||
        !std::isfinite(vecNorm(body_attitude.raw())) ||
        !std::isfinite(vecNorm(body_angular_rate.raw()))) return std::nullopt;
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        const auto& dynamics = leg.servoDynamics[joint];
        if (!(std::isfinite(dynamics.positive_direction.vmax_radps) &&
              dynamics.positive_direction.vmax_radps > 0.0 &&
              std::isfinite(dynamics.negative_direction.vmax_radps) &&
              dynamics.negative_direction.vmax_radps > 0.0 &&
              std::isfinite(request.issued.joint_state[joint].pos_rad.value) &&
              std::isfinite(request.measured.joint_state[joint].pos_rad.value) &&
              std::isfinite(request.measured.joint_state[joint].vel_radps.value))) return std::nullopt;
    }

    LegFK fk;
    const Vec3 up = request.world_up_body;
    const Vec3 observed = fk.footInBodyFrame(request.measured, leg).pos_body_m;
    const Vec3 issued = fk.footInBodyFrame(request.issued, leg).pos_body_m;
    const Vec3 plant = observed + up * (request.ground_projection_m - along(up, observed));
    const Vec3 delta = issued - observed;
    const Vec3 tangent = delta - up * along(up, delta);
    const double distance = vecNorm(tangent);
    const auto budget_ticks = static_cast<int>(std::floor((request.available_s + 1e-9) / request.dt_s));
    const auto grace_ticks = static_cast<int>(std::floor((landing_grace_s + 1e-9) / request.dt_s));
    const double initial_clearance = along(up, observed) - request.ground_projection_m;
    const auto predict_clearance = [&](const LegState& state, double time) {
        const auto attitude = integrateBodyAngularRate(body_attitude, body_angular_rate, time);
        const auto rotation = Mat3::rotZ(attitude.z) * Mat3::rotY(attitude.y) * Mat3::rotX(attitude.x);
        return world_vertical_mps * time + (rotation * fk.footInBodyFrame(state, leg).pos_body_m).z -
            request.ground_projection_m;
    };

    for (const double stroke_length : {.006, 0.0, .012}) {
        const Vec3 stroke = distance > 1e-8
            ? tangent * (std::min(stroke_length, distance) / distance) : Vec3{};
        const auto landing = LegIK::solveReachableFoot(FootTarget{plant + stroke}, leg);
        if (!landing) continue;
        for (const double height : {.018, .012, .008}) {
            const auto apex = LegIK::solveReachableFoot(FootTarget{plant + stroke * .2 + up * height}, leg);
            if (!apex) continue;
            for (const double dwell : {0.0, 2.0 * request.dt_s, 4.0 * request.dt_s}) {
                const double descent_begin = kAscentS + dwell;
                const double arrival_s = descent_begin + kDescentS;
                if (arrival_s + request.dt_s > budget_ticks * request.dt_s + 1e-9) continue;
                SampledWaveSwingFit fit{};
                fit.commands.reserve(budget_ticks);
                LegState command = request.issued;
                LegState actual = request.measured;
                double peak = initial_clearance;
                double middle_peak = 0.0;
                int clear_ticks = 0;
                int settled_ticks = 0;
                bool flew = false;
                for (int tick = 1; tick <= budget_ticks + grace_ticks; ++tick) {
                    const double elapsed = tick * request.dt_s;
                    if (tick <= budget_ticks) {
                        const auto reference = elapsed <= kAscentS
                            ? sampleSegment(request.issued, *apex, elapsed / kAscentS, SwingJointProfile::Smoothstep)
                            : sampleSegment(*apex, *landing, (elapsed - descent_begin) / kDescentS,
                                            SwingJointProfile::Smoothstep);
                        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                            auto& q = command.joint_state[joint].pos_rad.value;
                            const auto& limits = leg.servoDynamics[joint];
                            const double step_s = request.dt_s * request.rate_scale;
                            q += std::clamp(reference.joint_state[joint].pos_rad.value - q,
                                            -limits.negative_direction.vmax_radps * step_s,
                                             limits.positive_direction.vmax_radps * step_s);
                        }
                        const auto decoded = LegIK::solveReachableFoot(fk.footInBodyFrame(command, leg), leg);
                        if (!decoded) break;
                        bool round_trip = true;
                        for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                            round_trip &= std::abs(decoded->joint_state[joint].pos_rad.value -
                                command.joint_state[joint].pos_rad.value) <= 1e-8;
                        }
                        if (!round_trip) break;
                        fit.commands.push_back(command);
                    }
                    advanceFreeSwingJoints(actual, command, request.dt_s);
                    const double clearance = predict_clearance(actual, elapsed);
                    if (!std::isfinite(clearance)) break;
                    peak = std::max(peak, clearance);
                    if (elapsed >= .25 * request.available_s && elapsed <= .75 * request.available_s) {
                        middle_peak = std::max(middle_peak, clearance);
                    }
                    clear_ticks = clearance >= kFlightClearanceM ? clear_ticks + 1 : 0;
                    flew |= clear_ticks >= 2 && peak > initial_clearance;
                    settled_ticks = flew && elapsed >= arrival_s && clearance <= kFlightClearanceM
                        ? settled_ticks + 1 : 0;
                    if (settled_ticks >= 2 && middle_peak >= kFlightClearanceM) {
                        fit.predicted_middle_clearance_m = middle_peak;
                        fit.predicted_arrival_s = elapsed;
                        return fit;
                    }
                }
            }
        }
    }
    return std::nullopt;
}

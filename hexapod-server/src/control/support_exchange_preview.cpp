#include "support_exchange_preview.hpp"

#include "foot_reachability.hpp"
#include "hexapod_dynamics_constants.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "locomotion_stability.hpp"
#include "rate_feasible_swing.hpp"
#include "support_assessment.hpp"
#include "twist_field.hpp"
#include "wave_step_executor.hpp"
#include "wave_swing_execution.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string_view>

namespace {

constexpr double kPhaseEpsilon = 1e-9;

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

constexpr double kWaveTrackingResponseS = 2.0 / hexapod_dynamics::kServoOmegaN;

SupportExchangePose forecastIssuedPose(const SupportExchangePose& measured, const Vec3& issued_linear_world,
                                       const Vec3& issued_angular_body, double time_s) {
    const double measured_s = -kWaveTrackingResponseS * std::expm1(-time_s / kWaveTrackingResponseS);
    const double issued_s = time_s - measured_s;
    const Vec3 translation = measured.velocity_world * measured_s + issued_linear_world * issued_s;
    const Vec3 angular = measured.angular_rate_body.raw() * measured_s + issued_angular_body * issued_s;
    return {measured.origin_world + translation,
            integrateBodyAngularRate(measured.orientation, AngularVelocityRadPerSec3{angular}, 1.0), {}, {}};
}

double twistTravelTime(const SupportExchangePose& pose, double lead_s) {
    return pose.brake_response_s > 0.0
        ? -pose.brake_response_s * std::expm1(-lead_s / pose.brake_response_s) : lead_s;
}

Mat3 forecastRotation(const SupportExchangePose& pose, double lead_s) {
    const auto angle = integrateBodyAngularRate(pose.orientation, pose.angular_rate_body, lead_s);
    return Mat3::rotZ(angle.z) * Mat3::rotY(angle.y) * Mat3::rotX(angle.x);
}

std::optional<LegState> reachableAt(const SupportExchangePose& pose, const std::optional<Vec3>& world,
                                    const LegGeometry& leg, double lead_s) {
    if (!world || !finite(*world)) {
        return std::nullopt;
    }
    return LegIK::solveReachableFoot(FootTarget{pose.toBody(*world, lead_s)}, leg);
}

double reachMarginM(const LegGeometry& leg, const Vec3& point) {
    const double distance = foot_reachability::femurPlaneDistanceM(leg, point);
    const double inner = std::abs(leg.femurLength.value - leg.tibiaLength.value);
    const double outer = leg.femurLength.value + leg.tibiaLength.value;
    return std::min(distance - inner, outer - distance);
}

std::optional<double> supportPathInsetMarginM(const SupportExchangePose& pose,
                                               const Vec3& world_point, const LegGeometry& leg,
                                               double from_s, double until_s) {
    if (!(from_s >= 0.0 && from_s <= until_s && std::isfinite(until_s))) {
        return std::nullopt;
    }
    // Forecast samples include both endpoints and the intervening stance.
    constexpr int kIntervals = 8;
    double worst_margin = std::numeric_limits<double>::infinity();
    for (int sample = 0; sample <= kIntervals; ++sample) {
        const double time_s = std::lerp(from_s, until_s, static_cast<double>(sample) / kIntervals);
        const double margin = reachMarginM(leg, pose.toBody(world_point, time_s));
        if (!std::isfinite(margin)) {
            return std::nullopt;
        }
        worst_margin = std::min(worst_margin, margin);
    }
    return worst_margin - foot_reachability::kPlanningInsetM;
}

std::optional<double> stanceInsetHorizon(const SupportExchangePose& pose, const Vec3& anchor,
                                         const LegGeometry& leg, double release_s) {
    if (!finite(anchor) || !(release_s >= 0.0 && std::isfinite(release_s))) {
        return std::nullopt;
    }
    const auto in_reach = [&](double t) {
        return foot_reachability::footInReachAnnulus(
            leg, pose.toBody(anchor, t), foot_reachability::kPlanningInsetM);
    };
    if (!in_reach(0.0)) {
        return 0.0;
    }

    constexpr int kIntervals = 8;
    double inside_s = 0.0;
    for (int i = 1; i <= kIntervals; ++i) {
        double outside_s = release_s * i / kIntervals;
        if (in_reach(outside_s)) {
            inside_s = outside_s;
            continue;
        }
        // Refine the first sampled crossing of the planning inset.
        for (int iteration = 0; iteration < 8; ++iteration) {
            const double t = (inside_s + outside_s) * 0.5;
            if (in_reach(t)) {
                inside_s = t;
            } else {
                outside_s = t;
            }
        }
        return inside_s;
    }
    return release_s;
}

void previewSwingSupport(const SupportExchangeRequest& request,
                         const HexapodGeometry& geometry, double cycle_s,
                         SupportExchangePreview& preview) {
    const double swing_end_s = preview.lead_s + request.swing_s;
    const double confirmation_s = std::max(0.0, request.control_dt_s);
    struct SupportInterval {
        Vec3 anchor{};
        int leg{};
        double begin_s{};
        double end_s{};
    };
    // The outgoing window is shorter than a cycle. A foot can contribute its
    // current stance and, after a flight, its next stance within that window.
    std::array<SupportInterval, 2 * kNumLegs> intervals{};
    std::size_t interval_count = 0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto& foot = request.feet[leg];
        if (leg == preview.outgoing || !foot.enabled || !(foot.phase >= 0.0 && foot.phase < 1.0)) {
            continue;
        }
        const auto& geo = geometry.legGeometry[leg];
        const auto add_interval = [&](const std::optional<Vec3>& anchor, double stance_s,
                                      double until_s, double goal_s, bool planted) {
            if (!anchor || !finite(*anchor) || until_s <= preview.lead_s || stance_s > swing_end_s) {
                return;
            }
            double available_s = stance_s;
            if (!planted) {
                if (!foot.has_joint_state) {
                    return;
                }
                const auto target = reachableAt(request.pose, anchor, geo, goal_s);
                if (!target) {
                    return;
                }
                const auto command_s = swingJointTravelTime(foot.issued, *target, geo, request.rate_scale);
                const auto measured_s = swingJointTravelTime(foot.measured, *target, geo, request.rate_scale);
                if (!command_s || !measured_s) {
                    return;
                }
                // Joint travel is an optimistic lower bound on arrival. Reserve
                // one control sample for contact observation after that bound.
                available_s = std::max({stance_s, *command_s, *measured_s}) + confirmation_s;
            }
            if (available_s < until_s && available_s <= swing_end_s) {
                intervals[interval_count++] = {*anchor, leg, available_s, until_s};
            }
        };
        if (foot.phase < request.duty) {
            const auto& anchor = foot.planted_this_stance ? foot.planted_world : foot.landing_world;
            add_interval(anchor, 0.0, (request.duty - foot.phase) * cycle_s,
                         preview.lead_s, foot.planted_this_stance && foot.contact);
        }
        const double touchdown_s = (1.0 - foot.phase) * cycle_s;
        add_interval(foot.landing_world, touchdown_s, touchdown_s + request.duty * cycle_s,
                     touchdown_s, false);
    }

    // Inspect both endpoints, intermediate body poses, and both sides of every
    // support change. A grid alone can miss a gap between liftoff and touchdown.
    constexpr int kIntervals = 8;
    std::array<double, kIntervals + 1 + 8 * kNumLegs> samples{};
    std::size_t count = 0;
    for (int sample = 0; sample <= kIntervals; ++sample) {
        samples[count++] = std::lerp(preview.lead_s, swing_end_s,
            static_cast<double>(sample) / kIntervals);
    }
    for (std::size_t index = 0; index < interval_count; ++index) {
        for (const double boundary : {intervals[index].begin_s, intervals[index].end_s}) {
            if (boundary > preview.lead_s && boundary <= swing_end_s) {
                samples[count++] = std::nextafter(boundary, preview.lead_s);
                samples[count++] = boundary;
            }
        }
    }
    std::sort(samples.begin(), samples.begin() + count);
    double worst = std::numeric_limits<double>::infinity();
    bool every_sample_has_hull = true;
    for (std::size_t sample = 0; sample < count; ++sample) {
        const double time_s = samples[sample];
        SupportAssessment support{};
        for (std::size_t index = 0; index < interval_count; ++index) {
            const auto& interval = intervals[index];
            if (time_s >= interval.begin_s && time_s < interval.end_s) {
                const Vec3 point = request.pose.toBody(interval.anchor, time_s);
                if (foot_reachability::footInReachAnnulus(geometry.legGeometry[interval.leg], point)) {
                    support.foot_xy_body_m[interval.leg] = {point.x, point.y};
                    support.effective_support[interval.leg] = true;
                    ++support.support_count;
                }
            }
        }
        if (support.support_count < 3) {
            every_sample_has_hull = false;
        } else {
            worst = std::min(worst, supportPolygonClearanceExcludingLeg(
                support, preview.outgoing, 0.0, 0.0));
        }
        if (!preview.first_swing_support_shortfall_s &&
            (support.support_count < 3 || worst <= 0.0)) {
            preview.first_swing_support_shortfall_s = time_s;
        }
    }
    if (every_sample_has_hull && std::isfinite(worst)) {
        preview.conditional_swing_margin_m = worst;
    }
}

void previewOutgoing(const SupportExchangeRequest& request, int index,
                     const LegGeometry& leg, SupportExchangePreview& preview) {
    const auto& foot = request.feet[index];
    // A leg currently in swing must receive before its next liftoff. A
    // previous stance anchor would describe the wrong starting point.
    const auto& anchor = foot.phase < request.duty && foot.planted_this_stance
        ? foot.planted_world : foot.landing_world;
    if (!anchor || !finite(*anchor)) {
        return;
    }
    const auto start = reachableAt(request.pose, anchor, leg, preview.lead_s);
    preview.outgoing_start_reachable = start.has_value();
    const auto apex = LegIK::solveReachableFoot(FootTarget{foot.nominal_apex_body}, leg);
    const auto landing = LegIK::solveReachableFoot(FootTarget{foot.nominal_landing_body}, leg);
    if (!start || !apex || !landing) {
        return;
    }
    preview.outgoing_smoothstep_slot_s = minimumSwingSlot(
        *start, *apex, *landing, leg, request.control_dt_s, request.rate_scale);
    preview.outgoing_trapezoid_slot_s = minimumSwingSlot(
        *start, *apex, *landing, leg, request.control_dt_s, request.rate_scale,
        SwingJointProfile::TrapezoidalVelocity);
    const auto up = swingJointTravelTime(*start, *apex, leg, request.rate_scale);
    const auto down = swingJointTravelTime(*apex, *landing, leg, request.rate_scale);
    if (up && down) {
        const double travel_s = *up + *down;
        preview.outgoing_travel_s = travel_s;
        if (travel_s > request.swing_s) {
            preview.cadence_scale_from_travel = request.swing_s / travel_s;
        }
    }
}

// The same receiving point must work in every exchange that expects the leg
// to support. Search the bounded inward family only while the foot is unloaded.
void previewSharedLanding(const SupportExchangeRequest& request, int index, const HexapodGeometry& geometry,
                          double cycle_s, std::array<SupportExchangePreview, 2>& previews) {
    const auto& leg = geometry.legGeometry[index];
    const auto& foot = request.feet[index];
    if (foot.contact || !foot.has_joint_state || !foot.landing_world || !finite(*foot.landing_world)) {
        return;
    }
    double first_release_s = std::numeric_limits<double>::infinity();
    double last_release_s = 0.0;
    double touchdown_s = 0.0;
    for (const auto& preview : previews) {
        const auto& status = preview.feet[index];
        if (status.role == ExchangeSupportRole::Receiving) {
            if (preview.lead_s < first_release_s) {
                first_release_s = preview.lead_s;
                touchdown_s = status.scheduled_contact_s;
            }
            last_release_s = std::max(last_release_s, preview.lead_s);
        }
    }
    if (!(touchdown_s > 0.0 && touchdown_s <= first_release_s)) {
        return;
    }

    const Vec3 nominal = *foot.landing_world;
    Vec3 inward = request.pose.toWorld(leg.bodyCoxaOffset, touchdown_s) - nominal;
    inward.z = 0.0;
    const double distance = vecNorm(inward);
    for (const double offset : {0.0, 0.003, 0.006, 0.009, 0.012}) {
        if (offset > 0.0 && (!(distance > 0.0) || offset > distance)) {
            continue;
        }
        const Vec3 world = offset == 0.0 ? nominal : nominal + inward * (offset / distance);
        const auto target = reachableAt(request.pose, world, leg, touchdown_s);
        if (!target) {
            continue;
        }
        const auto travel = swingJointTravelTime(foot.issued, *target, leg, request.rate_scale);
        if (!travel || *travel > touchdown_s) {
            continue;
        }
        const auto path_margin = supportPathInsetMarginM(request.pose, world, leg, touchdown_s, last_release_s);
        if (!path_margin || *path_margin < -1e-12) {
            continue;
        }
        const auto works_at_release = [&](const SupportExchangePreview& preview) {
            return preview.feet[index].role != ExchangeSupportRole::Receiving ||
                reachableAt(request.pose, world, leg, preview.lead_s).has_value();
        };
        if (!std::all_of(previews.begin(), previews.end(), works_at_release)) {
            continue;
        }
        std::optional<std::array<double, 2>> coverage_delta;
        if (request.audit_shared_landing_support && previews.back().outgoing >= 0) {
            coverage_delta.emplace();
            if (offset > 0.0) {
                auto alternate = request;
                alternate.feet[index].landing_world = world;
                for (std::size_t event = 0; event < previews.size(); ++event) {
                    const auto& current = previews[event];
                    SupportExchangePreview changed{};
                    changed.outgoing = current.outgoing;
                    changed.lead_s = current.lead_s;
                    previewSwingSupport(alternate, geometry, cycle_s, changed);
                    const double end_s = current.lead_s + request.swing_s;
                    (*coverage_delta)[event] = changed.first_swing_support_shortfall_s.value_or(end_s) -
                        current.first_swing_support_shortfall_s.value_or(end_s);
                }
            }
        }
        for (auto& preview : previews) {
            auto& status = preview.feet[index];
            if (status.role == ExchangeSupportRole::Receiving) {
                status.shared_landing_coverage_delta_s = coverage_delta;
                status.shared_landing_world = world;
                status.shared_landing_shift_m = offset;
                status.shared_landing_travel_s = travel;
            }
        }
        return;
    }
}

} // namespace

SupportExchangePose SupportExchangePose::at(double lead_s) const {
    const double travel_s = twistTravelTime(*this, lead_s);
    const double remaining = brake_response_s > 0.0 ? std::exp(-lead_s / brake_response_s) : 1.0;
    return {origin_world + velocity_world * travel_s,
            integrateBodyAngularRate(orientation, angular_rate_body, travel_s),
            velocity_world * remaining, AngularVelocityRadPerSec3{angular_rate_body.raw() * remaining},
            brake_response_s};
}

Vec3 SupportExchangePose::toWorld(const Vec3& body_point, double lead_s) const {
    const double travel_s = twistTravelTime(*this, lead_s);
    return origin_world + velocity_world * travel_s + forecastRotation(*this, travel_s) * body_point;
}

Vec3 SupportExchangePose::toBody(const Vec3& world_point, double lead_s) const {
    const double travel_s = twistTravelTime(*this, lead_s);
    return forecastRotation(*this, travel_s).transpose() * (world_point - origin_world - velocity_world * travel_s);
}

namespace {

WaveSupportForecast forecastFixedWaveSupport(const auto& to_body,
                                        const std::array<LegGeometry, kNumLegs>& legs,
                                        const std::array<int, 3>& support_legs,
                                        const std::array<Vec3, 3>& anchors_world,
                                        const Vec3& projected_com_body_m,
                                        double max_s, double margin_m, double inset_m, double start_s,
                                        bool recover_inset = false,
                                        const SupportExchangePose* gravity_pose = nullptr) {
    using Limit = WaveSupportForecast::Limit;
    if (!(max_s > 0.0 && max_s <= 1.0 && start_s >= 0.0 && start_s <= 1.0) ||
        !finite(projected_com_body_m)) return {};
    // Retain the last complete sample, including both reach and hull checks.
    constexpr double kSupportSampleS = .020;
    std::array<double, 3> initial_inset_m{};
    double horizon_s = 0.0;
    for (int sample = 0; ; ++sample) {
        const double time_s = std::min(max_s, sample * kSupportSampleS);
        SupportAssessment support{};
        const Vec3 com = gravity_pose
            ? gravity_pose->toWorld(projected_com_body_m, start_s + time_s) : projected_com_body_m;
        support.projected_com_xy_m = {com.x, com.y};
        for (std::size_t index = 0; index < support_legs.size(); ++index) {
            const int leg = support_legs[index];
            if (leg < 0 || leg >= kNumLegs || support.effective_support[leg]) return {};
            const Vec3 foot = to_body(anchors_world[index], start_s + time_s);
            if (!finite(foot)) return {horizon_s, Limit::MissingGeometry, leg};
            double required_inset_m = foot_reachability::kPlanningInsetM;
            if (recover_inset && time_s < max_s) {
                if (sample == 0) {
                    const auto& geo = legs[leg];
                    const double d = foot_reachability::femurPlaneDistanceM(geo, foot);
                    const double inner = std::abs(geo.femurLength.value - geo.tibiaLength.value);
                    const double outer = geo.femurLength.value + geo.tibiaLength.value;
                    initial_inset_m[index] = std::clamp(std::min(d - inner, outer - d),
                        0.0, required_inset_m);
                }
                required_inset_m = initial_inset_m[index];
            }
            if (!foot_reachability::footInReachAnnulus(legs[leg], foot, required_inset_m)) {
                return {horizon_s, Limit::ReachInset, leg};
            }
            if (!LegIK::solveReachableFoot(FootTarget{foot}, legs[leg])) {
                return {horizon_s, Limit::JointReach, leg};
            }
            const Vec3 support_point = gravity_pose ? anchors_world[index] : foot;
            support.foot_xy_body_m[leg] = {support_point.x, support_point.y};
            support.effective_support[leg] = true;
        }
        if (!(supportPolygonClearanceExcludingLeg(support, -1, margin_m, inset_m) >= 0.0)) {
            return {horizon_s, Limit::Margin};
        }
        horizon_s = time_s;
        if (time_s == max_s) return {horizon_s, Limit::None};
    }
}

} // namespace

std::optional<WaveStandbyLoadPreview> previewWaveStandbyLoad(
    const std::array<Vec3, 3>& primary_world, const Vec3& standby_world,
    const std::array<double, 3>& primary_load_n, double minimum_load_n) {
    if (!finite(standby_world) || !std::isfinite(minimum_load_n) || minimum_load_n < 0.0 ||
        !std::all_of(primary_world.begin(), primary_world.end(), [](const Vec3& foot) { return finite(foot); })) {
        return std::nullopt;
    }
    const auto twice_area = [](const Vec3& a, const Vec3& b, const Vec3& c) {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    };
    const double area = twice_area(primary_world[0], primary_world[1], primary_world[2]);
    constexpr double kMinimumTwiceAreaM2 = 1e-9;
    if (!std::isfinite(area) || std::abs(area) <= kMinimumTwiceAreaM2) {
        return std::nullopt;
    }

    WaveStandbyLoadPreview result;
    result.additional_standby_load_n = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < primary_world.size(); ++i) {
        const double load = primary_load_n[i];
        if (!std::isfinite(load) || load < minimum_load_n) return std::nullopt;

        // The standby point's barycentric weights decompose its vertical
        // wrench into the primary feet. A negative weight loads that foot.
        const double weight = twice_area(standby_world, primary_world[(i + 1) % 3],
                                         primary_world[(i + 2) % 3]) / area;
        if (!std::isfinite(weight)) return std::nullopt;
        result.primary_change_per_newton[i] = -weight;
        if (weight > 0.0) {
            result.additional_standby_load_n =
                std::min(result.additional_standby_load_n, (load - minimum_load_n) / weight);
        }
    }
    if (!std::isfinite(result.additional_standby_load_n)) return std::nullopt;
    return result;
}

std::optional<std::array<double, kNumLegs>> allocateWaveNormalLoads(
    const std::array<std::optional<Vec3>, kNumLegs>& feet_from_origin,
    const std::array<double, kNumLegs>& current_load_n, const Vec3& wrench,
    double minimum_load_n) {
    if (!finite(wrench) || !std::isfinite(minimum_load_n) || minimum_load_n < 0.0) {
        return std::nullopt;
    }
    std::array<Vec3, kNumLegs> columns{};
    unsigned receivers = 0;
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (const auto& p = feet_from_origin[foot]) {
            if (!finite(*p) || !std::isfinite(current_load_n[foot]) || current_load_n[foot] < 0.0) {
                return std::nullopt;
            }
            columns[foot] = {1.0, p->x, p->y};
            receivers |= 1u << foot;
        }
    }
    const auto dot = [](const Vec3& a, const Vec3& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    };

    // Enumerate the active lower bounds. At most six normal forces enter
    // this small equality-constrained least-change problem.
    std::optional<std::array<double, kNumLegs>> best;
    double best_error = std::numeric_limits<double>::infinity();
    for (unsigned fixed = receivers;; fixed = (fixed - 1u) & receivers) {
        const unsigned free = receivers & ~fixed;
        if (std::popcount(free) >= 3) {
            Vec3 rows[3]{};
            Vec3 deficit = wrench;
            std::array<double, kNumLegs> loads{};
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (!(receivers & (1u << foot))) continue;
                const auto& c = columns[foot];
                const bool at_bound = fixed & (1u << foot);
                loads[foot] = at_bound ? minimum_load_n : current_load_n[foot];
                deficit = deficit - c * loads[foot];
                if (!at_bound) {
                    rows[0] = rows[0] + c;
                    rows[1] = rows[1] + c * c.y;
                    rows[2] = rows[2] + c * c.z;
                }
            }
            const Vec3 a = cross(rows[1], rows[2]);
            const Vec3 b = cross(rows[2], rows[0]);
            const Vec3 c = cross(rows[0], rows[1]);
            const double det = dot(rows[0], a);
            if (det > 1e-12) {
                const Vec3 dual = (a * deficit.x + b * deficit.y + c * deficit.z) * (1.0 / det);
                bool feasible = true;
                double error = 0.0;
                Vec3 obtained{};
                for (int foot = 0; foot < kNumLegs; ++foot) {
                    if (!(receivers & (1u << foot))) continue;
                    if (free & (1u << foot)) loads[foot] += dot(columns[foot], dual);
                    if (!std::isfinite(loads[foot]) || loads[foot] < minimum_load_n - 1e-9) {
                        feasible = false;
                        break;
                    }
                    loads[foot] = std::max(minimum_load_n, loads[foot]);
                    const double change = loads[foot] - current_load_n[foot];
                    error += change * change;
                    obtained = obtained + columns[foot] * loads[foot];
                }
                if (feasible && error < best_error &&
                    vecNorm(obtained - wrench) <= 1e-8 * std::max(1.0, vecNorm(wrench))) {
                    best = loads;
                    best_error = error;
                }
            }
        }
        if (fixed == 0) break;
    }
    return best;
}

std::optional<double> WaveStanceHandback::update(std::uint64_t now_us, bool preparing,
    double issued_world_z, double stance_world_z, double response_s) {
    if (!now_us || now_us < last_us_ || !std::isfinite(issued_world_z) || !std::isfinite(stance_world_z) ||
        !(std::isfinite(response_s) && response_s > 0.0)) {
        *this = {};
        return std::nullopt;
    }
    last_us_ = now_us;
    if (preparing) {
        was_preparing_ = true;
        restore_us_ = 0;
        return std::nullopt;
    }
    if (was_preparing_) {
        was_preparing_ = false;
        restore_us_ = now_us;
        from_world_z_ = issued_world_z;
    }
    if (!restore_us_) return std::nullopt;
    const double u = static_cast<double>(now_us - restore_us_) * 1e-6 / response_s;
    if (u >= 1.0 - 1e-9) {
        restore_us_ = 0;
        return std::nullopt;
    }
    return std::lerp(from_world_z_, stance_world_z, u * u * (3.0 - 2.0 * u));
}

std::optional<WaveDeparturePreview> previewWaveDeparture(
    const SupportExchangePose& pose, const LegGeometry& leg, const LegState& issued,
    const LegState& measured, unsigned receiving_mask,
    const std::array<double, kNumLegs>& projected_load_n) {
    constexpr unsigned all_feet = (1u << kNumLegs) - 1u;
    if ((receiving_mask & ~all_feet) || std::popcount(receiving_mask) != 3) return std::nullopt;
    WaveDeparturePreview result;
    result.weakest_projected_load_n = std::numeric_limits<double>::infinity();
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (!(receiving_mask & (1u << foot))) continue;
        const double load = projected_load_n[foot];
        if (!std::isfinite(load)) return std::nullopt;
        if (load < result.weakest_projected_load_n) {
            result.weakest_projected_load_n = load;
            result.limiting_foot = foot;
        }
    }
    LegFK fk;
    const Vec3 issued_world = pose.toWorld(fk.footInBodyFrame(issued, leg).pos_body_m, 0.0);
    const Vec3 measured_world = pose.toWorld(fk.footInBodyFrame(measured, leg).pos_body_m, 0.0);
    if (!finite(issued_world) || !finite(measured_world)) return std::nullopt;
    result.donor_target_separation_m =
        std::hypot(issued_world.x - measured_world.x, issued_world.y - measured_world.y);
    for (int joint = 0; joint < kJointsPerLeg; ++joint) {
        const double error = issued.joint_state[joint].pos_rad.value - measured.joint_state[joint].pos_rad.value;
        if (!std::isfinite(error)) return std::nullopt;
        result.donor_tracking_error_rad = std::max(result.donor_tracking_error_rad, std::abs(error));
    }
    return result;
}

std::optional<RateFeasibleSwing> fitWaveWorldDeparture(
    const SupportExchangePose& pose, const LegGeometry& leg, const LegState& issued,
    const LegState& measured, const Vec3& landing_world, double duration_s, double landing_window_s,
    double dt_s, double rate_scale, WaveAscentTiming timing) {
    if (!(dt_s >= .001 && duration_s > 6.0 * dt_s && duration_s <= WaveStepExecutor::kMaximumSwingS &&
          landing_window_s > 0.0 && landing_window_s <= WaveStepExecutor::kLandingGraceS &&
          rate_scale > 0.0 && rate_scale <= 1.0 &&
          timing.minimum_clearance_time_s >= 0.0 && timing.minimum_clearance_time_s < duration_s) ||
        !finite(landing_world)) return std::nullopt;
    LegFK fk;
    const Vec3 issued_world = pose.toWorld(fk.footInBodyFrame(issued, leg).pos_body_m, 0.0);
    const Vec3 measured_world = pose.toWorld(fk.footInBodyFrame(measured, leg).pos_body_m, 0.0);
    if (!finite(issued_world) || !finite(measured_world)) return std::nullopt;

    // Forecast both descent outcomes. When the contact gate misses its cutoff,
    // the foot must still be able to return vertically inside the same slot.
    const auto rateFeasible = [&](const WaveWorldDeparture& path, double lift_s, double departure_s,
                                  double arrival_s, bool transfer) {
        LegState previous = issued;
        double previous_s = -dt_s;
        const double confirm_by_s = duration_s + landing_window_s;
        for (int tick = 0; tick <= static_cast<int>(std::ceil(confirm_by_s / dt_s)); ++tick) {
            const double time_s = std::min(tick * dt_s, confirm_by_s);
            const auto world = path.point(time_s, lift_s, departure_s, arrival_s, transfer);
            const auto target = reachableAt(pose, world, leg, time_s);
            if (!target) return false;
            const auto travel = swingJointTravelTime(previous, *target, leg, rate_scale);
            if (!travel || *travel > time_s - previous_s + 1e-9) return false;
            previous = *target;
            previous_s = time_s;
        }
        return true;
    };
    const double arrival_s = duration_s - dt_s;
    constexpr std::array lift_fractions{.35, .45, .55};
    constexpr std::array clearances_m{.016, .012, .008};
    for (std::size_t order = 0; order < lift_fractions.size() * clearances_m.size(); ++order) {
        // A grounded, reacquired support hold can spend more of the same
        // slot on ascent if that buys physical clearance. The ordinary
        // departure keeps its existing short-ascent priority.
        const auto lift_index = timing.prefer_clearance ? order % lift_fractions.size() : order / clearances_m.size();
        const auto clearance_index = timing.prefer_clearance ? order / lift_fractions.size() : order % clearances_m.size();
        const double lift_fraction = lift_fractions[lift_index];
        const double clearance_m = clearances_m[clearance_index];
        const double lift_s = std::ceil(lift_fraction * duration_s / dt_s) * dt_s;
        const double departure_s = std::max(lift_s + WaveStepExecutor::landingConfirmationReserveS(dt_s),
            std::ceil(timing.minimum_clearance_time_s / dt_s - 1e-9) * dt_s);
        if (departure_s + dt_s > arrival_s) continue;
        const Vec3 start = timing.continue_issued_start ? issued_world
            : Vec3{measured_world.x, measured_world.y, issued_world.z};
        const Vec3 apex{start.x, start.y, landing_world.z + clearance_m};
        if (apex.z <= start.z) continue;
        const WaveWorldDeparture path{start, apex, landing_world};
        if (!rateFeasible(path, lift_s, departure_s, arrival_s, true) ||
            !rateFeasible(path, lift_s, departure_s, arrival_s, false)) continue;
        double ascent_s = lift_s;
        if (timing.hold_apex) {
            // Give the plant more time at the same apex. Shorten only
            // the ascent, retaining the clearance sample, landing and
            // both the normal and vertical-return rate checks.
            for (int tick = 2; tick * dt_s < lift_s - 1e-9; ++tick) {
                const double earlier_s = tick * dt_s;
                if (rateFeasible(path, earlier_s, departure_s, arrival_s, true) &&
                    rateFeasible(path, earlier_s, departure_s, arrival_s, false)) {
                    ascent_s = earlier_s;
                    break;
                }
            }
        }
        const auto lift = reachableAt(pose, apex, leg, ascent_s);
        if (!lift) continue;
        const auto make_plan = [&](double arrival) -> std::optional<RateFeasibleSwing> {
            const auto landing = reachableAt(pose, landing_world, leg, arrival);
            if (!landing) return std::nullopt;
            return RateFeasibleSwing{issued, *lift, *landing, ascent_s, arrival, duration_s,
                                    departure_s, SwingJointProfile::Smoothstep, path};
        };
        if (!timing.reserve_plant_timing) {
            if (auto plan = make_plan(arrival_s)) return plan;
            continue;
        }

        // Reserve plant settling inside the original deadline. Start at the
        // earliest command tick that can fit both continuations.
        for (int tick = 1; ; ++tick) {
            const double arrival = std::min(departure_s + tick * dt_s, arrival_s);
            if (rateFeasible(path, ascent_s, departure_s, arrival, true) &&
                rateFeasible(path, ascent_s, departure_s, arrival, false)) {
                const auto plan = make_plan(arrival);
                const auto response = plan ? forecastWorldSwingTiming(*plan, pose, leg, measured,
                    landing_world.z, dt_s, landing_window_s) : std::nullopt;
                if (response && response->fits()) return plan;
            }
            if (arrival >= arrival_s) break;
        }
    }
    return std::nullopt;
}

std::optional<RateFeasibleSwing> fitWaveApproachReturn(
    const SupportExchangePose& brake, const LegGeometry& geometry, const LegState& issued,
    double ground_world_z, double remaining_s, double dt_s, double rate_scale) {
    if (!(dt_s >= .001 && dt_s < .05 && remaining_s <= WaveStepExecutor::kMaximumSwingS &&
          rate_scale > 0.0 && rate_scale <= 1.0) || !std::isfinite(ground_world_z)) {
        return std::nullopt;
    }
    const double motion_s = remaining_s - WaveStepExecutor::landingConfirmationReserveS(dt_s);
    const double latest_arrival_s = motion_s - dt_s;
    if (!(latest_arrival_s >= dt_s)) return std::nullopt;

    const Vec3 start = brake.toWorld(LegFK{}.footInBodyFrame(issued, geometry).pos_body_m, 0.0);
    if (!finite(start) || start.z < ground_world_z) return std::nullopt;
    const Vec3 vertical_landing{start.x, start.y, ground_world_z};
    const auto fit = [&](const Vec3& landing, double arrival_s,
                         SwingJointProfile profile) -> std::optional<RateFeasibleSwing> {
        const WaveWorldDeparture path{start, start, landing};
        const auto end = reachableAt(brake, landing, geometry, arrival_s);
        if (!end) return std::nullopt;

        auto previous = issued;
        double previous_s = 0.0;
        for (int tick = 1; previous_s < remaining_s; ++tick) {
            const double time_s = std::min(tick * dt_s, remaining_s);
            const auto point = path.point(time_s, 0.0, 0.0, arrival_s, true, profile);
            const auto next = reachableAt(brake, point, geometry, time_s);
            if (!next) return std::nullopt;
            const auto travel = swingJointTravelTime(previous, *next, geometry, rate_scale);
            if (!travel || *travel > time_s - previous_s + 1e-9) return std::nullopt;
            previous_s = time_s;
            previous = *next;
        }
        return RateFeasibleSwing{issued, issued, *end, 0.0, arrival_s, motion_s, 0.0,
                                profile, path};
    };
    const auto earliest = [&](const Vec3& landing) -> std::optional<RateFeasibleSwing> {
        // The slot is an absolute bound. Arrive early when the directional
        // rate budget allows it, so the plant can settle into contact.
        for (int tick = 1; ; ++tick) {
            const double arrival_s = std::min(tick * dt_s, latest_arrival_s);
            for (const auto profile : {SwingJointProfile::Smoothstep, SwingJointProfile::TrapezoidalVelocity}) {
                if (const auto plan = fit(landing, arrival_s, profile)) return plan;
            }
            if (arrival_s >= latest_arrival_s) return std::nullopt;
        }
    };
    if (const auto vertical = earliest(vertical_landing)) return vertical;

    // Intersect the landing plane with the arc at the currently issued
    // tibia angle. A nearest-XY projection can force the leg near full
    // extension, spending rate on the tibia as the foot descends. This
    // endpoint preserves the bend and turns the femur toward the floor.
    const auto joints = geometry.servo.toJointAngles(issued).joint_state;
    const double coxa = joints[COXA].pos_rad.value + legFrameYawRad(geometry);
    const double tibia = joints[TIBIA].pos_rad.value;
    const Vec3 radial{std::cos(coxa), std::sin(coxa), 0.0};
    const Vec3 femur_base = geometry.bodyCoxaOffset + radial * geometry.coxaLength.value;
    const Vec3 origin = brake.toWorld(femur_base, latest_arrival_s);
    const Vec3 radial_world = brake.toWorld(femur_base + radial, latest_arrival_s) - origin;
    const Vec3 up_world = brake.toWorld(femur_base + Vec3{0, 0, 1}, latest_arrival_s) - origin;
    const double radius = std::hypot(geometry.femurLength.value +
        geometry.tibiaLength.value * std::cos(tibia), geometry.tibiaLength.value * std::sin(tibia));
    const double height_span = radius * std::hypot(radial_world.z, up_world.z);
    const double height_delta = ground_world_z - origin.z;
    if (!(height_span > 0.0 && std::abs(height_delta) <= height_span)) return std::nullopt;

    const double angle = std::asin(height_delta / height_span) -
        std::atan2(radial_world.z, up_world.z);
    if (!(std::cos(angle) >= 0.0)) return std::nullopt;
    Vec3 nearer = origin + (radial_world * std::cos(angle) + up_world * std::sin(angle)) * radius;
    nearer.z = ground_world_z;
    return earliest(nearer);
}

bool supportExchangeTimingTraceEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_WAVE_MOTION_SHADOW");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

void traceSupportExchangeTiming(const SupportExchangeTimingPreview& preview,
    const RateFeasibleSwing& plan, const LegState& measured,
    const LegGeometry& leg, const Vec3& world_up_body) {
    if (!supportExchangeTimingTraceEnabled()) return;
    const auto flight = forecastSwingContact(plan, measured, leg, world_up_body,
        preview.ground_projection_m, preview.dt_s, preview.ascent_wait_s, preview.landing_window_s);
    std::fprintf(stderr,
        "{\"kind\":\"support_exchange_timing_preview\",\"schema_version\":1,"
        "\"time_us\":%llu,\"sample_id\":%llu,\"gait\":\"%s\",\"leg\":%d,\"receiving_mask\":%u,"
        "\"support_s\":%.9g,\"support_limit\":%d,\"support_leg\":%d,"
        "\"braked_support_s\":%.9g,\"following_leg\":%d,\"following_support_s\":%.9g,"
        "\"slot_s\":%.9g,\"landing_window_s\":%.9g,\"preparation_s\":%.9g,\"valid_forecast\":%s,"
        "\"predicted_peak_clearance_m\":%.9g,\"predicted_clearance_s\":%.9g,\"predicted_plane_band_s\":%.9g}\n",
        static_cast<unsigned long long>(preview.time.value), static_cast<unsigned long long>(preview.sample_id),
        preview.gait == GaitType::WAVE ? "WAVE" : "TRIPOD", preview.leg, preview.receiving_mask,
        preview.support.duration_s, static_cast<int>(preview.support.limit), preview.support.limiting_leg,
        preview.braked_support ? preview.braked_support->duration_s : -1.0,
        preview.following_leg, preview.following_support_s.value_or(-1.0),
        plan.duration_s, preview.landing_window_s, preview.preparation_s, flight ? "true" : "false",
        flight ? flight->peak_clearance_m : 0.0, flight ? flight->clearance_s.value_or(-1.0) : -1.0,
        flight ? flight->return_to_plane_band_s.value_or(-1.0) : -1.0);
}

void projectWaveSupportToGravityPlane(SupportAssessment& support, const RobotState& state,
                                      const HexapodGeometry& geometry) {
    const SupportExchangePose pose{{}, state.body_twist_state.twist_pos_rad, {}, {}};
    LegFK fk;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (support.support_point_source[leg] != SupportPointSource::JointFk) continue;
        const Vec3 body = fk.footInBodyFrame(state.leg_states[leg], geometry.legGeometry[leg]).pos_body_m;
        const Vec3 horizontal = pose.toWorld(body, 0.0);
        support.foot_xy_body_m[leg] = {horizontal.x, horizontal.y};
    }
    const auto& com = support.projected_com_xy_m;
    const Vec3 horizontal_com = pose.toWorld({com.x, com.y, 0.0}, 0.0);
    support.projected_com_xy_m = {horizontal_com.x, horizontal_com.y};
}

WaveSupportForecast forecastWaveSupport(const SupportExchangePose& pose,
                                        const std::array<LegGeometry, kNumLegs>& legs,
                                        const std::array<int, 3>& support_legs,
                                        const std::array<Vec3, 3>& anchors_world,
                                        const Vec3& projected_com_body_m,
                                        double max_s, double margin_m, double inset_m, double start_s,
                                        WaveSupportProjection projection) {
    return forecastFixedWaveSupport(
        [&](const Vec3& foot, double time_s) { return pose.toBody(foot, time_s); },
        legs, support_legs, anchors_world, projected_com_body_m, max_s, margin_m, inset_m, start_s, false,
        projection == WaveSupportProjection::GravityPlane ? &pose : nullptr);
}

WaveSupportForecast forecastRecoveringWaveSupport(const SupportExchangePose& pose,
    const std::array<LegGeometry, kNumLegs>& legs, const std::array<int, 3>& support_legs,
    const std::array<Vec3, 3>& anchors_world, const Vec3& projected_com_body_m,
    double max_s, double margin_m, double inset_m) {
    return forecastFixedWaveSupport(
        [&](const Vec3& foot, double time_s) { return pose.toBody(foot, time_s); },
        legs, support_legs, anchors_world, projected_com_body_m, max_s, margin_m, inset_m, 0.0, true);
}

WaveSupportForecast forecastBrakedSupport(const SupportExchangePose& pose,
    const std::array<LegGeometry, kNumLegs>& legs, const std::array<int, 3>& support_legs,
    const std::array<Vec3, 3>& anchors_world, const Vec3& projected_com_body_m,
    double max_s, double margin_m, double inset_m, double response_s) {
    if (!(response_s > 0.0 && std::isfinite(response_s))) return {};
    auto braked = pose;
    braked.brake_response_s = response_s;
    return forecastWaveSupport(braked, legs, support_legs, anchors_world,
        projected_com_body_m, max_s, margin_m, inset_m);
}

std::optional<FixedFootTravelForecast> forecastFixedFootTravel(const SupportExchangePose& pose,
    const LegGeometry& leg, const LegState& issued, const Vec3& anchor_world,
    double horizon_s, double dt_s, double rate_scale) {
    if (!(dt_s >= .001 && dt_s < .05 && horizon_s >= dt_s && horizon_s <= 1.0)) {
        return std::nullopt;
    }
    auto previous = reachableAt(pose, anchor_world, leg, 0.0);
    if (!previous) return std::nullopt;
    const auto alignment = swingJointTravelTime(issued, *previous, leg, rate_scale);
    if (!alignment) return std::nullopt;

    FixedFootTravelForecast forecast{};
    forecast.initial_alignment_s = *alignment;
    const int ticks = static_cast<int>(std::ceil(horizon_s / dt_s));
    for (int tick = 1; tick <= ticks; ++tick) {
        const double time_s = std::min(horizon_s, tick * dt_s);
        const double interval_s = time_s - forecast.reachable_s;
        if (interval_s <= 1e-9) {
            forecast.reachable_s = time_s;
            break;
        }
        const auto next = reachableAt(pose, anchor_world, leg, time_s);
        if (!next) break;
        const auto travel = swingJointTravelTime(*previous, *next, leg, rate_scale);
        if (!travel) return std::nullopt;
        const double rate_fraction = *travel / interval_s;
        if (rate_fraction > forecast.peak_rate_fraction) {
            forecast.peak_rate_fraction = rate_fraction;
            forecast.peak_rate_at_s = time_s;
            for (int joint = 0; joint < kJointsPerLeg; ++joint) {
                forecast.peak_joint_delta_rad[joint] =
                    next->joint_state[joint].pos_rad.value - previous->joint_state[joint].pos_rad.value;
            }
        }
        if (*travel > interval_s + 1e-9 && !forecast.first_over_rate_s) {
            forecast.first_over_rate_s = time_s;
        }
        previous = next;
        forecast.reachable_s = time_s;
    }
    return forecast;
}

WaveApproachPlan planWaveApproach(const WaveApproachRequest& request,
                                  const HexapodGeometry& geometry) {
    using Limit = WaveApproachPlan::Limit;
    WaveApproachPlan result;
    if (request.donor < 0 || request.donor >= kNumLegs ||
        !(request.dt_s >= .001 && request.dt_s < .05) ||
        !(request.rate_scale > 0.0 && request.rate_scale <= 1.0) ||
        !finite(request.touchdown_world) || !finite(request.projected_com_body_m)) return result;

    const auto donor_bit = 1u << request.donor;
    if (!(request.stance_mask & donor_bit) || !request.plants[request.donor]) return result;
    const double confirm_s = WaveStepExecutor::landingConfirmationReserveS(request.dt_s);
    if (!(request.remaining_s >= request.dt_s &&
          request.remaining_s <= WaveStepExecutor::kMaximumSwingS)) {
        result.limit = Limit::Window;
        return result;
    }

    const bool swing_time_fits = request.remaining_s - confirm_s > 6.0 * request.dt_s;
    // Use issued anchors to budget changes in command. Use measured anchors
    // for support geometry, so tracking error cannot manufacture margin.
    unsigned travel_ok = 0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto bit = 1u << leg;
        if (!(request.stance_mask & bit) || !request.plants[leg]) continue;
        const auto& geometry_leg = geometry.legGeometry[leg];
        const auto& foot = *request.plants[leg];
        const auto issued_anchor = request.brake.toWorld(
            LegFK{}.footInBodyFrame(foot.issued, geometry_leg).pos_body_m, 0.0);
        const auto travel = forecastFixedFootTravel(request.brake, geometry_leg, foot.issued,
            issued_anchor, request.remaining_s, request.dt_s, request.rate_scale);
        if (travel && travel->reachable_s >= request.remaining_s && !travel->first_over_rate_s &&
            travel->initial_alignment_s <= request.dt_s) travel_ok |= bit;
    }

    unsigned flight_mask = 0;
    for (auto offered = request.loaded_triangles; offered; offered &= offered - 1) {
        const unsigned mask = std::countr_zero(offered);
        if (std::popcount(mask) != 3 || (mask & travel_ok) != mask) continue;
        std::array<int, 3> legs{};
        std::array<Vec3, 3> anchors{};
        std::size_t index = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!(mask & (1u << leg))) continue;
            legs[index] = leg;
            anchors[index++] = request.plants[leg]->planted_world;
        }
        if (!result.brake_mask && travel_ok == request.stance_mask) {
            const auto support = forecastRecoveringWaveSupport(request.brake, geometry.legGeometry,
                legs, anchors, request.projected_com_body_m, request.remaining_s, request.margin_m,
                request.inset_m);
            if (support.duration_s >= request.remaining_s) result.brake_mask = mask;
        }
        if (swing_time_fits && request.donor_unloaded && !request.flight_in_progress &&
            !flight_mask && !(mask & donor_bit) &&
            (travel_ok & ~donor_bit) == (request.stance_mask & ~donor_bit)) {
            const auto support = forecastWaveSupport(request.brake, geometry.legGeometry,
                legs, anchors, request.projected_com_body_m, request.remaining_s, request.margin_m,
                request.inset_m);
            if (support.duration_s >= request.remaining_s) flight_mask = mask;
        }
    }

    if (!swing_time_fits) {
        result.limit = Limit::Window;
        return result;
    }
    if (!request.donor_unloaded) {
        result.limit = result.brake_mask ? Limit::DonorLoad : Limit::BrakeSupport;
        return result;
    }
    if (request.flight_in_progress) {
        result.limit = Limit::FlightInProgress;
        return result;
    }
    if (!flight_mask) {
        result.limit = Limit::FlightSupport;
        return result;
    }
    const auto& donor = *request.plants[request.donor];
    result.swing = fitWaveWorldDeparture(request.brake, geometry.legGeometry[request.donor],
        donor.issued, donor.measured, request.touchdown_world, request.remaining_s - confirm_s,
        confirm_s, request.dt_s, request.rate_scale);
    result.limit = result.swing ? Limit::None : Limit::SwingFit;
    if (result.swing) result.flight_mask = flight_mask;
    return result;
}

WaveAlternateSupportPlan planWaveAlternateSupport(
    const WaveAlternateSupportRequest& request, const HexapodGeometry& geometry) {
    WaveAlternateSupportPlan best{};
    if (request.replace_leg < 0 || request.replace_leg >= kNumLegs ||
        std::popcount(request.primary_mask) != 3 ||
        !(request.primary_mask & (1u << request.replace_leg)) ||
        !(request.margin_m >= 0.0 && request.inset_m >= 0.0) ||
        !std::isfinite(request.margin_m + request.inset_m) ||
        !(request.supported_s >= 0.0 && request.supported_s <= 1.0) ||
        !(request.clearance_reserve_m >= 0.0 && std::isfinite(request.clearance_reserve_m))) return best;

    struct SupportEdge {
        Vec3 inward;
        double distance{};
    };
    std::array<SupportEdge, 6> edges{};
    const Vec3 com = request.pose.toWorld(request.projected_com_body_m, 0.0);
    if (!finite(com)) return best;
    const auto dot = [](const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y; };
    const auto triangle_edges = [&](unsigned mask, std::size_t first) {
        std::array<Vec3, 3> points{};
        std::size_t n = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!(mask & (1u << leg))) continue;
            if (!request.feet[leg] || !finite(request.feet[leg]->planted_world)) return false;
            points[n++] = request.feet[leg]->planted_world;
        }
        if (n != points.size()) return false;
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Vec3& a = points[i];
            const Vec3 edge = points[(i + 1) % points.size()] - a;
            const double length = std::hypot(edge.x, edge.y);
            if (!(length > 1e-9)) return false;
            Vec3 normal{-edge.y / length, edge.x / length, 0.0};
            if (dot(normal, points[(i + 2) % points.size()] - a) < 0.0) normal = normal * -1.0;
            edges[first + i] = {normal, request.margin_m + request.inset_m - dot(normal, com - a)};
        }
        return true;
    };
    if (!triangle_edges(request.primary_mask, 0) ||
        std::any_of(edges.begin(), edges.begin() + 3, [](const SupportEdge& e) { return e.distance > 1e-9; })) {
        return best;
    }

    // Project the swept COM into each support edge. Intersect the resulting
    // half-planes before choosing a body translation. A point on the static
    // overlap boundary is insufficient when the body is still moving.
    const auto reserve_trajectory = [&](std::size_t first) {
        if (request.supported_s <= 0.0) return;
        const double sample_s = std::clamp(request.dt_s, .001, .020);
        for (std::size_t index = first; index < first + 3; ++index) {
            auto& edge = edges[index];
            double outside_m = 0.0;
            for (int sample = 1; ; ++sample) {
                const double time_s = std::min(request.supported_s, sample * sample_s);
                const Vec3 drift = request.pose.toWorld(request.projected_com_body_m, time_s) - com;
                outside_m = std::max(outside_m, -dot(edge.inward, drift));
                if (time_s == request.supported_s) break;
            }
            edge.distance += outside_m + request.clearance_reserve_m;
        }
    };
    reserve_trajectory(0);

    constexpr unsigned kFeet = (1u << kNumLegs) - 1u;
    const unsigned eligible = request.eligible_mask & kFeet & ~(1u << request.replace_leg);
    double best_distance = std::numeric_limits<double>::infinity();
    for (unsigned mask = eligible; mask; mask = (mask - 1) & eligible) {
        if (std::popcount(mask) != 3 || !triangle_edges(mask, 3)) continue;
        reserve_trajectory(3);
        std::optional<Vec3> shift;
        const auto consider = [&](const Vec3& candidate) {
            if (!finite(candidate) || (shift && dot(candidate, candidate) >= dot(*shift, *shift))) return;
            for (const auto& edge : edges) {
                if (dot(edge.inward, candidate) < edge.distance - 1e-9) return;
            }
            shift = candidate;
        };
        // The closest point of the convex overlap is the origin, an edge
        // projection or a vertex formed by two of the inset support lines.
        consider({});
        for (std::size_t i = 0; i < edges.size(); ++i) {
            const auto& a = edges[i];
            consider(a.inward * a.distance);
            for (std::size_t j = i + 1; j < edges.size(); ++j) {
                const auto& b = edges[j];
                const double det = a.inward.x * b.inward.y - a.inward.y * b.inward.x;
                if (std::abs(det) <= 1e-9) continue;
                consider({(a.distance * b.inward.y - b.distance * a.inward.y) / det,
                          (b.distance * a.inward.x - a.distance * b.inward.x) / det, 0.0});
            }
        }
        if (!shift) continue;

        using Limit = WaveAlternateSupportPlan::Limit;
        const bool time_fits = request.preparation_s >= request.dt_s && request.preparation_s <= 1.0 &&
            request.dt_s >= .001 && request.dt_s < .05;
        const auto check_shift = [&](const Vec3& displacement) -> std::pair<Limit, int> {
            if (!time_fits) return {Limit::Time, -1};
            auto transfer = request.pose;
            transfer.velocity_world = displacement * (1.0 / request.preparation_s);
            transfer.angular_rate_body = {};
            transfer.brake_response_s = 0.0;
            auto following = request.pose;
            following.origin_world = following.origin_world + displacement;
            LegFK fk;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                if (!((mask | request.primary_mask) & (1u << leg))) continue;
                const auto& foot = *request.feet[leg];
                const auto& geo = geometry.legGeometry[leg];
                // Physical anchors define the support polygon. The issued
                // anchors preserve command continuity through the transfer.
                const auto issued_anchor = request.pose.toWorld(
                    fk.footInBodyFrame(foot.issued, geo).pos_body_m, 0.0);
                const auto fit = forecastFixedFootTravel(transfer, geo, foot.issued, issued_anchor,
                    request.preparation_s, request.dt_s, request.rate_scale);
                if (!fit || fit->reachable_s < request.preparation_s) return {Limit::Reach, leg};
                if (fit->first_over_rate_s) return {Limit::Rate, leg};
                if (request.supported_s > 0.0) {
                    const auto next = reachableAt(following, issued_anchor, geo, 0.0);
                    if (!next) return {Limit::Reach, leg};
                    const auto hold = forecastFixedFootTravel(following, geo, *next, issued_anchor,
                        request.supported_s, request.dt_s, request.rate_scale);
                    if (!hold || hold->reachable_s < request.supported_s) return {Limit::Reach, leg};
                    if (hold->first_over_rate_s) return {Limit::Rate, leg};
                }
            }
            if (request.supported_s > 0.0) {
                for (const unsigned triangle : {request.primary_mask, mask}) {
                    std::array<int, 3> legs{};
                    std::array<Vec3, 3> anchors{};
                    std::size_t index = 0;
                    for (int leg = 0; leg < kNumLegs; ++leg) {
                        if (!(triangle & (1u << leg))) continue;
                        legs[index] = leg;
                        anchors[index++] = request.feet[leg]->planted_world;
                    }
                    const auto support = forecastWaveSupport(following, geometry.legGeometry, legs, anchors,
                        request.projected_com_body_m, request.supported_s, request.margin_m, request.inset_m,
                        0.0, WaveSupportProjection::GravityPlane);
                    if (support.duration_s < request.supported_s) {
                        const auto binding = support.limit == WaveSupportForecast::Limit::Margin
                            ? Limit::MissingOverlap : Limit::Reach;
                        return {binding, support.limiting_leg};
                    }
                }
            }
            return {Limit::None, -1};
        };
        auto [limit, limiting_leg] = check_shift(*shift);
        if (limit == Limit::Reach && std::isfinite(request.maximum_body_drop_m) &&
            request.maximum_body_drop_m > 0.0) {
            // With fixed stance feet, reducing body height can free the
            // reach needed for the planar overlap. Use the caller's height
            // allowance and validate the whole path at the same joint rates.
            const Vec3 lowered{shift->x, shift->y, -request.maximum_body_drop_m};
            if (check_shift(lowered).first == Limit::None) {
                *shift = lowered;
                limit = Limit::None;
                limiting_leg = -1;
            }
        }
        const bool fits = limit == Limit::None;
        const double distance = dot(*shift, *shift);
        if ((!best.preparation_fits && fits) ||
            (best.preparation_fits == fits && distance < best_distance)) {
            best = {mask, *shift, fits, limit, limiting_leg};
            best_distance = distance;
        }
    }
    return best;
}

std::optional<WaveMotionPreview> previewWaveMotion(const RobotState& robot,
    const GaitState& gait, const SafetyState& safety, SupportAssessment support,
    const HexapodGeometry& geometry, const BodyTwist& request, double dt_s) {
    const auto& motion = robot.body_twist_state;
    if (!robot.valid || !robot.bus_ok || !robot.has_body_twist_state ||
        !robot.has_foot_contact_observation || !robot.has_foot_normal_impulse ||
        !(dt_s >= .001 && dt_s < .05) || !(gait.duty_factor > 0.0 && gait.duty_factor < 1.0) ||
        !(gait.swing_duration_s > 0.0 && std::isfinite(gait.swing_duration_s)) ||
        !finite(motion.body_trans_m) || !finite(motion.twist_pos_rad) || !finite(motion.body_trans_mps) ||
        !finite(motion.twist_vel_radps) || !finite(request.linear_mps) || !finite(request.angular_radps)) {
        return std::nullopt;
    }
    constexpr double preparation_s = 2.0 / hexapod_dynamics::kServoOmegaN;
    constexpr double landing_s = WaveStepExecutor::kLandingGraceS;
    const double cycle_s = gait.swing_duration_s / (1.0 - gait.duty_factor);
    WaveMotionPreview preview{};
    preview.lead_s = WaveStepExecutor::kMaximumSwingS;
    const Mat3 rotation = Mat3::rotZ(motion.twist_pos_rad.z) * Mat3::rotY(motion.twist_pos_rad.y) *
        Mat3::rotX(motion.twist_pos_rad.x);
    const SupportExchangePose pose{motion.body_trans_m, motion.twist_pos_rad,
                                   rotation * motion.body_trans_mps.raw(), motion.twist_vel_radps};
    std::array<Vec3, kNumLegs> anchors{};
    support.foot_xy_body_m = support.actual_foot_xy_body_m;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const double normal = robot.foot_normal_impulse_ns[leg] / dt_s;
        const double phase = gait.phase[leg];
        const bool scheduled_stance = gait.in_stance[leg] && phase >= 0.0 && phase < gait.duty_factor;
        support.effective_support[leg] = scheduled_stance && safety.leg_enabled[leg] &&
            robot.foot_contacts[leg] && std::isfinite(normal) && waveSwingFootLoaded(true, normal, true) &&
            support.support_point_source[leg] == SupportPointSource::JointFk &&
            robot.joint_state_quality[leg].position_valid &&
            robot.joint_state_quality[leg].source == JointStateSource::Simulated;
        if (!support.effective_support[leg]) continue;
        const Vec3 toe = LegFK{}.footInBodyFrame(robot.leg_states[leg], geometry.legGeometry[leg]).pos_body_m;
        if (!finite(toe)) {
            support.effective_support[leg] = false;
            continue;
        }
        anchors[leg] = pose.toWorld(toe, 0.0);
        const double lead_s = (gait.duty_factor - phase) * cycle_s;
        if (lead_s < preview.lead_s) {
            preview.donor = leg;
            preview.lead_s = lead_s;
        }
    }
    if (preview.donor < 0) return std::nullopt;

    // Preparation can overlap the time to nominal release. The minimum
    // window is an actuator lower bound, not a fitted path.
    const double earliest_s = std::max(preparation_s, preview.lead_s);
    preview.minimum_support_s = earliest_s + waveSwingActuatorBudgetS() + landing_s + dt_s;
    preview.nominal_support_s = earliest_s + std::min(gait.swing_duration_s, WaveStepExecutor::kMaximumSwingS)
        + landing_s + dt_s;
    const double horizon_s = std::min(1.0, std::max(preview.minimum_support_s, preview.nominal_support_s));
    const LocomotionStabilityConfig policy{};
    const double tilt = std::hypot(motion.twist_pos_rad.x, motion.twist_pos_rad.y);
    const double margin = policy.min_margin_required_m + std::clamp(0.04 * tilt, 0.0, 0.05);
    const Vec3 com{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
    const auto triangle = [&](const WaveReceivingGroup& group) {
        return std::array{anchors[group.legs[0]], anchors[group.legs[1]], anchors[group.legs[2]]};
    };
    const auto baseline = [&](const WaveReceivingGroup& group) {
        return forecastWaveSupport(pose, geometry.legGeometry, group.legs, triangle(group), com,
                                   horizon_s, margin, policy.support_inset_m);
    };
    const auto group = selectWaveReceivingGroup(support, preview.donor, -1, margin, policy.support_inset_m,
        [&](const WaveReceivingGroup& candidate) { return baseline(candidate).duration_s; });
    if (!group) return preview;
    preview.receivers = group->legs;
    preview.scheduled_support_s = horizon_s;
    for (int leg : preview.receivers) {
        preview.scheduled_support_s = std::min(preview.scheduled_support_s,
            (gait.duty_factor - gait.phase[leg]) * cycle_s);
    }
    preview.measured_twist = baseline(*group);
    const auto settling = [&](double planar_scale) {
        const Vec3 velocity = rotation * Vec3{planar_scale * request.linear_mps.x,
            planar_scale * request.linear_mps.y, request.linear_mps.z};
        const Vec3 angular = request.angular_radps;
        // First-order command tracking as a comparison hypothesis. Integrate
        // from the measured rates so a candidate cannot stop instantaneously.
        const auto sample = [&](const Vec3& foot, double time_s) {
            return forecastIssuedPose(pose, velocity, angular, time_s).toBody(foot, 0.0);
        };
        return forecastFixedWaveSupport(sample, geometry.legGeometry, group->legs, triangle(*group),
                                       com, horizon_s, margin, policy.support_inset_m, 0.0);
    };
    preview.settling_to_request = settling(1.0);
    preview.settling_to_half_planar_request = settling(0.5);
    return preview;
}

Vec3 proposeWaveSupportBodyShift(const SupportExchangePose& pose,
                                const std::array<LegGeometry, kNumLegs>& legs,
                                const std::array<int, 3>& support_legs,
                                const std::array<Vec3, 3>& anchors_world,
                                const Vec3& projected_com_body_m,
                                double margin_m, double inset_m, double max_shift_m) {
    if (!(max_shift_m > 0 && std::isfinite(max_shift_m))) return {};
    const auto reserve = [&](const SupportExchangePose& proposed) {
        double minimum = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < support_legs.size(); ++i) {
            const int leg = support_legs[i];
            if (leg < 0 || leg >= kNumLegs) return -std::numeric_limits<double>::infinity();
            const double margin = reachMarginM(legs[leg], proposed.toBody(anchors_world[i], 0.0));
            if (!std::isfinite(margin)) return -std::numeric_limits<double>::infinity();
            minimum = std::min(minimum, margin - foot_reachability::kPlanningInsetM);
        }
        return minimum;
    };
    auto hold = pose;
    hold.velocity_world = {};
    hold.angular_rate_body = {};
    double best_reserve = reserve(hold);
    if (!(best_reserve >= 0.0 && best_reserve < foot_reachability::kPlanningInsetM)) return {};
    Vec3 best{};
    constexpr std::array<double, 2> fractions{0.5, 1.0};
    for (double fraction : fractions) {
        constexpr int kDirections = 16;
        for (int i = 0; i < kDirections; ++i) {
            const double angle = 2.0 * std::acos(-1.0) * i / kDirections;
            const Vec3 shift{fraction * max_shift_m * std::cos(angle),
                             fraction * max_shift_m * std::sin(angle), 0.0};
            auto moved = hold;
            moved.origin_world = hold.origin_world + shift;
            const double candidate = reserve(moved);
            if (candidate <= best_reserve) continue;
            // Check the shifted hull and IK as well as the annulus.
            if (forecastWaveSupport(moved, legs, support_legs, anchors_world, projected_com_body_m,
                    .020, margin_m, inset_m).limit != WaveSupportForecast::Limit::None) continue;
            best_reserve = candidate;
            best = shift;
        }
        if (best_reserve >= foot_reachability::kPlanningInsetM) break;
    }
    return best;
}

double forecastFollowingWaveSupport(const SupportExchangePose& pose, const HexapodGeometry& geometry,
                                     const std::array<std::optional<Vec3>, kNumLegs>& anchors_world,
                                     int landing_leg, int next_donor, const Vec3& projected_com_body_m,
                                     double start_s, double max_s, double margin_m, double inset_m) {
    if (landing_leg < 0 || landing_leg >= kNumLegs || landing_leg == next_donor ||
        !anchors_world[landing_leg]) return 0.0;
    double best_s = 0.0;
    for (int a = 0; a < kNumLegs; ++a) {
        if (a == landing_leg || a == next_donor || !anchors_world[a]) continue;
        for (int b = a + 1; b < kNumLegs; ++b) {
            if (b == landing_leg || b == next_donor || !anchors_world[b]) continue;
            const auto horizon = forecastWaveSupport(pose, geometry.legGeometry, {landing_leg, a, b},
                {*anchors_world[landing_leg], *anchors_world[a], *anchors_world[b]},
                projected_com_body_m, max_s, margin_m, inset_m, start_s);
            best_s = std::max(best_s, horizon.duration_s);
            if (best_s == max_s) return best_s;
        }
    }
    return best_s;
}

namespace {

struct WaveSupportWindow {
    std::array<int, 3> supports;
    double support_s{};
};

std::optional<WaveSupportWindow> commonWaveSupport(
    const std::array<std::optional<Vec3>, kNumLegs>& measured_anchors,
    const std::array<std::optional<Vec3>, kNumLegs>& issued_anchors,
    int excluded, const SupportExchangePose& measured, const auto& to_issued_body,
    const HexapodGeometry& geometry, const Vec3& com, double start_s, double horizon_s,
    double margin_m, double inset_m, int also_excluded = -1) {
    std::optional<WaveSupportWindow> result;
    for (int a = 0; a < kNumLegs; ++a) {
        if (a == excluded || a == also_excluded || !measured_anchors[a] || !issued_anchors[a]) continue;
        for (int b = a + 1; b < kNumLegs; ++b) {
            if (b == excluded || b == also_excluded || !measured_anchors[b] || !issued_anchors[b]) continue;
            for (int c = b + 1; c < kNumLegs; ++c) {
                if (c == excluded || c == also_excluded || !measured_anchors[c] || !issued_anchors[c]) continue;
                const std::array contacts{a, b, c};
                const auto measured_support = forecastWaveSupport(measured, geometry.legGeometry, contacts,
                    {*measured_anchors[a], *measured_anchors[b], *measured_anchors[c]},
                    com, horizon_s, margin_m, inset_m, start_s);
                if (result && measured_support.duration_s <= result->support_s) continue;
                const auto issued_support = forecastFixedWaveSupport(to_issued_body, geometry.legGeometry, contacts,
                    {*issued_anchors[a], *issued_anchors[b], *issued_anchors[c]},
                    com, horizon_s, margin_m, inset_m, start_s);
                const double supported_s = std::min(measured_support.duration_s, issued_support.duration_s);
                if (!result || supported_s > result->support_s) {
                    result = WaveSupportWindow{contacts, supported_s};
                }
                if (supported_s >= horizon_s) return result;
            }
        }
    }
    return result;
}
} // namespace

std::optional<FollowingWaveStepFit> fitFollowingWaveStep(
    const FollowingWaveStepRequest& request, const HexapodGeometry& geometry, FollowingWaveStepBudget* budget) {
    if (budget) *budget = {};
    const int first = request.first_donor;
    const int second = request.second_donor;
    if (first < 0 || first >= kNumLegs || second < 0 || second >= kNumLegs || first == second ||
        !request.anchors_world[second] || !finite(request.first_landing_body) ||
        !std::isfinite(request.first_ground_world_z) ||
        !finite(request.second_lift_body) || !finite(request.second_landing_body) ||
        !finite(request.issued_linear_body_mps) || !finite(request.issued_angular_body_radps) ||
        !(request.dt_s >= .001 && request.dt_s < .05) ||
        !(request.landing_grace_s >= 2.0 * request.dt_s) ||
        !(request.first_arrival_s >= 0.0 && request.first_arrival_s <= request.first_loaded_s &&
          request.first_loaded_s <= request.second_release_s &&
          request.second_release_s < request.second_deadline_s && request.second_deadline_s <= 1.0)) {
        return std::nullopt;
    }

    const auto& measured = request.measured_pose;
    const Vec3 issued_world = forecastRotation(measured, 0.0) * request.issued_linear_body_mps;
    const auto issued_pose = [&](double time_s) {
        return forecastIssuedPose(measured, issued_world, request.issued_angular_body_radps, time_s);
    };
    const auto to_issued_body = [&](const Vec3& world, double time_s) {
        return issued_pose(time_s).toBody(world, 0.0);
    };
    auto observed_landing = measured.toWorld(request.first_landing_body, request.first_arrival_s);
    auto issued_landing = issued_pose(request.first_arrival_s).toWorld(request.first_landing_body, 0.0);
    observed_landing.z = issued_landing.z = request.first_ground_world_z;
    // Use the second donor during preparation and remove it only at
    // liftoff. The receiving triangle may change at that boundary.
    const double release = request.second_release_s;
    const double preparation_s = release - request.first_loaded_s;
    const double needed_s = request.second_deadline_s - release;
    const auto& legs = geometry.legGeometry;
    auto observed_anchors = request.anchors_world;
    auto issued_anchors = request.anchors_world;
    observed_anchors[first] = observed_landing;
    issued_anchors[first] = issued_landing;
    if (preparation_s > 0.0) {
        const auto preparing = commonWaveSupport(observed_anchors, issued_anchors, -1, measured, to_issued_body,
            geometry, request.projected_com_body_m, request.first_loaded_s, preparation_s,
            request.margin_m, request.inset_m);
        if (!preparing || preparing->support_s < preparation_s) return std::nullopt;
    }
    const auto result = commonWaveSupport(observed_anchors, issued_anchors, second, measured, to_issued_body,
        geometry, request.projected_com_body_m, release, needed_s, request.margin_m, request.inset_m);
    if (!result) return std::nullopt;
    const double available_s = std::min(WaveStepExecutor::kMaximumSwingS,
        result->support_s - request.landing_grace_s);
    if (budget) *budget = {result->support_s, std::max(available_s, 0.0)};
    if (!(available_s > 3.0 * request.dt_s)) return std::nullopt;

    const auto fit = [&](const Vec3& plant, const Vec3& up) {
        const auto start = LegIK::solveReachableFoot(FootTarget{plant}, legs[second]);
        if (!start) return false;
        const auto height = [&](const Vec3& point) { return point.x * up.x + point.y * up.y + point.z * up.z; };
        const double ground = height(plant);
        const Vec3 landing = request.second_landing_body + up * (ground - height(request.second_landing_body));
        return selectRateFeasibleSwing({*start, *start, request.second_lift_body, landing, up,
            ground, available_s, request.dt_s, request.rate_scale, true, .004}, legs[second], true).plan.has_value();
    };
    const auto& toe_world = *request.anchors_world[second];
    const Vec3 world_up{0, 0, 1};
    if (!fit(measured.toBody(toe_world, release), forecastRotation(measured, release).transpose() * world_up) ||
        !fit(to_issued_body(toe_world, release), forecastRotation(issued_pose(release), 0.0).transpose() * world_up)) {
        return std::nullopt;
    }
    return FollowingWaveStepFit{result->supports, result->support_s, available_s};
}

WavePairPreview previewWavePair(const SupportExchangeRequest& request, const HexapodGeometry& geometry,
    const std::array<std::optional<Vec3>, kNumLegs>& anchors_world, std::array<int, 2> donors,
    const Vec3& projected_com_body_m, const Vec3& issued_linear_body_mps, const Vec3& issued_angular_body_radps, bool reschedule) {
    using Outcome = WavePairPreview::Outcome;
    WavePairPreview preview{};
    preview.donors = donors;
    const auto [first, second] = donors;
    if (first < 0 || first >= kNumLegs || second < 0 || second >= kNumLegs || first == second ||
        !anchors_world[first] || !anchors_world[second] || !(request.duty > 0.0 && request.duty < 1.0) ||
        !(request.control_dt_s >= .001 && request.control_dt_s < .05) ||
        !(request.swing_s > 0.0 && std::isfinite(request.swing_s)) ||
        !finite(issued_linear_body_mps) || !finite(issued_angular_body_radps)) {
        return preview;
    }
    const auto& from = request.feet[first];
    const auto& follow = request.feet[second];
    if (!from.has_joint_state || !from.has_joint_velocity || !follow.has_joint_state ||
        !(from.phase >= 0.0 && from.phase < request.duty && follow.phase >= 0.0 && follow.phase < request.duty)) {
        return preview;
    }
    const double cycle_s = request.swing_s / (1.0 - request.duty);
    const double release_s = reschedule ? kWaveTrackingResponseS
        : std::max(kWaveTrackingResponseS, (request.duty - from.phase) * cycle_s);
    const double grace_s = std::min(WaveStepExecutor::kLandingGraceS,
        1.0 / hexapod_dynamics::kServoOmegaN + 2.0 * request.control_dt_s);
    const auto& pose = request.pose;
    const double tilt = std::hypot(pose.orientation.x, pose.orientation.y);
    const LocomotionStabilityConfig policy{};
    const double margin = policy.min_margin_required_m + std::clamp(.04 * tilt, 0.0, .05);
    const Vec3 issued_world = forecastRotation(pose, 0.0) * issued_linear_body_mps;
    const auto to_issued_body = [&](const Vec3& world, double time_s) {
        return forecastIssuedPose(pose, issued_world, issued_angular_body_radps, time_s).toBody(world, 0.0);
    };
    const double flight_horizon_s = std::min(1.0 - release_s, request.swing_s + grace_s);
    preview.first_release_s = release_s;
    preview.outcome = Outcome::FirstSupport;
    if (flight_horizon_s <= grace_s) return preview;
    const auto preparing = commonWaveSupport(anchors_world, anchors_world, -1, pose, to_issued_body, geometry,
        projected_com_body_m, 0.0, release_s, margin, policy.support_inset_m);
    if (!preparing || preparing->support_s < release_s) return preview;
    const auto support = commonWaveSupport(anchors_world, anchors_world, first, pose, to_issued_body, geometry,
        projected_com_body_m, release_s, flight_horizon_s, margin, policy.support_inset_m);
    if (!support) return preview;
    // Start the following load transfer during the first flight only if
    // another triangle covers that flight without either donor.
    const auto shared = commonWaveSupport(anchors_world, anchors_world, first, pose, to_issued_body, geometry,
        projected_com_body_m, release_s, flight_horizon_s, margin, policy.support_inset_m, second);
    preview.first_support_s = release_s + support->support_s;
    const double available_s = std::min({request.swing_s, WaveStepExecutor::kMaximumSwingS,
                                       support->support_s - grace_s});
    if (!(available_s > 3.0 * request.control_dt_s)) return preview;
    preview.outcome = Outcome::FirstTravel;

    const auto& leg = geometry.legGeometry[first];
    const auto release_pose = forecastIssuedPose(pose, issued_world, issued_angular_body_radps, release_s);
    const Vec3 first_anchor = release_pose.toBody(*anchors_world[first], 0.0);
    const auto issued_start = LegIK::solveReachableFoot(FootTarget{first_anchor}, leg);
    const auto measured_start = LegIK::solveReachableFoot(
        FootTarget{pose.toBody(*anchors_world[first], release_s)}, leg);
    if (!issued_start || !measured_start) return preview;
    const auto issued_travel = swingJointTravelTime(from.issued, *issued_start, leg, request.rate_scale);
    const auto measured_travel = swingJointTravelTime(from.measured, *measured_start, leg, request.rate_scale);
    if (!issued_travel || !measured_travel || std::max(*issued_travel, *measured_travel) > release_s) return preview;

    const Vec3 up = forecastRotation(release_pose, 0.0).transpose() * Vec3{0, 0, 1};
    const auto height = [&](const Vec3& point) { return point.x * up.x + point.y * up.y + point.z * up.z; };
    const double ground = height(first_anchor);
    const Vec3 landing = from.nominal_landing_body + up * (ground - height(from.nominal_landing_body));

    // Explore early touchdown as well as the longest supported slot. Each
    // time uses the same servo-rate and landing reserve checks as one step.
    for (double scale : {1.0, .75, .50}) {
        const double first_swing_s = scale * available_s;
        double second_release = 0.0;
        bool prepare_while_flying = false;
        const auto following = [&](const RateFeasibleSwing& first_fit, const Vec3& predicted_landing) {
            preview.outcome = Outcome::FollowingStep;
            const double first_loaded_s = release_s + first_fit.duration_s + grace_s;
            const bool can_prepare_while_first_flies = shared &&
                shared->support_s >= first_fit.duration_s + grace_s;
            const double prepare_second_s = first_loaded_s +
                (can_prepare_while_first_flies ? 0.0 : kWaveTrackingResponseS);
            const double second_release_s = reschedule ? prepare_second_s
                : std::max(prepare_second_s, (request.duty - follow.phase) * cycle_s);
            second_release = second_release_s;
            prepare_while_flying = can_prepare_while_first_flies;
            FollowingWaveStepBudget budget;
            const auto fit = fitFollowingWaveStep({
                pose, issued_linear_body_mps, issued_angular_body_radps, anchors_world, projected_com_body_m,
                first, second, predicted_landing, anchors_world[first]->z, follow.nominal_apex_body,
                follow.nominal_landing_body, release_s + first_fit.duration_s, first_loaded_s, second_release_s,
                std::min(1.0, second_release_s + request.swing_s + grace_s), grace_s, request.control_dt_s,
                request.rate_scale, margin, policy.support_inset_m
            }, geometry, &budget);
            if (budget.available_s > preview.best_following_budget.available_s ||
                (budget.available_s == preview.best_following_budget.available_s &&
                 budget.support_s > preview.best_following_budget.support_s)) {
                preview.best_following_budget = budget;
            }
            return fit;
        };
        const auto score = [&](const RateFeasibleSwing& first_fit, const Vec3& landing_body) {
            const auto next = following(first_fit, landing_body);
            return next ? next->swing_s : 0.0;
        };
        const auto first_fit = selectRateFeasibleSwing({
            *issued_start, *measured_start, from.nominal_apex_body, landing, up, ground, first_swing_s,
            request.control_dt_s, request.rate_scale, true, .004
        }, leg, true, score);
        if (first_fit.plan && first_fit.following_support_s.value_or(0.0) > 0.0) {
            preview.following = following(*first_fit.plan, first_fit.predicted_landing_body);
            if (preview.following) {
                preview.outcome = Outcome::Complete;
                preview.first_swing_s = first_fit.plan->duration_s;
                const auto& planned = *first_fit.plan;
                const auto issued_slot = minimumSwingSlot(from.issued, planned.lift, planned.landing, leg,
                    request.control_dt_s, request.rate_scale, planned.profile);
                const auto measured_slot = minimumSwingSlot(from.measured, planned.lift, planned.landing, leg,
                    request.control_dt_s, request.rate_scale, planned.profile);
                if (issued_slot && measured_slot) {
                    preview.first_current_slot_s = std::max(*issued_slot, *measured_slot);
                }
                preview.first_receivers = prepare_while_flying ? shared->supports : support->supports;
                preview.second_release_s = second_release;
                break;
            }
        }
    }
    return preview;
}

SupportExchangeCandidates selectSupportExchangeCandidates(const SupportExchangePreview& preview) {
    SupportExchangeCandidates selected{};
    if (preview.outgoing < 0 || preview.outgoing >= kNumLegs ||
        !std::isfinite(preview.lead_s) || preview.lead_s < 0.0) {
        return selected;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (leg == preview.outgoing) {
            continue;
        }
        const auto& foot = preview.feet[leg];
        const auto& margin = foot.support_path_min_inset_margin_m;
        selected.continuing_with_reach_reserve[leg] =
            foot.role == ExchangeSupportRole::Continuing && foot.conditional_support &&
            margin && std::isfinite(*margin) && *margin > 0.0;

        const auto& gap = foot.observed_ground_gap_m;
        const auto& eta = foot.descent_eta_s;
        selected.receivers_needing_observation[leg] =
            foot.role == ExchangeSupportRole::Receiving && !foot.observed_contact &&
            gap && std::isfinite(*gap) && *gap > 0.0 &&
            (!eta || !std::isfinite(*eta) || *eta <= 0.0 || *eta > preview.lead_s);
    }
    return selected;
}

std::array<SupportExchangePreview, 2> previewSupportExchanges(
    const SupportExchangeRequest& request, const HexapodGeometry& geometry) {
    std::array<SupportExchangePreview, 2> result{};
    if (!(request.duty > 0.0 && request.duty < 1.0) ||
        !(request.swing_s > 0.0 && std::isfinite(request.swing_s)) ||
        !finite(request.pose.origin_world) || !finite(request.pose.velocity_world) ||
        !finite(request.pose.orientation.raw()) || !finite(request.pose.angular_rate_body.raw())) {
        return result;
    }
    const double cycle_s = request.swing_s / (1.0 - request.duty);
    if (!std::isfinite(cycle_s)) {
        return result;
    }
    struct Release {
        double lead_s{std::numeric_limits<double>::infinity()};
        int leg{-1};
    };
    std::array<Release, 2> releases{};
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto& foot = request.feet[leg];
        if (!foot.enabled || !(foot.phase >= 0.0 && foot.phase < 1.0)) {
            continue;
        }
        const double lead_cycles = foot.phase < request.duty
            ? request.duty - foot.phase : 1.0 + request.duty - foot.phase;
        const Release release{lead_cycles * cycle_s, leg};
        if (release.lead_s < releases[0].lead_s) {
            releases[1] = releases[0];
            releases[0] = release;
        } else if (release.lead_s < releases[1].lead_s) {
            releases[1] = release;
        }
    }

    LegFK fk;
    for (std::size_t event = 0; event < releases.size() && releases[event].leg >= 0; ++event) {
        auto& preview = result[event];
        const auto release = releases[event];
        preview.outgoing = release.leg;
        preview.lead_s = release.lead_s;
        previewOutgoing(request, release.leg, geometry.legGeometry[release.leg], preview);
        SupportAssessment continuing{}, conditional{};
        const double swing_end_s = release.lead_s + request.swing_s;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            const auto& foot = request.feet[leg];
            if (!foot.enabled || leg == release.leg || !(foot.phase >= 0.0 && foot.phase < 1.0)) {
                continue;
            }
            const double future_phase = foot.phase + release.lead_s / cycle_s + kPhaseEpsilon;
            if (future_phase - std::floor(future_phase) >= request.duty) {
                continue;
            }
            const bool same_stance = foot.phase < request.duty && future_phase < 1.0;
            auto& status = preview.feet[leg];
            if (same_stance && foot.planted_this_stance) {
                status.role = foot.contact ? ExchangeSupportRole::Continuing : ExchangeSupportRole::Recovering;
            } else {
                status.role = ExchangeSupportRole::Receiving;
            }
            status.observed_contact = foot.contact;
            status.observed_contact_age_s = foot.observed_contact_age_s;
            const auto& world = status.role == ExchangeSupportRole::Receiving
                ? foot.landing_world : foot.planted_world;
            if (!same_stance) {
                status.scheduled_contact_s = (1.0 - foot.phase) * cycle_s;
            }
            if (!world || !finite(*world)) {
                continue;
            }
            status.target_body = request.pose.toBody(*world, release.lead_s);
            const auto& geo = geometry.legGeometry[leg];
            if (status.role == ExchangeSupportRole::Continuing && foot.resolved_stance_world) {
                status.resolved_stance_inset_horizon_s =
                    stanceInsetHorizon(request.pose, *foot.resolved_stance_world, geo, release.lead_s);
                status.observed_stance_inset_horizon_s =
                    stanceInsetHorizon(request.pose, *world, geo, release.lead_s);
            }
            const double margin = reachMarginM(geo, *status.target_body);
            if (std::isfinite(margin)) {
                status.reach_margin_m = margin;
            }
            status.support_path_min_inset_margin_m = supportPathInsetMarginM(
                request.pose, *world, geo, status.scheduled_contact_s, release.lead_s);
            if (foot.has_joint_state) {
                const Vec3 issued_toe = fk.footInBodyFrame(foot.issued, geo).pos_body_m;
                const double gap = request.pose.toWorld(issued_toe, 0.0).z - world->z;
                if (std::isfinite(gap)) {
                    status.issued_ground_gap_m = gap;
                }
            }
            if (foot.has_joint_state) {
                const Vec3 measured_toe = fk.footInBodyFrame(foot.measured, geo).pos_body_m;
                const Vec3 measured_world = request.pose.toWorld(measured_toe, 0.0);
                const double gap = measured_world.z - world->z;
                if (std::isfinite(gap)) {
                    status.observed_ground_gap_m = gap;
                }
                if (foot.has_joint_velocity && (gap > 0.0 || request.audit_shared_landing_support)) {
                    constexpr double kDerivativeDtS = 0.005;
                    LegState advanced = foot.measured;
                    for (auto& joint : advanced.joint_state) {
                        joint.pos_rad.value += kDerivativeDtS * joint.vel_radps.value;
                    }
                    const Vec3 next_toe = fk.footInBodyFrame(advanced, geo).pos_body_m;
                    const Vec3 next_world = request.pose.toWorld(next_toe, kDerivativeDtS);
                    if (request.audit_shared_landing_support) {
                        const double speed_mps = std::hypot(
                            next_world.x - measured_world.x, next_world.y - measured_world.y) / kDerivativeDtS;
                        if (std::isfinite(speed_mps)) {
                            status.observed_planar_speed_mps = speed_mps;
                        }
                    }
                    const double descent_m = gap - (next_world.z - world->z);
                    if (gap > 0.0 && std::isfinite(descent_m) && descent_m > 0.0) {
                        status.descent_eta_s = gap * kDerivativeDtS / descent_m;
                    }
                }
            }
            const auto goal = LegIK::solveReachableFoot(FootTarget{*status.target_body}, geo);
            status.reachable = goal.has_value();
            if (!goal) {
                continue;
            }
            if (foot.has_joint_state) {
                status.issued_travel_s = swingJointTravelTime(foot.issued, *goal, geo, request.rate_scale);
                status.measured_travel_s = swingJointTravelTime(foot.measured, *goal, geo, request.rate_scale);
            }
            const bool already_planted = status.role == ExchangeSupportRole::Continuing;
            if (!already_planted) {
                if (!foot.has_joint_state) {
                    continue;
                }
                // An airborne receiver must reach its landing by touchdown.
                // A recovery in the current stance has the release as its deadline.
                const double deadline_s = same_stance ? release.lead_s : status.scheduled_contact_s;
                const auto arrival_goal = same_stance ? goal : reachableAt(request.pose, world, geo, deadline_s);
                if (!arrival_goal) {
                    continue;
                }
                status.arrival_issued_travel_s = swingJointTravelTime(
                    foot.issued, *arrival_goal, geo, request.rate_scale);
                if (request.audit_shared_landing_support || request.need_measured_arrival_travel) {
                    status.arrival_measured_travel_s = swingJointTravelTime(
                        foot.measured, *arrival_goal, geo, request.rate_scale);
                }
                if (!status.arrival_issued_travel_s || *status.arrival_issued_travel_s > deadline_s ||
                    !status.support_path_min_inset_margin_m || *status.support_path_min_inset_margin_m < -1e-12) {
                    continue;
                }
            }
            status.conditional_support = true;
            const SupportPoint2 point{status.target_body->x, status.target_body->y};
            conditional.foot_xy_body_m[leg] = point;
            conditional.effective_support[leg] = true;
            if (status.role == ExchangeSupportRole::Continuing) {
                continuing.foot_xy_body_m[leg] = point;
                continuing.effective_support[leg] = true;
                const double next_lift_s = (request.duty - foot.phase) * cycle_s;
                if (next_lift_s > swing_end_s) {
                    const auto margin_through_swing =
                        supportPathInsetMarginM(request.pose, *world, geo, 0.0, swing_end_s);
                    status.continuing_through_swing = margin_through_swing &&
                        *margin_through_swing >= 0.0;
                }
            }
        }
        // Audit persistence using only already planted contacts. A future receiver
        // may help later, but cannot provide continuous support from liftoff.
        const auto continuing_count = std::count_if(preview.feet.begin(), preview.feet.end(),
            [](const ExchangeFootPreview& foot) { return foot.continuing_through_swing; });
        if (continuing_count >= 3) {
            constexpr int kHullIntervals = 8;
            double worst_margin = std::numeric_limits<double>::infinity();
            for (int sample = 0; sample <= kHullIntervals; ++sample) {
                const double time_s = std::lerp(release.lead_s, swing_end_s,
                    static_cast<double>(sample) / kHullIntervals);
                SupportAssessment persistent{};
                for (int leg = 0; leg < kNumLegs; ++leg) {
                    if (preview.feet[leg].continuing_through_swing) {
                        const Vec3 point = request.pose.toBody(*request.feet[leg].planted_world, time_s);
                        persistent.foot_xy_body_m[leg] = {point.x, point.y};
                        persistent.effective_support[leg] = true;
                    }
                }
                worst_margin = std::min(worst_margin,
                    supportPolygonClearanceExcludingLeg(persistent, release.leg, 0.0, 0.0));
            }
            preview.continuing_swing_margin_m = worst_margin;
        }
        preview.continuing_margin_m = supportPolygonClearanceExcludingLeg(continuing, release.leg, 0.0, 0.0);
        preview.conditional_margin_m = supportPolygonClearanceExcludingLeg(conditional, release.leg, 0.0, 0.0);
        previewSwingSupport(request, geometry, cycle_s, preview);
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        previewSharedLanding(request, leg, geometry, cycle_s, result);
    }
    return result;
}

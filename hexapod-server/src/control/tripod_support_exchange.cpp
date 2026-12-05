#include "tripod_support_exchange.hpp"

#include "gait_params.hpp"
#include "hexapod_dynamics_constants.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_assessment.hpp"
#include "support_exchange_preview.hpp"
#include "contact_foot_response.hpp"
#include "locomotion_stability.hpp"
#include "servo_dynamics_clamp.hpp"
#include "wave_swing_execution.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string_view>

namespace {
constexpr double kClearanceM = .002;
constexpr double kContactGraceHeightM = .001;
constexpr std::uint64_t kContactGraceUs = 20'000;
constexpr std::uint64_t kMaxSupportHoldUs = 250'000;
constexpr double kMaxReceiverWaitS = .360;
constexpr double kReserveLeadS = .300;
constexpr double kServoResponseS = 1.0 / hexapod_dynamics::kServoOmegaN;
constexpr double kLoadTransferS = 2.0 * kServoResponseS;

bool usableMeasuredSupport(const TripodSupportExchange::Sample& sample) {
    const auto& robot = sample.robot;
    const auto& pose = robot.body_twist_state;
    return sample.reserve_measured_support && sample.gait == GaitType::TRIPOD &&
        robot.valid && robot.bus_ok && robot.sample_id && robot.has_body_twist_state &&
        robot.has_foot_contact_observation && robot.has_foot_normal_impulse &&
        std::isfinite(pose.body_trans_m.x) && std::isfinite(pose.body_trans_m.y) &&
        std::isfinite(pose.body_trans_m.z) && std::isfinite(pose.twist_pos_rad.z) &&
        std::hypot(pose.twist_pos_rad.x, pose.twist_pos_rad.y) <= kWaveSwingTiltLimitRad &&
        std::isfinite(pose.body_trans_mps.x) && std::isfinite(pose.body_trans_mps.y) &&
        std::isfinite(pose.body_trans_mps.z) && std::isfinite(pose.twist_vel_radps.x) &&
        std::isfinite(pose.twist_vel_radps.y) && std::isfinite(pose.twist_vel_radps.z);
}

SupportExchangePose measuredPose(const RobotState& robot) {
    const auto& pose = robot.body_twist_state;
    const auto& angle = pose.twist_pos_rad;
    const Mat3 rotation = Mat3::rotZ(angle.z) * Mat3::rotY(angle.y) * Mat3::rotX(angle.x);
    return {pose.body_trans_m, angle, rotation * pose.body_trans_mps.raw(), pose.twist_vel_radps};
}

double footLoad(const TripodSupportExchange::Sample& sample, int leg) {
    return sample.robot.foot_normal_impulse_ns[leg] / sample.dt_s;
}

bool usableFoot(const TripodSupportExchange::Sample& sample, int leg);

bool planted(const TripodSupportExchange::Sample& sample, int leg) {
    return usableFoot(sample, leg) && sample.robot.foot_contacts[leg] &&
        std::isfinite(footLoad(sample, leg)) && footLoad(sample, leg) >= 0.0;
}


void traceMeasuredReturnTiming(const TripodSupportExchange::Sample& sample, const SupportExchangePose& pose,
    const WaveSupportForecast& forecast, const std::array<int, 3>& receivers, const WaveStepExecutor& step) {
    if (!supportExchangeTimingTraceEnabled()) return;
    unsigned receiving_mask = 0;
    for (int receiver : receivers) receiving_mask |= 1u << receiver;
    const auto& angle = pose.orientation;
    const Vec3 up = (Mat3::rotX(-angle.x) * Mat3::rotY(-angle.y)) * Vec3{0.0, 0.0, 1.0};
    const int leg = step.leg();
    traceSupportExchangeTiming({
        TimePointUs{sample.time_us}, sample.robot.sample_id, GaitType::TRIPOD, leg, receiving_mask,
        forecast, forecast, -1, std::nullopt, step.groundZ() - pose.origin_world.z,
        sample.dt_s, 0.0, WaveStepExecutor::kLandingGraceS,
    }, step.fittedPlan(), sample.robot.leg_states[leg], sample.geometry.legGeometry[leg], up);
}

void traceTripodFootTravel(const TripodSupportExchange::Sample& sample,
    const SupportExchangePose& pose, const JointTargets& issued, unsigned outgoing_mask,
    const std::array<int, 3>& receivers, double horizon_s) {
    if (!supportExchangeTimingTraceEnabled() || !sample.raw_sim_contacts) return;

    unsigned receiving_mask = 0;
    std::array<Vec3, 3> receiver_points{};
    std::array<double, 3> receiver_loads{};
    for (std::size_t i = 0; i < receivers.size(); ++i) {
        const int foot = receivers[i];
        receiving_mask |= 1u << foot;
        receiver_loads[i] = footLoad(sample, foot);
        receiver_points[i] = pose.toWorld(LegFK{}.footInBodyFrame(sample.robot.leg_states[foot],
            sample.geometry.legGeometry[foot]).pos_body_m, 0.0);
    }
    auto braked = pose;
    braked.brake_response_s = kLoadTransferS;
    const double rate_scale = walkSlewNoLoadFraction();
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (outgoing_mask & (1u << foot) || !(*sample.raw_sim_contacts)[foot] || !planted(sample, foot)) continue;
        const auto& geo = sample.geometry.legGeometry[foot];
        const Vec3 anchor = pose.toWorld(
            LegFK{}.footInBodyFrame(sample.robot.leg_states[foot], geo).pos_body_m, 0.0);
        const auto keep_moving = forecastFixedFootTravel(pose, geo, issued.leg_states[foot],
            anchor, horizon_s, sample.dt_s, rate_scale);
        const auto settle = forecastFixedFootTravel(braked, geo, issued.leg_states[foot],
            anchor, horizon_s, sample.dt_s, rate_scale);
        const auto reserve = receiving_mask & (1u << foot) ? std::nullopt :
            previewWaveStandbyLoad(receiver_points, anchor, receiver_loads, kWaveSwingReleaseLoadN);
        const FixedFootTravelForecast moving = keep_moving.value_or(FixedFootTravelForecast{});
        const auto& delta = moving.peak_joint_delta_rad;
        std::fprintf(stderr,
            "{\"kind\":\"tripod_foot_travel_preview\",\"schema_version\":1,"
            "\"sample_id\":%llu,\"time_us\":%llu,\"foot\":%d,\"outgoing_mask\":%u,\"receiving_mask\":%u,"
            "\"load_n\":%.9g,\"additional_load_n\":%.9g,\"horizon_s\":%.9g,"
            "\"initial_alignment_s\":%.9g,\"moving_reach_s\":%.9g,\"moving_peak_rate_fraction\":%.9g,"
            "\"braked_reach_s\":%.9g,\"braked_peak_rate_fraction\":%.9g,"
            "\"moving_first_over_rate_s\":%.9g,\"braked_first_over_rate_s\":%.9g,"
            "\"moving_peak_rate_at_s\":%.9g,\"moving_peak_joint_delta_rad\":[%.9g,%.9g,%.9g]}\n",
            static_cast<unsigned long long>(sample.robot.sample_id), static_cast<unsigned long long>(sample.time_us),
            foot, outgoing_mask, receiving_mask, footLoad(sample, foot), reserve ? reserve->additional_standby_load_n : -1.0,
            horizon_s, settle ? settle->initial_alignment_s : -1.0,
            keep_moving ? keep_moving->reachable_s : -1.0, keep_moving ? keep_moving->peak_rate_fraction : -1.0,
            settle ? settle->reachable_s : -1.0, settle ? settle->peak_rate_fraction : -1.0,
            keep_moving ? keep_moving->first_over_rate_s.value_or(-1.0) : -1.0,
            settle ? settle->first_over_rate_s.value_or(-1.0) : -1.0,
            moving.peak_rate_at_s, delta[COXA], delta[FEMUR], delta[TIBIA]);
    }
}

bool traceExchange() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_FOOTHOLD_REACH_TRACE");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

bool usableFoot(const TripodSupportExchange::Sample& sample, int leg) {
    if (leg < 0 || leg >= kNumLegs) return false;
    const auto& quality = sample.robot.joint_state_quality[leg];
    const auto& joints = sample.robot.leg_states[leg].joint_state;
    return sample.safety.leg_enabled[leg] && quality.position_valid &&
        quality.source == JointStateSource::Simulated &&
        std::all_of(joints.begin(), joints.end(), [](const JointState& joint) {
            return std::isfinite(joint.pos_rad.value);
        });
}

double toeHeight(const TripodSupportExchange::Sample& sample, int leg) {
    const auto& body = sample.robot.body_twist_state;
    const Mat3 rotation = Mat3::rotZ(body.twist_pos_rad.z) *
        Mat3::rotY(body.twist_pos_rad.y) * Mat3::rotX(body.twist_pos_rad.x);
    const Vec3 toe = LegFK{}.footInBodyFrame(
        sample.robot.leg_states[leg], sample.geometry.legGeometry[leg]).pos_body_m;
    return body.body_trans_m.z + (rotation * toe).z;
}

void holdStance(GaitState& gait, int leg) {
    gait.phase[leg] = std::nextafter(gait.duty_factor, 0.0);
    gait.in_stance[leg] = true;
}

void requestSwing(GaitState& gait, int leg, double fraction) {
    gait.phase[leg] = gait.duty_factor +
        (1.0-gait.duty_factor) * std::clamp(fraction, .0001, .999);
    gait.in_stance[leg] = false;
}

bool authorized(const GaitState& gait, int leg) {
    return gait.support_liftoff_safe_to_lift[leg] && !gait.stability_hold_stance[leg];
}

std::optional<double> nominalSwingSlot(const TripodTravelPreview& preview,
                                      const TripodSupportExchange::Sample& sample,
                                      const JointTargets* issued, int leg) {
    if (!issued || !preview.sample_us || sample.time_us < preview.sample_us ||
        sample.time_us - preview.sample_us > 10'000) {
        return std::nullopt;
    }
    const auto& geo = sample.geometry.legGeometry[leg];
    const auto lift = LegIK::solveReachableFoot(FootTarget{preview.apex_body}, geo);
    const auto landing = LegIK::solveReachableFoot(FootTarget{preview.landing_body}, geo);
    if (!lift || !landing) return std::nullopt;
    return minimumSwingSlot(issued->leg_states[leg], *lift, *landing, geo,
        sample.dt_s, preview.rate_scale, SwingJointProfile::TrapezoidalVelocity);
}

std::optional<RateFeasibleSwing> fitCompactSwing(const TripodSupportExchange::Sample& sample,
    const LegState& start, int leg, double rate_scale, double budget_s, double landing_response_s) {
    if (!(budget_s > 0.0)) return std::nullopt;
    const auto& pose = sample.robot.body_twist_state;
    const auto& attitude = pose.twist_pos_rad;
    const Vec3 up = (Mat3::rotX(-attitude.x) * Mat3::rotY(-attitude.y)) * Vec3{0,0,1};
    const double ground = toeHeight(sample, leg) - pose.body_trans_m.z;
    const auto& geometry = sample.geometry.legGeometry[leg];
    const double flight_budget = std::min(.500, budget_s);
    const Vec3 toe = LegFK{}.footInBodyFrame(start, geometry).pos_body_m;
    const auto dot = [](const Vec3& a, const Vec3& b) { return a.x*b.x+a.y*b.y+a.z*b.z; };
    const Vec3 plant = toe + up*(ground-dot(up,toe));
    const auto land = LegIK::solveReachableFoot(FootTarget{plant}, geometry);
    if (!land) return std::nullopt;
    const Vec3 radial = plant-geometry.bodyCoxaOffset;
    const Vec3 tangent = radial-up*dot(up,radial);
    const double distance = vecNorm(tangent);
    if (!(distance > 0.0)) return std::nullopt;
    // Keep room for a loaded stance to unload and track the apex. Allocate
    // remaining time inside the same bounded slot to holding the apex.
    const double moving_budget = flight_budget-kServoResponseS;
    for (const double clearance : {.024,.018,.012}) {
        std::optional<RateFeasibleSwing> best;
        for (const double outward : {0.0,.006,.012,.018,.024,.030,.036,.042}) {
            const Vec3 point = plant + tangent*(outward/distance) + up*clearance;
            const auto apex = LegIK::solveReachableFoot(FootTarget{point}, geometry);
            if (!apex) continue;
            const auto candidate = fitRateFeasibleSwing(start, *apex, *land, geometry,
                moving_budget, sample.dt_s, rate_scale, SwingJointProfile::TrapezoidalVelocity, true);
            if (candidate && (!best || candidate->arrival_s < best->arrival_s)) best = candidate;
        }
        if (best) {
            const double dwell = std::max(0.0, flight_budget-best->arrival_s-sample.dt_s-landing_response_s);
            best->duration_s = flight_budget;
            best->descent_start_s += dwell;
            best->arrival_s += dwell;
            if (traceExchange()) {
                std::fprintf(stderr, "[tripod-compact] fit_us=%llu leg=%d slot_ms=%.3f clearance_mm=%.3f dwell_ms=%.3f\n",
                    static_cast<unsigned long long>(sample.time_us), leg, 1000.0*flight_budget,
                    1000.0*clearance, 1000.0*dwell);
            }
            return best;
        }
    }
    return std::nullopt;
}

std::optional<RateFeasibleSwing> compactSwing(const TripodTravelPreview& preview,
    const TripodSupportExchange::Sample& sample, const JointTargets* issued, int leg, double budget_s) {
    if (!issued || !preview.sample_us || sample.time_us < preview.sample_us ||
        sample.time_us - preview.sample_us > 10'000) return std::nullopt;
    return fitCompactSwing(sample, issued->leg_states[leg], leg, preview.rate_scale, budget_s, 0.0);
}
}

std::optional<TripodSupportExchange::EntrySupportPreview> TripodSupportExchange::previewEntrySupport(
    const Sample& sample, const GaitState& scheduled) {
    const int landed = sample.completed_staged_wave_leg;
    if (!sample.retain_receiver_request || !sample.reserve_tripod_group || !sample.raw_sim_contacts ||
        !(sample.dt_s > 0.0 && sample.dt_s < .05) || !usableMeasuredSupport(sample) ||
        !planted(sample, landed) || sample.safety.inhibit_motion || sample.safety.torque_cut) {
        return std::nullopt;
    }
    unsigned loaded_mask = 0u;
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (!(*sample.raw_sim_contacts)[foot] || !planted(sample, foot)) return std::nullopt;
        if (footLoad(sample, foot) > kWaveSwingReleaseLoadN) loaded_mask |= 1u << foot;
    }
    if (!(loaded_mask & (1u << landed))) return std::nullopt;

    const auto offsets = gaitPresetTemplate(GaitType::TRIPOD).phase_offset;
    unsigned landing_group = 0u;
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (offsets[foot] == offsets[landed]) landing_group |= 1u << foot;
    }
    constexpr unsigned all_legs = (1u << kNumLegs) - 1u;
    if (std::popcount(landing_group) != 3 || std::popcount(all_legs ^ landing_group) != 3) {
        return std::nullopt;
    }
    MotionIntent intent{};
    intent.requested_mode = RobotMode::WALK;
    intent.gait = GaitType::TRIPOD;
    auto support = assessSupportState(sample.robot, intent, scheduled, sample.geometry, sample.safety);
    support.foot_xy_body_m = support.actual_foot_xy_body_m;
    const Vec3 com{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
    projectWaveSupportToGravityPlane(support, sample.robot, sample.geometry);
    const auto pose = measuredPose(sample.robot);
    const LocomotionStabilityConfig policy{};
    const double tilt = std::hypot(pose.orientation.x, pose.orientation.y);
    const double margin = policy.min_margin_required_m + std::clamp(.04 * tilt, 0.0, .05);
    for (const unsigned receivers : {landing_group, all_legs ^ landing_group}) {
        if (!waveLoadedTriangles(support, loaded_mask, receivers, margin, policy.support_inset_m)) continue;
        std::array<int, 3> legs{};
        std::array<Vec3, 3> anchors{};
        std::size_t count = 0;
        int donor = -1;
        for (int foot = 0; foot < kNumLegs; ++foot) {
            if (receivers & (1u << foot)) {
                legs[count] = foot;
                const auto toe = LegFK{}.footInBodyFrame(sample.robot.leg_states[foot],
                    sample.geometry.legGeometry[foot]).pos_body_m;
                anchors[count++] = pose.toWorld(toe, 0.0);
            } else if (foot != landed && (donor < 0 || footLoad(sample, foot) < footLoad(sample, donor))) {
                donor = foot;
            }
        }
        constexpr double horizon_s = WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS;
        const auto forecast = forecastWaveSupport(pose, sample.geometry.legGeometry, legs,
            anchors, com, horizon_s, margin, policy.support_inset_m);
        const auto triangles = waveLoadedTriangles(support, loaded_mask, all_legs & ~(1u << donor),
                                                  margin, policy.support_inset_m);
        return EntrySupportPreview{
            loaded_mask, receivers, donor, footLoad(sample, donor), forecast.duration_s, triangles};
    }
    return std::nullopt;
}

bool TripodSupportExchange::hasActiveMeasuredReturn() const {
    if (measured_.step.active()) return true;
    if (!measured_group_.deadline_us || !measured_group_.release_us) return false;
    for (std::size_t i = 0; i < measured_group_.outgoing.size(); ++i) {
        if (!measured_group_.settled[i] && measured_group_.steps[i].active()) return true;
    }
    return false;
}

void TripodSupportExchange::finishReturnOwnershipIfIdle() {
    if (!return_owned_ || hasActiveMeasuredReturn()) return;
    *this = {};
}

bool TripodSupportExchange::retainActiveReturns(std::uint64_t now_us, ReturnOwnership reason) {
    if (reason == ReturnOwnership::None || !now_us || !hasActiveMeasuredReturn()) return false;
    if (measured_.donor >= 0 && !measured_.step.active()) measured_ = {};
    if (measured_group_.deadline_us && !measured_group_.release_us) measured_group_ = {};
    if (!hasActiveMeasuredReturn()) return false;
    // STAND/reversal can be held for many ticks. Keep ownership without
    // re-arming or re-logging every control sample.
    if (return_owned_ && ownership_ == reason) {
        targets_.preserve_measured_support = reason == ReturnOwnership::Stop;
        targets_.return_owned = true;
        return true;
    }
    skip_measured_departure_.fill(true);
    transition_us_ = 0;
    anchor_ = -1;
    receiver_ = -1;
    reception_ = {};
    support_group_ = {};
    support_ = {};
    next_group_until_us_ = 0;
    next_group_member_ = -1;
    wave_departures_ = {};
    rewind_plant_height_ = {};
    return_owned_ = true;
    ownership_ = reason;
    retain_us_ = now_us;
    // STAND zeros travel; reversal/event keep body demand while the owned
    // descent finishes and new departures stay inhibited.
    targets_.preserve_measured_support = reason == ReturnOwnership::Stop;
    targets_.return_owned = true;
    if (traceExchange()) {
        const char* tag = reason == ReturnOwnership::Stop ? "stop-retain"
            : reason == ReturnOwnership::CommandChange ? "command-retain" : "event-retain";
        if (measured_.step.active()) {
            std::fprintf(stderr, "[tripod-measured-%s] time_us=%llu donor=%d\n",
                tag, static_cast<unsigned long long>(now_us), measured_.donor);
        }
        if (measured_group_.deadline_us) {
            for (std::size_t i = 0; i < measured_group_.outgoing.size(); ++i) {
                if (!measured_group_.settled[i] && measured_group_.steps[i].active()) {
                    std::fprintf(stderr, "[tripod-measured-%s] time_us=%llu donor=%d\n",
                        tag, static_cast<unsigned long long>(now_us), measured_group_.outgoing[i]);
                }
            }
        }
    }
    return true;
}

void TripodSupportExchange::reset(std::uint64_t commanded_stop_us) {
    if (commanded_stop_us && retainActiveReturns(commanded_stop_us, ReturnOwnership::Stop)) return;
    if (commanded_stop_us && traceExchange()) {
        if (measured_.step.active()) {
            std::fprintf(stderr, "[tripod-measured-interrupt] time_us=%llu donor=%d\n",
                static_cast<unsigned long long>(commanded_stop_us), measured_.donor);
        }
        if (measured_group_.deadline_us) {
            for (std::size_t i = 0; i < measured_group_.outgoing.size(); ++i) {
                if (!measured_group_.settled[i]) {
                    std::fprintf(stderr, "[tripod-measured-interrupt] time_us=%llu donor=%d\n",
                        static_cast<unsigned long long>(commanded_stop_us), measured_group_.outgoing[i]);
                }
            }
        }
        if (group_handoff_) {
            std::fprintf(stderr, "[tripod-handoff-stop] time_us=%llu\n",
                static_cast<unsigned long long>(commanded_stop_us));
        }
    }
    *this = {};
}

void TripodSupportExchange::observeTransition(
    const Sample& sample, const GaitState* previous, const GaitState& gait) {
    const auto now = sample.time_us;
    const int landed = sample.completed_staged_wave_leg;
    const bool owned_landing = sample.gait == GaitType::TRIPOD && sample.retain_receiver_request &&
        sample.raw_sim_contacts && planted(sample, landed) && (*sample.raw_sim_contacts)[landed] &&
        footLoad(sample, landed) > kWaveSwingReleaseLoadN;
    if (sample.gait == GaitType::WAVE) {
        if (previous_gait_ != GaitType::WAVE) wave_departures_ = {};
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (gait.in_stance[leg] || !usableFoot(sample, leg)) {
                wave_departures_[leg] = {};
            } else if (previous && previous->in_stance[leg] && sample.robot.foot_contacts[leg]) {
                wave_departures_[leg] = {now, toeHeight(sample, leg)};
            }
        }
    } else if (previous_gait_ == GaitType::WAVE || owned_landing) {
        transition_us_ = now;
        anchor_ = -1;
        receiver_ = -1;
        reception_ = {};
        support_group_ = {};
        support_ = {};
        targets_ = {};
        anchor_clear_ticks_ = owned_landing ? 2u : 0u;
        anchor_contact_ticks_ = owned_landing ? 2u : 0u;
        anchor_flew_ = owned_landing;
        if (owned_landing) {
            // prepare() was suspended while the WAVE executor owned flight.
            // Carry its touchdown observation into this exchange directly.
            anchor_ = landed;
        } else {
            std::uint64_t newest = 0;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const auto departure = wave_departures_[leg].time_us;
                if (!usableFoot(sample, leg) || !departure || now-departure > kMaxSupportHoldUs ||
                    !previous || previous->in_stance[leg]) continue;
                if (departure > newest) {
                    newest = departure;
                    anchor_ = leg;
                } else if (departure == newest) {
                    anchor_ = -1;
                }
            }
        }
        if (anchor_ >= 0) receiver_ = contralateralSameRowPartner(anchor_);
        if (traceExchange()) {
            std::fprintf(stderr, "[tripod-exchange] transition_us=%llu anchor=%d receiver=%d\n",
                static_cast<unsigned long long>(now), anchor_, receiver_);
        }
    }
    previous_gait_ = sample.gait;
    if (sample.gait != GaitType::TRIPOD || !usableFoot(sample, anchor_)) return;
    const bool grounded = sample.robot.foot_contacts[anchor_];
    if (anchor_flew_) {
        anchor_contact_ticks_ = grounded ? std::min(2u, anchor_contact_ticks_ + 1) : 0;
    } else {
        const bool clear = !grounded && toeHeight(sample, anchor_) -
            wave_departures_[anchor_].height_m >= kClearanceM;
        anchor_clear_ticks_ = clear ? anchor_clear_ticks_ + 1 : 0;
        anchor_flew_ = anchor_clear_ticks_ >= 2;
    }
}

void TripodSupportExchange::prepareReceiver(
    const Sample& sample, const GaitState* previous, GaitState& gait) {
    if (receiver_ < 0) return;
    const auto now = sample.time_us;
    const bool in_stance = gait.in_stance[receiver_];
    const double phase = (gait.phase[receiver_]-gait.duty_factor)/(1.0-gait.duty_factor);
    auto& r = reception_;
    const bool eligible = !r.start_us && sample.gait == GaitType::TRIPOD &&
        transition_us_ && now - transition_us_ <= 850'000 && usableFoot(sample, receiver_) &&
        !in_stance && sample.robot.foot_contacts[receiver_];
    if (!eligible || !sample.retain_receiver_request) r.pending_phase.reset();
    const bool departure = eligible && previous && previous->in_stance[receiver_];
    if (sample.retain_receiver_request && eligible && anchor_flew_ && !receive_window_ &&
        (departure || r.pending_phase)) {
        if (!r.pending_phase) {
            r.pending_phase = phase;
            if (traceExchange()) {
                std::fprintf(stderr, "[tripod-exchange] defer_receiver_us=%llu receiver=%d\n",
                    static_cast<unsigned long long>(now), receiver_);
            }
        }
        holdStance(gait, receiver_);
        return;
    }
    if (receive_window_ && eligible && (departure || r.pending_phase)) {
        r.start_us = now;
        r.ground_z = toeHeight(sample, receiver_);
        r.natural_phase = phase;
        if (r.pending_phase) {
            r.phase_debt = std::max(0.0, phase - *r.pending_phase);
            r.pending_phase.reset();
        }
        for (int leg = 0; leg < kNumLegs; ++leg) {
            support_group_[leg] = leg != receiver_ && sample.safety.leg_enabled[leg] && gait.in_stance[leg];
        }
        if (traceExchange()) {
            std::fprintf(stderr, "[tripod-exchange] select_us=%llu receiver=%d\n",
                static_cast<unsigned long long>(now), receiver_);
        }
    }
    if (!r.start_us || r.done) return;
    if (!receive_window_ || now-r.start_us > 1'000'000 || (in_stance && r.phase_debt <= .005)) {
        r.done = true;
        return;
    }
    r.natural_phase = in_stance
        ? std::min(1.5, r.natural_phase + sample.dt_s/std::max(gait.swing_duration_s, .10))
        : std::max(phase, r.natural_phase);
    if (r.canceled) {
        if (in_stance) r.done = true;
        else holdStance(gait, receiver_);
    } else if (r.phase_debt > 0.0) {
        const double delayed_phase = r.natural_phase-r.phase_debt;
        if (delayed_phase < 1.0) requestSwing(gait, receiver_, delayed_phase);
        else r.done = true;
    }
}

bool TripodSupportExchange::prepareReturn(
    const Sample& sample, int leg, bool natural_stance, GaitState& gait) {
    auto& foot = support_[leg];
    auto& swing = foot.swing;
    if (!swing.authorized_us) return false;
    const auto age_s = (sample.time_us-swing.authorized_us)*1e-6;
    const bool eligible = exchange_live_ && usableFoot(sample, leg);
    const bool expired = !swing.finished && age_s > swing.duration_s+kMaxSupportHoldUs*1e-6;
    if (eligible && expired && !swing.flew && sample.robot.foot_contacts[leg]) {
        swing.finished = true;
        if (traceExchange()) {
            std::fprintf(stderr, "[tripod-exchange] missed_lift_us=%llu leg=%d timeout=1\n",
                static_cast<unsigned long long>(sample.time_us), leg);
        }
    } else if (!eligible || expired) {
        if (traceExchange()) {
            std::fprintf(stderr, "[tripod-exchange] clear_us=%llu leg=%d age_ms=%.3f\n",
                static_cast<unsigned long long>(sample.time_us), leg, age_s*1e3);
        }
        swing = {};
        foot.held_us = 0;
        return false;
    }
    if (swing.finished) {
        if (natural_stance) {
            swing = {};
            return false;
        }
        holdStance(gait, leg);
        return true;
    }
    const auto observed_sample = sample.robot.sample_id;
    const bool fresh = !swing.compact || observed_sample > swing.last_observed_sample;
    if (swing.start_us && fresh) {
        if (swing.compact && observed_sample - swing.last_observed_sample != 1) {
            swing.clear_ticks = swing.contact_ticks = 0;
        }
        swing.last_observed_sample = observed_sample;
        const bool grounded = sample.robot.foot_contacts[leg];
        const bool clear = !grounded && toeHeight(sample, leg)-swing.release_height_m >= kClearanceM;
        if (!swing.flew) {
            swing.clear_ticks = clear ? swing.clear_ticks + 1 : 0;
            swing.flew = swing.clear_ticks >= 2;
        }
        const bool touchdown = grounded && (!swing.compact || !swing.flew ||
            (sample.robot.has_foot_normal_impulse &&
             waveSwingFootLoaded(true, sample.robot.foot_normal_impulse_ns[leg] / sample.dt_s, grounded)));
        swing.contact_ticks = touchdown ? std::min(2u, swing.contact_ticks+1) : 0;
        if (swing.elapsed_s >= swing.duration_s && swing.contact_ticks >= 2) {
            swing.finished = true;
            if (traceExchange()) {
                if (swing.flew) {
                    std::fprintf(stderr, "[tripod-exchange] touch_us=%llu leg=%d flew=1\n",
                        static_cast<unsigned long long>(sample.time_us), leg);
                } else {
                    std::fprintf(stderr, "[tripod-exchange] missed_lift_us=%llu leg=%d timeout=0\n",
                        static_cast<unsigned long long>(sample.time_us), leg);
                }
            }
            if (!natural_stance) holdStance(gait, leg);
            return true;
        }
    }
    requestSwing(gait, leg, swing.elapsed_s/swing.duration_s);
    return true;
}

void TripodSupportExchange::prepare(const Sample& sample, const GaitState* previous, GaitState& gait) {
    targets_.returns = {};
    targets_.measured_plants_world = {};
    targets_.preserve_measured_support =
        return_owned_ && ownership_ == ReturnOwnership::Stop;
    targets_.return_owned = return_owned_;
    targets_.group_owns_stance = false;
    targets_.recent_group_landing.fill(false);
    targets_.landed_tripod_leg = -1;
    targets_.measured_handoff_feet = {};
    targets_.measured_handoff_blend = 0.0;
    const bool owned_return = return_owned_ && hasActiveMeasuredReturn();
    if (!sample.time_us || sample.time_us <= last_sample_us_ ||
        !(sample.dt_s > 0.0 && sample.dt_s < .05) ||
        !(gait.duty_factor > 0.0 && gait.duty_factor < 1.0) ||
        !(gait.swing_duration_s > 0.0 && std::isfinite(gait.swing_duration_s)) ||
        (!owned_return && sample.gait != GaitType::WAVE && sample.gait != GaitType::TRIPOD)) {
        reset();
        return;
    }
    last_sample_us_ = sample.time_us;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& plant = rewind_plant_height_[leg];
        if (!sample.retain_receiver_request || sample.gait != GaitType::TRIPOD ||
            gait.in_stance[leg] || !usableFoot(sample, leg)) {
            plant.reset();
            continue;
        }
        // A blending offset can cross zero backwards and make an
        // existing plant look like the end of a swing.
        const bool grounded = sample.robot.foot_contacts[leg];
        const bool back_wrap = grounded && previous && previous->in_stance[leg] &&
            gait.phase[leg] - previous->phase[leg] > .5;
        if (!plant && back_wrap) {
            const double height = toeHeight(sample, leg);
            if (std::isfinite(height)) plant = height;
            if (plant && traceExchange()) {
                std::fprintf(stderr, "[tripod-exchange] rewind_stance_us=%llu leg=%d\n",
                    static_cast<unsigned long long>(sample.time_us), leg);
            }
        }
        // Brief contact loss alone does not create a lift event. The
        // stability check still needs measured contact to count this foot.
        if (plant && !grounded && toeHeight(sample, leg) >= *plant + kClearanceM) plant.reset();
        if (plant) {
            gait.in_stance[leg] = true;
            gait.phase[leg] = 0.0;
        }
    }
    if (owned_return) {
        // STAND owns only the already-airborne measured returns. Do not open
        // ordinary WAVE/TRIPOD exchanges or book a new departure.
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (skip_measured_departure_[leg]) holdStance(gait, leg);
        }
        prepareMeasuredReservation(sample, previous, gait);
        return;
    }
    observeTransition(sample, previous, gait);
    const auto now = sample.time_us;
    receive_window_ = sample.gait==GaitType::TRIPOD && transition_us_ && now-transition_us_<=1'900'000 &&
        anchor_flew_ && usableFoot(sample, receiver_) && (anchor_contact_ticks_>=2 || reception_.start_us);
    prepareReceiver(sample, previous, gait);
    const auto& r = reception_;
    reserve_window_ = receive_window_ && r.start_us && now-r.start_us < 1'200'000;
    waiting_for_receiver_ = reserve_window_ && r.held_s>=.025 && !r.canceled && !r.done && r.clear_ticks<2;
    exchange_live_ = sample.gait==GaitType::TRIPOD && anchor_flew_ && r.start_us && !r.canceled;
    targets_.preview_requested = reserve_window_ ? support_group_ : std::array<bool, kNumLegs>{};

    const auto natural_stance = gait.in_stance;
    const double span = 1.0-gait.duty_factor;
    bool returning_past_schedule = false;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& foot = support_[leg];
        const bool stance = natural_stance[leg];
        foot.inherited_stability_hold = false;
        if (prepareReturn(sample, leg, stance, gait)) {
            returning_past_schedule |= stance && !foot.swing.finished;
            continue;
        }
        const bool pending_hold = foot.held_us && !foot.release_phase;
        if ((!reserve_window_ && !pending_hold) || !support_group_[leg] || !usableFoot(sample, leg)) {
            foot.held_us = 0;
            continue;
        }
        const bool grounded = sample.robot.foot_contacts[leg];
        const double height = toeHeight(sample, leg);
        if (grounded && (stance || foot.held_us)) {
            foot.contact_us = now;
            foot.ground_z = height;
        }
        if (stance) foot.held_us = 0;
        // The grace preserves an issued stance target. Release still needs live contact.
        const bool recently_planted = foot.contact_us && now-foot.contact_us<=kContactGraceUs &&
            std::abs(height-foot.ground_z)<kContactGraceHeightM;
        foot.inherited_stability_hold = grounded && recently_planted && !stance &&
            previous && !previous->in_stance[leg] && previous->stability_hold_stance[leg];
        if (foot.inherited_stability_hold) foot.contact_us = now;
        const double lead_s = (gait.duty_factor-gait.phase[leg])*gait.swing_duration_s/span;
        if (waiting_for_receiver_ && !foot.attempted && !stance && previous &&
            previous->in_stance[leg] && recently_planted && lead_s<=kReserveLeadS) {
            beginSupportHold(foot, leg, now);
        }
        if (!foot.held_us) continue;
        foot.natural_phase = std::clamp((gait.phase[leg]-gait.duty_factor)/span, 0.0, .999);
        if (foot.release_phase) {
            requestSwing(gait, leg, (foot.natural_phase-*foot.release_phase)/(1.0-*foot.release_phase));
        } else if (recently_planted) {
            if (foot.compact_return) gait.stability_hold_stance[leg] = true;
            else holdStance(gait, leg);
        } else {
            foot.held_us = 0;
        }
    }
    if (returning_past_schedule && previous) {
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (usableFoot(sample, leg) && !natural_stance[leg] && !support_group_[leg] &&
                sample.robot.foot_contacts[leg] && (leg!=receiver_ || r.done) &&
                previous->in_stance[leg]) {
                holdStance(gait, leg);
            }
        }
    }
    prepareMeasuredReservation(sample, previous, gait);
}

void TripodSupportExchange::beginSupportHold(SupportFoot& foot, int leg, std::uint64_t now) {
    foot.attempted = true;
    foot.held_us = now;
    if (traceExchange()) {
        std::fprintf(stderr, "[tripod-exchange] hold_us=%llu leg=%d\n",
            static_cast<unsigned long long>(now), leg);
    }
}

void TripodSupportExchange::resolveReceiver(const Sample& sample, GaitState& gait) {
    auto& r = reception_;
    if (!receive_window_ || !r.start_us || r.done) return;
    const bool grounded = sample.robot.foot_contacts[receiver_];
    if (r.clear_ticks < 2) {
        r.clear_ticks = !grounded && toeHeight(sample, receiver_)-r.ground_z>=kClearanceM
            ? r.clear_ticks+1 : 0;
    }
    r.waiting = !r.canceled && grounded && r.clear_ticks<2 && !authorized(gait, receiver_);
    if (r.waiting) {
        gait.stability_hold_stance[receiver_] = true;
        if (r.held_s+.25*sample.dt_s>=kMaxReceiverWaitS || r.natural_phase>=.95) {
            r.canceled = true;
        } else {
            r.held_s += sample.dt_s;
            r.phase_debt += sample.dt_s/std::max(gait.swing_duration_s, .10);
        }
    }
    if (r.canceled) return;
    if (r.held_s>0.0 && !r.resumed && !r.waiting && gait.support_liftoff_safe_to_lift[receiver_]) {
        r.resumed = true;
        const double cycle_s = gait.swing_duration_s/(1.0-gait.duty_factor);
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (support_group_[leg] && (gait.duty_factor-gait.phase[leg])*cycle_s<kReserveLeadS) {
                r.needs_anchor = true;
            }
        }
    }
    if (r.held_s>=.040 && r.needs_anchor && r.clear_ticks<2) {
        targets_.anchor_leg = anchor_;
        targets_.anchor_generation = r.start_us;
        targets_.anchor_until_us = sample.time_us + 45'000;
    }
}

void TripodSupportExchange::resolve(const Sample& sample, const JointTargets* issued,
    const std::array<TripodTravelPreview, kNumLegs>& previews, GaitState& gait) {
    if (!last_sample_us_ || sample.time_us != last_sample_us_ || targets_.landed_tripod_leg >= 0) return;
    resolveReceiver(sample, gait);
    const auto now = sample.time_us;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& foot = support_[leg];
        auto& swing = foot.swing;
        const bool observed_contact = sample.robot.foot_contacts[leg];
        if (foot.compact_return && foot.held_us && !foot.release_phase && waiting_for_receiver_ &&
            reception_.clear_ticks < 2 && now-foot.held_us<kMaxSupportHoldUs) {
            gait.stability_hold_stance[leg] = true;
        }
        // The stance edge can pass while stability is holding this foot and the
        // receiver is still accumulating its wait. Adopt that existing hold only
        // after the fresh support decision confirms both feet still need it.
        if (waiting_for_receiver_ && exchange_live_ && reception_.waiting && !reception_.canceled &&
            !foot.attempted && foot.inherited_stability_hold && gait.stability_hold_stance[leg] &&
            sample.robot.has_foot_normal_impulse && sample.robot.sample_id) {
            const double phase = std::clamp((gait.phase[leg]-gait.duty_factor)/(1.0-gait.duty_factor), 0.0, .999);
            const double remaining = gait.swing_duration_s*(1.0-phase);
            const double anticipated_budget = remaining-kMaxSupportHoldUs*1e-6-kServoResponseS;
            const auto fit = compactSwing(previews[leg], sample, issued, leg, anticipated_budget);
            if (traceExchange()) {
                std::fprintf(stderr, "[tripod-compact] admit_us=%llu leg=%d available_ms=%.3f fit=%d\n",
                    static_cast<unsigned long long>(now), leg, anticipated_budget*1000.0, bool(fit));
            }
            if (fit) {
                beginSupportHold(foot, leg, now);
                foot.natural_phase = phase;
                foot.compact_return = true;
                gait.stability_hold_stance[leg] = true;
            } else {
                foot.attempted = true;
            }
        }
        if (reserve_window_ && exchange_live_ && foot.held_us && !foot.release_phase && authorized(gait, leg) &&
            observed_contact && foot.natural_phase<=.60 &&
            (!waiting_for_receiver_ || reception_.clear_ticks>=2 || now-foot.held_us>=kMaxSupportHoldUs)) {
            const double remaining_s = gait.swing_duration_s*(1.0-foot.natural_phase);
            const double limit_s = std::min(gait.swing_duration_s, remaining_s+kMaxSupportHoldUs*1e-6);
            std::optional<RateFeasibleSwing> compact;
            if (foot.compact_return) {
                compact = compactSwing(previews[leg], sample, issued, leg, limit_s-kServoResponseS);
            }
            const auto slot = compact ? std::optional{compact->duration_s}
                : foot.compact_return ? std::nullopt : nominalSwingSlot(previews[leg], sample, issued, leg);
            const double required_s = slot.value_or(0.0)+kServoResponseS;
            if (!slot || required_s > limit_s+1e-9) {
                if (!foot.reported_missing_budget && traceExchange()) {
                    std::fprintf(stderr, "[tripod-exchange] no_slot_us=%llu leg=%d required_ms=%.3f limit_ms=%.3f\n",
                        static_cast<unsigned long long>(now), leg, slot ? required_s*1e3 : -1.0, limit_s*1e3);
                }
                foot.reported_missing_budget = true;
                if (foot.compact_return) {
                    foot.held_us = 0;
                    foot.compact_return = false;
                }
                continue;
            }
            foot.release_phase = foot.natural_phase;
            if (compact || required_s>remaining_s) {
                swing = {now, 0, required_s, 0.0, toeHeight(sample, leg)};
                swing.compact = compact;
                if (compact) gait.stability_hold_stance[leg] = true;
                if (traceExchange() && required_s>remaining_s+1e-9) {
                    std::fprintf(stderr, "[tripod-exchange] reserve_us=%llu leg=%d raw_ms=%.3f budget_ms=%.3f\n",
                        static_cast<unsigned long long>(now), leg, remaining_s*1e3, required_s*1e3);
                }
            }
        }
        if (!swing.authorized_us || swing.finished || swing.authorized_us==now ||
            gait.in_stance[leg] || !exchange_live_) continue;
        if (authorized(gait, leg) || (swing.start_us && !observed_contact)) {
            if (swing.start_us) {
                swing.elapsed_s += sample.dt_s;
            } else {
                swing.start_us = now;
                swing.last_observed_sample = sample.robot.sample_id;
                if (traceExchange()) {
                    std::fprintf(stderr, "[tripod-exchange] command_us=%llu leg=%d\n",
                        static_cast<unsigned long long>(now), leg);
                }
            }
        }
        if (swing.start_us) {
            auto& target = targets_.returns[leg];
            target = {swing.start_us, std::clamp(swing.elapsed_s/swing.duration_s, 0.0, 1.0)};
            if (swing.compact) {
                const RateFeasibleSwing& fit = *swing.compact;
                target.compact = TripodReturnTarget::CompactPose{
                    fit.sample(swing.elapsed_s), fit.sample(swing.elapsed_s+sample.dt_s),
                    swing.release_height_m, swing.elapsed_s >= fit.arrival_s};
            }
        }
    }
    resolveMeasuredReservation(sample, issued, gait);
    resolveGroupReservation(sample, issued, gait);
    if (return_owned_) {
        targets_.preserve_measured_support = ownership_ == ReturnOwnership::Stop;
        targets_.return_owned = true;
        finishReturnOwnershipIfIdle();
    }
}

void TripodSupportExchange::cancelMeasuredReservation(GaitState& gait) {
    const int donor = measured_.donor;
    if (donor >= 0) {
        skip_measured_departure_[donor] = true;
        holdStance(gait, donor);
    }
    measured_ = {};
}

void TripodSupportExchange::prepareMeasuredReservation(
    const Sample& sample, const GaitState* previous, GaitState& gait) {
    if (sample.gait != GaitType::TRIPOD && !return_owned_) {
        skip_measured_departure_ = {};
        measured_ = {};
        measured_handoff_us_ = 0;
        group_handoff_ = false;
        measured_handoff_feet_ = {};
        measured_group_ = {};
        next_group_until_us_ = 0;
        next_group_member_ = -1;
        landed_tripod_.reset();
        recent_group_landing_.fill(false);
        recent_group_until_us_ = 0;
        return;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!skip_measured_departure_[leg]) continue;
        // While returns are owned, keep inhibiting every departure until they
        // finish, even if the scheduler reports stance.
        if (!return_owned_ && gait.in_stance[leg]) skip_measured_departure_[leg] = false;
        else holdStance(gait, leg);
    }
    if (!usableMeasuredSupport(sample) && !(return_owned_ && hasActiveMeasuredReturn())) {
        // Evidence loss mid-flight is an event-triggered handoff: finish the
        // bounded descent under ownership instead of wiping the reservation.
        if (hasActiveMeasuredReturn() &&
            retainActiveReturns(sample.time_us, ReturnOwnership::Event)) {
            // Fall through into the owned-return maintenance path below.
        } else {
            if (measured_.donor >= 0) cancelMeasuredReservation(gait);
            if (measured_group_.deadline_us) retireGroup(gait, sample.time_us);
            finishReturnOwnershipIfIdle();
            return;
        }
    }

    const auto now = sample.time_us;
    if (measured_handoff_us_) {
        const double elapsed_s = (now - measured_handoff_us_) * 1e-6;
        if (elapsed_s < kLoadTransferS) {
            targets_.measured_handoff_feet = measured_handoff_feet_;
            targets_.group_owns_stance = group_handoff_;
            const double u = elapsed_s / kLoadTransferS;
            targets_.measured_handoff_blend = 1.0 - u * u * (3.0 - 2.0 * u);
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (measured_handoff_feet_[foot] && !gait.in_stance[foot]) {
                    skip_measured_departure_[foot] = true;
                    holdStance(gait, foot);
                }
            }
            return;
        }
        const bool landed_and_loaded = landed_tripod_ && sample.raw_sim_contacts &&
            std::all_of(landed_tripod_->begin(), landed_tripod_->end(), [&](int leg) {
                const double load = footLoad(sample, leg);
                return (*sample.raw_sim_contacts)[leg] && usableFoot(sample, leg) &&
                    std::isfinite(load) && load > kWaveSwingReleaseLoadN;
            });
        if (landed_and_loaded) {
            targets_.landed_tripod_leg = landed_tripod_->front();
            recent_group_landing_.fill(false);
            for (int foot : *landed_tripod_) recent_group_landing_[foot] = true;
            recent_group_until_us_ = now + static_cast<std::uint64_t>(
                gait.swing_duration_s / (1.0 - gait.duty_factor) * 1e6);
        }
        if (group_handoff_ && traceExchange()) {
            std::fprintf(stderr, "[tripod-handoff-end] time_us=%llu loaded=%d\n",
                static_cast<unsigned long long>(now), landed_and_loaded);
        }
        landed_tripod_.reset();
        measured_handoff_us_ = 0;
        group_handoff_ = false;
        measured_handoff_feet_ = {};
        if (landed_and_loaded) {
            // The caller adopts the touchdown phase after prepare. Retain
            // stance for this sample so neither stage can release a foot
            // using the schedule that preceded the receipt.
            targets_.recent_group_landing = recent_group_landing_;
            for (int foot = 0; foot < kNumLegs; ++foot) holdStance(gait, foot);
            return;
        }
    }
    if (now < recent_group_until_us_) targets_.recent_group_landing = recent_group_landing_;
    if (return_owned_) {
        // Keep an already-released group or single return alive; never book.
        if (measured_group_.deadline_us) {
            prepareGroupReservation(sample, previous, gait);
            return;
        }
        if (measured_.donor >= 0 && measured_.step.active()) {
            requestSwing(gait, measured_.donor, measured_.step.phase(now, sample.dt_s));
        }
        return;
    }
    if (sample.completed_staged_wave_leg >= 0 && traceExchange()) {
        const auto entry = previewEntrySupport(sample, gait);
        std::fprintf(stderr, "[tripod-entry-preview] time_us=%llu loaded=%u receiving=%u donor=%d "
            "donor_n=%.6f geometric_s=%.6f triangles=%llu\n",
            static_cast<unsigned long long>(now), entry ? entry->measured_loaded_mask : 0u,
            entry ? entry->receiving_mask : 0u, entry ? entry->first_donor : -1,
            entry ? entry->first_donor_load_n : -1.0, entry ? entry->geometric_support_s : 0.0,
            static_cast<unsigned long long>(entry ? entry->loaded_triangles : 0));
    }
    if (prepareGroupReservation(sample, previous, gait)) return;
    const double cycle_s = gait.swing_duration_s / (1.0 - gait.duty_factor);
    if (measured_.donor < 0 && previous && sample.retain_receiver_request) {
        // Include actuator travel when checking which contacts may leave
        // before the first fitted lift can safely clear the ground.
        const double overlap_s = sample.reserve_tripod_group
            ? waveSwingActuatorBudgetS() : kLoadTransferS;
        for (int donor = 0; donor < kNumLegs; ++donor) {
            if (gait.in_stance[donor] || !previous->in_stance[donor] ||
                !planted(sample, donor) || footLoad(sample, donor) <= kWaveSwingReleaseLoadN) continue;
            int departing_supports = 0;
            for (int leg = 0; leg < kNumLegs; ++leg) {
                const double until_s = (gait.duty_factor - gait.phase[leg]) * cycle_s;
                if (leg != donor && previous->in_stance[leg] && until_s <= overlap_s && planted(sample, leg) &&
                    footLoad(sample, leg) > kWaveSwingReleaseLoadN) ++departing_supports;
            }
            if (departing_supports < 2) continue;
            measured_.donor = donor;
            measured_.deadline_us = now + kMaxSupportHoldUs;
            const auto toe = LegFK{}.footInBodyFrame(sample.robot.leg_states[donor],
                sample.geometry.legGeometry[donor]).pos_body_m;
            measured_.donor_anchor = measuredPose(sample.robot).toWorld(toe, 0.0);
            if (traceExchange()) std::fprintf(stderr, "[tripod-measured-book] time_us=%llu donor=%d\n",
                static_cast<unsigned long long>(now), donor);
            break;
        }
    }

    const int donor = measured_.donor;
    if (donor < 0) return;
    if (measured_.step.active()) {
        // Active flight owns the leg until independently observed landing
        // or its bounded landing search has finished.
        requestSwing(gait, donor, measured_.step.phase(now, sample.dt_s));
    } else {
        if (now >= measured_.deadline_us || !usableFoot(sample, donor)) {
            if (traceExchange()) std::fprintf(stderr, "[tripod-measured-cancel] time_us=%llu donor=%d\n",
                static_cast<unsigned long long>(now), donor);
            cancelMeasuredReservation(gait);
            return;
        }
        holdStance(gait, donor);
    }
    if (measured_.group) {
        for (int leg : measured_.group->legs) holdStance(gait, leg);
    } else if (previous) {
        // Prevent another departure while looking for a receiving set.
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!gait.in_stance[leg] && previous->in_stance[leg] && planted(sample, leg)) holdStance(gait, leg);
        }
    }
}

void TripodSupportExchange::resolveMeasuredReservation(
    const Sample& sample, const JointTargets* issued, GaitState& gait) {
    const int donor = measured_.donor;
    if (donor < 0) return;
    if (!issued) {
        cancelMeasuredReservation(gait);
        return;
    }
    const auto now = sample.time_us;
    const auto pose = measuredPose(sample.robot);
    const auto observedWorld = [&](int foot) {
        const auto point = LegFK{}.footInBodyFrame(sample.robot.leg_states[foot],
            sample.geometry.legGeometry[foot]).pos_body_m;
        return pose.toWorld(point, 0.0);
    };
    constexpr double max_s = WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS;
    const LocomotionStabilityConfig policy{};
    const double tilt = std::hypot(pose.orientation.x, pose.orientation.y);
    const double margin = policy.min_margin_required_m + std::clamp(.04 * tilt, 0.0, .05);
    MotionIntent intent{};
    intent.gait = GaitType::TRIPOD;
    intent.requested_mode = RobotMode::WALK;
    auto support = assessSupportState(sample.robot, intent, gait, sample.geometry, sample.safety);
    const Vec3 com{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
    support.foot_xy_body_m = support.actual_foot_xy_body_m;

    if (measured_.step.active() && sample.robot.sample_id > measured_.last_sample) {
        if (traceExchange() && sample.gait == GaitType::TRIPOD && sample.raw_sim_contacts) {
            auto gravity_support = support;
            projectWaveSupportToGravityPlane(gravity_support, sample.robot, sample.geometry);
            unsigned loaded = 0u, interval_loaded = 0u, receiving = 0u;
            for (int foot : measured_.group->legs) receiving |= 1u << foot;
            for (int foot = 0; foot < kNumLegs; ++foot) {
                if (foot != donor && (gait.in_stance[foot] || gait.stability_hold_stance[foot]) &&
                    usableFoot(sample, foot) && waveSwingFootLoaded(true, footLoad(sample, foot), true)) {
                    interval_loaded |= 1u << foot;
                    if ((*sample.raw_sim_contacts)[foot]) loaded |= 1u << foot;
                }
            }
            // Normal impulse integrates the completed interval. A manifold bit
            // describes the endpoint, so record the two support tests separately.
            const auto triangles = waveLoadedTriangles(gravity_support, loaded, loaded, margin, policy.support_inset_m);
            const auto interval_triangles = waveLoadedTriangles(
                gravity_support, interval_loaded, interval_loaded, margin, policy.support_inset_m);
            std::fprintf(stderr, "[tripod-return-support] time_us=%llu sample=%llu donor=%d receiving=%u "
                "loaded=%u triangles=%llu interval_loaded=%u interval_triangles=%llu\n",
                static_cast<unsigned long long>(now), static_cast<unsigned long long>(sample.robot.sample_id),
                donor, receiving, loaded, static_cast<unsigned long long>(triangles), interval_loaded,
                static_cast<unsigned long long>(interval_triangles));
        }
        measured_.last_sample = sample.robot.sample_id;
        const bool contact = sample.robot.foot_contacts[donor];
        // During group trials, require simultaneous raw contact as well as
        // fused stance and load before declaring the initial foot landed.
        const bool usable = usableFoot(sample, donor) && (!sample.reserve_tripod_group || sample.raw_sim_contacts);
        const bool loaded = contact && footLoad(sample, donor) > kWaveSwingReleaseLoadN &&
            (!sample.reserve_tripod_group || (sample.raw_sim_contacts && (*sample.raw_sim_contacts)[donor]));
        const auto outcome = measured_.step.observe(now, sample.robot.sample_id, usable,
            contact, observedWorld(donor).z - measured_.step.groundZ(), loaded, true);
        if (outcome != WaveStepExecutor::Outcome::Running) {
            if (traceExchange()) std::fprintf(stderr,
                "[tripod-measured-end] time_us=%llu donor=%d outcome=%d\n",
                static_cast<unsigned long long>(now), donor, static_cast<int>(outcome));
            if (outcome == WaveStepExecutor::Outcome::Landed) {
                measured_handoff_us_ = now;
                if (sample.reserve_tripod_group && !return_owned_) {
                    const double cycle_s = gait.swing_duration_s / (1.0 - gait.duty_factor);
                    next_group_until_us_ = now + static_cast<std::uint64_t>(cycle_s * 1e6 + .5);
                    next_group_member_ = donor;
                }
                measured_handoff_feet_[donor] = true;
                for (int foot : measured_.group->legs) measured_handoff_feet_[foot] = true;
                targets_.measured_handoff_feet = measured_handoff_feet_;
                targets_.measured_handoff_blend = 1.0;
            }
            cancelMeasuredReservation(gait);
            return;
        }
    }
    if (measured_.step.active() && now >= measured_.deadline_us) {
        cancelMeasuredReservation(gait);
        return;
    }

    if (return_owned_ && measured_.step.active()) {
        const auto& step = measured_.step;
        const double phase = step.phase(now, sample.dt_s);
        requestSwing(gait, donor, phase);
        targets_.returns[donor] = {step.startUs(), phase, TripodReturnTarget::CompactPose{
            step.sample(now, 0.0), step.sample(now, sample.dt_s), step.groundZ(),
            false, step.landing(), step.landingBlend(now, 0.0), step.descentExtension()}};
        return;
    }

    if (!measured_.group) {
        std::array<Vec3, kNumLegs> observed{};
        for (int foot = 0; foot < kNumLegs; ++foot) {
            const auto phase = (gait.phase[foot] - gait.duty_factor) / (1.0 - gait.duty_factor);
            // A late returning foot may be prepared after physical contact.
            // It still has to carry measured load before it can authorize lift.
            support.effective_support[foot] = foot != donor && planted(sample, foot) &&
                (gait.in_stance[foot] || phase >= .85);
            if (support.effective_support[foot]) observed[foot] = observedWorld(foot);
        }
        const auto anchors = [&](const WaveReceivingGroup& group) {
            return std::array{observed[group.legs[0]], observed[group.legs[1]], observed[group.legs[2]]};
        };
        const auto horizon = [&](const WaveReceivingGroup& group) {
            return forecastWaveSupport(pose, sample.geometry.legGeometry, group.legs, anchors(group),
                com, max_s, margin, policy.support_inset_m).duration_s;
        };
        measured_.group = selectWaveReceivingGroup(support, donor, -1, margin, policy.support_inset_m, horizon);
        if (measured_.group) {
            measured_.anchors = anchors(*measured_.group);
            measured_.body_height_m = pose.origin_world.z;
            for (std::size_t i = 0; i < measured_.anchors.size(); ++i) {
                const int foot = measured_.group->legs[i];
                const auto prior = LegFK{}.footInBodyFrame(issued->leg_states[foot],
                    sample.geometry.legGeometry[foot]).pos_body_m;
                // Keep the preload that supported the body before the reservation.
                const double issued_z = pose.toWorld(prior, 0.0).z;
                measured_.preload_m[i] = std::clamp(measured_.anchors[i].z - issued_z,
                    0.0, contact_foot_response::kMaxTouchdownExtensionM);
            }
            if (traceExchange()) std::fprintf(stderr, "[tripod-measured-group] time_us=%llu donor=%d group=%d,%d,%d\n",
                static_cast<unsigned long long>(now), donor, measured_.group->legs[0],
                measured_.group->legs[1], measured_.group->legs[2]);
        }
    }

    targets_.preserve_measured_support = true;
    if (!measured_.group) return;
    const auto& group = *measured_.group;
    double total = 0.0;
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (planted(sample, foot)) total += footLoad(sample, foot);
    }
    constexpr double policy_depth = contact_foot_response::kMaxTouchdownExtensionM;
    bool loaded = true;
    for (std::size_t i = 0; i < group.legs.size(); ++i) {
        const int foot = group.legs[i];
        holdStance(gait, foot);
        loaded &= planted(sample, foot) && footLoad(sample, foot) > kWaveSwingReleaseLoadN;
        const double share = planted(sample, foot) && total > 0.0 ? footLoad(sample, foot) / total : 0.0;
        Vec3 point = measured_.anchors[i];
        const double lost_height = measured_.body_height_m - pose.origin_world.z;
        const double load_depth = policy_depth * std::clamp(group.load_share[i] - share, 0.0, 1.0);
        point.z -= std::clamp(measured_.preload_m[i] + lost_height + load_depth, 0.0, policy_depth);
        targets_.measured_plants_world[foot] = point;
    }

    if (!measured_.step.active()) {
        if (return_owned_) return;
        targets_.measured_plants_world[donor] = measured_.donor_anchor + Vec3{0.0, 0.0, measured_.unload_m};
        const auto id = sample.robot.sample_id;
        if (id <= measured_.last_sample) return;
        const double normal = footLoad(sample, donor);
        const bool support_ready = loaded && gait.support_liftoff_safe_to_lift[donor];
        const bool ready = support_ready && std::isfinite(normal) && normal >= 0.0 &&
            normal <= kWaveSwingReleaseLoadN;
        measured_.ready_samples = ready ? (id == measured_.last_sample + 1 ? measured_.ready_samples + 1 : 1) : 0;
        if (!ready) {
            // Ease the last preload out only while the receiving feet carry load.
            // Stay inside the existing flight-confirmation height during preparation.
            const double dz = kClearanceM * sample.dt_s / kServoResponseS;
            measured_.unload_m = std::clamp(measured_.unload_m + (support_ready ? dz : -dz), 0.0, kClearanceM);
            targets_.measured_plants_world[donor]->z = measured_.donor_anchor.z + measured_.unload_m;
        }
        measured_.last_sample = id;
        if (traceExchange()) std::fprintf(stderr,
            "[tripod-measured-load] time_us=%llu donor=%d donor_n=%.3f receiving=%d ready_samples=%u\n",
            static_cast<unsigned long long>(now), donor, normal, loaded, measured_.ready_samples);
        if (measured_.ready_samples < 2) return;

        const auto forecast = forecastBrakedSupport(pose, sample.geometry.legGeometry, group.legs,
            measured_.anchors, com, max_s, margin, policy.support_inset_m, kLoadTransferS);
        const double horizon = forecast.duration_s;
        const double budget = horizon - WaveStepExecutor::kLandingGraceS - sample.dt_s;
        const auto fit = fitCompactSwing(sample, issued->leg_states[donor], donor, walkSlewNoLoadFraction(),
            budget, kServoResponseS);
        if (traceExchange()) std::fprintf(stderr,
            "[tripod-measured-fit] time_us=%llu donor=%d horizon_s=%.4f limit=%d limiting_leg=%d fit=%d\n",
            static_cast<unsigned long long>(now), donor, horizon, static_cast<int>(forecast.limit),
            forecast.limiting_leg, fit.has_value());
        if (!fit || !measured_.step.commit(donor, now, id, true, *fit, measured_.donor_anchor.z,
                true, 0.0, WaveStepExecutor::kLandingGraceS)) return;
        measured_.deadline_us = now + static_cast<std::uint64_t>(
            (fit->duration_s + WaveStepExecutor::kLandingGraceS) * 1e6 + .5);
        targets_.measured_plants_world[donor].reset();
        traceMeasuredReturnTiming(sample, pose, forecast, group.legs, measured_.step);
        traceTripodFootTravel(sample, pose, *issued, 1u << donor, group.legs,
            fit->duration_s + WaveStepExecutor::kLandingGraceS + kLoadTransferS);
        if (traceExchange()) std::fprintf(stderr,
            "[tripod-measured-launch] time_us=%llu donor=%d slot_s=%.4f horizon_s=%.4f\n",
            static_cast<unsigned long long>(now), donor, fit->duration_s, horizon);
    }

    const auto& step = measured_.step;
    const double phase = step.phase(now, sample.dt_s);
    requestSwing(gait, donor, phase);
    targets_.returns[donor] = {step.startUs(), phase, TripodReturnTarget::CompactPose{
        step.sample(now, 0.0), step.sample(now, sample.dt_s), step.groundZ(),
        false, step.landing(), step.landingBlend(now, 0.0), step.descentExtension()}};
}

void TripodSupportExchange::retireGroup(GaitState& gait, std::uint64_t now, bool landed) {
    landed_tripod_.reset();
    if (landed) landed_tripod_ = measured_group_.outgoing;
    for (int leg : measured_group_.outgoing) {
        skip_measured_departure_[leg] = true;
        holdStance(gait, leg);
    }
    measured_group_ = {};
    measured_handoff_us_ = now;
    group_handoff_ = true;
    measured_handoff_feet_.fill(true);
    targets_.measured_handoff_feet = measured_handoff_feet_;
    targets_.measured_handoff_blend = 1.0;
    targets_.measured_plants_world = {};
    targets_.preserve_measured_support = false;
    targets_.group_owns_stance = true;
}

bool TripodSupportExchange::prepareGroupReservation(
    const Sample& sample, const GaitState* previous, GaitState& gait) {
    if (!sample.reserve_tripod_group || measured_.donor >= 0) return false;
    auto& group = measured_group_;
    const auto now = sample.time_us;
    if (!group.deadline_us && return_owned_) return false;
    if (!group.deadline_us && next_group_until_us_ >= now && previous && sample.raw_sim_contacts) {
        std::array<int, 3> outgoing{}, receiving{};
        std::size_t departures = 0, plants = 0;
        for (int leg = 0; leg < kNumLegs; ++leg) {
            if (!planted(sample, leg)) return false;
            if (gait.in_stance[leg]) {
                if (plants == receiving.size()) return false;
                receiving[plants++] = leg;
            } else {
                if (!previous->in_stance[leg] || departures == outgoing.size()) return false;
                outgoing[departures++] = leg;
            }
        }
        if (departures == outgoing.size() && plants == receiving.size() &&
            std::find(outgoing.begin(), outgoing.end(), next_group_member_) != outgoing.end()) {
            group.outgoing = outgoing;
            group.receiving = receiving;
            group.deadline_us = now + kMaxSupportHoldUs;
            next_group_until_us_ = 0;
            if (traceExchange()) {
                for (int leg : outgoing) {
                    std::fprintf(stderr, "[tripod-measured-book] time_us=%llu donor=%d\n",
                        static_cast<unsigned long long>(now), leg);
                    std::fprintf(stderr, "[tripod-measured-group] time_us=%llu donor=%d group=%d,%d,%d\n",
                        static_cast<unsigned long long>(now), leg, receiving[0], receiving[1], receiving[2]);
                }
            }
        }
    }
    if (!group.deadline_us) return false;
    for (int leg : group.receiving) holdStance(gait, leg);
    for (std::size_t i = 0; i < group.outgoing.size(); ++i) {
        const int leg = group.outgoing[i];
        if (group.steps[i].active()) requestSwing(gait, leg, group.steps[i].phase(now, sample.dt_s));
        else holdStance(gait, leg);
    }
    return true;
}

void TripodSupportExchange::resolveGroupReservation(
    const Sample& sample, const JointTargets* issued, GaitState& gait) {
    auto& group = measured_group_;
    if (!group.deadline_us) return;
    const auto now = sample.time_us;
    const auto id = sample.robot.sample_id;
    if (!issued || !sample.raw_sim_contacts || now > group.deadline_us) {
        if (traceExchange()) {
            for (std::size_t i = 0; i < group.outgoing.size(); ++i) {
                if (!group.settled[i]) std::fprintf(stderr, "[tripod-measured-cancel] time_us=%llu donor=%d\n",
                    static_cast<unsigned long long>(now), group.outgoing[i]);
            }
        }
        retireGroup(gait, now);
        return;
    }
    const auto& contacts = *sample.raw_sim_contacts;
    const auto supporting = [&](int leg) {
        return usableFoot(sample, leg) && contacts[leg] && footLoad(sample, leg) > kWaveSwingReleaseLoadN;
    };
    const bool fresh = id > group.last_sample;
    const bool consecutive = fresh && id == group.last_sample + 1;
    if (fresh) group.last_sample = id;
    const auto pose = measuredPose(sample.robot);
    const auto footWorld = [&](int leg, const LegState& state) {
        return pose.toWorld(LegFK{}.footInBodyFrame(state, sample.geometry.legGeometry[leg]).pos_body_m, 0.0);
    };
    const auto observedWorld = [&](int leg) { return footWorld(leg, sample.robot.leg_states[leg]); };
    constexpr double depth_limit = contact_foot_response::kMaxTouchdownExtensionM;
    if (!group.captured) {
        for (int leg = 0; leg < kNumLegs; ++leg) group.anchors[leg] = observedWorld(leg);
        for (std::size_t i = 0; i < group.receiving.size(); ++i) {
            const int leg = group.receiving[i];
            group.preload_m[i] = std::clamp(group.anchors[leg].z -
                footWorld(leg, issued->leg_states[leg]).z, 0.0, depth_limit);
        }
        group.body_height_m = pose.origin_world.z;
        group.captured = true;
    }
    const LocomotionStabilityConfig policy{};
    const double margin = policy.min_margin_required_m +
        std::clamp(.04 * std::hypot(pose.orientation.x, pose.orientation.y), 0.0, .05);
    MotionIntent intent{};
    intent.requested_mode = RobotMode::WALK;
    intent.gait = GaitType::TRIPOD;
    auto support = assessSupportState(sample.robot, intent, gait, sample.geometry, sample.safety);
    support.foot_xy_body_m = support.actual_foot_xy_body_m;
    support.effective_support.fill(false);
    bool loaded = true;
    for (int leg : group.receiving) {
        support.effective_support[leg] = usableFoot(sample, leg);
        loaded &= supporting(leg);
    }
    const auto triangle = selectWaveReceivingGroup(support, -1, -1, margin, policy.support_inset_m);
    double total = 0.0;
    for (int leg = 0; leg < kNumLegs; ++leg) if (planted(sample, leg)) total += footLoad(sample, leg);
    targets_.preserve_measured_support = true;
    targets_.group_owns_stance = true;
    for (std::size_t i = 0; i < group.receiving.size(); ++i) {
        const int leg = group.receiving[i];
        const double share = planted(sample, leg) && total > 0.0 ? footLoad(sample, leg) / total : 0.0;
        const double extra = triangle ? depth_limit * std::max(0.0, triangle->load_share[i] - share) : 0.0;
        Vec3 target = group.anchors[leg];
        target.z -= std::clamp(group.preload_m[i] + group.body_height_m - pose.origin_world.z + extra,
            0.0, depth_limit);
        targets_.measured_plants_world[leg] = target;
    }

    if (!group.release_us) {
        if (return_owned_) return;
        bool all_unloaded = loaded && triangle.has_value();
        for (std::size_t i = 0; i < group.outgoing.size(); ++i) {
            const int leg = group.outgoing[i];
            const double normal = footLoad(sample, leg);
            const bool unloading_safe = loaded && triangle && gait.support_liftoff_safe_to_lift[leg];
            const bool unloaded = usableFoot(sample, leg) && std::isfinite(normal) &&
                normal >= 0.0 && normal <= kWaveSwingReleaseLoadN;
            all_unloaded &= unloading_safe && unloaded;
            if (fresh && !(unloading_safe && unloaded)) {
                const double gap = observedWorld(leg).z - group.anchors[leg].z;
                const double dz = depth_limit * sample.dt_s / kLoadTransferS;
                const bool can_ease = unloading_safe && std::isfinite(gap) && gap < kClearanceM;
                group.unload_m[i] = std::clamp(group.unload_m[i] + (can_ease ? dz : -dz), 0.0, depth_limit);
            }
            targets_.measured_plants_world[leg] = group.anchors[leg] + Vec3{0.0, 0.0, group.unload_m[i]};
        }
        if (fresh) group.ready_samples = all_unloaded ? (consecutive ? group.ready_samples + 1 : 1) : 0;
        if (traceExchange() && fresh) std::fprintf(stderr,
            "[tripod-group-load] time_us=%llu loaded=%d margin=%d outgoing_n=%.3f,%.3f,%.3f ready=%u\n",
            static_cast<unsigned long long>(now), loaded, triangle.has_value(),
            footLoad(sample, group.outgoing[0]), footLoad(sample, group.outgoing[1]),
            footLoad(sample, group.outgoing[2]), group.ready_samples);
        if (!fresh || group.ready_samples < 2) return;

        const Vec3 com{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};
        const auto& receiving = group.receiving;
        const std::array anchors{group.anchors[receiving[0]], group.anchors[receiving[1]], group.anchors[receiving[2]]};
        constexpr double max_s = WaveStepExecutor::kMaximumSwingS + WaveStepExecutor::kLandingGraceS;
        const auto forecast = forecastBrakedSupport(pose, sample.geometry.legGeometry, receiving, anchors,
            com, max_s, margin, policy.support_inset_m, kLoadTransferS);
        const double budget = std::min(
            forecast.duration_s - WaveStepExecutor::kLandingGraceS - sample.dt_s,
            WaveStepExecutor::kMaximumSwingS - kLoadTransferS - kServoResponseS);
        std::array<WaveStepExecutor, 3> pending{};
        double longest_s = 0.0;
        for (std::size_t i = 0; i < pending.size(); ++i) {
            const int leg = group.outgoing[i];
            const auto fit = fitCompactSwing(sample, issued->leg_states[leg], leg, walkSlewNoLoadFraction(),
                budget, kServoResponseS);
            if (traceExchange()) std::fprintf(stderr,
                "[tripod-group-fit] time_us=%llu leg=%d support_s=%.3f limit=%d limit_leg=%d fit=%d\n",
                static_cast<unsigned long long>(now), leg, forecast.duration_s,
                static_cast<int>(forecast.limit), forecast.limiting_leg, fit.has_value());
            if (!fit || !pending[i].commit(leg, now, id, true, *fit, group.anchors[leg].z,
                    true, 0.0, WaveStepExecutor::kLandingGraceS)) return;
            longest_s = std::max(longest_s, fit->duration_s);
        }
        unsigned outgoing_mask = 0;
        for (int foot : group.outgoing) outgoing_mask |= 1u << foot;
        traceTripodFootTravel(sample, pose, *issued, outgoing_mask, receiving,
            longest_s + WaveStepExecutor::kLandingGraceS + kLoadTransferS);
        group.steps = pending;
        group.release_us = now;
        group.deadline_us = now + static_cast<std::uint64_t>(
            (longest_s + WaveStepExecutor::kLandingGraceS) * 1e6 + .5);
        for (const auto& started : group.steps) {
            const int leg = started.leg();
            targets_.measured_plants_world[leg].reset();
            traceMeasuredReturnTiming(sample, pose, forecast, receiving, started);
            if (traceExchange()) std::fprintf(stderr, "[tripod-measured-launch] time_us=%llu donor=%d\n",
                static_cast<unsigned long long>(now), leg);
        }
    }
    for (std::size_t i = 0; i < group.outgoing.size(); ++i) {
        const int leg = group.outgoing[i];
        auto& step = group.steps[i];
        if (fresh && now > group.release_us && step.active()) {
            const bool contact = contacts[leg];
            const auto outcome = step.observe(now, id, usableFoot(sample, leg), contact,
                observedWorld(leg).z - step.groundZ(), contact && footLoad(sample, leg) > kWaveSwingReleaseLoadN, true);
            if (outcome != WaveStepExecutor::Outcome::Running) {
                group.settled[i] = true;
                group.failed |= outcome != WaveStepExecutor::Outcome::Landed;
                group.anchors[leg] = footWorld(leg, issued->leg_states[leg]);
                if (traceExchange()) std::fprintf(stderr, "[tripod-measured-end] time_us=%llu donor=%d outcome=%d\n",
                    static_cast<unsigned long long>(now), leg, static_cast<int>(outcome));
            }
        }
        if (step.active()) {
            const double phase = step.phase(now, sample.dt_s);
            requestSwing(gait, leg, phase);
            // Transport the compact trajectory with the measured support plane
            // during ascent and dwell as well as during landing.
            const double u = std::clamp((now - group.release_us) * 1e-6 / kLoadTransferS, 0.0, 1.0);
            const double ground_blend = u * u * (3.0 - 2.0 * u);
            targets_.returns[leg] = {step.startUs(), phase, TripodReturnTarget::CompactPose{
                step.sample(now, 0.0), step.sample(now, sample.dt_s), step.groundZ(),
                false, step.landing(), ground_blend, step.descentExtension()}};
        } else {
            holdStance(gait, leg);
            targets_.measured_plants_world[leg] = group.anchors[leg];
        }
    }
    if (std::all_of(group.settled.begin(), group.settled.end(), [](bool settled) { return settled; })) {
        retireGroup(gait, now, !group.failed);
    }
}

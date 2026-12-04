#include "body_foothold_planner.hpp"

#include "body_controller.hpp"
#include "foot_reachability.hpp"
#include "leg_fk.hpp"
#include "leg_ik.hpp"
#include "rate_feasible_swing.hpp"
#include "support_assessment.hpp"
#include "support_exchange_preview.hpp"
#include "wave_step_executor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <string_view>

namespace body_foothold {
namespace {

constexpr double kReachBudgetM = 0.045;
constexpr double kTouchdownShiftM = 0.015;
constexpr double kSlowdownFactor = 0.45;
constexpr double kMinMotionReserveS = 0.010;
constexpr double kForecastMaxS = 0.40;

Vec3 xy(double x, double y, double z = 0.0) { return {x, y, z}; }

double hypot_xy(const Vec3& a, const Vec3& b) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}

unsigned popcount(unsigned mask) {
    unsigned n = 0;
    while (mask) {
        n += mask & 1u;
        mask >>= 1u;
    }
    return n;
}

bool bit(unsigned mask, int leg) {
    return leg >= 0 && leg < kNumLegs && ((mask >> leg) & 1u) != 0u;
}

std::array<int, 3> triangleFromMask(unsigned mask) {
    std::array<int, 3> legs{-1, -1, -1};
    int filled = 0;
    for (int leg = 0; leg < kNumLegs && filled < 3; ++leg) {
        if (bit(mask, leg)) {
            legs[static_cast<std::size_t>(filled++)] = leg;
        }
    }
    return legs;
}

Decision refuse(BindingConstraint binding, int screened = 0, int fitted = 0) {
    return {DecisionKind::Refuse, binding, std::nullopt, screened, fitted};
}

Decision prepare(BindingConstraint binding, Proposal proposal, int screened, int fitted) {
    proposal.body_path = BodyPathKind::Hold;
    return {DecisionKind::Prepare, binding, proposal, screened, fitted};
}

bool validateSnapshot(const MeasuredSnapshot& snap, const Request& req, BindingConstraint& binding) {
    if (!snap.pose_valid || snap.sample_id == 0 || snap.command_identity == 0 ||
        snap.intent_generation == 0 || snap.command_identity != req.command_identity ||
        snap.intent_generation != req.intent_generation) {
        binding = BindingConstraint::InvalidEvidence;
        return false;
    }
    if (req.donor < 0 || req.donor >= kNumLegs || popcount(req.receiving_mask) < 3) {
        binding = BindingConstraint::MissingSupportedGeometry;
        return false;
    }
    if (bit(req.receiving_mask, req.donor)) {
        binding = BindingConstraint::MissingSupportedGeometry;
        return false;
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!snap.legs[static_cast<std::size_t>(leg)].joints_valid) {
            binding = BindingConstraint::InvalidEvidence;
            return false;
        }
    }
    unsigned measured_support = 0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const auto& evidence = snap.legs[static_cast<std::size_t>(leg)];
        if (leg == req.donor) {
            continue;
        }
        if (evidence.contact_raw && evidence.load_n > 1.0 && evidence.stance_anchor_world) {
            measured_support |= 1u << leg;
        }
    }
    if ((measured_support & req.receiving_mask) != req.receiving_mask) {
        binding = BindingConstraint::MissingSupportedGeometry;
        return false;
    }
    if (!snap.floor_height_m || !snap.landing_patch_known ||
        !std::isfinite(*snap.floor_height_m)) {
        binding = BindingConstraint::UnknownGround;
        return false;
    }
    return true;
}

SupportExchangePose makePose(const MeasuredSnapshot& snap) {
    return SupportExchangePose{
        snap.body_position_world,
        EulerAnglesRad3{snap.body_rpy_rad.x, snap.body_rpy_rad.y, snap.body_rpy_rad.z},
        snap.body_twist_world_mps,
        AngularVelocityRadPerSec3{0.0, 0.0, snap.body_yaw_rate_radps},
    };
}

std::array<BodyPathSample, kMaxBodyPaths> makeBodyPaths(const MeasuredSnapshot& snap,
                                                        const Request& req) {
    const double speed = std::hypot(snap.body_twist_world_mps.x, snap.body_twist_world_mps.y);
    const double lead = std::max(req.nominal_touchdown_s, req.required_swing_s);
    std::array<BodyPathSample, kMaxBodyPaths> paths{};
    paths[0] = {BodyPathKind::Continue, lead,
                {snap.body_position_world.x + snap.body_twist_world_mps.x * lead,
                 snap.body_position_world.y + snap.body_twist_world_mps.y * lead,
                 snap.body_position_world.z},
                speed};
    paths[1] = {BodyPathKind::Slowdown, lead,
                {snap.body_position_world.x + snap.body_twist_world_mps.x * lead * kSlowdownFactor,
                 snap.body_position_world.y + snap.body_twist_world_mps.y * lead * kSlowdownFactor,
                 snap.body_position_world.z},
                speed * kSlowdownFactor};
    paths[2] = {BodyPathKind::Hold, lead, snap.body_position_world, 0.0};
    (void)req;
    return paths;
}

std::array<Vec3, kMaxTouchdownsPerPath> makeTouchdowns(const Request& req, double floor_z) {
    const Vec3 nominal{req.nominal_touchdown_world.x, req.nominal_touchdown_world.y, floor_z};
    return {
        nominal,
        {nominal.x - kTouchdownShiftM, nominal.y, floor_z},
        {nominal.x + kTouchdownShiftM, nominal.y, floor_z},
        {nominal.x, nominal.y - kTouchdownShiftM, floor_z},
        {nominal.x, nominal.y + kTouchdownShiftM, floor_z},
    };
}

double shiftReachReserve(const Request& req, const Vec3& touchdown) {
    return kReachBudgetM - hypot_xy(req.nominal_touchdown_world, touchdown);
}

double annulusReachMargin(const SupportExchangePose& pose, const HexapodGeometry& geometry,
                          int donor, const Vec3& touchdown_world) {
    const LegGeometry& leg = geometry.legGeometry[static_cast<std::size_t>(donor)];
    const Vec3 body = pose.toBody(touchdown_world, 0.0);
    const double distance = foot_reachability::femurPlaneDistanceM(leg, body);
    const double inner = std::abs(leg.femurLength.value - leg.tibiaLength.value);
    const double outer = leg.femurLength.value + leg.tibiaLength.value;
    return std::min(distance - inner, outer - distance) - foot_reachability::kPlanningInsetM;
}

struct GeometryScreen {
    bool ok{false};
    BindingConstraint binding{BindingConstraint::None};
    double annulus_margin_m{std::numeric_limits<double>::quiet_NaN()};
    double polygon_clearance_m{std::numeric_limits<double>::quiet_NaN()};
    double forecast_support_s{std::numeric_limits<double>::quiet_NaN()};
    double following_support_s{std::numeric_limits<double>::quiet_NaN()};
};

GeometryScreen screenWithHelpers(const MeasuredSnapshot& snap, const Request& req,
                                 const HexapodGeometry& geometry, const Vec3& touchdown_world,
                                 double path_lead_s, bool hold_body_still = true) {
    GeometryScreen out{};
    auto pose = makePose(snap);
    // Book-time cheap screens hold the body still; travel is represented by
    // body-path candidates. Release commit screens keep measured body motion.
    if (hold_body_still) {
        pose.velocity_world = {};
        pose.angular_rate_body = {};
    }
    out.annulus_margin_m = annulusReachMargin(pose, geometry, req.donor, touchdown_world);
    if (!(out.annulus_margin_m >= 0.0) ||
        !foot_reachability::footInReachAnnulus(geometry.legGeometry[static_cast<std::size_t>(req.donor)],
                                               pose.toBody(touchdown_world, 0.0))) {
        out.binding = BindingConstraint::Reach;
        return out;
    }

    const auto receivers = triangleFromMask(req.receiving_mask);
    if (receivers[0] < 0 || receivers[1] < 0 || receivers[2] < 0) {
        out.binding = BindingConstraint::MissingSupportedGeometry;
        return out;
    }

    SupportAssessment support{};
    support.observations_available = true;
    std::array<Vec3, 3> anchors_world{};
    std::array<std::optional<Vec3>, kNumLegs> all_anchors{};
    double com_x = 0.0;
    double com_y = 0.0;
    for (std::size_t i = 0; i < receivers.size(); ++i) {
        const int leg = receivers[i];
        const auto& world = snap.legs[static_cast<std::size_t>(leg)].stance_anchor_world;
        if (!world) {
            out.binding = BindingConstraint::MissingSupportedGeometry;
            return out;
        }
        anchors_world[i] = *world;
        all_anchors[static_cast<std::size_t>(leg)] = *world;
        const Vec3 body = pose.toBody(*world, 0.0);
        support.effective_support[static_cast<std::size_t>(leg)] = true;
        support.foot_xy_body_m[static_cast<std::size_t>(leg)] = {body.x, body.y};
        support.support_point_source[static_cast<std::size_t>(leg)] = SupportPointSource::JointFk;
        support.support_count += 1;
        com_x += body.x;
        com_y += body.y;
    }
    support.projected_com_xy_m = {com_x / 3.0, com_y / 3.0};
    const Vec3 projected_com_body{support.projected_com_xy_m.x, support.projected_com_xy_m.y, 0.0};

    out.polygon_clearance_m =
        supportPolygonClearanceExcludingLeg(support, req.donor, req.margin_m, req.inset_m);
    if (!(out.polygon_clearance_m >= 0.0)) {
        out.binding = BindingConstraint::Clearance;
        return out;
    }

    const auto forecast = forecastWaveSupport(
        pose, geometry.legGeometry, receivers, anchors_world, projected_com_body,
        std::min(kForecastMaxS, std::max(req.confirm_by_s, path_lead_s)), req.margin_m, req.inset_m);
    out.forecast_support_s = forecast.duration_s;
    if (forecast.limit == WaveSupportForecast::Limit::ReachInset ||
        forecast.limit == WaveSupportForecast::Limit::JointReach) {
        out.binding = BindingConstraint::Reach;
        return out;
    }
    if (forecast.limit == WaveSupportForecast::Limit::Margin ||
        forecast.limit == WaveSupportForecast::Limit::MissingGeometry) {
        out.binding = BindingConstraint::Clearance;
        return out;
    }

    all_anchors[static_cast<std::size_t>(req.donor)] = touchdown_world;
    out.following_support_s = forecastFollowingWaveSupport(
        pose, geometry, all_anchors, req.donor, req.next_donor, projected_com_body,
        req.required_swing_s, kForecastMaxS, req.margin_m, req.inset_m);
    out.ok = true;
    return out;
}

double motionBudgetS(const Request& req) {
    return req.confirm_by_s - req.earliest_release_s - req.preparation_reserve_s -
           req.landing_proof_reserve_s;
}

LegState legStateFromJoints(const Vec3& joints_rad) {
    LegState state{};
    state.joint_state[0].pos_rad = AngleRad{joints_rad.x};
    state.joint_state[1].pos_rad = AngleRad{joints_rad.y};
    state.joint_state[2].pos_rad = AngleRad{joints_rad.z};
    return state;
}

Vec3 jointsFromLegState(const LegState& state) {
    return {state.joint_state[0].pos_rad.value, state.joint_state[1].pos_rad.value,
            state.joint_state[2].pos_rad.value};
}

struct RateFitScreen {
    bool ok{false};
    BindingConstraint binding{BindingConstraint::Rate};
    double arrival_s{std::numeric_limits<double>::quiet_NaN()};
    double duration_s{std::numeric_limits<double>::quiet_NaN()};
};

RateFitScreen fitFinalistSwing(const MeasuredSnapshot& snap, const Request& req,
                               const HexapodGeometry& geometry, const Vec3& touchdown_world,
                               double available_s) {
    RateFitScreen out{};
    if (!(req.command_dt_s >= 0.001) || !(available_s > 3.0 * req.command_dt_s) ||
        !(req.rate_scale > 0.0) || !(req.lift_clearance_m > 0.0)) {
        out.binding = BindingConstraint::Rate;
        return out;
    }
    const auto& geo = geometry.legGeometry[static_cast<std::size_t>(req.donor)];
    const auto& evidence = snap.legs[static_cast<std::size_t>(req.donor)];
    const LegState issued = legStateFromJoints(evidence.issued_joints_rad);
    for (const auto& joint : issued.joint_state) {
        if (!std::isfinite(joint.pos_rad.value)) {
            out.binding = BindingConstraint::InvalidEvidence;
            return out;
        }
    }
    const auto pose = makePose(snap);
    LegFK fk;
    const Vec3 start_body = fk.footInBodyFrame(issued, geo).pos_body_m;
    const Vec3 land_body = pose.toBody(touchdown_world, 0.0);
    if (!std::isfinite(start_body.x) || !std::isfinite(land_body.x) ||
        !std::isfinite(land_body.y) || !std::isfinite(land_body.z)) {
        out.binding = BindingConstraint::Reach;
        return out;
    }
    // Match the controller exchange fitter: search lift clearances / profiles
    // instead of a single midpoint apex (which rate-fails live slots).
    LegState measured = issued;
    for (auto& joint : measured.joint_state) {
        joint.vel_radps.value = 0.0;
    }
    const Vec3 world_up{0.0, 0.0, 1.0};
    const double ground_projection_m =
        std::isfinite(req.stance_height_m) ? -req.stance_height_m : land_body.z;
    const Vec3 nominal_lift{std::lerp(start_body.x, land_body.x, 0.2),
                            std::lerp(start_body.y, land_body.y, 0.2),
                            start_body.z + req.lift_clearance_m};
    const RateFeasibleSwingRequest swing_request{
        issued, measured, nominal_lift, land_body, world_up, ground_projection_m,
        available_s, req.command_dt_s, req.rate_scale, false, 0.0};
    const auto selected = selectRateFeasibleSwing(swing_request, geo, true);
    if (!selected.plan) {
        out.binding = BindingConstraint::Rate;
        return out;
    }
    out.ok = true;
    out.binding = BindingConstraint::None;
    out.arrival_s = selected.plan->arrival_s;
    out.duration_s = selected.plan->duration_s;
    return out;
}

}  // namespace

std::string_view fixtureLabel(FixtureId id) {
    switch (id) {
    case FixtureId::R1ShortHorizonInsufficientSupport:
        return "r1-short-horizon-insufficient-support";
    case FixtureId::PositiveSupportedReturn:
        return "positive-supported-return";
    case FixtureId::DiagonalPassingReference:
        return "diagonal-passing-reference";
    }
    return "unknown";
}

bool identitiesMatch(const MeasuredSnapshot& a, const MeasuredSnapshot& b) {
    return a.sample_id == b.sample_id && a.command_time_us == b.command_time_us &&
           a.acquisition_time_us == b.acquisition_time_us && a.frame_epoch == b.frame_epoch &&
           a.command_identity == b.command_identity && a.intent_generation == b.intent_generation;
}

bool identitiesMatch(const Request& a, const Request& b) {
    return a.intent_generation == b.intent_generation &&
           a.proposal_identity == b.proposal_identity && a.command_identity == b.command_identity &&
           a.donor == b.donor && a.receiving_mask == b.receiving_mask;
}

FixtureCase makeFixture(FixtureId id) {
    FixtureCase fixture{};
    fixture.id = id;
    fixture.label = fixtureLabel(id).data();

    MeasuredSnapshot snap{};
    snap.command_time_us = 57'650'000;
    snap.acquisition_time_us = 57'649'500;
    snap.sample_id = 11'430;
    snap.frame_epoch = 7;
    snap.pose_valid = true;
    // Z-up world; body XY is the support plane (matches SupportExchangePose helpers).
    snap.body_position_world = {0.0, 0.0, 0.12};
    snap.body_rpy_rad = {};
    snap.body_twist_world_mps = {0.12, 0.02, 0.0};
    snap.body_yaw_rate_radps = 0.0;
    snap.intent_generation = 42;
    snap.command_identity = 9001;
    snap.floor_height_m = 0.0;
    snap.landing_patch_known = true;

    constexpr int kDonor = 1;
    constexpr unsigned kReceivers = (1u << 0) | (1u << 3) | (1u << 4);
    const std::array<Vec3, kNumLegs> anchors{
        xy(0.12, 0.10), xy(0.12, -0.10), xy(0.00, 0.14),
        xy(0.00, -0.14), xy(-0.12, 0.10), xy(-0.12, -0.10),
    };
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& evidence = snap.legs[static_cast<std::size_t>(leg)];
        evidence.joints_valid = true;
        evidence.joint_age_us = 5'000;
        evidence.issued_joints_rad = {0.1, 0.4, -1.1};
        evidence.measured_joints_rad = evidence.issued_joints_rad;
        evidence.stance_anchor_world = anchors[static_cast<std::size_t>(leg)];
        if (leg == kDonor) {
            evidence.contact_raw = false;
            evidence.contact_fused = false;
            evidence.load_n = 0.0;
        } else if (bit(kReceivers, leg)) {
            evidence.contact_raw = true;
            evidence.contact_fused = true;
            evidence.load_n = 8.0;
        } else {
            evidence.contact_raw = true;
            evidence.contact_fused = true;
            evidence.load_n = 4.0;
        }
    }

    Request req{};
    req.intent_generation = snap.intent_generation;
    req.proposal_identity = 501;
    req.command_identity = snap.command_identity;
    req.donor = kDonor;
    req.next_donor = 2;
    req.receiving_mask = kReceivers;
    req.earliest_release_s = 0.0;
    req.confirm_by_s = 0.320;
    req.nominal_lift_s = 0.040;
    req.nominal_touchdown_s = 0.260;
    req.required_swing_s = 0.290;
    req.governed_vx_mps = 0.10;
    req.governed_vy_mps = 0.0;
    req.stance_height_m = 0.120;
    req.nominal_touchdown_world = xy(0.13, -0.11);
    req.following_step_required = true;
    req.min_following_support_s = 0.080;

    fixture.snapshot = snap;
    fixture.request = req;

    switch (id) {
    case FixtureId::R1ShortHorizonInsufficientSupport:
        fixture.request.measured_support_horizon_s = 0.090;
        fixture.request.following_support_horizon_s = 0.040;
        fixture.request.required_swing_s = 0.290;
        fixture.request.confirm_by_s = 0.320;
        fixture.expected_kind = DecisionKind::Prepare;
        fixture.expected_binding = BindingConstraint::InsufficientTime;
        break;
    case FixtureId::PositiveSupportedReturn:
        fixture.snapshot.sample_id = 12'010;
        fixture.snapshot.command_time_us = 58'100'000;
        fixture.request.proposal_identity = 502;
        fixture.request.measured_support_horizon_s = 0.300;
        fixture.request.following_support_horizon_s = 0.160;
        fixture.request.required_swing_s = 0.220;
        fixture.request.confirm_by_s = 0.300;
        fixture.expected_kind = DecisionKind::Feasible;
        fixture.expected_binding = BindingConstraint::None;
        break;
    case FixtureId::DiagonalPassingReference:
        fixture.snapshot.sample_id = 10'700;
        fixture.snapshot.command_time_us = 53'500'000;
        fixture.snapshot.body_twist_world_mps = {0.08, 0.08, 0.0};
        fixture.request.proposal_identity = 503;
        fixture.request.donor = 0;
        fixture.request.next_donor = 3;
        fixture.request.receiving_mask = (1u << 2) | (1u << 4) | (1u << 5);
        fixture.request.measured_support_horizon_s = 0.280;
        fixture.request.following_support_horizon_s = 0.200;
        fixture.request.required_swing_s = 0.200;
        fixture.request.confirm_by_s = 0.280;
        fixture.request.nominal_touchdown_world = xy(0.14, 0.11);
        for (int leg = 0; leg < kNumLegs; ++leg) {
            auto& evidence = fixture.snapshot.legs[static_cast<std::size_t>(leg)];
            if (leg == fixture.request.donor) {
                evidence.contact_raw = false;
                evidence.contact_fused = false;
                evidence.load_n = 0.0;
            } else if (bit(fixture.request.receiving_mask, leg)) {
                evidence.contact_raw = true;
                evidence.contact_fused = true;
                evidence.load_n = 8.0;
            } else {
                evidence.contact_raw = true;
                evidence.contact_fused = true;
                evidence.load_n = 3.5;
            }
        }
        fixture.expected_kind = DecisionKind::Feasible;
        fixture.expected_binding = BindingConstraint::None;
        break;
    }
    return fixture;
}

void alignFixtureToGeometry(FixtureCase& fixture, const HexapodGeometry& geometry) {
    const double height = fixture.request.stance_height_m;
    fixture.snapshot.body_position_world = {0.0, 0.0, height};
    fixture.snapshot.floor_height_m = 0.0;
    const auto pose = makePose(fixture.snapshot);
    const auto nominal = computeNominalStance(geometry, height);
    for (int leg = 0; leg < kNumLegs; ++leg) {
        auto& evidence = fixture.snapshot.legs[static_cast<std::size_t>(leg)];
        evidence.stance_anchor_world = pose.toWorld(nominal[static_cast<std::size_t>(leg)], 0.0);
        if (const auto joints = LegIK::solveReachableFoot(
                FootTarget{nominal[static_cast<std::size_t>(leg)]},
                geometry.legGeometry[static_cast<std::size_t>(leg)])) {
            evidence.issued_joints_rad = jointsFromLegState(*joints);
            evidence.measured_joints_rad = evidence.issued_joints_rad;
            evidence.joints_valid = true;
        }
    }
    const int donor = fixture.request.donor;
    // Keep the nominal donor stance as the touchdown seed so annulus screens
    // see an in-reach point; search shifts stay inside the shift budget.
    fixture.request.nominal_touchdown_world =
        pose.toWorld(nominal[static_cast<std::size_t>(donor)], 0.0);
    fixture.request.nominal_touchdown_world.z = *fixture.snapshot.floor_height_m;
}

Decision evaluate(const MeasuredSnapshot& snapshot, const Request& request,
                  const HexapodGeometry* geometry) {
    BindingConstraint binding = BindingConstraint::None;
    if (!validateSnapshot(snapshot, request, binding)) {
        return refuse(binding);
    }

    const double floor_z = *snapshot.floor_height_m;
    const double budget = motionBudgetS(request);
    if (!(budget > kMinMotionReserveS) || !(request.required_swing_s > 0.0)) {
        return refuse(BindingConstraint::InsufficientTime);
    }

    const auto paths = makeBodyPaths(snapshot, request);
    const auto touchdowns = makeTouchdowns(request, floor_z);

    Decision best_prepare = refuse(BindingConstraint::InsufficientTime);
    Decision best_feasible = refuse(BindingConstraint::ExhaustedBudget);
    int screened = 0;
    int fitted = 0;

    for (const auto& path : paths) {
        for (const auto& touchdown : touchdowns) {
            if (screened >= kMaxBodyPaths * kMaxTouchdownsPerPath) {
                break;
            }
            ++screened;

            const double shift_reach = shiftReachReserve(request, touchdown);
            if (shift_reach < 0.0) {
                continue;
            }

            // Measured support horizon gates release before geometry helpers. A
            // short achieved horizon must remain InsufficientTime (R1 case).
            const double need = request.required_swing_s + request.landing_proof_reserve_s;
            const double measured_horizon = request.measured_support_horizon_s;
            if (measured_horizon + 1e-9 < need) {
                if (path.kind == BodyPathKind::Hold || path.kind == BodyPathKind::Slowdown) {
                    Proposal prep{};
                    prep.source_sample_id = snapshot.sample_id;
                    prep.command_identity = request.command_identity;
                    prep.frame_epoch = snapshot.frame_epoch;
                    prep.donor = request.donor;
                    prep.receiving_mask = request.receiving_mask;
                    prep.body_path = path.kind;
                    prep.touchdown_world = touchdown;
                    prep.earliest_release_s = request.earliest_release_s;
                    prep.arrival_s = request.nominal_touchdown_s;
                    prep.confirm_by_s = request.confirm_by_s;
                    prep.support_reserve_s = measured_horizon - need;
                    prep.reach_reserve_m = shift_reach;
                    prep.following_support_s = request.following_support_horizon_s;
                    prep.following_feasible =
                        request.following_support_horizon_s >= request.min_following_support_s;
                    prep.limiting_leg = request.donor;
                    if (geometry != nullptr) {
                        const auto preview =
                            screenWithHelpers(snapshot, request, *geometry, touchdown, path.lead_s);
                        prep.used_geometry_helpers = true;
                        prep.annulus_reach_margin_m = preview.annulus_margin_m;
                        prep.polygon_clearance_m = preview.polygon_clearance_m;
                        prep.forecast_support_s = preview.forecast_support_s;
                    }
                    if (best_prepare.kind != DecisionKind::Prepare) {
                        best_prepare = prepare(BindingConstraint::InsufficientTime, prep,
                                               screened, fitted);
                    }
                }
                continue;
            }

            GeometryScreen geometry_screen{};
            double reach = shift_reach;
            double horizon = measured_horizon;
            if (geometry != nullptr) {
                geometry_screen =
                    screenWithHelpers(snapshot, request, *geometry, touchdown, path.lead_s);
                if (!geometry_screen.ok) {
                    if ((geometry_screen.binding == BindingConstraint::Reach ||
                         geometry_screen.binding == BindingConstraint::Clearance ||
                         geometry_screen.binding ==
                             BindingConstraint::MissingSupportedGeometry) &&
                        (path.kind == BodyPathKind::Hold || path.kind == BodyPathKind::Slowdown) &&
                        best_prepare.kind != DecisionKind::Prepare) {
                        Proposal prep{};
                        prep.source_sample_id = snapshot.sample_id;
                        prep.command_identity = request.command_identity;
                        prep.frame_epoch = snapshot.frame_epoch;
                        prep.donor = request.donor;
                        prep.receiving_mask = request.receiving_mask;
                        prep.body_path = path.kind;
                        prep.touchdown_world = touchdown;
                        prep.earliest_release_s = request.earliest_release_s;
                        prep.arrival_s = request.nominal_touchdown_s;
                        prep.confirm_by_s = request.confirm_by_s;
                        prep.reach_reserve_m = geometry_screen.annulus_margin_m;
                        prep.used_geometry_helpers = true;
                        prep.annulus_reach_margin_m = geometry_screen.annulus_margin_m;
                        prep.polygon_clearance_m = geometry_screen.polygon_clearance_m;
                        prep.forecast_support_s = geometry_screen.forecast_support_s;
                        prep.limiting_leg = request.donor;
                        best_prepare =
                            prepare(geometry_screen.binding, prep, screened, fitted);
                    }
                    continue;
                }
                reach = std::min(shift_reach, geometry_screen.annulus_margin_m);
                if (std::isfinite(geometry_screen.forecast_support_s)) {
                    horizon = std::min(horizon, geometry_screen.forecast_support_s);
                }
                if (horizon + 1e-9 < need) {
                    if ((path.kind == BodyPathKind::Hold || path.kind == BodyPathKind::Slowdown) &&
                        best_prepare.kind != DecisionKind::Prepare) {
                        Proposal prep{};
                        prep.source_sample_id = snapshot.sample_id;
                        prep.command_identity = request.command_identity;
                        prep.frame_epoch = snapshot.frame_epoch;
                        prep.donor = request.donor;
                        prep.receiving_mask = request.receiving_mask;
                        prep.body_path = path.kind;
                        prep.touchdown_world = touchdown;
                        prep.earliest_release_s = request.earliest_release_s;
                        prep.arrival_s = request.nominal_touchdown_s;
                        prep.confirm_by_s = request.confirm_by_s;
                        prep.support_reserve_s = horizon - need;
                        prep.reach_reserve_m = reach;
                        prep.following_support_s = request.following_support_horizon_s;
                        prep.following_feasible = request.following_support_horizon_s >=
                                                   request.min_following_support_s;
                        prep.limiting_leg = request.donor;
                        prep.used_geometry_helpers = true;
                        prep.annulus_reach_margin_m = geometry_screen.annulus_margin_m;
                        prep.polygon_clearance_m = geometry_screen.polygon_clearance_m;
                        prep.forecast_support_s = geometry_screen.forecast_support_s;
                        best_prepare = prepare(BindingConstraint::InsufficientTime, prep,
                                               screened, fitted);
                    }
                    continue;
                }
            }

            if (need > budget + 1e-9) {
                continue;
            }

            if (fitted >= kMaxFitFinalists) {
                break;
            }
            ++fitted;

            RateFitScreen rate_fit{};
            double arrival_s = std::min(request.nominal_touchdown_s, budget);
            double support_need = need;
            if (geometry != nullptr) {
                // Finalists get a full rate-limited swing fit; failure is Rate/Reach.
                rate_fit = fitFinalistSwing(snapshot, request, *geometry, touchdown, budget);
                if (!rate_fit.ok) {
                    if ((path.kind == BodyPathKind::Hold || path.kind == BodyPathKind::Slowdown) &&
                        best_prepare.kind != DecisionKind::Prepare) {
                        Proposal prep{};
                        prep.source_sample_id = snapshot.sample_id;
                        prep.command_identity = request.command_identity;
                        prep.frame_epoch = snapshot.frame_epoch;
                        prep.donor = request.donor;
                        prep.receiving_mask = request.receiving_mask;
                        prep.body_path = path.kind;
                        prep.touchdown_world = touchdown;
                        prep.earliest_release_s = request.earliest_release_s;
                        prep.arrival_s = arrival_s;
                        prep.confirm_by_s = request.confirm_by_s;
                        prep.support_reserve_s = horizon - need;
                        prep.reach_reserve_m = reach;
                        prep.following_support_s = request.following_support_horizon_s;
                        prep.following_feasible = request.following_support_horizon_s >=
                                                   request.min_following_support_s;
                        prep.limiting_leg = request.donor;
                        prep.used_geometry_helpers = true;
                        prep.annulus_reach_margin_m = geometry_screen.annulus_margin_m;
                        prep.polygon_clearance_m = geometry_screen.polygon_clearance_m;
                        prep.forecast_support_s = geometry_screen.forecast_support_s;
                        best_prepare =
                            prepare(rate_fit.binding, prep, screened, fitted);
                    }
                    continue;
                }
                arrival_s = rate_fit.arrival_s;
                support_need = rate_fit.duration_s + request.landing_proof_reserve_s;
                if (horizon + 1e-9 < support_need) {
                    if ((path.kind == BodyPathKind::Hold || path.kind == BodyPathKind::Slowdown) &&
                        best_prepare.kind != DecisionKind::Prepare) {
                        Proposal prep{};
                        prep.source_sample_id = snapshot.sample_id;
                        prep.command_identity = request.command_identity;
                        prep.frame_epoch = snapshot.frame_epoch;
                        prep.donor = request.donor;
                        prep.receiving_mask = request.receiving_mask;
                        prep.body_path = path.kind;
                        prep.touchdown_world = touchdown;
                        prep.earliest_release_s = request.earliest_release_s;
                        prep.arrival_s = arrival_s;
                        prep.confirm_by_s = request.confirm_by_s;
                        prep.support_reserve_s = horizon - support_need;
                        prep.reach_reserve_m = reach;
                        prep.following_support_s = request.following_support_horizon_s;
                        prep.following_feasible = request.following_support_horizon_s >=
                                                   request.min_following_support_s;
                        prep.limiting_leg = request.donor;
                        prep.used_geometry_helpers = true;
                        prep.used_rate_fit = true;
                        prep.fitted_arrival_s = rate_fit.arrival_s;
                        prep.fitted_duration_s = rate_fit.duration_s;
                        prep.annulus_reach_margin_m = geometry_screen.annulus_margin_m;
                        prep.polygon_clearance_m = geometry_screen.polygon_clearance_m;
                        prep.forecast_support_s = geometry_screen.forecast_support_s;
                        best_prepare = prepare(BindingConstraint::InsufficientTime, prep,
                                               screened, fitted);
                    }
                    continue;
                }
            }

            Proposal proposal{};
            proposal.source_sample_id = snapshot.sample_id;
            proposal.command_identity = request.command_identity;
            proposal.frame_epoch = snapshot.frame_epoch;
            proposal.donor = request.donor;
            proposal.receiving_mask = request.receiving_mask;
            proposal.body_path = path.kind;
            proposal.touchdown_world = touchdown;
            proposal.earliest_release_s = request.earliest_release_s;
            proposal.arrival_s = arrival_s;
            proposal.confirm_by_s = request.confirm_by_s;
            proposal.support_reserve_s = horizon - support_need;
            proposal.reach_reserve_m = reach;
            proposal.following_support_s = request.following_support_horizon_s;
            // A positive geometric following forecast may tighten the request
            // value; zero/failed lookups keep the request's conditional evidence.
            if (geometry != nullptr && std::isfinite(geometry_screen.following_support_s) &&
                geometry_screen.following_support_s > 0.0) {
                proposal.following_support_s =
                    std::min(proposal.following_support_s, geometry_screen.following_support_s);
            }
            proposal.following_feasible =
                !request.following_step_required ||
                proposal.following_support_s >= request.min_following_support_s;
            proposal.limiting_leg = request.donor;
            proposal.used_geometry_helpers = geometry != nullptr;
            proposal.annulus_reach_margin_m = geometry_screen.annulus_margin_m;
            proposal.polygon_clearance_m = geometry_screen.polygon_clearance_m;
            proposal.forecast_support_s = geometry_screen.forecast_support_s;
            if (rate_fit.ok) {
                proposal.used_rate_fit = true;
                proposal.fitted_arrival_s = rate_fit.arrival_s;
                proposal.fitted_duration_s = rate_fit.duration_s;
            }

            if (request.following_step_required && !proposal.following_feasible) {
                if (best_prepare.kind != DecisionKind::Prepare) {
                    best_prepare = prepare(BindingConstraint::DeadEndNextStep, proposal,
                                           screened, fitted);
                }
                continue;
            }

            const bool better =
                best_feasible.kind != DecisionKind::Feasible ||
                (path.kind == BodyPathKind::Continue &&
                 best_feasible.proposal->body_path != BodyPathKind::Continue) ||
                (path.kind == best_feasible.proposal->body_path &&
                 proposal.support_reserve_s > best_feasible.proposal->support_reserve_s + 1e-9);
            if (better) {
                best_feasible = {DecisionKind::Feasible, BindingConstraint::None, proposal,
                                 screened, fitted};
            }
        }
        if (fitted >= kMaxFitFinalists) {
            break;
        }
    }

    if (best_feasible.kind == DecisionKind::Feasible) {
        best_feasible.candidates_screened = screened;
        best_feasible.candidates_fitted = fitted;
        return best_feasible;
    }
    if (best_prepare.kind == DecisionKind::Prepare) {
        best_prepare.candidates_screened = screened;
        best_prepare.candidates_fitted = fitted;
        return best_prepare;
    }
    return refuse(BindingConstraint::Reach, screened, fitted);
}

WaveBookingAssessment assessWaveBooking(const WaveBookingBudget& budget) {
    const auto validDuration = [](double seconds) { return std::isfinite(seconds) && seconds >= 0.0; };
    constexpr unsigned all_legs = (1u << kNumLegs) - 1u;
    if (budget.donor < 0 || budget.donor >= kNumLegs ||
        ((budget.receiving_mask | budget.freshly_loaded_mask) & ~all_legs) ||
        popcount(budget.receiving_mask) != 3 || bit(budget.receiving_mask, budget.donor) ||
        !validDuration(budget.support_s) || !validDuration(budget.prepare_s) ||
        !(validDuration(budget.touchdown_proof_s) && budget.touchdown_proof_s > 0.0) ||
        (budget.travel_and_descent_s && !validDuration(*budget.travel_and_descent_s)) ||
        (budget.loaded_rise && !validDuration(budget.loaded_rise->elapsed_s)) ||
        (budget.minimum_following_support_s && !validDuration(*budget.minimum_following_support_s)) ||
        (budget.following_support_s && !validDuration(*budget.following_support_s))) return {};

    WaveBookingAssessment assessment;
    const auto finish = [&](WaveBookingLimit limit) {
        assessment.limit = limit;
        return assessment;
    };
    if ((budget.freshly_loaded_mask & budget.receiving_mask) != budget.receiving_mask) {
        return finish(WaveBookingLimit::ReceiversUnproven);
    }
    const double after_overhead = budget.support_s - budget.prepare_s - budget.touchdown_proof_s;
    if (after_overhead <= 0.0) return finish(WaveBookingLimit::NoClearanceTime);
    if (!budget.travel_and_descent_s) return finish(WaveBookingLimit::MissingMotionFit);

    const double lift_budget = after_overhead - *budget.travel_and_descent_s;
    assessment.clearance_budget_s = lift_budget;
    if (lift_budget <= 0.0) return finish(WaveBookingLimit::NoClearanceTime);
    // The same allowance is used by the legacy coordinator for deadline
    // rounding. It does not extend the planner's reserved window.
    constexpr double kTimeRoundoffS = 1e-9;
    if (budget.loaded_rise) {
        const auto& rise = *budget.loaded_rise;
        if (rise.kind == LoadedRiseEvidence::Kind::ConservativeClearBy) {
            assessment.clearance_slack_s = lift_budget - rise.elapsed_s;
            if (*assessment.clearance_slack_s < -kTimeRoundoffS) {
                return finish(WaveBookingLimit::LoadedRiseExceedsBudget);
            }
        } else if (rise.elapsed_s + kTimeRoundoffS >= lift_budget) {
            return finish(WaveBookingLimit::LoadedRiseExceedsBudget);
        }
    }
    if (budget.minimum_following_support_s) {
        if (!budget.following_support_s) return finish(WaveBookingLimit::FollowingSupportUnknown);
        if (*budget.following_support_s + kTimeRoundoffS < *budget.minimum_following_support_s) {
            return finish(WaveBookingLimit::FollowingSupportTooShort);
        }
    }
    if (!assessment.clearance_slack_s) return finish(WaveBookingLimit::LoadedRiseUnknown);
    return finish(WaveBookingLimit::WithinBudget);
}

namespace {

// A contact on the ground and its last accepted command are distinct states.
// Model a horizontal rebase during preparation while preserving issued world
// height. Neither kinematic fit nor rate reserve establishes contact load.
WaveReceiverFit fitWaveReceiverPath(const WavePathRequest& request, const SupportExchangePose& path,
                                    const std::array<int, 3>& receivers, const std::array<Vec3, 3>& measured,
                                    const HexapodGeometry& geometry, double horizon_s) {
    WaveReceiverFit result;
    std::array<Vec3, 3> start;
    std::array<Vec3, 3> target;
    std::array<LegState, 3> previous;
    double max_rebase_m = 0.0;
    std::optional<double> static_rebase_s{0.0};
    LegFK fk;
    for (std::size_t i = 0; i < receivers.size(); ++i) {
        const auto foot = receivers[i];
        const auto& issued = request.issued_receivers[foot];
        const auto& geo = geometry.legGeometry[foot];
        if (!issued) {
            result.limiting_foot = foot;
            return result;
        }
        previous[i] = *issued;
        start[i] = path.toWorld(fk.footInBodyFrame(*issued, geo).pos_body_m, 0.0);
        target[i] = {measured[i].x, measured[i].y, start[i].z};
        const double gap_m = vecNorm(target[i] - start[i]);
        if (!std::isfinite(gap_m)) {
            result.limiting_foot = foot;
            return result;
        }
        max_rebase_m = std::max(max_rebase_m, gap_m);
        // Stationary-pose joint travel helps explain the first binding tick.
        // The moving-body feasibility decision uses the per-tick fit below.
        const auto stationary_target = LegIK::solveReachableFoot(FootTarget{path.toBody(target[i], 0.0)}, geo);
        const auto travel = stationary_target
            ? swingJointTravelTime(*issued, *stationary_target, geo, request.rate_scale) : std::nullopt;
        if (static_rebase_s && travel) {
            static_rebase_s = std::max(*static_rebase_s, *travel);
        } else {
            static_rebase_s.reset();
        }
    }
    result.max_xy_rebase_m = max_rebase_m;
    result.static_rebase_s = static_rebase_s;

    const double prepare_s = request.budget.prepare_s;
    for (int tick = 1; result.fitted_s < horizon_s - 1e-9; ++tick) {
        const double time_s = std::min(horizon_s, tick * request.dt_s);
        const double fraction = prepare_s > 0.0 ? std::min(1.0, time_s / prepare_s) : 1.0;
        for (std::size_t i = 0; i < receivers.size(); ++i) {
            const auto foot = receivers[i];
            const auto& geo = geometry.legGeometry[foot];
            const Vec3 body_target = path.toBody(start[i] + (target[i] - start[i]) * fraction, time_s);
            const auto joints = foot_reachability::footInReachAnnulus(geo, body_target)
                ? LegIK::solveReachableFoot(FootTarget{body_target}, geo) : std::nullopt;
            if (!joints) {
                result.limit = WaveReceiverLimit::Reach;
                result.limiting_foot = foot;
                return result;
            }
            const auto travel = swingJointTravelTime(previous[i], *joints, geo, request.rate_scale);
            if (!travel || *travel > time_s - result.fitted_s + 1e-9) {
                result.limit = WaveReceiverLimit::Rate;
                result.limiting_foot = foot;
                return result;
            }
            previous[i] = *joints;
        }
        result.fitted_s = time_s;
    }
    result.limit = WaveReceiverLimit::Fits;
    return result;
}

}  // namespace

std::array<WavePathCandidate, 2> previewWavePaths(const WavePathRequest& request,
                                                const HexapodGeometry& geometry) {
    std::array<WavePathCandidate, 2> candidates{};
    candidates[1].body_path = BodyPathKind::Slowdown;
    for (auto& candidate : candidates) {
        candidate.budget = request.budget;
        candidate.budget.travel_and_descent_s.reset();
        candidate.budget.following_support_s.reset();
        // A familiar starting pose is insufficient provenance for transferring
        // a rise bound to a new fitted trajectory or release time.
        candidate.budget.loaded_rise.reset();
        candidate.assessment = assessWaveBooking(candidate.budget);
    }

    constexpr unsigned all_legs = (1u << kNumLegs) - 1u;
    const int donor = request.budget.donor;
    const auto mask = request.budget.receiving_mask;
    if (donor < 0 || donor >= kNumLegs || (mask & ~all_legs) || popcount(mask) != 3 || bit(mask, donor) ||
        (request.budget.freshly_loaded_mask & mask) != mask ||
        !(request.dt_s >= .001 && request.dt_s < .05 && request.budget.prepare_s >= 0.0 &&
          request.budget.prepare_s < request.budget.support_s && request.budget.support_s <= 1.0 &&
          request.budget.touchdown_proof_s > 0.0 &&
          request.budget.touchdown_proof_s <= WaveStepExecutor::kLandingGraceS &&
          request.brake_response_s > 0.0 && std::isfinite(request.brake_response_s))) return candidates;

    const auto receivers = triangleFromMask(mask);
    std::array<Vec3, 3> anchors;
    for (std::size_t i = 0; i < receivers.size(); ++i) {
        const auto& anchor = request.measured_plants_world[receivers[i]];
        if (!anchor) {
            for (auto& candidate : candidates) {
                candidate.budget.freshly_loaded_mask &= ~(1u << receivers[i]);
                candidate.assessment = assessWaveBooking(candidate.budget);
            }
            return candidates;
        }
        anchors[i] = *anchor;
    }
    const auto& leg = geometry.legGeometry[donor];
    LegFK fk;
    const Vec3 issued_world = request.measured_pose.toWorld(fk.footInBodyFrame(request.issued, leg).pos_body_m, 0.0);
    const Vec3 measured_world = request.measured_pose.toWorld(fk.footInBodyFrame(request.measured, leg).pos_body_m, 0.0);

    for (auto& candidate : candidates) {
        auto path = request.measured_pose;
        path.brake_response_s = candidate.body_path == BodyPathKind::Slowdown ? request.brake_response_s : 0.0;
        candidate.support = forecastWaveSupport(path, geometry.legGeometry, receivers, anchors,
            request.projected_com_body, request.budget.support_s, request.margin_m, request.inset_m);
        candidate.budget.support_s = candidate.support.duration_s;
        candidate.release_pose = path.at(request.budget.prepare_s);

        // Model preparation as world-anchored stance. Check that the
        // required donor rebase can keep pace during preparation.
        LegState issued = request.issued;
        const auto prepared = [&] {
            double last_s = 0.0;
            for (int tick = 1; last_s < request.budget.prepare_s; ++tick) {
                const double time_s = std::min(request.budget.prepare_s, tick * request.dt_s);
                if (time_s - last_s <= 1e-9) break;
                const auto target = LegIK::solveReachableFoot(FootTarget{path.toBody(issued_world, time_s)}, leg);
                if (!target) return false;
                const auto travel = swingJointTravelTime(issued, *target, leg, request.rate_scale);
                if (!travel || *travel > time_s - last_s + 1e-9) return false;
                issued = *target;
                last_s = time_s;
            }
            return true;
        };
        const double available_s = candidate.budget.support_s - candidate.budget.prepare_s -
                                   candidate.budget.touchdown_proof_s;
        if (available_s > 0.0 && prepared()) {
            const auto measured = LegIK::solveReachableFoot(
                FootTarget{candidate.release_pose.toBody(measured_world, 0.0)}, leg);
            if (measured) {
                const double duration_s = std::min(WaveStepExecutor::kMaximumSwingS,
                    std::floor((available_s + 1e-9) / request.dt_s) * request.dt_s);
                const auto fit = [&](const Vec3& landing) {
                    return fitWaveWorldDeparture(candidate.release_pose, leg, issued, *measured,
                        landing, duration_s, request.budget.touchdown_proof_s, request.dt_s, request.rate_scale);
                };
                candidate.swing = fit(request.landing_world);
                if (!candidate.swing) {
                    const Vec3 toward_toe{measured_world.x - request.landing_world.x,
                                          measured_world.y - request.landing_world.y, 0.0};
                    const double distance = vecNorm(toward_toe);
                    if (distance > 0.0 && std::isfinite(distance)) {
                        const double shift_m = std::min(distance, kMaxLiveTouchdownApplyM);
                        candidate.swing = fit(request.landing_world + toward_toe * (shift_m / distance));
                        if (candidate.swing) candidate.landing_shift_m = shift_m;
                    }
                }
            }
        }
        if (candidate.swing) {
            const auto& swing = *candidate.swing;
            candidate.budget.support_s = candidate.budget.prepare_s + swing.duration_s +
                                        candidate.budget.touchdown_proof_s;
            candidate.budget.travel_and_descent_s = swing.duration_s - swing.descent_start_s;
            if (candidate.budget.minimum_following_support_s && request.next_donor >= 0) {
                auto plants = request.measured_plants_world;
                plants[donor] = swing.world_departure->landing_world;
                candidate.budget.following_support_s = forecastFollowingWaveSupport(path, geometry,
                    plants, donor, request.next_donor, request.projected_com_body, candidate.budget.support_s,
                    *candidate.budget.minimum_following_support_s, request.margin_m, request.inset_m);
            }
        }
        candidate.assessment = assessWaveBooking(candidate.budget);
        if (candidate.budget.support_s > 0.0) {
            candidate.receiver_fit = fitWaveReceiverPath(request, path, receivers, anchors, geometry,
                                                         candidate.budget.support_s);
        }
    }
    return candidates;
}

bool shadowEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_SHADOW");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

bool liveEnabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("HEXAPOD_NATIVE_BODY_FOOTHOLD_LIVE");
        return value && std::string_view(value) == "1";
    }();
    return enabled;
}

namespace {

// Emit JSON numbers without nan/inf so shadow/live lines stay machine-parseable.
void appendJsonNumber(char* buffer, std::size_t capacity, double value) {
    if (!std::isfinite(value)) {
        std::snprintf(buffer, capacity, "null");
        return;
    }
    std::snprintf(buffer, capacity, "%.6f", value);
}

const char* waveBookingLimitName(WaveBookingLimit limit) {
    switch (limit) {
        case WaveBookingLimit::InvalidEvidence: return "invalid_evidence";
        case WaveBookingLimit::ReceiversUnproven: return "receivers_unproven";
        case WaveBookingLimit::MissingMotionFit: return "missing_motion_fit";
        case WaveBookingLimit::NoClearanceTime: return "no_clearance_time";
        case WaveBookingLimit::LoadedRiseUnknown: return "loaded_rise_unknown";
        case WaveBookingLimit::LoadedRiseExceedsBudget: return "loaded_rise_exceeds_budget";
        case WaveBookingLimit::FollowingSupportUnknown: return "following_support_unknown";
        case WaveBookingLimit::FollowingSupportTooShort: return "following_support_too_short";
        case WaveBookingLimit::WithinBudget: return "within_budget";
    }
    return "invalid_evidence";
}

const char* waveReceiverLimitName(WaveReceiverLimit limit) {
    switch (limit) {
        case WaveReceiverLimit::MissingCommand: return "missing_command";
        case WaveReceiverLimit::Reach: return "reach";
        case WaveReceiverLimit::Rate: return "rate";
        case WaveReceiverLimit::Fits: return "fits";
    }
    return "missing_command";
}

std::array<char, 32> number(std::optional<double> value) {
    std::array<char, 32> buffer{};
    appendJsonNumber(buffer.data(), buffer.size(),
                     value.value_or(std::numeric_limits<double>::quiet_NaN()));
    return buffer;
}

}  // namespace

void traceWaveBooking(const WaveBookingBudget& budget, std::uint64_t time_us,
                      std::uint64_t sample_id, const char* stage, const char* timing_basis,
                      std::optional<double> braked_support_s) {
    const auto assessment = assessWaveBooking(budget);
    std::fprintf(stderr, "{\"kind\":\"wave_booking_shadow\",\"schema_version\":1,"
        "\"time_us\":%llu,\"sample_id\":%llu,\"stage\":\"%s\",\"timing_basis\":\"%s\",\"donor\":%d,"
        "\"receiving_mask\":%u,\"freshly_loaded_mask\":%u,\"binding\":\"%s\","
        "\"support_s\":%s,\"preparation_s\":%s,\"travel_and_descent_s\":%s,\"touchdown_proof_s\":%s,"
        "\"clearance_budget_s\":%s,\"following_support_s\":%s,\"braked_support_geometry_s\":%s}\n",
        static_cast<unsigned long long>(time_us), static_cast<unsigned long long>(sample_id),
        stage, timing_basis, budget.donor, budget.receiving_mask, budget.freshly_loaded_mask,
        waveBookingLimitName(assessment.limit),
        number(budget.support_s).data(), number(budget.prepare_s).data(),
        number(budget.travel_and_descent_s).data(), number(budget.touchdown_proof_s).data(),
        number(assessment.clearance_budget_s).data(), number(budget.following_support_s).data(),
        number(braked_support_s).data());
}

void traceWavePath(const WavePathCandidate& candidate, std::uint64_t time_us,
                   std::uint64_t sample_id, const char* stage) {
    const auto& budget = candidate.budget;
    const auto& assessment = candidate.assessment;
    const auto& swing = candidate.swing;
    std::fprintf(stderr, "{\"kind\":\"wave_path_candidate\",\"schema_version\":1,"
        "\"time_us\":%llu,\"sample_id\":%llu,\"stage\":\"%s\",\"body_path\":\"%s\",\"donor\":%d,"
        "\"receiving_mask\":%u,\"binding\":\"%s\",\"support_geometry_s\":%s,"
        "\"support_limit\":%d,\"limiting_leg\":%d,\"preparation_s\":%s,\"flight_s\":%s,"
        "\"landing_shift_m\":%s,"
        "\"release_speed_mps\":%s,\"travel_and_descent_s\":%s,\"touchdown_proof_s\":%s,"
        "\"clearance_budget_s\":%s,\"following_support_s\":%s,"
        "\"receiver_fit\":\"%s\",\"receiver_limiting_foot\":%d,\"receiver_fit_s\":%s,"
        "\"receiver_max_xy_rebase_m\":%s,\"receiver_static_rebase_s\":%s}\n",
        static_cast<unsigned long long>(time_us), static_cast<unsigned long long>(sample_id),
        stage, candidate.body_path == BodyPathKind::Slowdown ? "brake" : "continue", budget.donor,
        budget.receiving_mask, waveBookingLimitName(assessment.limit),
        number(candidate.support.duration_s).data(),
        static_cast<int>(candidate.support.limit), candidate.support.limiting_leg,
        number(budget.prepare_s).data(), number(swing ? std::optional{swing->duration_s} : std::nullopt).data(),
        number(swing ? std::optional{candidate.landing_shift_m} : std::nullopt).data(),
        number(vecNorm(candidate.release_pose.velocity_world)).data(),
        number(budget.travel_and_descent_s).data(), number(budget.touchdown_proof_s).data(),
        number(assessment.clearance_budget_s).data(), number(budget.following_support_s).data(),
        waveReceiverLimitName(candidate.receiver_fit.limit), candidate.receiver_fit.limiting_foot,
        number(candidate.receiver_fit.fitted_s).data(), number(candidate.receiver_fit.max_xy_rebase_m).data(),
        number(candidate.receiver_fit.static_rebase_s).data());
}


void traceLivePublish(const Decision& decision, std::uint64_t time_us, int donor,
                      unsigned receiving_mask, bool booked, bool touchdown_applied,
                      bool body_shift_applied) {
    const char* kind = decision.kind == DecisionKind::Feasible ? "feasible"
        : decision.kind == DecisionKind::Prepare ? "prepare" : "refuse";
    char fitted_arrival[32];
    char fitted_duration[32];
    char support_reserve[32];
    char reach_reserve[32];
    appendJsonNumber(fitted_arrival, sizeof(fitted_arrival),
                     decision.proposal ? decision.proposal->fitted_arrival_s
                                       : std::numeric_limits<double>::quiet_NaN());
    appendJsonNumber(fitted_duration, sizeof(fitted_duration),
                     decision.proposal ? decision.proposal->fitted_duration_s
                                       : std::numeric_limits<double>::quiet_NaN());
    appendJsonNumber(support_reserve, sizeof(support_reserve),
                     decision.proposal ? decision.proposal->support_reserve_s
                                       : std::numeric_limits<double>::quiet_NaN());
    appendJsonNumber(reach_reserve, sizeof(reach_reserve),
                     decision.proposal ? decision.proposal->reach_reserve_m
                                       : std::numeric_limits<double>::quiet_NaN());
    std::fprintf(stderr,
        "{\"kind\":\"body_foothold_live\",\"schema_version\":1,"
        "\"time_us\":%llu,\"donor\":%d,\"receiving_mask\":%u,\"booked\":%s,"
        "\"decision\":\"%s\",\"binding\":%d,\"screened\":%d,\"fitted\":%d,"
        "\"rate_fit\":%s,\"body_path\":%d,\"fitted_arrival_s\":%s,"
        "\"fitted_duration_s\":%s,\"support_reserve_s\":%s,\"reach_reserve_m\":%s,"
        "\"touchdown_applied\":%s,\"body_shift_applied\":%s",
        static_cast<unsigned long long>(time_us), donor, receiving_mask,
        booked ? "true" : "false", kind, static_cast<int>(decision.binding),
        decision.candidates_screened, decision.candidates_fitted,
        (decision.proposal && decision.proposal->used_rate_fit) ? "true" : "false",
        decision.proposal ? static_cast<int>(decision.proposal->body_path) : -1,
        fitted_arrival, fitted_duration, support_reserve, reach_reserve,
        touchdown_applied ? "true" : "false", body_shift_applied ? "true" : "false");
    if (decision.proposal) {
        std::fprintf(stderr, ",\"touchdown_world\":[%.6f,%.6f,%.6f]",
                     decision.proposal->touchdown_world.x, decision.proposal->touchdown_world.y,
                     decision.proposal->touchdown_world.z);
    }
    std::fprintf(stderr, "}\n");
}

ReleaseCommitScreen screenReleaseCommitTarget(const MeasuredSnapshot& snapshot,
                                              const Request& request,
                                              const HexapodGeometry& geometry,
                                              const Vec3& touchdown_world,
                                              double path_lead_s) {
    ReleaseCommitScreen out{};
    // Current receiving triangle was already authorized for this owner window —
    // keep that screen body-held so measured travel does not invent a ReachInset
    // miss inside a budget the exchange already accepted.
    const GeometryScreen geo = screenWithHelpers(snapshot, request, geometry, touchdown_world,
                                                 path_lead_s, /*hold_body_still=*/true);
    out.annulus_margin_m = geo.annulus_margin_m;
    out.polygon_clearance_m = geo.polygon_clearance_m;
    out.forecast_support_s = geo.forecast_support_s;
    if (!geo.ok) {
        out.binding = geo.binding;
        return out;
    }

    // Following-step / handback transition: measured body motion at release, with
    // the fitted donor plant against the snapshot receiving feet (callers should
    // stamp actual measured receivers into the snapshot before screening).
    auto pose = makePose(snapshot);
    const auto receivers = triangleFromMask(request.receiving_mask);
    std::array<std::optional<Vec3>, kNumLegs> all_anchors{};
    double com_x = 0.0;
    double com_y = 0.0;
    int anchor_count = 0;
    for (int leg : receivers) {
        if (leg < 0) {
            out.binding = BindingConstraint::MissingSupportedGeometry;
            return out;
        }
        const auto& world = snapshot.legs[static_cast<std::size_t>(leg)].stance_anchor_world;
        if (!world) {
            out.binding = BindingConstraint::MissingSupportedGeometry;
            return out;
        }
        all_anchors[static_cast<std::size_t>(leg)] = *world;
        const Vec3 body = pose.toBody(*world, 0.0);
        com_x += body.x;
        com_y += body.y;
        ++anchor_count;
    }
    if (anchor_count != 3) {
        out.binding = BindingConstraint::MissingSupportedGeometry;
        return out;
    }
    all_anchors[static_cast<std::size_t>(request.donor)] = touchdown_world;
    const Vec3 projected_com_body{com_x / 3.0, com_y / 3.0, 0.0};
    // Transition after the fitted swing arrives: receiving triangle + planted
    // donor must still support when next_donor leaves.
    out.following_support_s = forecastFollowingWaveSupport(
        pose, geometry, all_anchors, request.donor, request.next_donor, projected_com_body,
        request.required_swing_s, kForecastMaxS, request.margin_m, request.inset_m);
    if (request.following_step_required &&
        !(std::isfinite(out.following_support_s) &&
          out.following_support_s >= request.min_following_support_s - 1e-12)) {
        out.binding = BindingConstraint::DeadEndNextStep;
        return out;
    }
    out.ok = true;
    out.binding = BindingConstraint::None;
    return out;
}

Vec3 workingFrameTouchdownToBody(const Vec3& touchdown_world, double body_height_m) {
    const SupportExchangePose working{{0.0, 0.0, body_height_m}, {}, {}, {}};
    return working.toBody(touchdown_world, 0.0);
}

bool fitsOwnerDeadline(double slot_s, double landing_window_s, double owner_remain_s) {
    if (!(std::isfinite(slot_s) && slot_s > 0.0) ||
        !(std::isfinite(landing_window_s) && landing_window_s >= 0.0)) {
        return false;
    }
    if (!(std::isfinite(owner_remain_s) && owner_remain_s > 0.0)) {
        return false;
    }
    return slot_s + landing_window_s <= owner_remain_s + 1e-12;
}

RetargetResult tryRetargetSwingTouchdownDetailed(
    const RateFeasibleSwing& swing, const LegGeometry& leg, const Vec3& landing_body_m,
    double command_dt_s, double rate_scale, double max_xy_shift_m) {
    RetargetResult out{};
    const double duration_s = swing.duration_s;
    out.slot_s = duration_s;
    if (!(max_xy_shift_m >= 0.0) || !(command_dt_s >= 0.001) || !(rate_scale > 0.0) ||
        !(duration_s > 3.0 * command_dt_s)) {
        out.status = RetargetStatus::BadArgs;
        return out;
    }
    if (!std::isfinite(landing_body_m.x) || !std::isfinite(landing_body_m.y) ||
        !std::isfinite(landing_body_m.z)) {
        out.status = RetargetStatus::BadArgs;
        return out;
    }
    LegFK fk;
    const Vec3 current = fk.footInBodyFrame(swing.landing, leg).pos_body_m;
    const double shift_xy = std::hypot(landing_body_m.x - current.x, landing_body_m.y - current.y);
    out.requested_shift_m = shift_xy;
    if (!(std::isfinite(shift_xy) && shift_xy <= max_xy_shift_m + 1e-9)) {
        out.status = RetargetStatus::ShiftCap;
        return out;
    }
    if (!(shift_xy > 1e-4)) {
        out.status = RetargetStatus::NotMeaningful;
        out.accepted_shift_m = 0.0;
        return out;
    }
    const auto landing = LegIK::solveReachableFoot(FootTarget{landing_body_m}, leg);
    if (!landing) {
        out.status = RetargetStatus::IkFail;
        return out;
    }
    // The early-arrival fit gives the minimum duration for the new descent.
    // Preserve the release's lift, apex wait, arrival and confirmation budget.
    const auto fitted = fitRateFeasibleSwing(swing.start, swing.lift, *landing, leg, duration_s,
                                             command_dt_s, rate_scale, swing.profile, true);
    if (!fitted) {
        out.status = RetargetStatus::RateFail;
        return out;
    }
    const auto descent_span_s = [](const RateFeasibleSwing& plan) {
        return plan.arrival_s - (plan.profile == SwingJointProfile::Smoothstep
            ? plan.lift_s : plan.descent_start_s);
    };
    if (!(descent_span_s(*fitted) <= descent_span_s(swing) + 1e-12)) {
        out.status = RetargetStatus::RateFail;
        return out;
    }
    const Vec3 new_xy = fk.footInBodyFrame(*landing, leg).pos_body_m;
    out.accepted_shift_m = std::hypot(new_xy.x - current.x, new_xy.y - current.y);
    out.status = RetargetStatus::Applied;
    out.swing = swing;
    out.swing->landing = *landing;
    return out;
}

std::optional<RateFeasibleSwing> tryRetargetSwingTouchdown(
    const RateFeasibleSwing& swing, const LegGeometry& leg, const Vec3& landing_body_m,
    double command_dt_s, double rate_scale, double max_xy_shift_m) {
    auto result = tryRetargetSwingTouchdownDetailed(swing, leg, landing_body_m, command_dt_s,
                                                    rate_scale, max_xy_shift_m);
    if (result.status != RetargetStatus::Applied) {
        return std::nullopt;
    }
    return result.swing;
}

void traceFollowingSupportForecast(std::uint64_t time_us, const char* role, int donor,
                                   int next_donor, double next_donor_lead_s,
                                   const Request& request, const MeasuredSnapshot& snapshot,
                                   const Vec3& touchdown_world, const ReleaseCommitScreen& screen) {
    const char* role_label = (role && role[0] != '\0') ? role : "unknown";
    char following_s[32];
    char forecast_s[32];
    char required_s[32];
    char min_following_s[32];
    char next_lead_s[32];
    char polygon_s[32];
    appendJsonNumber(following_s, sizeof(following_s), screen.following_support_s);
    appendJsonNumber(forecast_s, sizeof(forecast_s), screen.forecast_support_s);
    appendJsonNumber(required_s, sizeof(required_s), request.required_swing_s);
    appendJsonNumber(min_following_s, sizeof(min_following_s), request.min_following_support_s);
    appendJsonNumber(next_lead_s, sizeof(next_lead_s), next_donor_lead_s);
    appendJsonNumber(polygon_s, sizeof(polygon_s), screen.polygon_clearance_m);
    std::fprintf(stderr,
        "{\"kind\":\"body_foothold_following_forecast\",\"schema_version\":1,"
        "\"time_us\":%llu,\"role\":\"%s\",\"donor\":%d,\"next_donor\":%d,"
        "\"next_donor_lead_s\":%s,\"receiving_mask\":%u,"
        "\"required_swing_s\":%s,\"min_following_support_s\":%s,"
        "\"following_support_s\":%s,\"forecast_support_s\":%s,"
        "\"polygon_clearance_m\":%s,\"screen_ok\":%s,\"binding\":%d,"
        "\"touchdown_world\":[%.6f,%.6f,%.6f],\"support_feet\":[",
        static_cast<unsigned long long>(time_us), role_label, donor, next_donor, next_lead_s,
        request.receiving_mask, required_s, min_following_s, following_s, forecast_s, polygon_s,
        screen.ok ? "true" : "false", static_cast<int>(screen.binding), touchdown_world.x,
        touchdown_world.y, touchdown_world.z);
    bool first = true;
    for (int foot = 0; foot < kNumLegs; ++foot) {
        if (!bit(request.receiving_mask, foot)) {
            continue;
        }
        const auto& world = snapshot.legs[static_cast<std::size_t>(foot)].stance_anchor_world;
        if (!first) {
            std::fprintf(stderr, ",");
        }
        first = false;
        if (world) {
            std::fprintf(stderr, "{\"leg\":%d,\"anchor\":[%.6f,%.6f,%.6f]}", foot, world->x,
                         world->y, world->z);
        } else {
            std::fprintf(stderr, "{\"leg\":%d,\"anchor\":null}", foot);
        }
    }
    std::fprintf(stderr, "]}\n");
}

void traceLiveRetarget(std::uint64_t time_us, int donor, std::uint64_t planner_sample_id,
                       const Vec3& booked_world, const Vec3& release_body,
                       const Vec3& baseline_body, const RetargetResult& result, bool committed,
                       double remain_s, double owner_deadline_remain_s,
                       double exchange_deadline_remain_s, const char* diagnostic_kind,
                       int diagnostic_binding) {
    const char* status = "bad_args";
    switch (result.status) {
    case RetargetStatus::Applied:
        status = "applied";
        break;
    case RetargetStatus::NotMeaningful:
        status = "not_meaningful";
        break;
    case RetargetStatus::ShiftCap:
        status = "shift_cap";
        break;
    case RetargetStatus::IkFail:
        status = "ik_fail";
        break;
    case RetargetStatus::RateFail:
        status = "rate_fail";
        break;
    case RetargetStatus::ScreenFail:
        status = "screen_fail";
        break;
    case RetargetStatus::OwnerDeadline:
        status = "owner_deadline";
        break;
    case RetargetStatus::BadArgs:
        status = "bad_args";
        break;
    }
    char requested[32];
    char accepted[32];
    char slot[32];
    char remain[32];
    char owner_remain[32];
    char exchange_remain[32];
    appendJsonNumber(requested, sizeof(requested), result.requested_shift_m);
    appendJsonNumber(accepted, sizeof(accepted), result.accepted_shift_m);
    appendJsonNumber(slot, sizeof(slot), result.slot_s);
    appendJsonNumber(remain, sizeof(remain), remain_s);
    appendJsonNumber(owner_remain, sizeof(owner_remain), owner_deadline_remain_s);
    appendJsonNumber(exchange_remain, sizeof(exchange_remain), exchange_deadline_remain_s);
    std::fprintf(stderr,
        "{\"kind\":\"body_foothold_retarget\",\"schema_version\":1,"
        "\"time_us\":%llu,\"donor\":%d,\"planner_sample_id\":%llu,"
        "\"status\":\"%s\",\"committed\":%s,\"requested_shift_m\":%s,"
        "\"accepted_shift_m\":%s,\"slot_s\":%s,\"remain_s\":%s,"
        "\"owner_deadline_remain_s\":%s,\"exchange_deadline_remain_s\":%s,"
        "\"booked_world\":[%.6f,%.6f,%.6f],"
        "\"release_body\":[%.6f,%.6f,%.6f],"
        "\"baseline_body\":[%.6f,%.6f,%.6f]",
        static_cast<unsigned long long>(time_us), donor,
        static_cast<unsigned long long>(planner_sample_id), status,
        committed ? "true" : "false", requested, accepted, slot, remain, owner_remain,
        exchange_remain, booked_world.x, booked_world.y, booked_world.z, release_body.x,
        release_body.y, release_body.z, baseline_body.x, baseline_body.y, baseline_body.z);
    if (diagnostic_kind && diagnostic_kind[0] != '\0') {
        std::fprintf(stderr, ",\"fresh_diagnostic\":\"%s\",\"fresh_binding\":%d", diagnostic_kind,
                     diagnostic_binding);
    }
    std::fprintf(stderr, "}\n");
}

Decision evaluateShadow(const MeasuredSnapshot& snapshot, const Request& request,
                        const HexapodGeometry* geometry, std::uint64_t time_us,
                        const char* event) {
    const Decision decision = evaluate(snapshot, request, geometry);
    const char* kind = decision.kind == DecisionKind::Feasible ? "feasible"
        : decision.kind == DecisionKind::Prepare ? "prepare" : "refuse";
    const char* event_label = (event && event[0] != '\0') ? event : "book";
    char measured_s[32];
    char following_s[32];
    char required_s[32];
    appendJsonNumber(measured_s, sizeof(measured_s), request.measured_support_horizon_s);
    appendJsonNumber(following_s, sizeof(following_s), request.following_support_horizon_s);
    appendJsonNumber(required_s, sizeof(required_s), request.required_swing_s);
    std::fprintf(stderr,
        "{\"kind\":\"body_foothold_shadow\",\"schema_version\":1,"
        "\"event\":\"%s\",\"time_us\":%llu,\"sample_id\":%llu,\"donor\":%d,"
        "\"receiving_mask\":%u,\"decision\":\"%s\",\"binding\":%d,"
        "\"screened\":%d,\"fitted\":%d,\"measured_support_s\":%s,"
        "\"following_support_s\":%s,\"required_swing_s\":%s,\"helpers\":%s",
        event_label, static_cast<unsigned long long>(time_us),
        static_cast<unsigned long long>(snapshot.sample_id), request.donor,
        request.receiving_mask, kind, static_cast<int>(decision.binding),
        decision.candidates_screened, decision.candidates_fitted,
        measured_s, following_s, required_s,
        (decision.proposal && decision.proposal->used_geometry_helpers) ? "true" : "false");
    if (decision.proposal) {
        char support_reserve[32];
        char reach_reserve[32];
        char forecast_support[32];
        char fitted_arrival[32];
        char fitted_duration[32];
        appendJsonNumber(support_reserve, sizeof(support_reserve),
                         decision.proposal->support_reserve_s);
        appendJsonNumber(reach_reserve, sizeof(reach_reserve),
                         decision.proposal->reach_reserve_m);
        appendJsonNumber(forecast_support, sizeof(forecast_support),
                         decision.proposal->forecast_support_s);
        appendJsonNumber(fitted_arrival, sizeof(fitted_arrival),
                         decision.proposal->fitted_arrival_s);
        appendJsonNumber(fitted_duration, sizeof(fitted_duration),
                         decision.proposal->fitted_duration_s);
        std::fprintf(stderr,
            ",\"support_reserve_s\":%s,\"reach_reserve_m\":%s,"
            "\"forecast_support_s\":%s,\"following_feasible\":%s,"
            "\"rate_fit\":%s,\"fitted_arrival_s\":%s,\"fitted_duration_s\":%s",
            support_reserve, reach_reserve, forecast_support,
            decision.proposal->following_feasible ? "true" : "false",
            decision.proposal->used_rate_fit ? "true" : "false", fitted_arrival,
            fitted_duration);
    }
    std::fprintf(stderr, "}\n");
    return decision;
}

}  // namespace body_foothold

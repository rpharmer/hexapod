#include "body_foothold_planner.hpp"

#include <cmath>

namespace body_foothold {
namespace {

constexpr double kReachBudgetM = 0.045;
constexpr double kTouchdownShiftM = 0.015;
constexpr double kSlowdownFactor = 0.45;
constexpr double kMinMotionReserveS = 0.010;

Vec3 xz(double x, double z) { return {x, 0.0, z}; }

double hypot_xz(const Vec3& a, const Vec3& b) {
    const double dx = a.x - b.x;
    const double dz = a.z - b.z;
    return std::sqrt(dx * dx + dz * dz);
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

std::array<BodyPathSample, kMaxBodyPaths> makeBodyPaths(const MeasuredSnapshot& snap,
                                                        const Request& req) {
    const double speed = std::hypot(snap.body_twist_world_mps.x, snap.body_twist_world_mps.z);
    const double lead = std::max(req.nominal_touchdown_s, req.required_swing_s);
    std::array<BodyPathSample, kMaxBodyPaths> paths{};
    paths[0] = {BodyPathKind::Continue, lead,
                {snap.body_position_world.x + snap.body_twist_world_mps.x * lead,
                 snap.body_position_world.y,
                 snap.body_position_world.z + snap.body_twist_world_mps.z * lead},
                speed};
    paths[1] = {BodyPathKind::Slowdown, lead,
                {snap.body_position_world.x + snap.body_twist_world_mps.x * lead * kSlowdownFactor,
                 snap.body_position_world.y,
                 snap.body_position_world.z + snap.body_twist_world_mps.z * lead * kSlowdownFactor},
                speed * kSlowdownFactor};
    paths[2] = {BodyPathKind::Hold, lead, snap.body_position_world, 0.0};
    (void)req;
    return paths;
}

std::array<Vec3, kMaxTouchdownsPerPath> makeTouchdowns(const Request& req, double floor_z) {
    const Vec3 nominal{req.nominal_touchdown_world.x, floor_z, req.nominal_touchdown_world.z};
    return {
        nominal,
        {nominal.x - kTouchdownShiftM, floor_z, nominal.z},
        {nominal.x + kTouchdownShiftM, floor_z, nominal.z},
        {nominal.x, floor_z, nominal.z - kTouchdownShiftM},
        {nominal.x, floor_z, nominal.z + kTouchdownShiftM},
    };
}

double reachReserve(const Request& req, const Vec3& touchdown) {
    // First slice: candidates must stay inside the existing shift budget
    // around the nominal endpoint (full hip/annulus screens come later).
    return kReachBudgetM - hypot_xz(req.nominal_touchdown_world, touchdown);
}

double motionBudgetS(const Request& req) {
    return req.confirm_by_s - req.earliest_release_s - req.preparation_reserve_s -
           req.landing_proof_reserve_s;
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
    snap.body_position_world = {0.90, 0.12, 0.05};
    snap.body_rpy_rad = {};
    snap.body_twist_world_mps = {0.12, 0.0, 0.02};
    snap.body_yaw_rate_radps = 0.0;
    snap.intent_generation = 42;
    snap.command_identity = 9001;
    snap.floor_height_m = 0.0;
    snap.landing_patch_known = true;

    // Nominal WAVE receivers L3/R2/L1 while donor R1 (leg 1) returns.
    constexpr int kDonor = 1;
    constexpr unsigned kReceivers = (1u << 0) | (1u << 3) | (1u << 4);
    const std::array<Vec3, kNumLegs> anchors{
        xz(0.75, 0.12), xz(0.95, -0.05), xz(1.05, 0.10),
        xz(0.70, -0.12), xz(0.88, 0.18), xz(1.10, -0.08),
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
    req.nominal_touchdown_world = xz(1.02, -0.04);
    req.following_step_required = true;
    req.min_following_support_s = 0.080;

    fixture.snapshot = snap;
    fixture.request = req;

    switch (id) {
    case FixtureId::R1ShortHorizonInsufficientSupport:
        // Motivating failure: measured horizon 80–100 ms vs ~290 ms swing need.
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
        fixture.snapshot.body_twist_world_mps = {0.08, 0.0, 0.08};
        fixture.request.proposal_identity = 503;
        fixture.request.donor = 0;
        fixture.request.next_donor = 3;
        fixture.request.receiving_mask = (1u << 2) | (1u << 4) | (1u << 5);
        fixture.request.measured_support_horizon_s = 0.280;
        fixture.request.following_support_horizon_s = 0.200;
        fixture.request.required_swing_s = 0.200;
        fixture.request.confirm_by_s = 0.280;
        fixture.request.nominal_touchdown_world = xz(0.82, 0.14);
        // Refresh contacts for the diagonal receiving set.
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

Decision evaluate(const MeasuredSnapshot& snapshot, const Request& request) {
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

            const double reach = reachReserve(request, touchdown);
            if (reach < 0.0) {
                continue;
            }

            // Achieved-motion horizon gates release; planned slowdown only prepares.
            const double horizon = request.measured_support_horizon_s;
            const double need = request.required_swing_s + request.landing_proof_reserve_s;
            if (horizon + 1e-9 < need) {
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
                    prep.support_reserve_s = horizon - need;
                    prep.reach_reserve_m = reach;
                    prep.following_support_s = request.following_support_horizon_s;
                    prep.following_feasible =
                        request.following_support_horizon_s >= request.min_following_support_s;
                    prep.limiting_leg = request.donor;
                    if (best_prepare.kind != DecisionKind::Prepare) {
                        best_prepare = prepare(BindingConstraint::InsufficientTime, prep,
                                               screened, fitted);
                    }
                }
                continue;
            }

            if (need > budget + 1e-9) {
                continue;
            }

            if (fitted >= kMaxFitFinalists) {
                break;
            }
            ++fitted;

            Proposal proposal{};
            proposal.source_sample_id = snapshot.sample_id;
            proposal.command_identity = request.command_identity;
            proposal.frame_epoch = snapshot.frame_epoch;
            proposal.donor = request.donor;
            proposal.receiving_mask = request.receiving_mask;
            proposal.body_path = path.kind;
            proposal.touchdown_world = touchdown;
            proposal.earliest_release_s = request.earliest_release_s;
            proposal.arrival_s = std::min(request.nominal_touchdown_s, budget);
            proposal.confirm_by_s = request.confirm_by_s;
            proposal.support_reserve_s = horizon - need;
            proposal.reach_reserve_m = reach;
            proposal.following_support_s = request.following_support_horizon_s;
            proposal.following_feasible =
                !request.following_step_required ||
                request.following_support_horizon_s >= request.min_following_support_s;
            proposal.limiting_leg = request.donor;

            if (request.following_step_required && !proposal.following_feasible) {
                if (best_prepare.kind != DecisionKind::Prepare) {
                    best_prepare = prepare(BindingConstraint::DeadEndNextStep, proposal,
                                           screened, fitted);
                }
                continue;
            }

            // Prefer useful Continue motion among feasible candidates.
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

}  // namespace body_foothold

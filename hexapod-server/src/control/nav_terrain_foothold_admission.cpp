#include "nav_terrain_foothold_admission.hpp"

#include <cmath>

namespace nav_foothold_admit {
namespace {

bool isFinite(double v) {
    return std::isfinite(v);
}

}  // namespace

const char* verdictName(Verdict verdict) {
    switch (verdict) {
        case Verdict::Admit:
            return "admit";
        case Verdict::Refuse:
            return "refuse";
        case Verdict::StopFallback:
            return "stop_fallback";
    }
    return "unknown";
}

const char* refuseReasonName(RefuseReason reason) {
    switch (reason) {
        case RefuseReason::None:
            return "none";
        case RefuseReason::HeightChangeTooLarge:
            return "height_change_too_large";
        case RefuseReason::OutOfReach:
            return "out_of_reach";
        case RefuseReason::DescentClearanceInsufficient:
            return "descent_clearance_insufficient";
        case RefuseReason::NoBackupOrStop:
            return "no_backup_or_stop";
        case RefuseReason::ContactNotFresh:
            return "contact_not_fresh";
        case RefuseReason::MappedTouchdownDisagree:
            return "mapped_touchdown_disagree";
        case RefuseReason::TerrainUnknown:
            return "terrain_unknown";
        case RefuseReason::SensorAuthorityForbidden:
            return "sensor_authority_forbidden";
    }
    return "unknown";
}

Decision evaluate(const PerceptionProposal& proposal,
                  const MeasuredOwnerEvidence& evidence,
                  const Limits& limits) {
    Decision out;
    out.proposal_id = proposal.proposal_id;
    out.release_authority_measured_owner = true;
    out.sensor_authority = false;
    out.perception_influenced = true;
    out.height_change_m =
        std::abs(proposal.mapped_height_z_m - proposal.nominal_stance_z_m);

    auto refuse = [&](RefuseReason reason, const char* detail) {
        out.verdict = Verdict::Refuse;
        out.reason = reason;
        out.detail = detail;
        return out;
    };

    if (proposal.sensor_authority_requested) {
        return refuse(RefuseReason::SensorAuthorityForbidden,
                      "perception may propose; sensor authority not granted");
    }
    if (proposal.terrain_kind == nav_terrain::TerrainKind::Unknown ||
        proposal.terrain_kind == nav_terrain::TerrainKind::MissingReturns ||
        proposal.unknown_fraction > limits.max_unknown_fraction + kEpsM) {
        return refuse(RefuseReason::TerrainUnknown,
                      "unknown or missing terrain cannot admit foothold");
    }
    if (out.height_change_m > limits.max_modest_height_change_m + kEpsM) {
        return refuse(RefuseReason::HeightChangeTooLarge,
                      "height change exceeds modest admission limit");
    }
    if (evidence.reach_margin_m < limits.min_reach_margin_m - kEpsM) {
        return refuse(RefuseReason::OutOfReach, "foothold outside known reach");
    }
    if (evidence.descent_clearance_m + kEpsM < evidence.min_descent_clearance_m) {
        return refuse(RefuseReason::DescentClearanceInsufficient,
                      "descent clearance below required minimum");
    }
    if (!evidence.backup_reachable && !evidence.stop_available) {
        return refuse(RefuseReason::NoBackupOrStop,
                      "need reachable backup or stop before admit");
    }
    if (!evidence.contact_fresh) {
        return refuse(RefuseReason::ContactNotFresh,
                      "fresh contact confirmation required");
    }
    if (evidence.has_touchdown_measurement) {
        if (!isFinite(evidence.measured_touchdown_z_m)) {
            return refuse(RefuseReason::MappedTouchdownDisagree,
                          "touchdown measurement invalid");
        }
        out.map_touchdown_error_m =
            std::abs(evidence.measured_touchdown_z_m - proposal.mapped_height_z_m);
        if (out.map_touchdown_error_m > limits.max_map_touchdown_disagree_m + kEpsM) {
            return refuse(RefuseReason::MappedTouchdownDisagree,
                          "mapped height disagrees with measured touchdown");
        }
    }

    if (!evidence.backup_reachable && evidence.stop_available) {
        // Executable support sequence can fall back to stop instead of backup.
        out.verdict = Verdict::StopFallback;
        out.reason = RefuseReason::None;
        out.detail =
            "admitted with stop fallback; measured owner retains release";
        return out;
    }

    out.verdict = Verdict::Admit;
    out.reason = RefuseReason::None;
    out.detail = "modest foothold admitted; measured owner retains release";
    return out;
}

Fixture makeFixture(FixtureId id) {
    Fixture fixture;
    fixture.id = id;
    fixture.limits = {};
    fixture.proposal.touchdown_x_m = 0.12;
    fixture.proposal.touchdown_y_m = 0.08;
    fixture.proposal.mapped_height_z_m = 0.010;
    fixture.proposal.nominal_stance_z_m = 0.0;
    fixture.proposal.height_uncertainty_z_m = 0.005;
    fixture.proposal.terrain_kind = nav_terrain::TerrainKind::Plane;
    fixture.proposal.unknown_fraction = 0.0;
    fixture.proposal.sensor_authority_requested = false;
    fixture.proposal.proposal_id = static_cast<std::uint64_t>(id) + 1;
    fixture.evidence.reach_margin_m = 0.020;
    fixture.evidence.descent_clearance_m = 0.020;
    fixture.evidence.min_descent_clearance_m = kDefaultMinDescentClearanceM;
    fixture.evidence.backup_reachable = true;
    fixture.evidence.stop_available = true;
    fixture.evidence.contact_fresh = true;
    fixture.evidence.has_touchdown_measurement = false;

    switch (id) {
        case FixtureId::ModestHeightAdmit:
            fixture.label = "modest_height_admit";
            fixture.expected_verdict = Verdict::Admit;
            break;
        case FixtureId::StopFallbackAdmit:
            fixture.label = "stop_fallback_admit";
            fixture.evidence.backup_reachable = false;
            fixture.evidence.stop_available = true;
            fixture.expected_verdict = Verdict::StopFallback;
            break;
        case FixtureId::HeightTooLargeRefuse:
            fixture.label = "height_too_large_refuse";
            fixture.proposal.mapped_height_z_m = 0.050;  // > 0.030 modest
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::HeightChangeTooLarge;
            break;
        case FixtureId::OutOfReachRefuse:
            fixture.label = "out_of_reach_refuse";
            fixture.evidence.reach_margin_m = -0.005;
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::OutOfReach;
            break;
        case FixtureId::DescentClearanceRefuse:
            fixture.label = "descent_clearance_refuse";
            fixture.evidence.descent_clearance_m = 0.005;
            fixture.evidence.min_descent_clearance_m = 0.010;
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::DescentClearanceInsufficient;
            break;
        case FixtureId::NoBackupOrStopRefuse:
            fixture.label = "no_backup_or_stop_refuse";
            fixture.evidence.backup_reachable = false;
            fixture.evidence.stop_available = false;
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::NoBackupOrStop;
            break;
        case FixtureId::ContactNotFreshRefuse:
            fixture.label = "contact_not_fresh_refuse";
            fixture.evidence.contact_fresh = false;
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::ContactNotFresh;
            break;
        case FixtureId::MappedTouchdownDisagreeRefuse:
            fixture.label = "mapped_touchdown_disagree_refuse";
            fixture.evidence.has_touchdown_measurement = true;
            fixture.evidence.measured_touchdown_z_m = 0.040;  // map says 0.010
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::MappedTouchdownDisagree;
            break;
        case FixtureId::TerrainUnknownRefuse:
            fixture.label = "terrain_unknown_refuse";
            fixture.proposal.terrain_kind = nav_terrain::TerrainKind::MissingReturns;
            fixture.proposal.unknown_fraction = 0.75;
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::TerrainUnknown;
            break;
        case FixtureId::SensorAuthorityRequestRefuse:
            fixture.label = "sensor_authority_request_refuse";
            fixture.proposal.sensor_authority_requested = true;
            fixture.expected_verdict = Verdict::Refuse;
            fixture.expected_reason = RefuseReason::SensorAuthorityForbidden;
            break;
    }
    return fixture;
}

}  // namespace nav_foothold_admit

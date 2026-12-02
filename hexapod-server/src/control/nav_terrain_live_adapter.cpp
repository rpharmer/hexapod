#include "nav_terrain_live_adapter.hpp"

#include <cstdlib>
#include <string_view>

namespace nav_terrain_live {
namespace {

bool envFlagIsOne(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr && std::string_view(value) == "1";
}

}  // namespace

bool envLiveEnabled() {
    static const bool enabled = envFlagIsOne("HEXAPOD_NAV_TERRAIN_LIVE");
    return enabled;
}

bool liveEnabled(bool config_flag) {
    return config_flag || envLiveEnabled();
}

nav_foothold_admit::PerceptionProposal makeProposalFromPatch(
    const nav_terrain::TerrainPatch& patch,
    double touchdown_x_m,
    double touchdown_y_m,
    double nominal_stance_z_m,
    std::uint64_t proposal_id,
    bool sensor_authority_requested) {
    nav_foothold_admit::PerceptionProposal proposal{};
    proposal.touchdown_x_m = touchdown_x_m;
    proposal.touchdown_y_m = touchdown_y_m;
    proposal.mapped_height_z_m = patch.ground_z_m;
    proposal.nominal_stance_z_m = nominal_stance_z_m;
    proposal.height_uncertainty_z_m = patch.uncertainty_z_m;
    proposal.terrain_kind = patch.kind;
    proposal.unknown_fraction = patch.unknown_fraction;
    proposal.sensor_authority_requested = sensor_authority_requested;
    proposal.proposal_id = proposal_id;
    return proposal;
}

ProposalTickResult evaluateProposalTick(const ProposalTickInput& input) {
    ProposalTickResult out{};
    out.sensor_authority = false;
    out.release_authority_measured_owner = true;
    out.defaults_promoted = false;
    out.live_applied = true;

    if (!input.observations.has_value()) {
        out.proposal_emitted = false;
        out.detail = "no_terrain_observation";
        out.admission.verdict = nav_foothold_admit::Verdict::Refuse;
        out.admission.reason = nav_foothold_admit::RefuseReason::TerrainUnknown;
        out.admission.release_authority_measured_owner = true;
        out.admission.sensor_authority = false;
        out.admission.perception_influenced = false;
        out.admission.detail = "no observation set for live proposal";
        return out;
    }

    out.patch = nav_terrain::summarize(*input.observations, input.now_us, input.stale_timeout_s);
    // Live path never grants sensor authority even if summarize somehow did.
    out.patch.sensor_authority = false;

    if (input.reference.has_value()) {
        out.classification = nav_terrain::classify(
            *input.observations, *input.reference, input.now_us, input.stale_timeout_s);
        out.classification->sensor_authority = false;
    }

    out.proposal = makeProposalFromPatch(out.patch,
                                         input.touchdown_x_m,
                                         input.touchdown_y_m,
                                         input.nominal_stance_z_m,
                                         input.proposal_id,
                                         input.sensor_authority_requested);
    out.proposal_emitted = true;

    out.admission =
        nav_foothold_admit::evaluate(out.proposal, input.evidence, input.limits);
    out.admission.sensor_authority = false;
    out.admission.release_authority_measured_owner = true;

    if (out.admission.verdict == nav_foothold_admit::Verdict::Admit) {
        out.detail = "proposal_admitted_owner_retains_release";
    } else if (out.admission.verdict == nav_foothold_admit::Verdict::StopFallback) {
        out.detail = "proposal_stop_fallback";
    } else {
        out.detail = out.admission.detail;
    }
    return out;
}

}  // namespace nav_terrain_live

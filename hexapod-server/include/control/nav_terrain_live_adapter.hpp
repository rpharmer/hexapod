#pragma once

#include "nav_command.hpp"
#include "nav_terrain_foothold_admission.hpp"
#include "nav_terrain_observation.hpp"

#include <cstdint>
#include <optional>

/** Opt-in live §6.2–§6.3 terrain observation + foothold-admission proposals.
 *
 * Default off. Enable with `HEXAPOD_NAV_TERRAIN_LIVE=1` and/or
 * `nav_bridge.terrain_foothold_live` / Tuning.NavTerrainFootholdLive.
 *
 * Perception may propose; the measured owner retains release authority.
 * `sensor_authority` is always false — requesting it refuses admission.
 * Does not book MeasuredHandoff or mutate plant defaults.
 */
namespace nav_terrain_live {

[[nodiscard]] bool envLiveEnabled();
[[nodiscard]] bool liveEnabled(bool config_flag);

struct ProposalTickInput {
    /** Body-frame candidate touchdown relative to current pose origin. */
    double touchdown_x_m{0.12};
    double touchdown_y_m{0.0};
    double nominal_stance_z_m{0.0};
    std::uint64_t now_us{0};
    std::uint64_t proposal_id{1};
    /** When set, summarize/classify this observation set. */
    std::optional<nav_terrain::ObservationSet> observations{};
    /** Optional reference used only for classification match reporting. */
    std::optional<nav_terrain::ReferenceTerrain> reference{};
    nav_foothold_admit::MeasuredOwnerEvidence evidence{};
    nav_foothold_admit::Limits limits{};
    double stale_timeout_s{nav_terrain::kDefaultStaleTimeoutS};
    /** Always refused when true. */
    bool sensor_authority_requested{false};
};

struct ProposalTickResult {
    nav_terrain::TerrainPatch patch{};
    std::optional<nav_terrain::Classification> classification{};
    nav_foothold_admit::PerceptionProposal proposal{};
    nav_foothold_admit::Decision admission{};
    bool proposal_emitted{false};
    bool sensor_authority{false};
    bool release_authority_measured_owner{true};
    bool defaults_promoted{false};
    bool live_applied{true};
    const char* detail{""};
};

/** Build a perception proposal from a terrain patch + candidate XY. */
[[nodiscard]] nav_foothold_admit::PerceptionProposal makeProposalFromPatch(
    const nav_terrain::TerrainPatch& patch,
    double touchdown_x_m,
    double touchdown_y_m,
    double nominal_stance_z_m,
    std::uint64_t proposal_id,
    bool sensor_authority_requested = false);

/** One live tick: summarize terrain (if provided), propose, admit/refuse. */
[[nodiscard]] ProposalTickResult evaluateProposalTick(const ProposalTickInput& input);

}  // namespace nav_terrain_live

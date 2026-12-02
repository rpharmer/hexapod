#pragma once

#include "nav_command.hpp"
#include "nav_gait_obstacle_recovery.hpp"

#include <cstdint>

/** Opt-in live §6.4 gait-choice / endpoint-replan / bounded recovery proposals.
 *
 * Default off. Enable with `HEXAPOD_NAV_OBSTACLE_LIVE=1` and/or
 * `nav_bridge.obstacle_recovery_live` / Tuning.NavObstacleRecoveryLive.
 *
 * Proposals only: does not promote gait defaults, does not grant sensor
 * authority, and does not book MeasuredHandoff. Measured owner retains
 * release. `live_authority` / `sensor_authority` stay false.
 */
namespace nav_obstacle_live {

[[nodiscard]] bool envLiveEnabled();
[[nodiscard]] bool liveEnabled(bool config_flag);

struct ProposalTickInput {
    nav_recovery::GaitChoiceInput gait{};
    nav_recovery::EndpointReplanInput replan{};
    nav_recovery::ObstacleRecoveryInput recovery{};
    nav_recovery::GaitHysteresisTable hysteresis{nav_recovery::observationHysteresis()};
    nav_recovery::RecoveryLimits limits{nav_recovery::observationRecoveryLimits()};
    /** Which capabilities to evaluate this tick (all true by default). */
    bool eval_gait{true};
    bool eval_replan{true};
    bool eval_recovery{true};
};

struct ProposalTickResult {
    nav_recovery::GaitChoiceDecision gait{};
    nav_recovery::EndpointReplanDecision replan{};
    nav_recovery::ObstacleRecoveryDecision recovery{};
    bool gait_emitted{false};
    bool replan_emitted{false};
    bool recovery_emitted{false};
    bool sensor_authority{false};
    bool release_authority_measured_owner{true};
    bool defaults_promoted{false};
    bool live_applied{true};
    bool live_authority{false};
    const char* detail{""};
};

/** Evaluate enabled §6.4 capabilities and return proposals (no plant mutation). */
[[nodiscard]] ProposalTickResult evaluateProposalTick(const ProposalTickInput& input);

/** Map walk gait onto observation labels without promoting defaults. */
[[nodiscard]] nav_recovery::GaitLabel gaitLabelFromType(GaitType gait);

}  // namespace nav_obstacle_live

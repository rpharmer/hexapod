#include "nav_obstacle_live_adapter.hpp"

#include <cstdlib>
#include <string_view>

namespace nav_obstacle_live {
namespace {

bool envFlagIsOne(const char* name) {
    const char* value = std::getenv(name);
    return value != nullptr && std::string_view(value) == "1";
}

void forceProposalAuthority(nav_recovery::GaitChoiceDecision& d) {
    d.defaults_promoted = false;
    d.live_authority = false;
}

void forceProposalAuthority(nav_recovery::EndpointReplanDecision& d) {
    d.defaults_promoted = false;
    d.live_authority = false;
}

void forceProposalAuthority(nav_recovery::ObstacleRecoveryDecision& d) {
    d.defaults_promoted = false;
    d.live_authority = false;
}

}  // namespace

bool envLiveEnabled() {
    static const bool enabled = envFlagIsOne("HEXAPOD_NAV_OBSTACLE_LIVE");
    return enabled;
}

bool liveEnabled(bool config_flag) {
    return config_flag || envLiveEnabled();
}

nav_recovery::GaitLabel gaitLabelFromType(GaitType gait) {
    switch (gait) {
        case GaitType::TRIPOD:
            return nav_recovery::GaitLabel::Tripod;
        case GaitType::RIPPLE:
            return nav_recovery::GaitLabel::Ripple;
        case GaitType::WAVE:
        case GaitType::CRAWL:
        case GaitType::TURN_IN_PLACE:
            return nav_recovery::GaitLabel::Wave;
    }
    return nav_recovery::GaitLabel::Wave;
}

ProposalTickResult evaluateProposalTick(const ProposalTickInput& input) {
    ProposalTickResult out{};
    out.sensor_authority = false;
    out.release_authority_measured_owner = true;
    out.defaults_promoted = false;
    out.live_applied = true;
    out.live_authority = false;

    // Observation tables only — never promote.
    auto hysteresis = input.hysteresis;
    hysteresis.defaults_promoted = false;
    auto limits = input.limits;
    limits.defaults_promoted = false;

    if (input.eval_gait) {
        out.gait = nav_recovery::evaluateGaitChoice(input.gait, hysteresis);
        forceProposalAuthority(out.gait);
        out.gait_emitted = true;
    }
    if (input.eval_replan) {
        out.replan = nav_recovery::evaluateEndpointReplan(input.replan, limits);
        forceProposalAuthority(out.replan);
        out.replan_emitted = true;
    }
    if (input.eval_recovery) {
        out.recovery = nav_recovery::evaluateObstacleRecovery(input.recovery, limits);
        forceProposalAuthority(out.recovery);
        out.recovery_emitted = true;
    }

    if (out.recovery_emitted &&
        (out.recovery.verdict == nav_recovery::Verdict::Recover ||
         out.recovery.verdict == nav_recovery::Verdict::StopFallback)) {
        out.detail = "obstacle_recovery_proposal";
    } else if (out.replan_emitted && out.replan.verdict == nav_recovery::Verdict::Replan) {
        out.detail = "endpoint_replan_proposal";
    } else if (out.gait_emitted && out.gait.verdict == nav_recovery::Verdict::Transition) {
        out.detail = "gait_choice_proposal";
    } else {
        out.detail = "section6_4_hold_or_refuse";
    }
    return out;
}

}  // namespace nav_obstacle_live

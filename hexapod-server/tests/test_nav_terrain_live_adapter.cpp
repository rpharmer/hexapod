#include "nav_terrain_live_adapter.hpp"
#include "navigation_manager.hpp"

#include "motion_intent_utils.hpp"

#include <cstdlib>
#include <iostream>
#include <string_view>

namespace {

using nav_foothold_admit::RefuseReason;
using nav_foothold_admit::Verdict;

void check(bool condition, const char* message) {
    if (condition) {
        return;
    }
    std::cerr << "FAIL: " << message << '\n';
    std::exit(EXIT_FAILURE);
}

void fillState(RobotState& est, const NavPose2d& pose, TimePointUs now, uint64_t sample_id) {
    est.valid = true;
    est.has_body_twist_state = true;
    est.body_twist_state.body_trans_m.x = pose.x_m;
    est.body_twist_state.body_trans_m.y = pose.y_m;
    est.body_twist_state.twist_pos_rad.z = pose.yaw_rad;
    est.sample_id = sample_id;
    est.timestamp_us = now;
}

void testDefaultsOff() {
    check(!nav_terrain_live::liveEnabled(false), "config+env default off");
}

void testAdmitPlaneProposal() {
    const auto fixture = nav_terrain::makeFixture(nav_terrain::FixtureId::PlaneKnown);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);

    nav_terrain_live::ProposalTickInput input{};
    input.observations = obs;
    input.reference = fixture.reference;
    input.now_us = fixture.query_time_us;
    input.touchdown_x_m = 0.12;
    input.touchdown_y_m = 0.0;
    input.nominal_stance_z_m = fixture.reference.plane_z_m;
    input.proposal_id = 7;
    input.evidence.reach_margin_m = 0.02;
    input.evidence.descent_clearance_m = 0.020;
    input.evidence.backup_reachable = true;
    input.evidence.stop_available = true;
    input.evidence.contact_fresh = true;

    const auto result = nav_terrain_live::evaluateProposalTick(input);
    check(result.live_applied, "live applied");
    check(result.proposal_emitted, "proposal emitted");
    check(!result.sensor_authority, "no sensor authority");
    check(result.release_authority_measured_owner, "owner retains release");
    check(!result.defaults_promoted, "defaults off");
    check(result.patch.sensor_authority == false, "patch no authority");
    check(result.admission.verdict == Verdict::Admit, "admit plane");
    check(result.admission.release_authority_measured_owner, "admission owner");
    check(result.proposal.proposal_id == 7u, "proposal id");
}

void testSensorAuthorityRequestRefused() {
    const auto fixture = nav_terrain::makeFixture(nav_terrain::FixtureId::PlaneKnown);
    const auto obs = nav_terrain::synthesize(fixture.reference, fixture.capture_time_us);

    nav_terrain_live::ProposalTickInput input{};
    input.observations = obs;
    input.now_us = fixture.query_time_us;
    input.nominal_stance_z_m = fixture.reference.plane_z_m;
    input.sensor_authority_requested = true;
    input.evidence.reach_margin_m = 0.02;
    input.evidence.contact_fresh = true;
    input.evidence.backup_reachable = true;
    input.evidence.stop_available = true;

    const auto result = nav_terrain_live::evaluateProposalTick(input);
    check(result.admission.verdict == Verdict::Refuse, "refuse");
    check(result.admission.reason == RefuseReason::SensorAuthorityForbidden, "authority forbidden");
    check(!result.sensor_authority, "still false");
}

void testMissingObservationRefuses() {
    nav_terrain_live::ProposalTickInput input{};
    input.now_us = 1'000'000;
    const auto result = nav_terrain_live::evaluateProposalTick(input);
    check(!result.proposal_emitted, "no proposal");
    check(result.admission.verdict == Verdict::Refuse, "refuse");
    check(result.admission.reason == RefuseReason::TerrainUnknown, "unknown");
    check(result.release_authority_measured_owner, "owner retains");
}

void testNavigationManagerLiveTerrainMonitor() {
    control_config::NavBridgeConfig bridge{};
    bridge.terrain_foothold_live = true;
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{}, bridge);
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav.startNavigateToPose(walk, NavPose2d{0.40, 0.0, 0.0});
    check(nav.monitor().terrain_foothold_live, "monitor shows terrain live");

    RobotState est{};
    fillState(est, NavPose2d{0.0, 0.0, 0.0}, TimePointUs{1'000'000}, 1);
    (void)nav.mergeIntent(walk, est, TimePointUs{1'020'000});
    check(nav.monitor().terrain_foothold_live, "still live after tick");
    check(!nav.monitor().terrain_sensor_authority, "no sensor authority on monitor");
    check(nav.monitor().terrain_release_authority_measured_owner, "owner on monitor");
    // Empty map → no elevation samples → refuse / no emit.
    check(std::string_view{nav.monitor().terrain_admission_verdict} == "refuse" ||
              !nav.monitor().terrain_proposal_emitted,
          "empty map refuses or skips emit");
}

void testNavigationManagerDefaultOff() {
    NavigationManager nav(LocalMapConfig{}, LocalPlannerConfig{});
    MotionIntent walk = makeMotionIntent(RobotMode::WALK, GaitType::TRIPOD, 0.14);
    nav.startNavigateToPose(walk, NavPose2d{0.40, 0.0, 0.0});
    check(!nav.monitor().terrain_foothold_live, "terrain live defaults off");
}

}  // namespace

int main() {
    unsetenv("HEXAPOD_NAV_TERRAIN_LIVE");
    testDefaultsOff();
    testAdmitPlaneProposal();
    testSensorAuthorityRequestRefused();
    testMissingObservationRefuses();
    testNavigationManagerLiveTerrainMonitor();
    testNavigationManagerDefaultOff();
    std::cout << "ok\n";
    return EXIT_SUCCESS;
}

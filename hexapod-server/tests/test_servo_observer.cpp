#include "servo_dynamics_clamp.hpp"
#include "servo_observer.hpp"
#include "geometry_config.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

bool expect(bool ok, const char* msg) {
    if (!ok) {
        std::cerr << "FAIL: " << msg << '\n';
    }
    return ok;
}

} // namespace

int main() {
    const ServoObserverConfig default_observer_config{};
    const ServoDirectionDynamics default_servo_dynamics{};
    if (!expect(std::abs(default_observer_config.positive_rate_limit_radps
                         - hexapod_dynamics::kServoNoLoadSpeedRadPerSec) < 1.0e-12,
                "observer default should use the MG996R no-load speed")
        || !expect(std::abs(default_servo_dynamics.vmax_radps
                            - hexapod_dynamics::kServoNoLoadSpeedRadPerSec) < 1.0e-12,
                   "geometry default should use the MG996R no-load speed")) {
        return EXIT_FAILURE;
    }

    ServoObserverConfig cfg{};
    cfg.positive_rate_limit_radps = 1.0;
    cfg.negative_rate_limit_radps = 1.0;
    cfg.lag_tau_s = 0.0;
    cfg.deadband_rad = 0.0;
    ServoObserver observer{cfg};

    JointTargets command{};
    command.leg_states[0].joint_state[0].pos_rad = AngleRad{1.0};
    observer.update(command, 0.1);
    const RobotState& first = observer.state();
    if (!expect(first.leg_states[0].joint_state[0].pos_rad.value == 1.0,
                "first update should initialize to command") ||
        !expect(first.joint_state_quality[0].source == JointStateSource::ObserverEstimate,
                "observer state should be marked as observer estimate")) {
        return EXIT_FAILURE;
    }

    command.leg_states[0].joint_state[0].pos_rad = AngleRad{2.0};
    observer.update(command, 0.1);
    const RobotState& second = observer.state();
    if (!expect(second.leg_states[0].joint_state[0].pos_rad.value > 1.09 &&
                    second.leg_states[0].joint_state[0].pos_rad.value < 1.11,
                "observer should rate-limit motion toward command") ||
        !expect(second.joint_state_quality[0].velocity_valid,
                "observer should mark velocity valid after dt update")) {
        return EXIT_FAILURE;
    }

    JointTargets previous{};
    JointTargets requested{};
    const LegGeometry leg = defaultHexapodGeometry().legGeometry[0];
    const double femur_max = leg.servoDynamics[FEMUR].positive_direction.vmax_radps * 0.005;
    const double tibia_max = leg.servoDynamics[TIBIA].positive_direction.vmax_radps * 0.005;
    previous.leg_states[1].joint_state[FEMUR].pos_rad = AngleRad{0.0};
    previous.leg_states[1].joint_state[TIBIA].pos_rad = AngleRad{0.0};
    requested.leg_states[1].joint_state[FEMUR].pos_rad = AngleRad{femur_max * 0.5};
    requested.leg_states[1].joint_state[TIBIA].pos_rad = AngleRad{tibia_max * 2.0};
    const double step_scale = uniformLegStepScale(previous, requested, 1, leg, 0.005, 1.0);
    if (!expect(std::abs(step_scale - 0.5) < 1e-9,
                "uniform leg scale should follow the most clipped joint")) {
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

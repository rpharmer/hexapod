#include "sim_hardware_bridge.hpp"

#include "geometry_config.hpp"
#include "math_types.hpp"

#include <cmath>

SimHardwareBridge::SimHardwareBridge(SimHardwareFaultToggles fault_toggles,
                                     DurationSec read_cycle_period,
                                     DurationSec response_time_constant)
    : fault_toggles_(fault_toggles),
      read_cycle_period_(read_cycle_period),
      response_time_constant_(response_time_constant) {}

bool SimHardwareBridge::init() {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = RobotState{};
    commanded_targets_ = JointTargets{};

    state_.voltage = fault_toggles_.low_voltage ? fault_toggles_.low_voltage_value
                                                : fault_toggles_.nominal_voltage;
    state_.current = fault_toggles_.high_current ? fault_toggles_.high_current_value
                                                 : fault_toggles_.nominal_current;
    state_.bus_ok = !fault_toggles_.drop_bus;
    if (fault_toggles_.forced_contacts.has_value()) {
        state_.foot_contacts = *fault_toggles_.forced_contacts;
    }

    state_.timestamp_us = now_us();
    for (auto& quality : state_.joint_state_quality) {
        quality.position_valid = true;
        quality.velocity_valid = false;
        quality.source = JointStateSource::Simulated;
        quality.age_us = 0;
        quality.confidence = 1.0;
    }
    initialized_ = true;
    return true;
}

bool SimHardwareBridge::read(RobotState& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    const double tau_s = response_time_constant_.value;
    const double dt_s = read_cycle_period_.value;
    const double alpha = (tau_s <= 0.0) ? 1.0 : clamp01(1.0 - std::exp(-dt_s / tau_s));

    const HexapodGeometry& geo = geometry_config::activeHexapodGeometry();

    // Smooth in mechanical joint space (servo radians are affine: sign·joint + offset, not 2π-periodic).
    for (int leg = 0; leg < kNumLegs; ++leg) {
        const ServoCalibration& cal = geo.legGeometry[leg].servo;
        LegState joint_sim = cal.toJointAngles(state_.leg_states[leg]);
        const LegState joint_tgt = cal.toJointAngles(commanded_targets_.leg_states[leg]);
        for (int j = 0; j < kJointsPerLeg; ++j) {
            double& sj = joint_sim.joint_state[j].pos_rad.value;
            const double tj = joint_tgt.joint_state[j].pos_rad.value;
            const double shortest = shortestAngleDeltaRad(sj, tj);
            sj += alpha * shortest;
        }
        state_.leg_states[leg] = cal.toServoAngles(joint_sim);
    }

    state_.bus_ok = !fault_toggles_.drop_bus;
    state_.voltage = fault_toggles_.low_voltage ? fault_toggles_.low_voltage_value
                                                : fault_toggles_.nominal_voltage;
    state_.current = fault_toggles_.high_current ? fault_toggles_.high_current_value
                                                 : fault_toggles_.nominal_current;
    if (fault_toggles_.forced_contacts.has_value()) {
        state_.foot_contacts = *fault_toggles_.forced_contacts;
    }

    state_.timestamp_us = now_us();
    for (auto& quality : state_.joint_state_quality) {
        quality.position_valid = true;
        quality.velocity_valid = false;
        quality.source = JointStateSource::Simulated;
        quality.age_us = 0;
        quality.confidence = 1.0;
    }
    out = state_;
    out.estimation_evidence.simulated = true;
    return true;
}

bool SimHardwareBridge::write(const JointTargets& in) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!initialized_) {
        return false;
    }

    commanded_targets_ = in;
    return !fault_toggles_.drop_bus;
}

void SimHardwareBridge::setFaultToggles(const SimHardwareFaultToggles& fault_toggles) {
    std::lock_guard<std::mutex> lock(mutex_);
    fault_toggles_ = fault_toggles;
}

#pragma once

#include "visualiser/robot/imu_observation.hpp"

namespace visualiser::ui {

// Display only. Shares no robot pose, command client or runtime state.
void DrawImuPanel(const visualiser::robot::ImuObservationState& state,
                  bool& open,
                  double now_ms = visualiser::robot::ObservationClockMs());

}  // namespace visualiser::ui

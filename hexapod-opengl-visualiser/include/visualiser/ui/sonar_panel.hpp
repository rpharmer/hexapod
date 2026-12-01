#pragma once
#include "visualiser/robot/sonar_observation.hpp"
namespace visualiser::ui {
void DrawSonarPanel(const visualiser::robot::SonarObservationState& sonar,
                    double now_ms = visualiser::robot::SonarNowMs());
}

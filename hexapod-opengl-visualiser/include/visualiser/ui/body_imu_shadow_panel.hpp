#pragma once
#include "visualiser/robot/body_imu_shadow.hpp"
namespace visualiser::ui {
void DrawBodyImuShadowPanel(const visualiser::robot::BodyImuShadowState&,double now_ms=visualiser::robot::SonarNowMs());
}

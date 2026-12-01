#pragma once
#include "visualiser/robot/optical_flow_observation.hpp"
namespace visualiser::ui {
void DrawOpticalFlowPanel(const robot::OpticalFlowState&,double now_ms=robot::SonarNowMs());
void DrawEstimationEvidencePanel(const robot::EstimationEvidenceState&);
}

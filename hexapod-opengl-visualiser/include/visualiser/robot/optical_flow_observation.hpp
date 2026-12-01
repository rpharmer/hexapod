#pragma once
#include "visualiser/robot/sonar_observation.hpp"
namespace visualiser::robot {
struct OpticalFlowState {
    bool valid{false},simulated{false},range_fresh{false},flow_fresh{false},mount_configured{false};
    std::string health,protocol,units;
    double received_ms{},range_age_ms{},flow_age_ms{};
    std::optional<double> range_m;
    std::optional<std::array<float,2>> candidate; // No vertical velocity observation.
    std::optional<std::array<float,2>> raw;
    std::optional<double> quality;
    bool aid_enabled{false},aid_shadow{true},aid_accepted{false},aid_applied{false},aid_update{false};
    std::string aid_reason,gyro_source;
    std::array<float,2> correction{},conditional_variance{};
    double temporal_span_mps{};
    bool rangeFresh(double now)const{return valid&&range_fresh&&now>=received_ms&&range_age_ms+now-received_ms<=200;}
    bool flowFresh(double now)const{return valid&&flow_fresh&&now>=received_ms&&flow_age_ms+now-received_ms<=200;}
};
bool ParseOpticalFlow(std::string_view,OpticalFlowState&,double now_ms=SonarNowMs());
struct EstimationEvidenceState {
    bool valid{false},proxy{false},simulated{false},position{false},velocity{false},heading{false},aided{false},gyro{false};
    int command_echo_legs{};
};
bool ParseEstimationEvidence(std::string_view,EstimationEvidenceState&);
}

#pragma once
#include "visualiser/robot/sonar_observation.hpp"
namespace visualiser::robot {
struct BodyImuShadowState {
    bool valid{false},observed{false},peer_authenticated{false},recorded{false};
    bool enabled{false},accepted{false},attitude{false},position{false};
    std::string health,reason;double received_ms{},gyro_age_ms{};uint64_t segment{};
    std::array<float,3> gyro{},orientation{},relative_position{},velocity{};
    bool fresh(double now)const{return valid&&enabled&&accepted&&now>=received_ms&&gyro_age_ms+now-received_ms<=50;}
};
bool ParseBodyImuShadow(std::string_view,BodyImuShadowState&,double now_ms=SonarNowMs());
}

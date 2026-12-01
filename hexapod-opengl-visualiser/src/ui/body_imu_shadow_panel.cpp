#include "visualiser/ui/body_imu_shadow_panel.hpp"
#include <imgui.h>
namespace visualiser::ui {
void DrawBodyImuShadowPanel(const visualiser::robot::BodyImuShadowState& s,double now){
    if(!ImGui::CollapsingHeader("Body IMU / relative odometry shadow"))return;
    ImGui::TextWrapped("Experimental observation/shadow only. No motor, navigation or absolute-heading authority.");
    if(!s.valid){ImGui::TextDisabled("No body IMU source or shadow telemetry.");return;}
    const bool recent=now>=s.received_ms&&now-s.received_ms<=200;
    if(s.observed)ImGui::TextWrapped("Source: %s | TLS peer: %s (server report; display UDP is not authenticated)",
        recent?s.health.c_str():"telemetry stale",recent&&s.peer_authenticated?"authenticated":"unavailable");
    if(s.recorded)ImGui::TextWrapped("RECORDED / SOFTWARE FIXTURE - not physical qualification.");
    if(!s.enabled){ImGui::TextDisabled("Mapping/relative odometry shadow is disabled.");return;}
    ImGui::TextWrapped("Shadow: %s | %s",s.fresh(now)?"accepted":"unavailable / stale",s.reason.c_str());
    ImGui::TextWrapped("Receipt bound includes an assumed acquisition budget. No calibrated full-state covariance.");
    if(!s.fresh(now))return;
    ImGui::Text("Body gyro (rad/s): %.3f  %.3f  %.3f",s.gyro[0],s.gyro[1],s.gyro[2]);
    ImGui::Text("Relative attitude (rad): %.3f  %.3f  %.3f",s.orientation[0],s.orientation[1],s.orientation[2]);
    if(s.position){
        ImGui::Text("Relative position segment %llu: %.3f  %.3f m",static_cast<unsigned long long>(s.segment),s.relative_position[0],s.relative_position[1]);
        ImGui::Text("Shadow velocity: %.3f  %.3f m/s",s.velocity[0],s.velocity[1]);
        ImGui::TextWrapped("Each rejection/gap starts a new local segment. This is not a continuous navigation pose.");
    }else ImGui::TextDisabled("No currently accepted planar velocity / position segment.");
}
}

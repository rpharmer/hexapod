#include "visualiser/ui/body_imu_shadow_panel.hpp"
#include <imgui.h>
#include <iostream>
#include <stdexcept>
void check(bool value,const char* why){if(!value)throw std::runtime_error(why);}
int main(){try{
    const std::string packet=R"({"body_imu_observation":{"schema_version":2,"sensor":"yahboom","frame":"sensor_unmapped","qualified_for_control":false,"timing_qualified":false,"peer_authenticated":true,"provenance":"recorded","health":"fresh_unqualified"},"body_imu_shadow":{"schema_version":1,"enabled":true,"shadow_only":true,"qualified_for_control":false,"timing_qualified":false,"absolute_heading_available":false,"navigation_authority":false,"full_state_covariance_available":false,"accepted":true,"reason":"accepted_shadow_only","recorded":true,"attitude_available":true,"relative_position_available":true,"gyro_age_upper_us":30000,"position_segment":1,"gyro_body_radps":[0,0,0.1],"relative_orientation_rad":[0,0,0.2],"relative_position_m":[0.1,0.05,0],"velocity_world_mps":[0.1,0.05,0]}})";
    visualiser::robot::BodyImuShadowState state;
    check(visualiser::robot::ParseBodyImuShadow(packet,state,1000)&&state.position&&state.recorded,"valid shadow parser");
    check(state.fresh(1010)&&!state.fresh(1030),"gyro display expiry");
    auto bad=packet;const auto offset=bad.find("\"navigation_authority\":false");bad.replace(offset,28,"\"navigation_authority\":true");
    check(!visualiser::robot::ParseBodyImuShadow(bad,state,1000)&&!state.valid,"authority promotion accepted");
    check(!visualiser::robot::ParseBodyImuShadow("{}",state,1000)&&!state.valid,"missing shadow retained");
    visualiser::robot::ParseBodyImuShadow(packet,state,1000);
    ImGui::CreateContext();auto& io=ImGui::GetIO();io.DisplaySize={800,600};io.DeltaTime=1.f/60;io.IniFilename=nullptr;
    unsigned char* pixels;int width,height;io.Fonts->GetTexDataAsRGBA32(&pixels,&width,&height);
    for(int n=0;n<3;++n){ImGui::NewFrame();ImGui::SetNextWindowSize({750,500});ImGui::Begin("Shadow test");
        ImGui::SetNextItemOpen(true,ImGuiCond_Always);visualiser::ui::DrawBodyImuShadowPanel(state,n?1100:1000);ImGui::End();ImGui::Render();}
    ImGui::DestroyContext();std::cout<<"body IMU shadow display freshness/authority/panel checks passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

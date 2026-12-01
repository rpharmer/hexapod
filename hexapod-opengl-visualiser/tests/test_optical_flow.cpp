#include "visualiser/ui/optical_flow_panel.hpp"
#include "optical_flow_observation.hpp"
#include <imgui.h>
#include <iostream>
#include <stdexcept>
namespace f=hexapod_bridge::flow;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
int main(){try{
    f::Snapshot s;s.stream[0]=1;s.sequence=s.range_sequence=s.flow_sequence=1;
    s.protocol=f::Protocol::IdealSim;s.status=f::Status::Receiving;s.distance_m=.2;s.raw_x=50;s.raw_y=-25;s.quality=80;
    f::ReceiverState rx;check(rx.accept(s,100,200),"receiver");auto v=rx.view(300);v.simulated=true;
    auto packet="{\"optical_flow_observation\":"+f::json(v)+"}";
    visualiser::robot::OpticalFlowState state;
    check(visualiser::robot::ParseOpticalFlow(packet,state,1000),"parse fresh");
    check(state.raw&&state.candidate&&state.simulated,"lost flow");
    check(state.flowFresh(1100)&&!state.flowFresh(1250),"display expiry");
    auto bad=packet;auto at=bad.find("\"qualified_for_control\":false");bad.replace(at,29,"\"qualified_for_control\":true");
    check(!visualiser::robot::ParseOpticalFlow(bad,state,1000)&&!state.valid,"promoted observation");
    v=rx.view(250000);v.simulated=true;packet="{\"optical_flow_observation\":"+f::json(v)+"}";
    check(visualiser::robot::ParseOpticalFlow(packet,state,1000)&&!state.raw&&!state.candidate,"stale display");
    check(!visualiser::robot::ParseOpticalFlow("{}",state,1000)&&!state.valid,"missing data retained");
    s.protocol=f::Protocol::MspV2;f::ReceiverState m;m.accept(s,100,200);v=m.view(300);
    packet="{\"optical_flow_observation\":"+f::json(v)+"}";
    check(visualiser::robot::ParseOpticalFlow(packet,state,1000)&&!state.candidate,"MSP candidate");
    s.protocol=f::Protocol::IdealSim;f::ReceiverState modeled;modeled.accept(s,100,200);v=modeled.view(300);v.simulated=true;
    const std::string aid=R"({"schema_version":1,"enabled":true,"experimental":true,"shadow":false,"accepted":true,"measurement_update":true,"applied":true,"reason":"accepted","scope":"world_planar_velocity_only","independent_gyro":true,"gyro_source":"physics_simulation","support_count":3,"distinct_consistent_samples":3,"covariance_scope":"conditional_velocity_error_not_full_state","uncertainty_qualified":false,"correction_world_mps":[0.05,-0.02],"covariance_diagonal_mps2":[0.01,0.01],"temporal_span_mps":0.01})";
    packet="{\"optical_flow_observation\":"+f::json(v)+",\"flow_velocity_aid\":"+aid+"}";
    check(visualiser::robot::ParseOpticalFlow(packet,state,1000)&&state.aid_enabled&&state.aid_accepted&&!state.aid_shadow,"velocity aid parser");
    const std::string evidence=R"({"estimation_evidence":{"schema_version":1,"contact_plane_proxy":true,"simulated":false,"planar_position_measured":false,"planar_velocity_measured":false,"heading_measured":false,"planar_velocity_aided":true,"independent_body_gyro":false,"command_echo_legs":6,"full_state_covariance_available":false}})";
    visualiser::robot::EstimationEvidenceState source_evidence;
    check(visualiser::robot::ParseEstimationEvidence(evidence,source_evidence)&&source_evidence.proxy&&
          source_evidence.command_echo_legs==6&&!source_evidence.position&&!source_evidence.heading,"proxy evidence parser");
    check(!visualiser::robot::ParseEstimationEvidence("{}",source_evidence)&&!source_evidence.valid,"missing evidence retained");
    visualiser::robot::ParseEstimationEvidence(evidence,source_evidence);
    ImGui::CreateContext();auto& io=ImGui::GetIO();io.DisplaySize={800,600};io.DeltaTime=1.f/60;io.IniFilename=nullptr;
    unsigned char* pixels;int width,height;io.Fonts->GetTexDataAsRGBA32(&pixels,&width,&height);
    for(int i=0;i<3;++i){
        ImGui::NewFrame();ImGui::SetNextWindowSize({750,500});ImGui::Begin("Flow test");
        ImGui::SetNextItemOpen(true,ImGuiCond_Always);visualiser::ui::DrawOpticalFlowPanel(state,i?1300:1000);
        ImGui::SetNextItemOpen(true,ImGuiCond_Always);visualiser::ui::DrawEstimationEvidencePanel(source_evidence);
        ImGui::End();ImGui::Render();check(ImGui::GetDrawData()->TotalVtxCount>0,"panel empty");if(i==1)state={};
    }
    ImGui::DestroyContext();std::cout<<"optical-flow parser and fresh/stale/missing panel passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

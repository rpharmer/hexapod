#include "visualiser/ui/optical_flow_panel.hpp"
#include <imgui.h>
namespace visualiser::ui {
void DrawOpticalFlowPanel(const robot::OpticalFlowState& flow,double now){
    if(!ImGui::CollapsingHeader("Optical flow / velocity aid"))return;
    if(flow.aid_enabled){
        const bool recent=now>=flow.received_ms&&now-flow.received_ms<=200;
        ImGui::TextColored({1,.8f,.3f,1},"EXPERIMENTAL %s",flow.aid_shadow?"VELOCITY SHADOW":"PLANAR VELOCITY AID OPT-IN");
        ImGui::Text("Aid: %s | update: %s",!recent?"telemetry stale":flow.aid_accepted?"accepted":
            flow.aid_reason=="bus_unavailable"?"held old estimate (bus fault)":flow.aid_applied?"fading":"rejected/warming",
            flow.aid_update?"new sample":"no new fusion");
        ImGui::Text("Correction world X/Y: %.3f, %.3f m/s",flow.correction[0],flow.correction[1]);
        ImGui::TextWrapped("Reason: %s | gyro: %s",flow.aid_reason.c_str(),flow.gyro_source.c_str());
        ImGui::Text("Time uncertainty span: %.3f m/s",flow.temporal_span_mps);
        ImGui::TextWrapped("Conditional two-state uncertainty only; not calibrated. No position/heading promotion.");
    }else ImGui::TextWrapped("Observation only; NOT odometry or velocity fusion.");
    if(!flow.valid){ImGui::TextUnformatted("No valid optical-flow observation received.");return;}
    ImGui::Text("Source: %s | protocol: %s",flow.simulated?"SIMULATED ideal optical model":"Physical MTF-02P (unqualified)",flow.protocol.c_str());
    ImGui::Text("Health: %s",now<flow.received_ms||now-flow.received_ms>200?"telemetry silent/stale":flow.health.c_str());
    if(flow.rangeFresh(now)&&flow.range_m)ImGui::Text("Range: %.1f mm",*flow.range_m*1000);
    else ImGui::TextUnformatted("Range: unavailable (not fresh)");
    if(flow.flowFresh(now)&&flow.raw&&flow.quality){
        ImGui::Text("Raw X/Y: %.0f, %.0f | quality: %.0f",(*flow.raw)[0],(*flow.raw)[1],*flow.quality);
        ImGui::Text("Units: %s | age bound: %.1f ms",flow.units.c_str(),flow.flow_age_ms+now-flow.received_ms);
    }else ImGui::TextUnformatted("Flow: unavailable (not fresh)");
    if(flow.flowFresh(now)&&flow.rangeFresh(now)&&flow.candidate){
        ImGui::Text("Candidate sensor X/Y: %.3f, %.3f m/s",(*flow.candidate)[0],(*flow.candidate)[1]);
    }else ImGui::TextUnformatted("Velocity candidate: unavailable");
    ImGui::TextWrapped("Raw candidate above has no gyro correction. The separate aid uses explicit calibration/height assumptions. Beam returns need not be ground.");
}
void DrawEstimationEvidencePanel(const robot::EstimationEvidenceState& e){
    if(!ImGui::CollapsingHeader("Estimate evidence / limits"))return;
    if(!e.valid){ImGui::TextUnformatted("Source evidence unavailable.");return;}
    ImGui::Text("Pose source: %s",e.simulated?"SIMULATED":e.proxy?"Contact-plane kinematic proxy":"unspecified");
    ImGui::Text("Command-echo joint legs: %d / 6",e.command_echo_legs);
    ImGui::Text("Planar position measured: %s",e.position?"yes":"NO");
    ImGui::Text("Planar velocity measured: %s | aided: %s",e.velocity?"yes":"NO",e.aided?"yes":"no");
    ImGui::Text("Heading measured: %s | independent base gyro: %s",e.heading?"yes":"NO",e.gyro?"yes":"no");
    ImGui::TextWrapped("Contact does not prove no-slip. Model trust is not calibrated covariance. Full-state covariance unavailable.");
}
}

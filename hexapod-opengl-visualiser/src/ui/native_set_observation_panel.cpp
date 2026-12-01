#include "visualiser/ui/native_set_observation_panel.hpp"
#include "imgui.h"

namespace visualiser::ui {
void DrawNativeSetObservationPanel(const robot::NativeSetObservationView& view){
    if(!view.present||!ImGui::CollapsingHeader("Interval observer (observe only)"))return;
    ImGui::TextWrapped("Observation only. Never the active estimate or a control input.");
    ImGui::TextWrapped("Conditional model bounds, NOT calibrated 95%% confidence. Physical/native uncertainty is unqualified.");
    if(!view.valid||!view.observation){ImGui::TextUnformatted("Invalid metadata: observation withheld.");return;}
    const auto& s=*view.observation;const auto now=robot::NativeObservationNowUs();
    const auto reason=[&](size_t output){
        using R=hexapod::native_set_observation::Reason;
        constexpr std::array<const char*,9> names{"ready","disabled","missing model","missing input","stale","deadline miss","source fault","queue loss","invalid"};
        const auto index=size_t(s.reasons[output]);return s.reasons[output]==R::Ready?"display expired":index<names.size()?names[index]:"invalid";
    };
    ImGui::Text("Profile %llu / epoch %llu",static_cast<unsigned long long>(s.context.profile_revision),static_cast<unsigned long long>(s.context.source_epoch));
    ImGui::TextWrapped(s.context.provenance==hexapod::native_set_observation::Provenance::DeclaredSyntheticModel?
        "Provenance: explicitly declared synthetic model (not physical calibration).":"Provenance: unknown / native unqualified.");
    ImGui::TextWrapped(s.context.frame==hexapod::native_set_observation::Frame::ReviewedLocalGravityAligned?
        "Reviewed local gravity-aligned frame; not body heading or global/world velocity.":"Frame unavailable: no reviewed model.");
    if(view.displayRecent(0,now)){const auto& h=*s.height;ImGui::Text("Range-time height: [%.6g, %.6g] m",h.height_m.lower,h.height_m.upper);}
    else ImGui::Text("Range-time height: %s",reason(0));
    if(view.displayRecent(1,now)){const auto& v=*s.vertical;
        ImGui::Text("Analysis-time height: [%.6g, %.6g] m",v.height_m.lower,v.height_m.upper);
        ImGui::Text("Vertical speed: [%.6g, %.6g] m/s",v.speed_mps.lower,v.speed_mps.upper);}
    else ImGui::Text("Analysis-time height / vertical speed: %s",reason(1));
    if(view.displayRecent(2,now)){const auto& p=*s.planar;
        ImGui::Text("Exposure-mean Vx: [%.6g, %.6g] m/s",p.mean_velocity_mps[0].lower,p.mean_velocity_mps[0].upper);
        ImGui::Text("Exposure-mean Vy: [%.6g, %.6g] m/s",p.mean_velocity_mps[1].lower,p.mean_velocity_mps[1].upper);}
    else ImGui::Text("Exposure-mean planar velocity: %s",reason(2));
    ImGui::Text("Sender analysis time: %llu us",static_cast<unsigned long long>(s.evaluated_us));
    ImGui::TextWrapped("Display expiry uses local wait only. Unknown network transit is not qualified; source timestamps are unchanged.");
}
} // namespace visualiser::ui

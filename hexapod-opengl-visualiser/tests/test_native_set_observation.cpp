#include "visualiser/robot/native_set_observation.hpp"
#include "visualiser/ui/native_set_observation_panel.hpp"
#include "native_set_observation_json.hpp"
#include "support/native_set_observation_fixture.hpp"
#include <imgui.h>
#include <iostream>
#include <stdexcept>

namespace w=hexapod::native_set_observation;namespace v=visualiser::robot;
namespace {
unsigned checks{};void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
std::string fragment(const w::Snapshot& s){const auto result=w::serialize(s,s.sampled_us);if(!result)throw std::runtime_error("invalid fixture");return *result;}
std::string packet(const w::Snapshot& s){return "{\"type\":\"joints\",\"native_set_observation\":"+fragment(s)+"}";}
void unavailable(const std::string& raw,const char* why){v::NativeSetObservationView view;
    v::ParseNativeSetObservation(packet(native_set_test::fixture()),view,5000000);
    v::ParseNativeSetObservation(raw,view,5000001);
    check(!view.valid&&!view.observation&&!view.displayRecent(0,5000001),why);}
void panel(){
    ImGui::CreateContext();auto& io=ImGui::GetIO();io.DisplaySize={800,600};io.DeltaTime=1.f/60;io.IniFilename=nullptr;
    unsigned char* pixels;int width,height;io.Fonts->GetTexDataAsRGBA32(&pixels,&width,&height);
    for(unsigned frame=0;frame<4;++frame){v::NativeSetObservationView view;
        v::ParseNativeSetObservation(packet(native_set_test::fixture()),view,v::NativeObservationNowUs());
        if(frame==1)view.received_local_us-=60000;
        if(frame==2){view={};view.present=true;}
        if(frame==3){auto unknown=native_set_test::fixture();unknown.height.reset();unknown.vertical.reset();unknown.planar.reset();unknown.reasons.fill(w::Reason::MissingModel);unknown.context={};
            v::ParseNativeSetObservation(packet(unknown),view,v::NativeObservationNowUs());}
        ImGui::NewFrame();ImGui::SetNextWindowPos({10,10});ImGui::SetNextWindowSize({750,550});ImGui::Begin("Native bounds test");
        ImGui::SetNextItemOpen(true,ImGuiCond_Always);visualiser::ui::DrawNativeSetObservationPanel(view);ImGui::End();ImGui::Render();
        check(ImGui::GetDrawData()&&ImGui::GetDrawData()->TotalVtxCount>0,"headless native panel did not render");
    }
    ImGui::DestroyContext();
}
}
int main(){try{
    const auto source=native_set_test::fixture();const auto raw=packet(source);v::NativeSetObservationView view;
    check(v::ParseNativeSetObservation(raw,view,5000000)&&view.valid,"valid full packet rejected");
    check(view.displayRecent(0,5000000)&&view.displayRecent(1,5000000)&&view.displayRecent(2,5000000),"unrelated viewer uptime was compared to source acquisition");
    check(view.observation->sampled_us==source.sampled_us&&view.observation->vertical->analysis_us==source.vertical->analysis_us&&
        view.observation->planar->support[3].sequence==source.planar->support[3].sequence,"UI relabelled source evidence");
    check(view.displayRecent(2,5014000)&&!view.displayRecent(2,5014001),"whole-exposure display deadline changed");
    check(view.displayRecent(0,5014001)&&view.displayRecent(1,5014001),"flow expiry suppressed independent outputs");
    check(!view.displayRecent(1,5035001)&&view.displayRecent(0,5035001),"vertical expiry relabelled old range-time height");
    check(!view.displayRecent(0,5049001),"evaluation display deadline renewed");
    check(!view.displayRecent(0,4999999)&&!view.displayRecent(3,5000000),"invalid local time/output accepted");
    v::ParseNativeSetObservation(raw,view,5010000);
    check(view.received_local_us==5000000&&!view.displayRecent(2,5020000),"duplicate packet renewed local display TTL");
    auto older=source;older.sampled_us--;v::ParseNativeSetObservation(packet(older),view,5010001);
    check(view.observation->sampled_us==source.sampled_us&&view.received_local_us==5000000,"older same-context packet renewed state");
    auto fault=source;fault.height.reset();fault.vertical.reset();fault.planar.reset();fault.reasons.fill(w::Reason::SourceFault);
    v::ParseNativeSetObservation(packet(fault),view,5010002);
    check(view.valid&&!view.displayRecent(0,5010002)&&!view.observation->height&&view.received_local_us==5000000,"same-tick source fault left old data visible");
    auto next=source;next.context.source_epoch++;next.sampled_us++;
    v::ParseNativeSetObservation(packet(next),view,6000000);
    check(view.valid&&view.observation->context.source_epoch==4&&view.received_local_us==6000000,"source epoch transition reused old metadata");
    check(!v::ParseNativeSetObservation("{\"type\":\"joints\"}",view,6000001)&&!view.present&&!view.observation,"absent optional source kept old bounds");

    auto duplicate=fragment(source);duplicate.insert(1,"\"control_authority\":true,");
    unavailable("{\"type\":\"joints\",\"native_set_observation\":"+duplicate+"}","nested duplicate authority was canonicalized away");
    unavailable("{\"type\":\"joints\",\"native_set_observation\":"+fragment(source)+",\"native_set_observation\":"+fragment(source)+"}","duplicate top-level native field accepted");
    unavailable("{\"type\":\"geometry\",\"native_set_observation\":"+fragment(source)+"}","native observation accepted on a geometry packet");
    unavailable("{\"type\":\"joints\",\"nested\":{\"native_set_observation\":"+fragment(source)+"}}","nested root-key lookalike accepted");
    unavailable("{\"type\":\"joints\",\"note\":\"\\\"native_set_observation\\\":{}\"}","quoted root-key lookalike accepted");
    unavailable(std::string(65508,' '),"oversized full packet accepted");
    unavailable("{\"type\":\"joints\",\"native_set_observation\":null}","null fragment retained old data");
    unavailable(raw+std::string(1,'\0'),"embedded NUL accepted");
    auto unknown=source;unknown.height.reset();unknown.vertical.reset();unknown.planar.reset();unknown.reasons.fill(w::Reason::MissingModel);unknown.context={};
    v::ParseNativeSetObservation(packet(unknown),view,7000000);
    check(view.valid&&!view.displayRecent(0,7000000)&&!view.displayRecent(1,7000000)&&!view.displayRecent(2,7000000),"unknown model invented output availability");
    check(!view.observation->native_qualified&&!view.observation->uncertainty_qualified&&!view.observation->control_authority,"display gained authority");
    // Deterministic bounded mutation screen, not qualification or fuzz coverage.
    uint64_t random=0x2ab413;for(unsigned i=0;i<1000;++i){auto changed=raw;random=random*6364136223846793005ULL+1;
        changed[size_t(random%changed.size())]=char((random>>32)%128);v::NativeSetObservationView mutated;
        v::ParseNativeSetObservation(changed,mutated,8000000);
        check(!mutated.observation||w::validAt(*mutated.observation,mutated.observation->sampled_us),"mutation escaped structural bounds");}
    panel();std::cout<<"native_set_view checks="<<checks<<" read_only=true source_times_unchanged=true authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

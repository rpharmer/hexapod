#include "support/practical_continuous_fixture.hpp"
#include "observation/practical_v1/continuous_source.hpp"
#include "observation/practical_v1/source.hpp"
#include "telemetry_json.hpp"
#include "visualiser/robot/practical_local_observation.hpp"
#include <iostream>

namespace p=practical_observation_v1;
namespace a=p::body_flow::async;
namespace c=practical_continuous;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
}
int main(){try{
    auto off=p::makeUnqualifiedContinuousObservationSession();
    check(!off->workerCreated()&&!off->trySnapshotObservation(),"continuous worker auto-started");
    std::atomic<uint64_t> now{1001000};server_shadow::WorkerClock clock{&now,[](void* x)noexcept{return static_cast<std::atomic<uint64_t>*>(x)->load();}};
    p::UnqualifiedContinuousSettings settings{true,telemetry::PracticalSourceProvenance::Native,clock};
    auto native=p::makeUnqualifiedContinuousObservationSession(settings);
    check(!native->workerCreated()&&native->submit({},now)==server_shadow::Submission::Stopped,"continuous path bypassed native gate");
    settings.provenance=telemetry::PracticalSourceProvenance::DeclaredSyntheticContract;
    c::s::Parameters parameters;parameters.segments_straight=parameters.segments_other=4;
    const auto first=c::s::packet(0,0,parameters);a::Model model;model.camera_x=first.camera_x;model.camera_y=first.camera_y;
    auto continuous=p::makeUnqualifiedContinuousObservationSession(settings,model);
    auto bounded=p::makeSyntheticBlockObservationSession({true,settings.provenance,1000000,clock},model);
    uint64_t events=0,after_six_seconds=0;std::optional<telemetry::PracticalLocalObservation> last;
    const auto wait=[&](const auto& source){const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(std::chrono::steady_clock::now()<until){const auto s=source->statistics();if(s.publications==events&&!s.in_flight)return;std::this_thread::yield();}
        throw std::runtime_error("continuous publication missing");};
    const auto result=c::run(0,8,false,0,[&](const a::Input& input,uint64_t host,const a::Payload& expected){
        now=host;++events;
        check(continuous->submit(input,host)==server_shadow::Submission::Accepted&&bounded->submit(input,host)==server_shadow::Submission::Accepted,"paired continuous submission failed");
        wait(continuous);wait(bounded);const auto view=continuous->trySnapshotObservation();
        if(view&&view->available){last=view;
            check(!view->block_regions&&view->height_m==expected.mean[0]&&view->estimate_time_us==expected.time_us&&
                  view->body_heading_velocity_mps[0]==expected.mean[1]&&view->body_heading_velocity_mps[1]==expected.mean[2],"continuous result refreshed/changed or inherited calibration");
            if(host>7000000){++after_six_seconds;const auto old=bounded->trySnapshotObservation();check(!old||!old->available,"bounded source silently became continuous");}
        }
    });
    check(result.available&&after_six_seconds>200&&last.has_value(),"continuous test lacked post-six-second results");
    check(continuous->diagnostics().events==events&&!continuous->diagnostics().deadline_misses,"continuous diagnostics lost events/nominal deadlines");
    telemetry::ControlStepTelemetry packet;packet.practical_local_observation=last;
    const auto wire=telemetry_json::serializeControlStepPacket(packet);visualiser::robot::PracticalLocalObservationView parsed;
    check(visualiser::robot::ParsePracticalLocalObservation(wire,parsed)&&parsed.available&&parsed.local_heading_exposure&&!parsed.block_regions,"continuous point wire/parser rejected");
    check(wire.find("\"uncertainty_qualified\":true")==std::string::npos&&wire.find("calibrated_region")==std::string::npos,"continuous point inherited qualified regions");
    const uint64_t original_host=now.load()+10000;now=original_host+50001;a::Input late;
    late.height={p::multirate::Kind::Acceleration,802,1,original_host,0};++events;
    check(continuous->submit(late,original_host)==server_shadow::Submission::Accepted,"deadline test admission failed");wait(continuous);
    const auto missed=continuous->trySnapshotObservation();
    check(continuous->diagnostics().deadline_misses==1&&continuous->diagnostics().max_queue_us==50001&&(!missed||!missed->available),"deadline miss not measured/fenced");
    now.fetch_add(150001);const auto stale=continuous->trySnapshotObservation();check(!stale||!stale->available,"continuous source renewed old evidence");
    a::Input bad;bad.synthetic=false;check(continuous->submit(bad,now)==server_shadow::Submission::Accepted,"native refusal test failed to reach processor");
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(continuous->statistics().terminal==server_shadow::WorkerReason::NoEstimate&&std::chrono::steady_clock::now()<until)std::this_thread::yield();
    check(continuous->statistics().terminal==server_shadow::WorkerReason::SourceFault&&!continuous->trySnapshotObservation(),"native relabel caused continuous inference");
    continuous->stop();continuous->join();bounded->stop();bounded->join();
    check(!continuous->trySnapshotObservation(),"continuous shutdown retained available output");
    std::cout<<"practical_continuous_source checks="<<checks<<" after_six_second_results="<<after_six_seconds
        <<" calibrated_regions=false native_qualified=false control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}

#include "support/practical_joint_joiner.hpp"
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace j=practical_local::joint;
namespace {
unsigned checks{};
void check(bool condition,const char* reason){++checks;if(!condition)throw std::runtime_error(reason);}
j::JoinCalibration calibration(){
    j::JoinCalibration c;c.revision=1;c.flow.configured=c.sonar.configured=true;
    c.flow.position_m=c.sonar.position_m={0,0,.1};return c;
}
struct Input {
    hexapod_bridge::flow::View flow;
    j::ExposureTiming timing;
    std::array<j::ExposureContext,4> contexts;
    uint64_t now{};
};
Input input(uint64_t sequence=1,uint64_t end=1000000,uint64_t epoch=1){
    Input f;f.now=end+1000;f.flow.mount=calibration().flow;
    f.flow.sample.stream[0]=1;f.flow.sample.sequence=f.flow.sample.flow_sequence=sequence;
    f.flow.sample.protocol=hexapod_bridge::flow::Protocol::IdealSim;
    f.flow.sample.status=hexapod_bridge::flow::Status::Receiving;
    f.flow.sample.raw_x=30;f.flow.sample.raw_y=-10;f.flow.sample.quality=30;
    f.flow.flow_age_upper_us=1000;f.flow.flow_fresh=f.flow.simulated=true;f.flow.health="fresh_unqualified";
    f.timing={f.flow.sample.stream,sequence,end-20000,end,j::TimingOrigin::SyntheticExact};
    for(size_t i=0;i<4;++i){
        auto& c=f.contexts[i];c.mean[0]=.26;
        c.begin_us=end-20000+i*5000;c.end_us=c.begin_us+5000;c.oldest_input_us=c.begin_us;
        c.source_epoch=epoch;c.calibration_revision=1;
        c.range.stream[0]=2;c.attitude.stream[0]=c.gyro.stream[0]=3;c.vertical_prior.stream[0]=4;
        c.range.sequence=c.attitude.sequence=c.gyro.sequence=c.vertical_prior.sequence=(sequence-1)*4+i+1;
        c.range.acquired_us=c.attitude.acquired_us=c.gyro.acquired_us=c.vertical_prior.acquired_us=c.begin_us;
    }
    return f;
}
j::JoinResult join(j::ExposureJoiner& joiner,const Input& f,uint64_t epoch=1){
    return joiner.join(f.flow,f.timing,f.contexts,epoch,f.now);
}
void rejects(){
    const auto expect=[](auto change,std::string_view reason){
        j::ExposureJoiner assembler(calibration());auto f=input();change(f);
        const auto out=join(assembler,f);
        check(!out.joined&&std::string_view(out.reason)==reason,"joiner rejection reason mismatch");
        check(!out.control_authority&&!out.uncertainty_qualified,"rejected join gained authority");
        // A failed transaction cannot consume any evidence or advance fences.
        check(join(assembler,input()).joined,"bad join consumed valid retry");
    };
    expect([](Input& f){f.timing.origin=j::TimingOrigin::Unknown;},"missing_exposure_timing");
    expect([](Input& f){f.flow.simulated=false;},"physical_context_not_qualified");
    expect([](Input& f){f.flow.sample.protocol=hexapod_bridge::flow::Protocol::Micolink;},"physical_context_not_qualified");
    expect([](Input& f){++f.timing.flow_sequence;},"flow_identity_mismatch");
    expect([](Input& f){f.timing.stream[0]=5;},"flow_identity_mismatch");
    expect([](Input& f){f.timing.end_us=f.now+1;},"invalid_exposure_time");
    expect([](Input& f){f.flow.flow_age_upper_us=0;},"invalid_exposure_time");
    expect([](Input& f){f.flow.flow_age_upper_us=60000;},"invalid_exposure_time");
    expect([](Input& f){f.flow.flow_age_upper_us.reset();},"flow_unavailable");
    expect([](Input& f){f.flow.sample.quality=0;},"flow_unavailable");
    expect([](Input& f){f.flow.mount.position_m[0]=.01;},"mount_revision_mismatch");
    expect([](Input& f){++f.contexts[1].begin_us;},"exposure_history_gap_or_overlap");
    expect([](Input& f){--f.contexts[1].begin_us;},"exposure_history_gap_or_overlap");
    expect([](Input& f){++f.contexts[2].source_epoch;},"context_revision_mismatch");
    expect([](Input& f){++f.contexts[2].calibration_revision;},"context_revision_mismatch");
    expect([](Input& f){f.contexts[0].oldest_input_us=f.now-60000;},"stale_supporting_input");
    expect([](Input& f){f.contexts[0].oldest_input_us=f.contexts[0].begin_us+1;},"stale_supporting_input");
    expect([](Input& f){f.contexts[0].range.acquired_us=f.now+1;},"invalid_context_identity");
    expect([](Input& f){f.contexts[0].gyro.stream={};},"invalid_context_identity");
    expect([](Input& f){f.contexts[0].simulated=false;},"physical_context_not_qualified");
    expect([](Input& f){f.contexts[1].range=f.contexts[0].range;f.contexts[1].oldest_input_us=f.contexts[0].oldest_input_us;f.contexts[1].mean[0]=.27;},"mutated_or_old_context_identity");
    expect([](Input& f){f.contexts[1].attitude.stream[0]=7;},"mutated_or_old_context_identity");
    expect([](Input& f){f.contexts[2].mean[1]=std::numeric_limits<double>::quiet_NaN();},"nonfinite_context");

    j::ExposureJoiner assembler(calibration());const auto f=input();
    check(!assembler.join(f.flow,f.timing,{},1,f.now).joined,"empty context history accepted");
    std::array<j::ExposureContext,17> too_many{};
    check(!assembler.join(f.flow,f.timing,too_many,1,f.now).joined,"unbounded context history accepted");
}
void identityAndOrder(){
    const auto original=input();std::array<size_t,4> order{0,1,2,3};
    do{
        j::ExposureJoiner assembler(calibration());auto f=original;
        for(size_t i=0;i<4;++i)f.contexts[i]=original.contexts[order[i]];
        const auto out=join(assembler,f);
        check(out.joined,"context arrival permutation changed join");
        check(out.event.oldest_input_us==f.timing.begin_us,"supporting history age was renewed");
        check(out.event.mean[j::FlowX]==.3&&out.event.mean[j::FlowY]==-.1,"native flow units were scaled with ToF or wrong units");
        for(const auto& c:out.event.contexts)if(c.duration_us!=10000)
            check(c.duration_us==5000,"context ordering/duration changed");
    }while(std::next_permutation(order.begin(),order.end()));

    j::ExposureJoiner assembler(calibration());check(join(assembler,original).joined,"identity setup rejected");
    check(std::string_view(join(assembler,original).reason)=="duplicate_or_old_flow","flow duplicate republished");
    auto next=input(2,1020000);
    next.flow.sample.stream[0]=next.timing.stream[0]=9;
    check(std::string_view(join(assembler,next).reason)=="source_session_mismatch","stream switch did not require new epoch");
    next=input(2,1020000);next.contexts[0].range=original.contexts[3].range;
    next.contexts[0].oldest_input_us=original.contexts[3].oldest_input_us;next.contexts[0].mean[0]=.28;
    check(std::string_view(join(assembler,next).reason)=="mutated_or_old_context_identity","cross-bundle identity mutation accepted");
    check(join(assembler,input(2,1020000)).joined,"rejected context mutated committed fences");
    check(std::string_view(join(assembler,input(3,1030000)).reason)=="overlapping_flow_exposures","overlapping flow accepted by nonoverlap profile");
    auto restarted=input(1,1040000,2);restarted.flow.sample.stream[0]=restarted.timing.stream[0]=9;
    check(join(assembler,restarted,2).joined,"new session did not reset evidence fences");
    check(std::string_view(join(assembler,input(3,1060000),1).reason)=="source_session_mismatch","old epoch returned");

    auto separate=input();
    for(size_t k=1;k<4;++k){
        separate.contexts[k].gyro=separate.contexts[0].gyro;
        separate.contexts[k].oldest_input_us=separate.contexts[0].oldest_input_us;
        separate.contexts[k].mean[1]=.01*double(k);
    }
    j::ExposureJoiner independent_channels(calibration());
    check(join(independent_channels,separate).joined,"new quaternion samples could not reuse an unchanged raw gyro channel");
    separate.contexts[2].mean[4]=.01;j::ExposureJoiner changed_gyro(calibration());
    check(!join(changed_gyro,separate).joined,"new attitude identity hid a mutated raw gyro identity");

    const auto maximum=input();std::array<j::ExposureContext,16> contexts;
    for(size_t k=0;k<16;++k){
        auto c=maximum.contexts[0];c.begin_us=maximum.timing.begin_us+k*1250;c.end_us=c.begin_us+1250;
        c.range.sequence=c.attitude.sequence=c.gyro.sequence=c.vertical_prior.sequence=k+1;
        c.range.acquired_us=c.attitude.acquired_us=c.gyro.acquired_us=c.vertical_prior.acquired_us=c.begin_us;
        contexts[k]=c;
    }
    std::reverse(contexts.begin(),contexts.end());j::ExposureJoiner bounded(calibration());
    check(bounded.join(maximum.flow,maximum.timing,contexts,1,maximum.now).joined,"maximum bounded context history rejected");
}
void pipeline(){
    j::ExposureJoiner assembler(calibration());j::WorkerModel model;
    const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)model.common_covariance[i][i]=sd[i]*sd[i];
    uint64_t now{};
    server_shadow::WorkerClock clock{&now,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    j::Processor processor(assembler.withMounts(model),clock);
    for(uint64_t i=1;i<=100;++i){
        const auto f=input(i,1000000+i*20000);now=f.now;const auto assembled=join(assembler,f);
        check(assembled.joined,"native replay pipeline join failed");
        const auto result=processor.process(assembled.event,now,{});
        check(result.accepted&&result.computed,"native replay event was rejected by worker");
        check(bool(result.value.available)==(i>=3),"native replay worker recovery changed");
        check(result.last_evidence_us==f.timing.begin_us,"pipeline used receipt/exposure midpoint as oldest input");
        check(!result.value.control_authority&&!result.value.uncertainty_qualified,"pipeline granted authority");
        check(std::abs(result.value.mean[0]-.16)<1e-10&&std::abs(result.value.mean[1]-.078)<1e-10&&
              std::abs(result.value.mean[2]-.026)<1e-10,"joined native units/frame geometry disagreed");
    }
}
}
int main(){
    try{rejects();identityAndOrder();pipeline();
        std::cout<<"{\"role\":\"synthetic_native_packet_exposure_joiner\",\"checks\":"<<checks
                 <<",\"physical_timing_qualified\":false,\"control_authority\":false,\"software_admission_passed\":false}\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

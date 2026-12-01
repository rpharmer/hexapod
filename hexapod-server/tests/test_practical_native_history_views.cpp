#include "support/native_history_fixture.hpp"
#include "observation/native_history_views.hpp"
#include "observation/native_view_session.hpp"
#include "support/native_geometry_fixture.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace n=practical_native;namespace i=hexapod_bridge::body_imu;namespace s=hexapod_bridge::sonar;namespace f=hexapod_bridge::flow;
using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
i::Wire wire(size_t channel){i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[channel]);w[3]=i::kKinds[channel];
    if(!channel)w[9]=8;else{w[6]=128;w[7]=63;}
    for(size_t k=0;k<i::kLengths[channel]-1;++k)w[i::kLengths[channel]-1]=uint8_t(w[i::kLengths[channel]-1]+w[k]);
    return w;}
}
int main(){try{auto d=descriptor();d.streams[2]=d.streams[1];std::array<t::Evidence,4> stamps{};
    for(size_t r=0;r<4;++r)stamps[r]=sample(r,1,990000,d).timing;
    s::View range;range.fresh=true;range.health="fresh_unqualified";range.age_upper_us=12000;
    range.sample.stream=d.streams[0];range.sample.sequence=1;range.sample.status=s::Status::Plausible;
    range.sample.pulse_ns=1000000;range.sample.distance_m=1000000*343./2e9;
    i::View imu;imu.peer_authenticated=true;imu.health="fresh_unqualified";imu.fresh[0]=imu.fresh[1]=true;
    imu.age_upper_us[0]=imu.age_upper_us[1]=12000;imu.sample.stream=d.streams[1];imu.sample.sequence=1;
    imu.sample.status=i::Status::Receiving;imu.sample.channel_sequence[0]=imu.sample.channel_sequence[1]=1;
    imu.sample.wire[0]=wire(0);imu.sample.wire[1]=wire(1);
    f::View flow;flow.flow_fresh=true;flow.health="fresh_unqualified";flow.flow_age_upper_us=12000;
    flow.sample.stream=d.streams[3];flow.sample.sequence=flow.sample.flow_sequence=1;flow.sample.status=f::Status::Receiving;
    flow.sample.protocol=f::Protocol::MspV2;flow.sample.raw_x=12;flow.sample.raw_y=-3;flow.sample.quality=80;
    const auto decode=[&]{return n::decodeNativeHistoryViews(d,range,imu,flow,stamps);};
    auto out=decode();check(out.present_mask==15&&!out.source_fault_mask,"independent view decode failed");
    check(out.samples[1].values[2]>9.8&&out.samples[2].values[0]==1,"source units or quaternion wrong");
    check(out.samples[3].values[0]==12&&out.samples[3].values[1]==-3,"flow silently scaled/rotated");
    n::NativeHistory<> history(d);for(size_t r=0;r<4;++r)history.insert(out.samples[r],d.source_epoch,1000000);
    check(history.query(1000000,bounds(d)).available,"same stream, different role identities collided");
    imu.age_upper_us[0]=50001;out=decode();check(out.present_mask==13&&out.errors[1]==n::DecodeError::Unavailable,"raw expiry suppressed independent quaternion or slipped 50 ms guard");
    imu.age_upper_us[0]=12000;imu.peer_authenticated=false;out=decode();check(out.source_fault_mask==6,"unauthenticated source not fenced");imu.peer_authenticated=true;
    flow.sample.status=f::Status::SourceFault;out=decode();check(out.source_fault_mask==8,"source fault hidden by fresh flags");flow.sample.status=f::Status::Receiving;
    ++stamps[2].sequence;out=decode();check(out.present_mask==11&&out.errors[2]==n::DecodeError::TimingIdentity,"wrong channel sequence accepted");--stamps[2].sequence;
    stamps[0].basis=t::Basis::HostChunkReceipt;stamps[0].earliest_end_us=stamps[0].latest_end_us;
    check(decode().present_mask==14,"receipt-only sonar relabelled acquisition");stamps[0]=sample(0,1,990000,d).timing;
    imu.sample.recorded=true;out=decode();check(out.present_mask==9&&out.errors[1]==n::DecodeError::SyntheticProvenance,"recorded source became native");imu.sample.recorded=false;
    flow.simulated=true;check(decode().present_mask==7,"simulation flow became native");flow.simulated=false;
    // Actual source-view -> independent native history -> geometry -> worker
    // integration, with declared models; still no physical timing admission.
    auto m=workerModel();m.descriptor=d;m.temporal=bounds(d);m.geometry.streams=d.streams;
    server_shadow::WorkerSettings settings;uint64_t now=1000000;
    settings.clock={&now,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    n::async::NativeViewSession session(m,settings);
    auto delivery=session.observe(range,imu,flow,stamps,d.source_epoch,now);
    check(delivery.submitted==4&&!delivery.source_fenced,"session did not deliver independent views");
    const auto timeout=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!session.snapshot().available){if(std::chrono::steady_clock::now()>timeout)throw std::runtime_error("native session result timeout");std::this_thread::yield();}
    auto visible=session.snapshot();check(visible.payload.observation.flow_sequence==1,"session output lost flow identity");
    delivery=session.observe(range,imu,flow,stamps,d.source_epoch,now);
    check(delivery.repeated_mask==15&&delivery.submitted==1,"latest-cache repeats filled the evidence queue");
    imu.peer_authenticated=false;delivery=session.observe(range,imu,flow,stamps,d.source_epoch,now);
    check(delivery.source_fenced&&!session.snapshot().available&&session.snapshot().reason==server_shadow::WorkerReason::SourceFault,
        "source fault waited behind worker before fencing cached observation");imu.peer_authenticated=true;
    check(session.observe(range,imu,flow,stamps,d.source_epoch,now).source_fenced,"old source epoch automatically recovered after fault");
    session.join();
    d.evidence[size_t(n::Premise::AcquisitionTiming)].state=n::State::Unknown;
    check(!decode().present_mask,"unknown acquisition law bypassed readiness");
    std::cout<<"native_history_views checks="<<checks<<" no_timestamp_inference=true control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

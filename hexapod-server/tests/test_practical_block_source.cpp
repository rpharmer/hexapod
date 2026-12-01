#include "support/practical_block_telemetry.hpp"
#include "support/practical_block_calibration_fixture.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include "telemetry_json.hpp"
#include "visualiser/robot/practical_local_observation.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <iostream>

namespace t=practical_local::tail;
namespace a=practical_local::body_flow::async;
namespace c=hexapod::practical_observation;
namespace v=visualiser::robot;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
telemetry::PracticalLocalObservation value(uint64_t start=1000000){
    telemetry::PracticalLocalObservation o;o.available=true;o.local_heading_exposure=true;
    o.reason="block_exposure_observation";o.height_m=.17;o.variance_m2=.0001;
    o.body_heading_velocity_mps={.08,-.02};o.joint_covariance={.0001,.00001,0,.00001,.0002,0,0,0,.0002};
    o.epoch=1;o.sequence=1;o.exposure_us=20000;o.estimate_time_us=start+390000;
    o.oldest_fast_time_us=start+380000;o.oldest_range_time_us=start+300000;o.age_us=20000;o.range_age_us=100000;
    c::BlockRegions b;b.model_signature=c::kBlockSignature;b.samples=2048;b.rank=1947;b.groups=3;b.episode_start_us=start;
    b.thresholds=c::kBlockThresholds;b.declared_synthetic_contract=true;
    for(size_t k=0;k<6;++k)b.half_width[k]=b.thresholds[k<3?(k==0?0:1):2]*std::sqrt(o.joint_covariance[(k%3)*4]);
    o.block_regions=b;return o;
}
std::string wire(const telemetry::PracticalLocalObservation& o){telemetry::ControlStepTelemetry s;s.practical_local_observation=o;return telemetry_json::serializeControlStepPacket(s);}
void replace(std::string& str,const std::string& from,const std::string& to){const auto at=str.find(from);check(at!=std::string::npos,"mutation absent");str.replace(at,from.size(),to);}
class Blockable final:public a::Worker::Processor {
    a::Processor inner_;
public:
    std::atomic<bool> hold{},entered{};
    Blockable(a::Model model,server_shadow::WorkerClock clock):inner_(model,clock){}
    a::Worker::Processed process(const a::Input& input,uint64_t host,std::stop_token stop)override{
        if(hold.load()){entered=true;while(hold.load()&&!stop.stop_requested())std::this_thread::yield();}
        return inner_.process(input,host,stop);
    }
};
void boundary(){
    std::atomic<uint64_t> now{1400000};server_shadow::WorkerClock clock{&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    telemetry::BoundedPracticalSourceSettings settings{true,telemetry::PracticalSourceProvenance::DeclaredSyntheticContract,1000000,clock};
    telemetry::BoundedPracticalObservationSource disabled;
    check(disabled.publish(value())==telemetry::PracticalPublication::Disabled&&!disabled.trySnapshotObservation(),"default source started");
    auto native=settings;native.provenance=telemetry::PracticalSourceProvenance::Native;
    telemetry::BoundedPracticalObservationSource native_source(native);
    check(native_source.publish(value())==telemetry::PracticalPublication::Disabled&&!native_source.trySnapshotObservation(),"native borrowed synthetic contract");
    telemetry::BoundedPracticalObservationSource source(settings);
    check(source.publish(value())==telemetry::PracticalPublication::Accepted,"bounded observation rejected");
    auto cached=source.trySnapshotObservation();check(cached&&cached->available,"cached source unavailable");
    const auto original=*cached;now=1400013;
    cached=source.trySnapshotObservation();check(cached&&cached->available&&cached->age_us==20013&&cached->estimate_time_us==original.estimate_time_us,
        "cached read changed acquisition time");
    check(cached->joint_covariance==original.joint_covariance&&cached->block_regions->half_width==original.block_regions->half_width,"cache changed regions");
    source.invalidate();cached=source.trySnapshotObservation();check(cached&&!cached->available,"loss fence retained availability");
    auto next=value();next.sequence=2;next.estimate_time_us+=1;next.age_us=20013;next.range_age_us=100013;
    check(source.publish(next)==telemetry::PracticalPublication::Accepted,"new same-episode result did not recover");
    check(source.publish(next)==telemetry::PracticalPublication::Rejected,"duplicate sequence accepted");
    check(!source.trySnapshotObservation(),"rejected update preserved cached output");
    next.sequence=3;next.estimate_time_us+=1;check(source.publish(next)==telemetry::PracticalPublication::Accepted,"new sequence failed after refusal");
    now=1430001;cached=source.trySnapshotObservation();check(cached&&!cached->available,"stale fast input renewed");
    now=1400000;check(!source.trySnapshotObservation(),"clock reversal not fenced");now=1440000;
    check(!source.trySnapshotObservation(),"reversed clock self recovered");
    source.stop();check(!source.trySnapshotObservation()&&source.publish(next)==telemetry::PracticalPublication::Stopped,"stopped source resurrected");
    for(unsigned k=0;k<12;++k){now=1400000;telemetry::BoundedPracticalObservationSource test(settings);auto bad=value();
        if(k==0)bad.block_regions->rank--;
        if(k==1)bad.block_regions->groups--;
        if(k==2)bad.block_regions->model_signature++;
        if(k==3)bad.block_regions->thresholds[0]+=.001;
        if(k==4)bad.block_regions->half_width[0]*=.9;
        if(k==5)bad.block_regions->declared_synthetic_contract=false;
        if(k==6)bad.epoch=2;
        if(k==7)bad.block_regions->episode_start_us++;
        if(k==8){bad.block_regions->queue_us=49999;bad.block_regions->compute_us=2;}
        if(k==9)bad.joint_covariance[4]=std::nan("");
        if(k==10)bad.body_heading_velocity_mps[0]=.26;
        if(k==11)bad.range_age_us++;
        check(test.publish(bad)==telemetry::PracticalPublication::Rejected,"invalid metadata admitted");
        v::PracticalLocalObservationView parsed;check(v::ParsePracticalLocalObservation(wire(bad),parsed)&&!parsed.available,"wire accepted invalid metadata");
    }
    // A late-arriving copy ages from original evidence rather than its arrival.
    now=1400007;telemetry::BoundedPracticalObservationSource delayed(settings);
    check(delayed.publish(value())==telemetry::PracticalPublication::Accepted,"small handoff wait rejected");
    check(delayed.trySnapshotObservation()->age_us==20007,"handoff wait not charged");
    now=1430001;telemetry::BoundedPracticalObservationSource stale(settings);
    check(stale.publish(value())==telemetry::PracticalPublication::Rejected,"old payload freshened on publication");
    // No rolling restart: even fresh sensor timestamps cannot extend episode.
    now=6999999;telemetry::BoundedPracticalObservationSource expiry(settings);auto last=value();
    last.sequence=300;last.estimate_time_us=6980000;last.oldest_fast_time_us=6970000;last.oldest_range_time_us=6900000;
    last.age_us=29999;last.range_age_us=99999;
    check(expiry.publish(last)==telemetry::PracticalPublication::Accepted,"end-of-episode observation rejected early");
    now=7000001;cached=expiry.trySnapshotObservation();check(cached&&!cached->available&&cached->reason=="episode_scope_expired","episode did not expire");
    v::PracticalLocalObservationView parsed;check(v::ParsePracticalLocalObservation(wire(last),parsed,100)&&parsed.available,"block packet roundtrip failed");
    check(parsed.displayRecent(101)&&!parsed.displayRecent(102),"display extended six-second scope");
    const auto good=wire(value());
    for(const auto& change:std::array<std::pair<std::string,std::string>,9>{{
        {"\"native_qualified\":false","\"native_qualified\":true"},
        {"\"method\":\"block_maximum_v1\"","\"method\":\"gaussian\""},
        {"declared_synthetic_contract","native"},{"independent_uniform_query_400_6000_ms","whole_path"},
        {"\"samples\":2048","\"samples\":2048,\"samples\":2048"},
        {"4505889458552089144","4505889458552089145"},
        {"\"groups\":3","\"groups\":2"},{"\"rank\":1947","\"rank\":1946"},
        {"\"calibrated_region\":{","\"calibrated_region\":null,\"junk\":{"}}}){
        auto bad=good;replace(bad,change.first,change.second);v::ParsePracticalLocalObservation(bad,parsed);
        check(!parsed.available,"parser downgraded corrupt block metadata");
    }
    now=1400000;telemetry::BoundedPracticalObservationSource concurrent(settings);concurrent.publish(value());
    std::atomic<unsigned> failures{};std::array<std::thread,4> readers;
    for(auto& thread:readers)thread=std::thread([&]{for(unsigned i=0;i<1000;++i){const auto o=concurrent.trySnapshotObservation();
        if(o&&(!o->available||o->block_regions->model_signature!=c::kBlockSignature))++failures;}});
    for(auto& thread:readers)thread.join();check(!failures,"concurrent cached reads corrupted output");
}
void workerPublisher(){
    const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);const auto law=t::standardizedLaw(reference);
    check(bool(law),"frozen law missing");auto shape=std::make_shared<const t::Density>(*law);const auto regions=t::block::prepared(*shape);
    std::atomic<uint64_t> now{1000000};server_shadow::WorkerSettings settings;
    settings.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    auto session=t::block::makeSession(1,2026102207ULL);
    auto processor=std::make_unique<Blockable>(session.model,settings.clock);auto* block=processor.get();
    auto worker=std::make_shared<a::Worker>(std::move(processor),settings);
    auto source=std::make_shared<t::BlockTelemetrySource>(worker,shape,regions,t::block::context(),
        telemetry::BoundedPracticalSourceSettings{true,telemetry::PracticalSourceProvenance::DeclaredSyntheticContract,1000000,settings.clock});
    uint64_t sequence=0;
    for(const auto& d:session.deliveries){if(d.host>2000000)break;now=d.host;
        check(worker->submit(d.input,d.host)==server_shadow::Submission::Accepted,"actual worker input refused");++sequence;
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);bool ready=false;
        while(std::chrono::steady_clock::now()<until){const auto v=worker->trySnapshot();if(v.computed&&v.result_sequence==sequence){ready=true;break;}std::this_thread::yield();}
        check(ready,"actual worker completion missing");
        source->trySnapshotObservation();
    }
    const auto out=source->trySnapshotObservation();check(out&&out->available&&out->block_regions,"qualified-model source unavailable");
    struct Socket {int fd{-1};~Socket(){if(fd>=0)::close(fd);}} socket;
    socket.fd=::socket(AF_INET,SOCK_DGRAM,0);check(socket.fd>=0,"socket failed");
    sockaddr_in addr{};addr.sin_family=AF_INET;addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    check(::bind(socket.fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))==0,"bind failed");socklen_t n=sizeof(addr);
    check(::getsockname(socket.fd,reinterpret_cast<sockaddr*>(&addr),&n)==0,"endpoint failed");
    timeval timeout{1,0};::setsockopt(socket.fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof(timeout));
    telemetry::TelemetryPublisherConfig cfg;cfg.enabled=true;cfg.udp_port=ntohs(addr.sin_port);cfg.practical_local_observer=source;
    auto publisher=telemetry::makeUdpTelemetryPublisher(cfg,nullptr);telemetry::ControlStepTelemetry control;
    const auto before=telemetry_json::serializeControlStepPacket(control);
    const auto receive=[&]{publisher->publishControlStep(control);std::array<char,65536> buffer{};const auto count=::recv(socket.fd,buffer.data(),buffer.size(),0);
        check(count>0,"publisher packet missing");return std::string(buffer.data(),size_t(count));};
    v::PracticalLocalObservationView parsed;check(v::ParsePracticalLocalObservation(receive(),parsed)&&parsed.available&&parsed.block_regions,"actual publisher/parser dropped calibrated regions");
    check(parsed.block_regions->thresholds==regions.thresholds()&&parsed.block_regions->model_signature==shape->signature(),"prepared identity truncated on wire");
    check(telemetry_json::serializeControlStepPacket(control)==before&&before.find("practical_local_observation")==std::string::npos,"observer changed default/active packet");
    block->hold=true;a::Input pending;
    check(worker->submit(pending,now.load())==server_shadow::Submission::Accepted,"blocker admission failed");
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(!block->entered.load()&&std::chrono::steady_clock::now()<until)std::this_thread::yield();
    check(block->entered.load(),"deterministic queue blocker did not start");
    unsigned retained=0,lost=0;
    for(unsigned i=0;i<18;++i){const auto result=worker->submit(pending,now.load());
        retained+=result==server_shadow::Submission::RetainedUnderPressure;lost+=result==server_shadow::Submission::InputLost;}
    check(retained==1&&lost==1,"actual pressure/loss path not exercised");
    const auto fenced=source->trySnapshotObservation();check(fenced&&!fenced->available,"new source cache hid worker input loss");
    v::ParsePracticalLocalObservation(receive(),parsed);check(!parsed.available,"publisher hid worker input loss");
    block->hold=false;
    now.fetch_add(150001);v::ParsePracticalLocalObservation(receive(),parsed);check(!parsed.available,"cached publisher renewed old evidence");
    source->stop();worker->join();check(!source->trySnapshotObservation(),"shutdown retained available source");
    check(worker->statistics().terminal==server_shadow::WorkerReason::InputLost,"source publication cleared sticky worker fault");
}
}
int main(){try{boundary();workerPublisher();std::cout<<"practical_block_source checks="<<checks<<" native_qualified=false control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<" after "<<checks<<" checks\n";return 1;}}

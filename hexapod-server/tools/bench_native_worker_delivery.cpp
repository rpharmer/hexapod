#include "support/native_qualification_adapter.hpp"
#include "observation/native_estimator_session.hpp"
#include <charconv>
#include <iostream>
#include <thread>

namespace f=native_qualification;namespace n=practical_native;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class Predicate>void until(Predicate ready){const auto limit=std::chrono::steady_clock::now()+std::chrono::seconds(3);while(!ready()){if(std::chrono::steady_clock::now()>limit)throw std::runtime_error("worker screen timeout");std::this_thread::yield();}}
struct GateClock {
    std::thread::id producer=std::this_thread::get_id();std::atomic<uint64_t> time{1010000};std::atomic<bool> block{},entered{};
    server_shadow::WorkerClock clock(){return {this,[](void* context)noexcept{auto& c=*static_cast<GateClock*>(context);
        if(std::this_thread::get_id()!=c.producer&&c.block.load()){c.entered=true;while(c.block.load())std::this_thread::yield();}return c.time.load();}};}
};
struct Release {GateClock& clock;~Release(){clock.block=false;}};
void prime(n::NativeEstimatorSession& session,const n::NativeEstimatorModel& model,GateClock& clock){const f::Scenario scenario(101);
    for(unsigned role=0;role<4;++role){const auto event=f::event(scenario,2,role,true);require(session.submit({f::measurement(scenario,event,model),model.descriptor.source_epoch},clock.time)==server_shadow::Submission::Accepted,"prime rejected");}
    if(model.schedule==n::NativeEvaluationSchedule::AnalysisTickAndFlow)require(session.submit({{},model.descriptor.source_epoch,n::async::Kind::Tick},clock.time)==server_shadow::Submission::Accepted,"prime analysis tick rejected");
    until([&]{return session.snapshot().observations.flow.available;});
    // Flow can publish before the explicitly queued analysis tick. Drain
    // priming before testing whether a later admission refreshes its result.
    until([&]{const auto s=session.statistics();return !s.in_flight&&!s.queued&&!s.pending_retry;});}
void selfTest(){
    for(bool batched:{false,true})for(unsigned mode=0;mode<3;++mode){auto model=f::candidate(false);if(batched)model.schedule=n::NativeEvaluationSchedule::AnalysisTickAndFlow;GateClock clock;server_shadow::WorkerSettings settings;settings.clock=clock.clock();
        n::NativeEstimatorSession session(model,settings);Release release{clock};prime(session,model,clock);
        clock.time=1020000;clock.block=true;
        require(session.submit({{},model.descriptor.source_epoch,n::async::Kind::Tick},clock.time)==server_shadow::Submission::Accepted,"gated tick rejected");until([&]{return clock.entered.load();});
        if(mode==0){clock.time=1071001;clock.block=false;until([&]{return session.deliveryStatistics().deadline_misses>0;});
            until([&]{return !session.statistics().in_flight;});const auto view=session.snapshot();
            require(view.reason==server_shadow::WorkerReason::Stale&&!view.observations.vertical.available&&!view.observations.flow.available,"queued deadline miss was published as fresh");
            const auto d=session.deliveryStatistics();require(d.max_queue_us>=51001&&d.max_queue_compute_us>=51001&&d.queue_compute_histogram[50]>0,"queue delay disappeared from statistics");
        }else if(mode==1){bool lost=false;for(unsigned k=0;k<20&&!lost;++k)lost=session.submit({{},model.descriptor.source_epoch,n::async::Kind::Tick},clock.time)==server_shadow::Submission::InputLost;
            const auto view=session.snapshot();require(lost&&view.reason==server_shadow::WorkerReason::InputLost&&!view.observations.height.available,"queue loss did not fence cache");
            require(session.statistics().peak_queued<=16,"native queue exceeded fixed budget");
        }else{session.submit({{},model.descriptor.source_epoch+1,n::async::Kind::Tick},clock.time);
            require(session.snapshot().reason==server_shadow::WorkerReason::SourceFault,"epoch fault waited behind worker queue");}
        clock.block=false;session.join();
    }
    {auto model=f::candidate(false);model.schedule=n::NativeEvaluationSchedule::AnalysisTickAndFlow;GateClock clock;server_shadow::WorkerSettings settings;settings.clock=clock.clock();
        n::NativeEstimatorSession session(model,settings);prime(session,model,clock);const auto original=session.snapshot();
        const auto before=session.deliveryStatistics().completed;clock.time=1040000;const f::Scenario scenario(101);const auto event=f::event(scenario,5,1,true);
        require(session.submit({f::measurement(scenario,event,model),model.descriptor.source_epoch},clock.time)==server_shadow::Submission::Accepted,"admission-only evidence rejected");
        until([&]{return session.deliveryStatistics().completed>before;});until([&]{return !session.statistics().in_flight;});
        const auto after=session.snapshot();require(after.result_revision==original.result_revision&&after.completion_us==original.completion_us,"admission-only packet refreshed evaluation");
        clock.time=1060001;require(session.snapshot().reason==server_shadow::WorkerReason::Stale,"input admission renewed stale analysis");session.join();}
    std::cout<<"native_worker_self_test cases=7 queue_age_preserved=true admission_cannot_refresh_analysis=true authority=false\n";
}
uint64_t steadyUs(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
bool contains(n::NativeEnclosure a,double x){return a.lower<=x&&x<=a.upper;}
int paced(uint64_t seed,unsigned regime,unsigned cycles){const f::Scenario scenario(seed,regime%2,regime>=2,true);const auto model=f::candidate(scenario.wide,true);
    const auto schedule=f::events(scenario,cycles);uint64_t origin=steadyUs();server_shadow::WorkerSettings settings;
    settings.clock={&origin,[](void* p)noexcept{return steadyUs()-*static_cast<uint64_t*>(p)+990000;}};
    n::NativeEstimatorSession session(model,settings);std::vector<uint64_t> flow_ends(cycles+1);uint64_t height_ready=0,vertical_ready=0,flow_ready=0,outside=0;
    for(const auto& event:schedule){n::async::Input input;input.epoch=model.descriptor.source_epoch;input.kind=event.query?n::async::Kind::Tick:n::async::Kind::Evidence;
        if(!event.query)input.sample=f::measurement(scenario,event,model);
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(origin+event.arrival-990000)));
        const auto host=settings.clock.now();const auto accepted=session.submit(input,host);
        require(accepted==server_shadow::Submission::Accepted||accepted==server_shadow::Submission::RetainedUnderPressure,"paced worker lost input");
        if(!event.query&&event.role==3)flow_ends.at(event.sequence)=event.actual_end;
        if(!event.query)continue;
        const auto view=session.snapshot();const auto& o=view.observations;
        if(o.height.available){++height_ready;const auto h=f::heightExtrema(scenario,o.height.earliest_us,o.height.latest_us);outside+=!(o.height.height_m.lower<=h[0]&&h[1]<=o.height.height_m.upper);}
        if(o.vertical.available){++vertical_ready;const auto truth=scenario.truth(double(o.vertical.time_us-model.vertical.initial.time_us)/1e6);outside+=!(contains(o.vertical.state[0],truth.height)&&contains(o.vertical.state[1],truth.velocity[2]));}
        if(event.sequence%2==0&&o.flow.available){++flow_ready;const auto end=flow_ends.at(o.flow_sequence);require(end!=0,"worker used unsubmitted flow");const double t=double(end-model.vertical.initial.time_us)/1e6;
            const auto truth=scenario.meanVelocity(t-.02,t);outside+=!(contains(o.flow.enclosure[1],truth[0])&&contains(o.flow.enclosure[2],truth[1]));}
    }
    until([&]{const auto s=session.statistics();return !s.in_flight&&!s.queued&&!s.pending_retry;});session.join();
    const auto d=session.deliveryStatistics();const auto stats=session.statistics();uint64_t cumulative=0,p99=0;
    for(unsigned k=0;k<51;++k){cumulative+=d.queue_compute_histogram[k];if(cumulative*100>=d.completed*99){p99=k==50?UINT64_MAX:uint64_t(k+1)*1000;break;}}
    const bool pass=height_ready*100>=cycles*95&&vertical_ready*100>=cycles*95&&flow_ready*100>=uint64_t(cycles/2)*95&&outside==0&&d.deadline_misses==0&&p99<=50000&&stats.lost==0&&stats.exceptions==0;
    std::cout<<"{\"scope\":\"native_paced_worker_development\",\"seed\":"<<seed<<",\"regime\":"<<regime<<",\"cycles\":"<<cycles<<",\"height_ready\":"<<height_ready<<",\"vertical_ready\":"<<vertical_ready<<",\"flow_ready\":"<<flow_ready<<",\"truth_outside\":"<<outside<<",\"processed\":"<<d.completed<<",\"deadline_misses\":"<<d.deadline_misses<<",\"max_queue_us\":"<<d.max_queue_us<<",\"max_compute_us\":"<<d.max_compute_us<<",\"queue_compute_p99_upper_us\":"<<p99<<",\"peak_queue\":"<<stats.peak_queued<<",\"pass\":"<<(pass?"true":"false")<<",\"qualification_trials\":0,\"control_authority\":false}\n";return pass?0:1;
}
uint64_t number(const char* s){uint64_t x{};const std::string_view v=s;auto [end,error]=std::from_chars(v.data(),v.data()+v.size(),x);require(error==std::errc{}&&end==v.data()+v.size(),"invalid argument");return x;}
}
int main(int argc,char** argv){try{if(argc==2&&std::string_view(argv[1])=="--self-test"){selfTest();return 0;}
    if(argc==5&&std::string_view(argv[1])=="--paced"){const auto seed=number(argv[2]),regime=number(argv[3]),cycles=number(argv[4]);require(seed&&regime<4&&cycles>=2&&cycles<=600,"bounded paced arguments required");return paced(seed,unsigned(regime),unsigned(cycles));}
    throw std::invalid_argument("use --self-test or --paced SEED REGIME CYCLES (software only)");
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

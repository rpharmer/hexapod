#include "support/native_vertical_fixture.hpp"
#include "observation/native_estimator_pipeline.hpp"
#include "observation/native_estimator_session.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <thread>

namespace n=practical_native;using namespace native_test;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double value){return x.lower<=value&&x.upper>=value;}
n::NativeEstimatorModel model(){return {descriptor(),bounds(),geometry(),inertial(),verticalSettings()};}
double heightAt(double t){return .174+.005*std::sin(2*t);}
void integrated(uint64_t cycles=300){auto m=model();n::NativeEstimatorPipeline estimator(m);
    std::array<double,3> max_width{};std::vector<uint64_t> costs;size_t ready_height{},ready_vertical{},ready_flow{},queries_flow{};
    n::NativeEstimatorView out;
    for(uint64_t cycle=1;cycle<=cycles;++cycle){const uint64_t now=990000+cycle*10000;const double time=double(now-970000)/1000000.;
        const auto start=std::chrono::steady_clock::now();
        for(size_t role=0;role<4;++role){if(role==0&&cycle!=1&&cycle%10!=0)continue;if(role==3&&cycle%2!=0)continue;
            auto data=sample(role,cycle,now);
            if(role==0)data.values[0]=heightAt(time-.001);
            if(role==1)data.values[2]+=-.02*std::sin(2*(time-.001));
            if(role==3){double inverse_height=0;for(size_t k=0;k<100;++k)inverse_height+=1/heightAt(time-.021+(double(k)+.5)*.02/100)/100;
                data.values[0]=.06*.02*inverse_height/.001;data.values[1]=.03*.02*inverse_height/.001;}
            out=estimator.process({data,m.descriptor.source_epoch},now,now);
        }
        costs.push_back(uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count()));
        if(out.height.available)++ready_height;
        if(out.vertical.available){++ready_vertical;
            check(contains(out.vertical.state[0],heightAt(time))&&contains(out.vertical.state[1],.01*std::cos(2*time)),"native vertical truth escaped integrated pipeline");
            check(out.vertical.replay_boundaries<=64&&out.vertical.retained_accelerations<=32&&out.vertical.retained_heights<=32,"native replay resource budget exceeded");}
        if(cycle%2==0){++queries_flow;if(out.flow.available){++ready_flow;
            check(contains(out.flow.enclosure[1],.06)&&contains(out.flow.enclosure[2],-.03),"vertical-history corrected flow lost true velocity");
            for(size_t k=0;k<3;++k)max_width[k]=std::max(max_width[k],out.flow.enclosure[k].upper-out.flow.enclosure[k].lower);}}
    }
    std::sort(costs.begin(),costs.end());
    std::cout<<"{\"scope\":\"native_pipeline_development_not_qualification\",\"cycles\":"<<cycles<<",\"nominal_event_time_s\":"<<cycles/100<<",\"height_ready\":"<<ready_height
        <<",\"vertical_ready\":"<<ready_vertical<<",\"flow_queries\":"<<queries_flow<<",\"flow_ready\":"<<ready_flow
        <<",\"maximum_full_width\":["<<max_width[0]<<','<<max_width[1]<<','<<max_width[2]<<"],\"cycle_p99_ns\":"<<costs[costs.size()*99/100-1]
        <<",\"cycle_max_ns\":"<<costs.back()<<",\"native_qualified\":false,\"control_authority\":false}\n";
    check(ready_height==cycles&&ready_vertical==cycles&&ready_flow==queries_flow,"nominal integrated path unavailable");
    // Withhold flow but continue the independent vertical inputs and range.
    for(uint64_t cycle=cycles+1;cycle<=cycles+10;++cycle){const uint64_t now=990000+cycle*10000;const double time=double(now-970000)/1000000.;
        for(size_t role=0;role<3;++role){auto data=sample(role,cycle,now);if(role==0)data.values[0]=heightAt(time-.001);if(role==1)data.values[2]+=-.02*std::sin(2*(time-.001));
            out=estimator.process({data,m.descriptor.source_epoch},now,now);}}
    check(out.height.available&&out.vertical.available&&!out.flow.available,"flow loss invalidated independent height or left stale flow usable");
    const uint64_t fault_time=990000+(cycles+11)*10000;
    out=estimator.process({{},m.descriptor.source_epoch,n::async::Kind::SourceFault},fault_time,fault_time);
    check(!out.height.available&&!out.vertical.available&&!out.flow.available,"source fault left outputs available");
}
void missingFlowModel(){auto m=model();m.descriptor.evidence[size_t(n::Premise::FlowUnitsScale)].state=n::State::Unknown;
    m.vertical.descriptor=m.descriptor;n::NativeEstimatorPipeline estimator(m);n::NativeEstimatorView out;
    for(size_t role=0;role<3;++role)out=estimator.process({sample(role),m.descriptor.source_epoch},1000000,1000000);
    check(out.height.available&&out.vertical.available&&!out.flow.available,"unknown flow calibration prevented independent height");
    check(!out.native_qualified&&!out.control_authority,"integrated provider granted authority");
    m=model();m.descriptor.evidence[size_t(n::Premise::GyroAccelErrorModel)].state=n::State::Unknown;m.vertical.descriptor=m.descriptor;
    n::NativeEstimatorPipeline height_only(m);
    for(size_t role:{size_t(0),size_t(2)})out=height_only.process({sample(role),m.descriptor.source_epoch},1000000,1000000);
    check(out.height.available&&!out.vertical.available&&!out.flow.available,"unknown acceleration model suppressed independent height");
}
void chronologicalDelivery(){auto m=model();n::NativeEstimatorPipeline forward(m),reverse(m);
    for(uint64_t cycle=1;cycle<=100;++cycle){const uint64_t now=990000+cycle*10000;const double t=double(now-970000)/1000000.;
        std::array<n::HistorySample,4> inputs{};
        for(size_t r=0;r<4;++r){inputs[r]=sample(r,cycle,now);
            if(r==0)inputs[r].values[0]=heightAt(t-.001);
            if(r==1)inputs[r].values[2]-=.02*std::sin(2*(t-.001));}
        n::NativeEstimatorView a,b;
        for(size_t r=0;r<4;++r)a=forward.process({inputs[r],m.descriptor.source_epoch},now,now);
        for(size_t r=4;r>0;--r)b=reverse.process({inputs[r-1],m.descriptor.source_epoch},now,now);
        check(a.vertical.available&&b.vertical.available,"permuted stream lost vertical availability");
        for(size_t k=0;k<2;++k)check(std::abs(a.vertical.state[k].lower-b.vertical.state[k].lower)<1e-10&&
            std::abs(a.vertical.state[k].upper-b.vertical.state[k].upper)<1e-10,"same retained native data had arrival-dependent vertical state");
    }
}
void worker(){const auto m=model();std::atomic<uint64_t> now{1000000};server_shadow::WorkerSettings settings;
    settings.clock={&now,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    n::NativeEstimatorSession session(m,settings);
    const auto until=[&](auto predicate){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
        while(!predicate()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("native estimator worker wait timeout");std::this_thread::yield();}};
    for(size_t r=0;r<4;++r)check(session.submit({sample(r,1,1000000),m.descriptor.source_epoch},1000000)==server_shadow::Submission::Accepted,"new native worker submission failed");
    until([&]{return session.snapshot().observations.flow.available;});
    now=1030001;auto snapshot=session.snapshot();
    check(snapshot.observations.height.available&&snapshot.observations.vertical.available&&!snapshot.observations.flow.available,"flow exposure did not expire independently");
    now=1060000;check(session.snapshot().reason==server_shadow::WorkerReason::Stale,"evaluation cache deadline silently extended");
    check(session.submit({{},m.descriptor.source_epoch,n::async::Kind::Tick},1060000)==server_shadow::Submission::Accepted,"native tick rejected");
    until([&]{return session.snapshot().result_revision==5;});snapshot=session.snapshot();
    check(snapshot.observations.height.available&&!snapshot.observations.vertical.available&&!snapshot.observations.flow.available,"historical height was relabelled as a fresh state or lost to flow expiry");
    session.submit({{},m.descriptor.source_epoch,n::async::Kind::SourceFault},1060000);
    snapshot=session.snapshot();check(snapshot.reason==server_shadow::WorkerReason::SourceFault&&!snapshot.observations.height.available,"source fault waited behind worker");session.join();
}
}
int main(int argc,char** argv){try{
    if(argc==2&&std::string_view(argv[1])=="--long-replay")integrated(60000);
    else if(argc==1){integrated();missingFlowModel();chronologicalDelivery();worker();}
    else throw std::invalid_argument("only --long-replay is supported");
    std::cout<<"native_pipeline checks="<<checks<<" vertical_motion_fixture_removed=true control_authority=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

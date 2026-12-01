#include "support/practical_probabilistic_filter.hpp"
#include "support/practical_probabilistic_publication.hpp"
#include <iostream>
#include <stdexcept>

namespace p=practical_probabilistic;
static size_t checks=0;
static void check(bool yes,const char* message){++checks;if(!yes)throw std::runtime_error(message);}
static p::Event imu(uint64_t seq,uint64_t at,uint64_t delivery){p::Event e;e.kind=p::Kind::Imu;e.sequence=seq;e.start=e.end=at;e.delivered=delivery;e.values[8]=9.80665;return e;}
int main(){
    try{
        constexpr uint64_t start=1000000;
        const auto boundary=p::publication(start,start+1,start,start,start-50000,true,true,true);
        check(boundary.height&&boundary.tilt&&!boundary.velocity,"flow ages out during computation");
        const auto range_boundary=p::publication(start,start+1,start,start-150000,start,true,true,true);
        check(!range_boundary.height&&!range_boundary.velocity&&range_boundary.tilt,"range ages out during computation");
        const auto imu_boundary=p::publication(start,start+1,start-50000,start,start,true,true,true);
        check(!imu_boundary.height&&!imu_boundary.velocity&&!imu_boundary.tilt,"IMU ages out during computation");
        const auto timely=p::publication(start,start+10,start,start,start-20000,true,true,true);
        check(timely.height&&timely.velocity&&timely.tilt&&timely.fast==start-20000,"fast evidence includes flow");
        for(const auto completion:{start-1,start+50001}){
            const auto late=p::publication(start,completion,start,start,start,true,true,true);
            check(!late.height&&!late.velocity&&!late.tilt,"deadline/reversed completion fails closed");
        }
        check(!p::publication(start,start,start+1,start,start,true,true,true).height,"future acquisition rejected");
        p::Model exact;exact.accel_process_density=0;exact.persistent_sd.fill(0);
        p::Filter f(start,exact);check(f.submit(imu(1,start,start)),"initial IMU");
        p::Event range;range.kind=p::Kind::Range;range.sequence=1;range.start=range.end=range.delivered=start;range.values[0]=.155;
        check(f.submit(range),"range");const auto posterior=f.snapshot(start);
        const double expected=.15-.01*.0025/(.0025+exact.range_bias_sd*exact.range_bias_sd+exact.range_sd*exact.range_sd);
        check(std::abs(posterior.x[0]-expected)<1e-10,"scalar Gaussian range oracle");
        p::Model shared=exact;shared.white[8][8]=.01;
        p::Filter force(start,shared);check(force.submit(imu(1,start,start)),"shared force input");
        const auto before=force.snapshot(start);auto once=before,split=before;
        p::predict(once,start+5000,shared);p::predict(split,start+2000,shared);p::predict(split,start+5000,shared);
        check(std::abs(once.p[1][1]-(.0225+.005*.005*.01))<1e-10,"held force error integrated with dt squared");
        check(std::abs(once.p[1][1]-split.p[1][1])<1e-10,"split propagation reuses original latent");
        check(force.submit(imu(2,start+5000,start+5000)),"new independent IMU");
        const auto twice=force.snapshot(start+10000);
        check(std::abs(twice.p[1][1]-(.0225+2*.005*.005*.01))<1e-10,"fresh packet not same persistent white draw");
        auto density=exact;density.accel_process_density=.03;
        p::Filter continuous(start,density);check(continuous.submit(imu(1,start,start)),"continuous process input");
        auto whole=continuous.snapshot(start),parts=whole;
        p::predict(whole,start+5000,density);p::predict(parts,start+2000,density);p::predict(parts,start+5000,density);
        check(std::abs(whole.p[1][1]-(.0225+.03*.03*.005))<1e-10,"process density dimensions");
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)check(std::abs(whole.p[i][j]-parts.p[i][j])<1e-10,"continuous process subdivision");
        for(size_t i=0;i<p::N;++i)for(size_t j=0;j<p::N;++j)check(std::abs(whole.p[i][j]-parts.p[i][j])<1e-9,"process/flow cross-covariance subdivision");
        p::Event flow;flow.kind=p::Kind::Flow;flow.sequence=1;flow.start=start;flow.end=start+20000;flow.delivered=start+20000;
        std::vector<p::Event> events{imu(1,start,start+20000),range,imu(2,start+5000,start+20000),imu(3,start+10000,start+20000),imu(4,start+15000,start+20000),imu(5,start+20000,start+20000),flow};
        for(auto& e:events)e.delivered=start+20000;
        p::Filter ordered(start,shared),reversed(start,shared);
        for(const auto& e:events){if(!ordered.submit(e))throw std::runtime_error("ordered event: "+ordered.lastError());check(true,"ordered event");}
        for(auto e=events.rbegin();e!=events.rend();++e)check(reversed.submit(*e),"reversed event pending context");
        const auto a=ordered.snapshot(start+20000),b=reversed.snapshot(start+20000);
        for(size_t i=0;i<p::N;++i){check(std::abs(a.x[i]-b.x[i])<1e-10,"arrival-order mean");for(size_t j=0;j<p::N;++j)check(std::abs(a.p[i][j]-b.p[i][j])<1e-10,"arrival-order covariance");}
        check(ordered.submit(events.back()),"exact duplicate");
        const auto duplicate=ordered.snapshot(start+20000);check(duplicate.x==a.x&&duplicate.p==a.p,"duplicate added no information");
        auto mutated=events.back();mutated.values[0]=.01;check(!ordered.submit(mutated),"mutated ID rejected");
        check(!ordered.healthy(),"integrity failure visible");const auto held=ordered.snapshot(start+20000);check(held.x==a.x&&held.p==a.p,"rejected state rolled back");
        for(uint64_t offset=25000;offset<=320000;offset+=5000){
            check(ordered.submit(imu(offset/5000+1,start+offset,start+offset)),"recovery IMU");
            if(offset%100000==0){auto next=range;next.sequence=offset/100000+1;next.start=next.end=next.delivered=start+offset;check(ordered.submit(next),"distinct recovery range");}
            if(offset%20000==0){auto next=flow;next.sequence=offset/20000;next.start=start+offset-20000;next.end=next.delivered=start+offset;check(ordered.submit(next),"distinct recovery flow");}
            if(offset<270000)check(!ordered.tiltHealthy(start+offset),"250ms recovery cannot shortcut");
            if(offset==270000){check(ordered.tiltHealthy(start+offset),"tilt recovers without waiting on range");check(!ordered.heightHealthy(start+offset),"height still needs third new range");}
            if(offset==300000)check(ordered.heightHealthy(start+offset)&&ordered.velocityHealthy(start+offset),"range/flow recovery completed");
        }
        p::Filter gap(start,shared);check(gap.submit(imu(1,start,start)),"flow-gap initial IMU");check(gap.submit(range),"flow-gap initial range");
        for(uint64_t offset=5000;offset<=60000;offset+=5000){
            check(gap.submit(imu(offset/5000+1,start+offset,start+offset)),"flow-gap IMU");
            if(offset%20000==0&&offset!=20000){auto next=flow;next.sequence=offset/20000;next.start=start+offset-20000;next.end=next.delivered=start+offset;check(gap.submit(next),"resume true next exposure after dropped flow");}
            if(offset==35000)check(gap.snapshot(start+offset).flow==0,"missing exposure did not invent flow evidence");
        }
        check(gap.snapshot(start+60000).flow==start+60000,"flow-gap recovery uses genuine acquisition");
        p::Filter bounded(start,shared);
        for(uint64_t k=0;k<250;++k){check(bounded.submit(imu(k+1,start+k*5000,start+k*5000)),"long IMU stream");check(bounded.retained()<=41,"bounded lag memory");check(bounded.applications()<=256,"bounded replay work");}
        std::cout<<"test-local reduced filter: "<<checks<<" checks; no qualification/authority\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

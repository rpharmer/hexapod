#include "native_completed_base_cache.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

using native_completed_state::BaseCache;
static void need(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
static RobotState sample(uint64_t sequence,uint64_t time){
    RobotState r;r.valid=r.bus_ok=r.has_body_twist_state=true;
    r.sample_id=sequence;r.timestamp_us.value=time;r.estimation_evidence.simulated=true;
    r.body_twist_state.body_trans_m={double(sequence),.2,.14};
    for(auto& q:r.joint_state_quality){q.position_valid=q.velocity_valid=true;q.source=JointStateSource::Simulated;}
    return r;
}
int main(){try{
    native_completed_state::SourceIdentity source{1,7,3,{1}};BaseCache cache;
    need(!cache.supportsSimulationControl()&&!cache.find(source,100000,100000),"cache grants authority or starts active");
    need(cache.begin(source),"explicit source begin failed");
    auto a=sample(1,100000);
    need(cache.store(source,a)==BaseCache::Store::Stored,"sample rejected");
    need(cache.store(source,a)==BaseCache::Store::Duplicate&&cache.size()==1,"duplicate renewed cache");
    const auto exact=cache.find(source,100000,105000);
    need(exact&&exact->sample_id==1&&exact->timestamp_us.value==100000&&exact->body_twist_state.body_trans_m.x==1,
         "completed lookup changed original identity/time/state");
    need(!cache.find(source,100001,105000)&&!cache.find(source,100000,105001)&&!cache.find(source,105001,105000),
         "missing, stale or future query substituted a sample");
    auto copy=*exact;copy.body_twist_state.body_trans_m.z=.2;
    need(copy.body_twist_state.body_trans_m.z==.2&&
         cache.find(source,100000,105000)->body_twist_state.body_trans_m.z==.14,"lookup exposed mutable cache storage");
    for(uint64_t k=2;k<=7;++k)need(cache.store(source,sample(k,95000+5000*k))==BaseCache::Store::Stored,"ring insert failed");
    need(cache.size()==4&&!cache.find(source,100000,100000)&&cache.find(source,130000,130000),"bounded ring or exact lookup failed");
    auto changed=sample(7,130000);changed.leg_states[0].joint_state[0].pos_rad.value=.1;
    need(cache.store(source,changed)==BaseCache::Store::Rejected&&!cache.find(source,130000,130000),"mutated identity not fenced");
    need(!cache.begin(source),"old epoch reused after cache fault");
    for(int variant=0;variant<8;++variant){
        ++source.epoch;need(cache.begin(source),"new epoch failed");
        auto bad=sample(1,100000);auto identity=source;
        if(variant==0)bad.estimation_evidence.simulated=false;
        if(variant==1)bad.joint_state_quality[2].source=JointStateSource::CommandEcho;
        if(variant==2)bad.probabilistic_control.applied=true;
        if(variant==3)bad.body_twist_state.body_trans_mps.y=std::numeric_limits<double>::quiet_NaN();
        if(variant==4)bad.bus_ok=false;
        if(variant==5)identity.generation++;
        if(variant==6)identity.boot[0]++;
        if(variant==7)identity.clock_domain++;
        need(cache.store(identity,bad)==BaseCache::Store::Rejected&&cache.size()==0,
             "physical/echo/aided/nonfinite/source mismatch entered completed cache");
    }
    ++source.epoch;need(cache.begin(source),"restart failed");
    need(cache.store(source,a)==BaseCache::Store::Stored,"restart seed");
    need(cache.store(source,sample(2,99999))==BaseCache::Store::Rejected,"clock reversal retained old cache");
    ++source.epoch;need(cache.begin(source),"gap epoch failed");
    need(cache.store(source,a)==BaseCache::Store::Stored&&
         cache.store(source,sample(3,110000))==BaseCache::Store::Stored,"gap capture failed");
    need(!cache.find(source,105000,110000),"cache interpolated over a missing sample");
    std::cout<<"completed native base-cache guards passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

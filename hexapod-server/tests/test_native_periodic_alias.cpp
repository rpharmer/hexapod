#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_integrated_pipeline.hpp"
#include <iostream>
namespace n=practical_native;
namespace e=n::experimental;
namespace f=native_gait_forward;
void check(bool value,const char* why){if(!value)throw std::runtime_error(why);}
f::State state(uint64_t us,int sign){
    const double amplitude=9.5*sign*((us/20000)%2?-1:1);
    uint64_t left=us%20000;double p=0,v=-amplitude*.02/3,a=0;
    while(left){const auto duration=std::min(left,uint64_t(5000));const double u=double(duration)/5000;
        p+=v*u*.005+amplitude*.005*.005*(2*u*u*u/3-u*u*u*u/3);
        v+=amplitude*.005*(2*u*u-4*u*u*u/3);a=amplitude*4*u*(1-u);left-=duration;}
    f::State out;out.position={p,0,.174};out.velocity={v,0,0};out.acceleration={a,0,0};out.quaternion={1,0,0,0};return out;
}
int main(){try{
    auto model=native_qualification::candidate(false,true);
    // Conditional class within both 1205 pilot motion envelopes. This is NOT
    // a reconstruction of either retained gait trace, or physical admission.
    model.geometry.planar_acceleration_bound_mps2=9.6;
    model.temporal.force_rate_mps3=31234;model.temporal.attitude_rate_radps=1.3;
    model.temporal.gyro_rate_radps2=model.inertial.angular_acceleration_bound_radps2=356;
    e::NativeIntegratedPipeline observer(model,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,
        {1000,false,false,false,true,false,true,true});
    f::Geometry geometry;e::IntegratedEstimatorView out;unsigned flows=0;
    for(uint64_t cycle=0;cycle<=80;++cycle){const uint64_t elapsed=cycle*5000,at=1000000+elapsed,now=at+2000;
        const auto plus=state(elapsed,1),minus=state(elapsed,-1);
        check(f::force(plus,geometry)==f::force(minus,geometry),"raw IMU distinguishes alias");
        check(f::range(plus,geometry)==f::range(minus,geometry),"range distinguishes horizontal alias");
        for(size_t role=0;role<4;++role){if((role==0&&cycle%20)||(role==3&&(cycle<4||cycle%4)))continue;
            n::HistorySample sample;auto& stamp=sample.timing;stamp.clock_domain=model.descriptor.clock_domain;
            stamp.stream=model.descriptor.streams[role];stamp.sequence=cycle+1;stamp.earliest_end_us=stamp.latest_end_us=at;
            stamp.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            stamp.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,
                hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
            if(role==0)sample.values[0]=f::range(plus,geometry);
            if(role==1){const auto force=f::force(plus,geometry);for(size_t j=0;j<3;++j)sample.values[j]=force[j];}
            if(role==2)sample.values[0]=1;
            if(role==3){stamp.integration_us=20000;sample.quality=100;++flows;
                // Independent floating quadrature is a consistency check;
                // the Python exact-rational proof establishes zero integral.
                double integral=0;for(uint64_t k=0;k<=200;++k){const double weight=k==0||k==200?1:(k%2?4:2);
                    integral+=weight*f::imageRate(state(elapsed-20000+k*100,1),geometry)[0]*.0001/3;}
                check(std::abs(integral)<1e-12,"independent optical-flow quadrature distinguishes alias");}
            observer.process({sample,model.descriptor.source_epoch},now,now);}
        out=observer.process({{},model.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        if(cycle>=4&&cycle%4==0){const auto a=state(elapsed+2000,1),b=state(elapsed+2000,-1);
            check(out.current_planar.available,"admissible periodic-alias observation unavailable");
            const auto box=out.current_planar.local_velocity_mps[0];
            check(box.lower<=std::min(a.velocity[0],b.velocity[0])&&box.upper>=std::max(a.velocity[0],b.velocity[0]),
                "observer excludes an indistinguishable periodic explanation");}
    }
    check(flows==20&&!out.control_authority&&!out.native_qualified,"alias test changed scope");
    const double gap=std::abs(state(402000,1).velocity[0]-state(402000,-1).velocity[0]);
    check(gap>.104&&gap<.105,"periodic-alias separation disagrees with exact rational result");
    std::cout<<"periodic_alias_gap_mps="<<gap<<" repeated_flow_exposures="<<flows<<" hardware_io=false control_admission=false\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

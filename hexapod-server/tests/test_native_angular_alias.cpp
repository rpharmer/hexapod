#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_integrated_pipeline.hpp"
#include <array>
#include <iostream>
#include <stdexcept>

namespace n=practical_native;
namespace e=n::experimental;
static void check(bool value,const char* message){if(!value)throw std::runtime_error(message);}

int main(){try{
    auto model=native_qualification::candidate(false,true);
    // Same error/geometry/prior contract. These explicit TURN motion bounds
    // are synthetic test inputs, not physical evidence or production defaults.
    model.geometry.planar_acceleration_bound_mps2=9.661997937244799;
    model.temporal.force_rate_mps3=61003.89807785808;
    model.temporal.attitude_rate_radps=1.2692926263346922;
    model.temporal.gyro_rate_radps2=model.inertial.angular_acceleration_bound_radps2=356.39830248552397;
    e::NativeIntegratedPipeline observer(model,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,
        {1000,false,false,false,true,false,true,true});
    e::IntegratedEstimatorView out;
    unsigned raw_count=0,attitude_count=0,flow_count=0,sonar_count=0;
    for(uint64_t cycle=0;cycle<=8;++cycle){
        const uint64_t at=1000000+cycle*5000,now=at+2000;
        for(unsigned role=0;role<4;++role){
            if((role==0&&cycle!=0)||(role==3&&(cycle!=4&&cycle!=8)))continue;
            n::HistorySample sample;
            auto& stamp=sample.timing;
            stamp.clock_domain=model.descriptor.clock_domain;stamp.stream=model.descriptor.streams[role];
            stamp.sequence=cycle+1;stamp.earliest_end_us=stamp.latest_end_us=at;
            stamp.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            stamp.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,
                hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,
                hexapod_bridge::timing::Role::Flow}[role];
            // Common packet recipe of audit_native_angular_alias.py. The
            // range is rounded well inside the original 1 mm error allowance.
            if(role==0){sample.values[0]=.194002;++sonar_count;}
            if(role==1){sample.values[2]=9.80665;++raw_count;}
            if(role==2){sample.values[0]=1;++attitude_count;}
            if(role==3){stamp.integration_us=20000;sample.quality=100;++flow_count;}
            observer.process({sample,model.descriptor.source_epoch},now,now);
        }
        out=observer.process({{},model.descriptor.source_epoch,n::async::Kind::Tick},now,now);
    }
    check(raw_count==9&&attitude_count==9&&sonar_count==1&&flow_count==2,"alias packet history changed");
    check(out.current_planar.available,"two-exposure angular alias unexpectedly unavailable");
    const auto box=out.current_planar.local_velocity_mps[0];
    // Outward guards around the independently certified continuous pair;
    // neither this guard nor the true velocities are passed to the observer.
    check(box.lower<=-.060541785&&box.upper>=.060538003,"observer excludes a legal angular-alias motion");
    check(box.upper-box.lower>.12,"ambiguous startup was spuriously narrowed below control width");
    check(!out.control_authority&&!out.native_qualified,"test-local observer granted authority");
    std::cout<<"angular_alias_packet_replay=true current_width_mps="<<box.upper-box.lower
             <<" native_qualified=false control_authority=false hardware_io=false\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

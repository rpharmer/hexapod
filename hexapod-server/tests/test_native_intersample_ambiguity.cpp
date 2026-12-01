#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_integrated_pipeline.hpp"
#include <iostream>

namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
constexpr double half=.01,peak=20,first=peak/3;
struct Motion {double p{},v{},a{},jerk{};};
// Two C2 position trajectories. In each 10 ms half, acceleration is
// amp*4*u*(1-u). The first amplitude is A, the second -3A. Both endpoint
// accelerations vanish; total displacement is zero, final velocity is not.
Motion pulse(double seconds,double sign,double h=half){
    Motion out;double t=seconds;
    for(const double amp:{first,-3*first}){if(t<=0)break;const double u=std::min(t/h,1.);
        out.p+=out.v*u*h+amp*h*h*(2*u*u*u/3-u*u*u*u/3);
        out.v+=amp*h*(2*u*u-4*u*u*u/3);
        out.a=amp*4*u*(1-u);out.jerk=amp*4*(1-2*u)/h;t-=h;
    }
    if(t>0){out.p+=out.v*t;out.a=out.jerk=0;}
    out.p*=sign;out.v*=sign;out.a*=sign;out.jerk*=sign;return out;
}
void cadenceFamily(){constexpr double common_force_rate=16000;
    for(const unsigned hz:{100U,200U}){const double h=1./hz;const unsigned delay_samples=hz/50-2;
        for(unsigned k=0;k<=hz/50;++k){const double t=k<delay_samples?0:double(k-delay_samples)*h;
            check(pulse(t,1,h).a==pulse(t,-1,h).a,"rate-scaled alias is visible at its own IMU sample times");}
        for(unsigned k=0;k<=2000;++k){const auto x=pulse(2*h*k/2000,1,h);
            check(std::abs(x.a)<=peak+1e-12&&std::abs(x.jerk)<=common_force_rate+1e-9,"rate alias exceeded common declared bounds");}
        const auto a=pulse(2*h+.002,1,h),b=pulse(2*h+.002,-1,h);
        check(std::abs(pulse(2*h,1,h).p)<1e-18,"rate-scaled pulse has nonzero integrated flow");
        check(std::abs((b.v-a.v)-8*peak*h/9)<1e-15,"rate alias separation formula");
        std::cout.precision(17);std::cout<<"{\"kind\":\"cadence_alias_family_same_motion_bounds_not_qualification\",\"imu_hz\":"<<hz
            <<",\"peak_acceleration_mps2\":"<<peak<<",\"common_force_rate_bound_mps3\":"<<common_force_rate
            <<",\"current_velocity_separation_mps\":"<<b.v-a.v<<",\"flow_exposure_s\":0.02,\"all_IMU_samples_identical\":true,\"flow_integrals_identical\":true,\"qualification_admitted\":false}\n";
    }
}
f::State state(double seconds,double sign,double h=half){const auto x=pulse(seconds,sign,h);f::State s;
    s.position={x.p,0,.174};s.velocity={x.v,0,0};s.acceleration={x.a,0,0};s.quaternion={1,0,0,0};return s;
}
void algebra(){f::Geometry g;const auto end=pulse(2*half,1);check(std::abs(end.p)<1e-18,"pulse displacement identity");
    check(std::abs(end.v+4*first*half/3)<1e-15,"pulse terminal velocity identity");
    double integrated=0;constexpr unsigned divisions=2000;
    for(unsigned k=0;k<=divisions;++k){const double t=2*half*double(k)/divisions;const auto x=pulse(t,1);
        check(std::abs(x.a)<=peak+1e-12&&std::abs(x.jerk)<=4*peak/half+1e-9,"pulse outside declared force/rate bounds");
        integrated+=(k==0||k==divisions?1:(k%2?4:2))*f::imageRate(state(t,1),g)[0];}
    integrated*=2*half/(3*divisions);check(std::abs(integrated)<1e-12,"independent pinhole quadrature disagrees with zero flow integral");
    for(const double t:{0.,half,2*half}){const auto a=state(t,1),b=state(t,-1);
        check(f::force(a,g)==f::force(b,g),"100 Hz raw accelerometer distinguishes proposed aliases");
        check(f::range(a,g)==f::range(b,g),"flat-plane sonar distinguishes horizontal aliases");}
    check(std::abs(pulse(half/2,1).a-pulse(half/2,-1).a)>10,"200 Hz midpoint sample failed to distinguish pair");
}
void candidate(bool imu_point=false,bool recenter=false,unsigned hz=100,bool shared=false,bool shared_height=false,bool coupled=false,bool impulse=false){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=peak;
    const double h=1./hz;const uint64_t period=1000000/hz,finish=42*hz/100;
    m.temporal.force_rate_mps3=4*peak/h;f::Geometry physical;
    e::NativeIntegratedPipeline observer(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,
        {imu_point||shared?1000U:5000U,false,imu_point,recenter,shared,shared_height,coupled,impulse});e::IntegratedEstimatorView out;
    for(uint64_t cycle=0;cycle<=finish;++cycle){const auto acquired=1000000+cycle*period,now=acquired+2000;
        const double t=(double(cycle)-double(finish-2))*h;const auto plus=state(t,1,h),minus=state(t,-1,h);
        for(size_t role=0;role<4;++role){if((role==0&&cycle%(hz/10))||(role==3&&(cycle<hz/50||cycle%(hz/50))))continue;
            n::HistorySample p;auto& stamp=p.timing;stamp.clock_domain=m.descriptor.clock_domain;stamp.stream=m.descriptor.streams[role];stamp.sequence=cycle+1;
            stamp.earliest_end_us=stamp.latest_end_us=acquired;stamp.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            stamp.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
            if(role==0){p.values[0]=f::range(plus,physical);check(p.values[0]==f::range(minus,physical),"range history not identical");}
            if(role==1){const auto force=f::force(plus,physical);check(force==f::force(minus,physical),"raw history not identical");for(size_t k=0;k<3;++k)p.values[k]=force[k];}
            if(role==2)p.values[0]=1;
            if(role==3){stamp.integration_us=20000;p.quality=100;
                // The two acceleration pulses occupy the final two IMU
                // periods; remaining exposure history is static at either rate.
                check(cycle<=finish-2||std::abs(plus.position[0])+std::abs(minus.position[0])<1e-18,"flow history not identical");}
            observer.process({p,m.descriptor.source_epoch},now,now);}
        out=observer.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
    }
    const auto a=pulse(2*h+.002,1,h),b=pulse(2*h+.002,-1,h);const double gap=std::abs(a.v-b.v);
    check(gap>.08,"counterexample did not produce the intended nonzero information lower bound");
    check(out.current_planar.available,"candidate unavailable on admissible ambiguity pair");const auto x=out.current_planar.local_velocity_mps[0];
    check(x.lower<=std::min(a.v,b.v)&&x.upper>=std::max(a.v,b.v),"candidate incorrectly excludes one indistinguishable explanation");
    check(!out.control_authority&&!out.native_qualified&&!out.current_planar.uncertainty_qualified,"ambiguity test granted authority");
    if(imu_point)check(out.imu_point_velocity.available&&out.independent_body_constraint.available,"point candidate bypassed mandatory constraints on ambiguity pair");
    if(shared)check(out.shared_offset_available&&out.independent_body_constraint.available,"shared candidate bypassed mandatory constraints on ambiguity pair");
    if(coupled)check(out.coupled_motion_available&&out.coupled_motion_passes==16,"coupled candidate bypassed motion premises on ambiguity pair");
    std::cout.precision(17);std::cout<<"{\"kind\":\"native_intersample_ambiguity_development_not_qualification\",\"imu_point_candidate\":"<<(imu_point?"true":"false")<<",\"recentered\":"<<(recenter?"true":"false")<<",\"shared_gyro\":"<<(shared?"true":"false")<<",\"shared_height\":"<<(shared_height?"true":"false")<<",\"coupled_motion\":"<<(coupled?"true":"false")<<",\"integrated_impulse\":"<<(impulse?"true":"false")<<",\"imu_hz\":"<<hz<<",\"flow_exposure_s\":0.02,\"peak_acceleration_mps2\":"<<peak
        <<",\"force_rate_bound_mps3\":"<<4*peak/h<<",\"indistinguishable_velocity_gap_mps\":"<<gap<<",\"candidate_velocity_full_width_mps\":"<<x.upper-x.lower
        <<",\"a_midpoint_at_twice_the_rate_distinguishes_this_pair\":true,\"higher_rate_sufficient_for_qualification\":false,\"control_admission\":false,\"hardware_io\":false,\"checks\":"<<checks<<"}\n";
}
}
int main(){try{algebra();candidate();candidate(true);candidate(true,true);candidate(true,false,200);candidate(true,true,200);candidate(false,false,100,true);candidate(false,false,200,true);candidate(false,false,100,true,true);candidate(false,false,200,true,true);candidate(false,false,100,true,false,true);candidate(false,false,200,true,false,true);candidate(false,false,100,true,false,true,true);candidate(false,false,200,true,false,true,true);cadenceFamily();std::cout<<"{\"kind\":\"cadence_alias_family_check_count\",\"checks\":"<<checks<<",\"qualification_admitted\":false}\n";return 0;}catch(const std::exception& x){std::cerr<<x.what()<<'\n';return 1;}}

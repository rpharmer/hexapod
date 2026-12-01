#include "observation/experimental/native_gyro_integral.hpp"
#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include <iostream>
namespace e=practical_native::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
void bounds(){const auto q0=f::fromRpy({.2,-.3,1.1});
    for(unsigned k=1;k<=300;++k){const double T=.005+.0001*k,a=.01+.00013*k,b=-.006-.00009*k;
        // Body X then body Y, constant rates on each half. These are exact
        // finite rotations and exact integrals; no reused numerical solver.
        const auto q1=f::product(f::product(q0,f::axis({1,0,0},a)),f::axis({0,1,0},b));
        const double W=2*std::max(std::abs(a),std::abs(b))/T*1.000001;
        for(unsigned variant=0;variant<3;++variant){auto begin=q0,end=q1;double error0=0,error1=0;
            if(variant==1)end=f::scale(end,-1); // antipodal representations
            if(variant==2){error0=.0003;error1=.0004;begin=f::product(begin,f::axis({0,0,1},error0));end=f::product(end,f::axis({0,1,0},-error1));}
            const auto p=e::encloseDeclaredBodyGyroIntegral(begin,end,error0,error1,W,T);check(p.available,"valid noncommuting rotation rejected");
            const f::V integral{a,b,0};for(size_t axis=0;axis<3;++axis)check(p.integral_rad[axis].lower<=integral[axis]&&p.integral_rad[axis].upper>=integral[axis],"gyro integral escaped coning/endpoint remainder");
            check(!p.source_proof&&!p.control_authority&&!p.uncertainty_qualified,"declared algebra promoted to source/control proof");}
        const auto delta=f::product(f::conjugate(q0),q1);const double v=std::hypot(delta[1],delta[2],delta[3]);
        const double logarithm_z=2*std::atan2(v,delta[0])*delta[3]/v;
        check(std::abs(logarithm_z)>1e-5,"test does not distinguish quaternion log from gyro integral");
        const auto fixed=e::encloseDeclaredBodyGyroIntegral(q0,f::product(q0,f::axis({.6,.8,0},a)),0,0,1.000001*a/T,T);
        check(fixed.available,"fixed-axis rotation rejected");for(size_t axis=0;axis<3;++axis){const double truth=f::V{.6*a,.8*a,0}[axis];
            check(fixed.integral_rad[axis].lower<=truth&&fixed.integral_rad[axis].upper>=truth,"fixed-axis integral excluded");}
    }
}
void rejects(){const f::Q q{1,0,0,0};
    check(!e::encloseDeclaredBodyGyroIntegral(q,q,0,0,10,1).available,"wrapped-lift domain admitted");
    check(!e::encloseDeclaredBodyGyroIntegral(q,q,-1,0,1,.02).available,"negative endpoint error admitted");
    check(!e::encloseDeclaredBodyGyroIntegral(q,q,0,NAN,1,.02).available,"NaN endpoint error admitted");
    check(!e::encloseDeclaredBodyGyroIntegral({0,0,0,0},q,0,0,1,.02).available,"singular quaternion admitted");
    check(!e::encloseDeclaredBodyGyroIntegral(q,q,0,0,1,0).available,"empty duration admitted");
    check(!e::encloseDeclaredBodyGyroIntegral(q,f::axis({1,0,0},.5),0,0,1,.02).available,"inconsistent norm-bound/endpoint rotations admitted");
}
void sourceProof(){namespace n=practical_native;auto m=native_qualification::candidate(false,true);m.temporal.attitude_rate_radps=6;
    m.geometry.body_from_imu=f::axis({0,0,1},.2);m.geometry.local_from_vendor=f::axis({0,1,0},-.3);
    const auto q0=f::fromRpy({.2,-.3,1.1}),q1=f::product(f::product(q0,f::axis({1,0,0},.04)),f::axis({0,1,0},-.05));
    std::array<n::HistorySample,2> samples{};
    for(size_t k=0;k<2;++k){auto& p=samples[k];auto& t=p.timing;t.role=hexapod_bridge::timing::Role::ImuQuaternion;
        t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[2];t.sequence=k+1;t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
        t.earliest_end_us=999500+20000*k;t.latest_end_us=1000500+20000*k;
        const auto vendor_q=f::product(f::product(f::conjugate(m.geometry.local_from_vendor),k?q1:q0),m.geometry.body_from_imu);
        for(size_t axis=0;axis<4;++axis)p.values[axis]=vendor_q[axis];}
    const auto solve=[&](const auto& model,const auto& p,uint64_t now=1022000){return e::projectAttitudeBodyGyroIntegral(model.descriptor,p[0],p[1],model.descriptor.source_epoch,now,
        1000000,1020000,model.temporal,model.geometry);};
    const auto p=solve(m,samples);check(p.available&&p.bound.available,"timestamped attitude integral proof unavailable");
    for(size_t k=0;k<3;++k){const double truth=f::V{.04,-.05,0}[k];check(p.bound.integral_rad[k].lower<=truth&&p.bound.integral_rad[k].upper>=truth,"source proof dropped true body gyro integral");}
    check(p.original_attitude[0].earliest_end_us==999500&&p.original_attitude[1].latest_end_us==1020500,"derived proof renewed original endpoint acquisition times");
    check(p.geometry_sha256==m.geometry.evidence.artifact_sha256&&p.temporal_sha256==m.temporal.evidence.artifact_sha256,"source context lost");
    check(!p.control_authority&&!p.native_qualified&&!p.uncertainty_qualified,"source proof granted authority");
    for(unsigned variant=0;variant<6;++variant){auto model=m;auto broken=samples;
        if(variant==0)model.temporal.evidence.state=n::State::Unknown;
        if(variant==1)broken[1].timing.clock_domain[0]^=1;
        if(variant==2)broken[0].values[0]=NAN;
        if(variant==3)model.geometry.source_epoch++;
        if(variant==4)model.geometry.imu_mount_angle_error_rad=-.01;
        if(variant==5)broken[1].timing.sequence=0;
        check(!solve(model,broken).available,"invalid attitude/source integral proof admitted");}
    check(!solve(m,samples,1080000).available,"expired endpoint source support renewed");
    check(!solve(m,samples,1010000).available,"future endpoint support admitted");
}
}
int main(){try{bounds();rejects();sourceProof();std::cout<<"native_gyro_integral checks="<<checks<<" source_factory_tested=true estimator_implemented=false qualification_admitted=false hardware_io=false\n";return 0;}
catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

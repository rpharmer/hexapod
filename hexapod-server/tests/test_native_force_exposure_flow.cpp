#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_force_exposure_flow.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include <nlohmann/json.hpp>
#include "native_e21_source_manifest.hpp"
#include <chrono>
#include <iostream>
namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
using json=nlohmann::json;
unsigned checks{};
void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double y){return x.lower<=y&&y<=x.upper;}
double width(n::NativeEnclosure x){return x.upper-x.lower;}
constexpr const char* general_sha="9d478b4405ae92e3928fb8142869b1d82e517d5e3039a85e5e0fe078658b5d6b";
constexpr const char* fixed_sha="d77ad898c82e413c874dcc5ee1e83ec892063ace0c1240ff47d7fe5758aa8191";
n::NativeEstimatorModel model(bool fixed=false){auto m=native_qualification::candidate(false,true);
    // New, conditional synthetic declaration; old 1205 packets stay intact.
    m.descriptor.profile_revision=m.temporal.profile_revision=m.geometry.profile_revision=m.inertial.profile_revision=fixed?1222:1221;
    m.vertical.descriptor=m.descriptor;m.vertical.initial.profile_revision=m.descriptor.profile_revision;
    m.geometry.planar_acceleration_bound_mps2=9.6;m.temporal.force_rate_mps3=31234;
    m.temporal.attitude_rate_radps=1.3;m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=356;
    if(fixed){m.temporal.attitude_rate_radps=0;m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=0;}
    return m;
}
e::ForceExposureContract contract(const n::NativeEstimatorModel& m){e::ForceExposureContract c;
    c.descriptor=m.descriptor;c.stream[0]=91;
    const std::string sha=m.descriptor.profile_revision==1222?fixed_sha:general_sha;
    for(size_t k=0;k<c.declaration_sha256.size();++k)c.declaration_sha256[k]=uint8_t(std::stoul(sha.substr(2*k,2),nullptr,16));
    c.geometry_sha256=m.geometry.evidence.artifact_sha256;c.temporal_sha256=m.temporal.evidence.artifact_sha256;c.inertial_sha256=m.inertial.evidence.artifact_sha256;
    c.semantics=e::ForceExposureSemantics::UniformSensorAxisIntegral;c.units=e::ForceExposureUnits::MetresPerSecond;
    c.maximum_duration_us=10000;c.maximum_age_us=50000;c.integral_norm_error_mps=1e-7;c.true_specific_force_norm_bound_mps2=30;return c;
}
n::HistorySample sample(const n::NativeEstimatorModel& m,size_t role,uint64_t at){n::HistorySample s;auto& t=s.timing;
    t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[role];t.sequence=(at-1000000)/5000+1;
    t.earliest_end_us=t.latest_end_us=at;t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
    t.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,
        hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
    if(role==1)s.values[2]=9.80665;
    if(role==2)s.values[0]=1;
    return s;
}
struct Fixture {
    n::NativeEstimatorModel m;e::ForceExposureContract c;
    e::ExposureMean identity{};std::array<n::NativeEnclosure,2> angle{};
    std::vector<e::ForceExposureCell> cells;std::vector<n::NativeAccelerationObservation> after;
    uint64_t now{};double truth{};
    Fixture(unsigned cycle,int sign,bool fixed=false):m(model(fixed)),c(contract(m)){const uint64_t start=1000000+cycle*20000,end=start+20000;now=end+2000;
        const double amplitude=sign*(cycle%2?-9.5:9.5),dt=.005;
        auto flow=sample(m,3,end);flow.timing.integration_us=20000;flow.quality=100;
        identity.available=true;identity.flow=flow.timing;identity.epoch=m.descriptor.source_epoch;
        identity.geometry_sha256=m.geometry.evidence.artifact_sha256;identity.temporal_sha256=m.temporal.evidence.artifact_sha256;
        // Independent analytic displacement is exactly zero for each full
        // exposure. All original nonzero camera/IMU/sonar origins remain.
        for(size_t j=0;j<2;++j)angle[j]={-m.geometry.flow_integral_error_rad[j],m.geometry.flow_integral_error_rad[j]};
        n::NativeVerticalMotion v;v.evidence=m.temporal.evidence;v.profile_revision=m.descriptor.profile_revision;v.source_epoch=m.descriptor.source_epoch;v.clock_domain=m.descriptor.clock_domain;
        v.earliest_start_us=start;v.latest_end_us=now;v.local_vertical_velocity_mps={-.001,.001};
        n::NativeExposureHeight h;h.evidence=v.evidence;h.profile_revision=v.profile_revision;h.source_epoch=v.source_epoch;h.clock_domain=v.clock_domain;
        h.geometry_sha256=identity.geometry_sha256;h.earliest_start_us=start;h.latest_end_us=now;h.body_height_m={.173,.175};
        for(unsigned k=0;k<4;++k){e::ForceExposureCell cell;auto& p=cell.exposure;
            p.stream=c.stream;p.clock_domain=c.descriptor.clock_domain;p.declaration_sha256=c.declaration_sha256;
            p.profile_revision=c.descriptor.profile_revision;p.epoch=c.descriptor.source_epoch;p.sequence=cycle*4+k+1;
            p.start_us=start+k*5000;p.end_us=p.start_us+5000;p.received_us=p.end_us+2000;p.semantics=c.semantics;p.units=c.units;
            // Closed-form integral of a=A*4u(1-u); not endpoint averaging.
            p.sensor_axis_integral_mps={amplitude*dt*2/3,0,9.80665*dt};
            cell.raw_start=sample(m,1,p.start_us);cell.raw_end=sample(m,1,p.end_us);
            cell.attitude_start=sample(m,2,p.start_us);cell.attitude_end=sample(m,2,p.end_us);
            auto range=sample(m,0,start);range.values[0]=.174+m.geometry.sonar_origin_body[2]+m.geometry.range_bias_m;
            std::array<n::HistorySample,4> supports{range,cell.raw_start,cell.attitude_start,flow};
            cell.geometry=e::projectSharedBodyFlowSpan(m.descriptor,supports,m.descriptor.source_epoch,now,p.start_us,p.end_us,m.temporal,m.geometry,v,h);
            check(cell.geometry.available,"analytic source geometry rejected");cells.push_back(cell);
        }
        const auto raw=sample(m,1,end),q=sample(m,2,end);
        after.push_back(n::projectNativeAcceleration(m.descriptor,raw,q,m.descriptor.source_epoch,now,end,now,m.temporal,m.geometry,m.inertial));
        const double u=.4,next=-amplitude;
        truth=-next*.02/3+next*.005*(2*u*u-4*u*u*u/3);
    }
    e::ForceExposureFlowResult solve()const{return e::solveForceExposureFlow(m,c,identity,angle,cells,after,now);}
};
json periodic(bool fixed){json report;report["queries"]=json::array();double baseline=0,exposure=0;unsigned ambiguous=0;std::vector<double> times;
    for(int sign:{-1,1})for(unsigned cycle=0;cycle<32;++cycle){const Fixture f(cycle,sign,fixed);const auto start=std::chrono::steady_clock::now();const auto out=f.solve();
        times.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count());
        check(out.available&&out.original.size()==4,"exposure-aware flow graph unavailable");
        for(size_t axis=0;axis<2;++axis){const auto a=out.instantaneous.local_velocity_mps[axis],b=out.with_exposure.local_velocity_mps[axis];
            check(contains(a,axis?0:f.truth)&&contains(b,axis?0:f.truth),"analytic current chassis velocity excluded");
            check(b.lower>=a.lower&&b.upper<=a.upper,"original raw/flow constraints lost");}
        const auto a=out.instantaneous.local_velocity_mps[0],b=out.with_exposure.local_velocity_mps[0];
        check(contains(a,-f.truth),"instantaneous graph spuriously resolves alias");
        check(width(b)<width(a)*.9,"new exposure observation adds no useful constraint");
        check(!out.control_authority&&!out.native_qualified&&!out.uncertainty_qualified,"test graph granted authority");
        baseline=std::max(baseline,width(a));exposure=std::max(exposure,width(b));ambiguous+=contains(b,-f.truth);
        if(fixed)check(!contains(b,-f.truth),"explicit fixed-attitude exposure model failed to distinguish the alias pair");
        json integrals=json::array();for(const auto& cell:f.cells)integrals.push_back(cell.exposure.sensor_axis_integral_mps);
        const auto budget=[](const e::IntegratedFlowBudget& source){json value;
            const auto bounds=[](const auto& intervals){json a=json::array();for(const auto x:intervals)a.push_back({x.lower,x.upper});return a;};
            value["matrix"]=bounds(source.matrix);value["angle"]=bounds(source.angle);value["offset"]=bounds(source.offset);
            value["motion"]=bounds(source.motion);value["after"]=bounds(source.after);return value;};
        report["queries"].push_back({{"cycle",cycle},{"sign",sign},{"now_us",f.now},{"instantaneous",{a.lower,a.upper}},{"with_exposure",{b.lower,b.upper}},
            {"instantaneous_planar",{{a.lower,a.upper},{out.instantaneous.local_velocity_mps[1].lower,out.instantaneous.local_velocity_mps[1].upper}}},
            {"with_exposure_planar",{{b.lower,b.upper},{out.with_exposure.local_velocity_mps[1].lower,out.with_exposure.local_velocity_mps[1].upper}}},
            {"sensor_axis_integrals_mps",integrals},{"imu_origin_body_m",f.m.inertial.imu_origin_body},
            {"instantaneous_budget",budget(out.instantaneous.algebra_budget)},{"exposure_budget",budget(out.with_exposure.algebra_budget)}});
    }
    std::sort(times.begin(),times.end());report["maximum_instantaneous_width_mps"]=baseline;report["maximum_exposure_width_mps"]=exposure;
    report["opposite_alias_still_contained_queries"]=ambiguous;report["compute_p99_us"]=times[static_cast<size_t>(std::ceil(.99*times.size()))-1];
    report["profile_revision"]=fixed?1222:1221;report["declaration_sha256"]=fixed?fixed_sha:general_sha;return report;
}
void changing(){auto m=model();m.temporal.attitude_rate_radps=5;m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=10;
    m.geometry.planar_acceleration_bound_mps2=50;m.temporal.force_rate_mps3=0;
    // A separate unit-test context, never attributed to either scored policy.
    m.descriptor.profile_revision=m.temporal.profile_revision=m.geometry.profile_revision=m.inertial.profile_revision=1223;
    m.vertical.descriptor=m.descriptor;m.vertical.initial.profile_revision=1223;
    auto c=contract(m);c.declaration_sha256={};c.declaration_sha256[0]=74;
    double peak_lever_change=0;
    for(unsigned k=0;k<100;++k){e::ForceExposureCell cell;const double a=k*.005,b=(k+1)*.005,dt=.005,g=9.80665;
        auto& p=cell.exposure;p.stream=c.stream;p.clock_domain=c.descriptor.clock_domain;p.declaration_sha256=c.declaration_sha256;p.profile_revision=c.descriptor.profile_revision;
        p.epoch=c.descriptor.source_epoch;p.sequence=k+1;p.start_us=1000000+k*5000;p.end_us=p.start_us+5000;p.received_us=p.end_us+2000;p.semantics=c.semantics;p.units=c.units;p.sensor_axis_integral_mps[2]=g*dt;
        const auto set=[&](uint64_t time,double t,n::HistorySample& raw,n::HistorySample& attitude){raw=sample(m,1,time);attitude=sample(m,2,time);
            const f::V w{3,2*std::sin(3*t),2*std::cos(3*t)};for(size_t j=0;j<3;++j)raw.values[j+3]=w[j];
            const auto q=f::product(f::axis({0,0,1},2*t),f::axis({1,0,0},3*t));for(size_t j=0;j<4;++j)attitude.values[j]=q[j];
            return f::rotate(f::matrix(q),f::cross(w,m.inertial.imu_origin_body));};
        const auto first=set(p.start_us,a,cell.raw_start,cell.attitude_start),last=set(p.end_us,b,cell.raw_end,cell.attitude_end);
        const auto out=e::projectBodyExposureIncrement(c,cell,m,p.received_us);check(out.available,"changing-axis body increment unavailable");
        const auto integral=[&](double rate){return (std::sin(rate*b)-std::sin(rate*a))/rate;};
        const auto cos_integral=[&](double rate){return (std::cos(rate*b)-std::cos(rate*a))/rate;};
        const f::V imu{g/2*(integral(-1)-integral(5)),g/2*(cos_integral(5)+cos_integral(1)),g*integral(3)-g*dt};
        for(size_t axis=0;axis<2;++axis){const double body=imu[axis]-last[axis]+first[axis];
            check(contains(out.body_delta_mps[axis],body),"endpoint lever correction excludes analytic chassis delta");
            check(contains(out.first.local_velocity_mps[axis],first[axis])&&contains(out.last.local_velocity_mps[axis],last[axis]),"endpoint lever velocity misses reference");
            peak_lever_change=std::max(peak_lever_change,std::abs(last[axis]-first[axis]));}
    }
    check(peak_lever_change>1e-3,"nonzero origin/changing-axis challenge is vacuous");
}
void rejection(){const Fixture f(0,1);for(unsigned k=0;k<19;++k){auto bad=f;
        if(k==0)bad.cells[1].exposure.start_us+=1;
        if(k==1)bad.cells[1].exposure.sequence=bad.cells[0].exposure.sequence;
        if(k==2)bad.cells[1].exposure.acquisition_uncertainty_us=1;
        if(k==3)bad.cells[1].exposure.semantics=e::ForceExposureSemantics::Unknown;
        if(k==4)bad.cells[1].exposure.sensor_axis_integral_mps[0]=10;
        if(k==5)bad.cells[1].raw_start.values[0]=.1;
        if(k==6)bad.cells[1].geometry.body.original_support[3].sequence+=1;
        if(k==7)bad.after.clear();
        if(k==8)bad.cells[1].raw_end.values[3]=NAN;
        if(k==9)bad.cells[1].exposure.epoch+=1;
        if(k==10)bad.cells[1].geometry.body.equation.matrix_rad_per_m[0]={NAN,NAN};
        if(k==11)bad.identity.flow.latest_end_us+=1;
        if(k==12)bad.cells[1].attitude_end.values[0]=0;
        if(k==13)bad.c.point=e::MotionPoint::BodyOrigin;
        if(k==14)bad.c.integral_norm_error_mps=NAN;
        if(k==15)bad.m.geometry.planar_acceleration_bound_mps2=-1;
        if(k==16)bad.cells[1].exposure.declaration_sha256[0]^=1;
        if(k==17)bad.cells[1].geometry.gyro_coefficient[0]={NAN,NAN};
        if(k==18)bad.now+=50001;
        check(!bad.solve().available,"faulty/gapped/conflicting evidence accepted");}
    check(f.solve().available,"invalid call contaminated an independent valid window");
}
int main(){try{json report;report["models"]={periodic(false),periodic(true)};changing();rejection();report["kind"]="E21_analytic_force_exposure_flow_not_qualification";
    report["checks"]=checks;report["hardware_io"]=false;report["control_authority"]=false;report["native_qualified"]=false;report["uncertainty_qualified"]=false;
    report["compiled_source_sha256"]=json::parse(native_e21_source_manifest);
    std::cout<<report.dump()<<'\n';return 0;}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

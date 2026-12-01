#include "support/practical_native_context.hpp"
#include "support/practical_vertical_acceleration.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <string_view>

namespace j=practical_local::joint;
namespace n=j::native;
namespace t=hexapod_bridge::timing;
namespace i=hexapod_bridge::body_imu;
namespace {
unsigned checks{};
void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
void near(double a,double b,double tol,const char* reason){check(std::abs(a-b)<tol,reason);}
using Q=std::array<double,4>;
Q product(Q a,Q b){return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
    a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
    a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};}
Q euler(double r,double p,double y){return product(product({std::cos(y/2),0,0,std::sin(y/2)},
    {std::cos(p/2),0,std::sin(p/2),0}),{std::cos(r/2),std::sin(r/2),0,0});}
j::Vector rotate(Q q,j::Vector v){
    const auto z=product(product(q,{0,v[0],v[1],v[2]}),{q[0],-q[1],-q[2],-q[3]});return {z[1],z[2],z[3]};
}
void checksum(i::Wire& w,size_t channel){const size_t end=i::kLengths[channel]-1;w[end]=0;for(size_t k=0;k<end;++k)w[end]=uint8_t(w[end]+w[k]);}
i::Wire raw(std::array<int16_t,9> values={100,200,2048,10,-20,30,0,0,0}){
    i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=23;w[3]=4;
    for(size_t k=0;k<9;++k){const uint16_t bits=uint16_t(values[k]);w[4+2*k]=uint8_t(bits);w[5+2*k]=uint8_t(bits>>8);}
    checksum(w,0);return w;
}
i::Wire quaternion(Q q){
    i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=21;w[3]=0x16;
    for(size_t k=0;k<4;++k){const float value=float(q[k]);uint32_t bits;std::memcpy(&bits,&value,4);
        for(size_t b=0;b<4;++b)w[4+4*k+b]=uint8_t(bits>>(8*b));}
    checksum(w,1);return w;
}
n::Calibration calibration(){
    n::Calibration c;c.join.revision=1;c.join.flow.configured=c.join.sonar.configured=true;
    c.join.flow.position_m=c.join.sonar.position_m={0,0,.1};
    c.quaternion_model_confirmed=c.synthetic_world_alignment=true;return c;
}
struct Fixture {hexapod_bridge::sonar::View sonar;i::View imu;n::ReplayTiming times;uint64_t now{1001000};};
Fixture fixture(){
    Fixture f;f.sonar.mount=calibration().join.sonar;f.sonar.simulated=f.sonar.fresh=true;
    f.sonar.health="fresh_unqualified";f.sonar.age_upper_us=1000;f.sonar.sample.stream[0]=2;
    f.sonar.sample.sequence=3;f.sonar.sample.status=hexapod_bridge::sonar::Status::Plausible;
    f.sonar.sample.pulse_ns=1500000;f.sonar.sample.distance_m=1500000*343./2e9;
    f.imu.health="fresh_unqualified";f.imu.sample.stream[0]=3;f.imu.sample.sequence=10;
    f.imu.sample.status=i::Status::Receiving;f.imu.sample.recorded=true;
    f.imu.sample.channel_sequence[0]=7;f.imu.sample.channel_sequence[1]=9;
    f.imu.sample.wire[0]=raw();f.imu.sample.wire[1]=quaternion({1,0,0,0});
    f.imu.fresh[0]=f.imu.fresh[1]=true;f.imu.age_upper_us[0]=2000;f.imu.age_upper_us[1]=3000;
    f.times.host_clock[0]=4;f.times.begin_us=980000;f.times.end_us=1000000;
    f.times.source_epoch=f.times.calibration_revision=1;
    const auto stamp=[&](t::Role role,t::Id stream,uint64_t seq){
        t::Evidence e;e.clock_domain=f.times.host_clock;e.stream=stream;e.sequence=seq;
        e.earliest_end_us=e.latest_end_us=990000;e.basis=t::Basis::SyntheticExact;e.role=role;return e;
    };
    f.times.range=stamp(t::Role::Sonar,f.sonar.sample.stream,3);
    f.times.attitude=stamp(t::Role::ImuQuaternion,f.imu.sample.stream,9);
    f.times.gyro=stamp(t::Role::ImuRaw,f.imu.sample.stream,7);
    t::Id prior{};prior[0]=5;f.times.vertical_prior=stamp(t::Role::VerticalPrior,prior,1);return f;
}
void timeContracts(){
    const auto f=fixture();check(t::valid(f.times.range),"valid time certificate rejected");
    for(auto basis:{t::Basis::Unknown,t::Basis::HostChunkReceipt,t::Basis::AcquisitionBoundsUnqualified}){
        auto time=f.times;time.range.basis=basis;
        if(basis==t::Basis::Unknown)time.range.earliest_end_us=time.range.latest_end_us=0;
        check(t::valid(time.range),"unqualified metadata cannot be retained");
        check(!n::replayContext(f.sonar,f.imu,calibration(),time,f.now).joined,"unqualified timing promoted to exact");
    }
    const auto expect=[](auto mutate,std::string_view reason){auto x=fixture();mutate(x);
        const auto out=n::replayContext(x.sonar,x.imu,calibration(),x.times,x.now);
        check(!out.joined&&std::string_view(out.reason)==reason,"invalid native replay acceptance/reason");
    };
    expect([](Fixture& x){x.times.attitude.clock_domain[0]=8;},"missing_exact_synthetic_acquisition");
    expect([](Fixture& x){++x.times.gyro.sequence;},"missing_exact_synthetic_acquisition");
    expect([](Fixture& x){x.times.attitude.role=t::Role::ImuRaw;},"missing_exact_synthetic_acquisition");
    expect([](Fixture& x){x.times.range.earliest_end_us=x.times.range.latest_end_us=x.now+1;},"missing_exact_synthetic_acquisition");
    expect([](Fixture& x){++x.times.attitude.earliest_end_us;++x.times.attitude.latest_end_us;},"asynchronous_context_requires_prediction");
    expect([](Fixture& x){x.times.range.integration_us=1000;},"asynchronous_context_requires_prediction");
    expect([](Fixture& x){x.imu.age_upper_us[1]=60000;},"native_channel_unavailable");
    expect([](Fixture& x){x.imu.fresh[1]=false;},"native_channel_unavailable");
    expect([](Fixture& x){x.imu.sample.wire[1][10]^=1;},"native_channel_unavailable");
    expect([](Fixture& x){x.imu.sample.recorded=false;},"native_profile_not_qualified");
    expect([](Fixture& x){x.sonar.simulated=false;},"native_profile_not_qualified");
    expect([](Fixture& x){x.times.calibration_revision=2;},"invalid_context_contract");
    auto missing=fixture();missing.imu.sample.channel_sequence[1]=0;missing.imu.sample.wire[1]={};missing.imu.fresh[1]=false;
    const auto partial=n::decode(missing.sonar,missing.imu,calibration());
    check(partial.gyro_valid&&!partial.attitude_valid,"partial channels were conflated");
    check(partial.gyro.acquired_us==0,"receipt age manufactured acquisition time");
}
void frames(){
    std::mt19937_64 rng(0x162604);std::uniform_real_distribution<double> angle(-.3,.3);
    const auto base=fixture();
    for(unsigned trial=0;trial<200;++trial){
        auto c=calibration();const auto mount=euler(angle(rng),angle(rng),angle(rng));
        c.sensor_x_body=rotate(mount,{1,0,0});c.sensor_y_body=rotate(mount,{0,1,0});c.gyro_bias_body={.01,-.02,.005};
        const double roll=angle(rng),pitch=angle(rng),yaw=angle(rng);const auto body=euler(roll,pitch,yaw);
        auto f=base;f.imu.sample.wire[1]=quaternion(product(body,mount));
        const auto decoded=n::decode(f.sonar,f.imu,c);check(decoded.gyro_valid&&decoded.attitude_valid&&decoded.range_valid,"proper native mount rejected");
        const auto raw_values=i::decode_channel(f.imu.sample.wire[0],0);
        const auto gyro=rotate(mount,{raw_values.values[3],raw_values.values[4],raw_values.values[5]});
        const auto accel=rotate(mount,{raw_values.values[0],raw_values.values[1],raw_values.values[2]});
        for(size_t k=0;k<3;++k){near(decoded.gyro_body[k],gyro[k]-c.gyro_bias_body[k],1e-12,"gyro mount/bias disagrees with independent quaternion oracle");
            near(decoded.specific_force_body[k],accel[k],1e-12,"force mount disagrees with oracle");}
        near(decoded.vendor_reference_body_rpy[0],roll,1e-7,"body roll mapping");
        near(decoded.vendor_reference_body_rpy[1],pitch,1e-7,"body pitch mapping");
        near(decoded.vendor_reference_body_rpy[2],yaw,1e-7,"vendor body yaw mapping");
        check(decoded.gyro.sequence==7&&decoded.attitude.sequence==9&&decoded.packet_age_upper_us[1]==3000&&decoded.packet_age_upper_us[2]==2000,
              "native channel identity/age was collapsed");
        check(!decoded.control_authority&&!decoded.uncertainty_qualified,"valid native bytes granted qualification");
    }
    auto c=calibration();c.sensor_y_body=c.sensor_x_body;
    check(!n::decode(base.sonar,base.imu,c).gyro_valid,"invalid mount accepted");
    c=calibration();c.quaternion_model_confirmed=false;
    check(!n::decode(base.sonar,base.imu,c).attitude_valid,"quaternion convention assumed without profile");
    c=calibration();c.synthetic_world_alignment=false;
    check(!n::replayContext(base.sonar,base.imu,c,base.times,base.now).joined,"vendor heading silently treated as qualified world heading");
}
void pipeline(){
    auto f=fixture();f.imu.sample.wire[0]=raw({0,0,2048,0,0,0,0,0,0});
    const auto c=calibration();const auto out=n::replayContext(f.sonar,f.imu,c,f.times,f.now);
    check(out.joined,"exact synthetic native context rejected");
    check(out.context.gyro.sequence==7&&out.context.attitude.sequence==9,"separate native channels lost in exposure context");
    check(out.context.oldest_input_us==980000,"context age renewed at receipt");
    hexapod_bridge::flow::View flow;flow.mount=c.join.flow;flow.health="fresh_unqualified";
    flow.flow_fresh=flow.simulated=true;flow.flow_age_upper_us=1000;
    flow.sample.stream[0]=6;flow.sample.sequence=flow.sample.flow_sequence=1;
    flow.sample.protocol=hexapod_bridge::flow::Protocol::IdealSim;flow.sample.status=hexapod_bridge::flow::Status::Receiving;
    flow.sample.quality=40;flow.sample.raw_x=30;
    j::ExposureTiming timing{flow.sample.stream,1,980000,1000000,j::TimingOrigin::SyntheticExact};
    j::ExposureJoiner joiner(c.join);
    const auto joined=joiner.join(flow,timing,std::span(&out.context,1),1,f.now);
    check(joined.joined,"native contexts failed exposure joiner");
    j::WorkerModel model;const j::InputVector sd{.005,.005,.005,.008,.01,.01,.01,.01,.02,.02,.005,.005,.001,.001,.001,.001,.001,.001};
    for(size_t k=0;k<j::kInputs;++k)model.common_covariance[k][k]=sd[k]*sd[k];
    server_shadow::WorkerClock clock{&f.now,[](void* p)noexcept{return *static_cast<uint64_t*>(p);}};
    j::Processor processor(joiner.withMounts(model),clock);
    const auto result=processor.process(joined.event,f.now,{});
    check(result.accepted&&result.computed&&!result.value.available,"new native pipeline skipped recovery");
    near(result.value.mean[0],f.sonar.sample.distance_m-.1,1e-12,"native range/mount clearance mapping");
    near(result.value.mean[1],.3*f.sonar.sample.distance_m,1e-12,"native flow units/range projection");
    const auto decoded=n::decode(f.sonar,f.imu,c);
    namespace a=practical_local::native_acceleration;
    a::Inputs input{};a::Covariance uncertainty{};
    for(size_t k=0;k<3;++k){input[a::ForceX+k]=decoded.specific_force_body[k];input[a::GyroX+k]=decoded.gyro_body[k];}
    for(size_t k=0;k<a::kInputs;++k)uncertainty[k][k]=1e-6;
    const auto vertical=a::project(input,uncertainty,true);
    check(vertical.valid,"native specific force could not enter vertical geometry");
    near(vertical.mean_mps2,decoded.specific_force_body[2]-9.80665,1e-12,"native specific force skipped gravity removal");
}
}
int main(){try{timeContracts();frames();pipeline();
    std::cout<<"{\"role\":\"native_wire_context_provenance_development\",\"checks\":"<<checks
             <<",\"physical_timing_qualified\":false,\"control_authority\":false,\"software_admission_passed\":false}\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

#include "observation/native_interval_inputs.hpp"
#include "observation/practical_v1/practical_body_flow_worker.hpp"
#include <iostream>
#include <random>
#include <stdexcept>
#include <type_traits>

namespace n=practical_native;
namespace t=hexapod_bridge::timing;
namespace {
unsigned checks{};void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
n::Descriptor descriptor(){n::Descriptor d;d.profile_revision=1;d.source_epoch=1;d.clock_domain[0]=1;
    for(size_t i=0;i<4;++i)d.streams[i][0]=uint8_t(i+2);
    for(auto& e:d.evidence){e.state=n::State::Supported;e.artifact_sha256[0]=1;}return d;}
n::NativeIntervalPacket packet(const n::Descriptor& d){n::NativeIntervalPacket p;p.epoch=1;p.now_us=1000000;
    constexpr std::array<t::Role,4> roles{t::Role::Sonar,t::Role::ImuRaw,t::Role::ImuQuaternion,t::Role::Flow};
    for(size_t i=0;i<4;++i){auto& e=p.timing[i];e.clock_domain=d.clock_domain;e.stream=d.streams[i];e.sequence=i+1;
        e.earliest_end_us=980000;e.latest_end_us=990000;e.role=roles[i];e.basis=t::Basis::AcquisitionBoundsUnqualified;}
    p.timing[0].earliest_end_us=940000;p.timing[0].latest_end_us=950000;p.timing[3].integration_us=20000;
    p.payload.range_m=.14;p.payload.specific_force_sensor_mps2={0,0,9.80665};p.payload.quaternion_vendor={1,0,0,0};
    return p;}
n::TemporalMotionBounds bounds(const n::Descriptor& d=descriptor()){n::TemporalMotionBounds b;b.evidence.state=n::State::Supported;b.evidence.artifact_sha256[0]=1;
    b.profile_revision=d.profile_revision;b.source_epoch=d.source_epoch;b.clock_domain=d.clock_domain;b.streams=d.streams;
    b.range_rate_mps=.2;b.force_rate_mps3=2;b.gyro_rate_radps2=.5;b.attitude_rate_radps=.4;
    b.range_base_error_m=.001;b.force_base_error_mps2=.01;b.gyro_base_error_radps=.002;b.attitude_base_error_rad=.003;return b;}
hexapod_bridge::body_imu::Wire wire(size_t channel){namespace i=hexapod_bridge::body_imu;i::Wire w{};
    w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[channel]);w[3]=i::kKinds[channel];
    if(!channel)w[9]=8;else{w[6]=128;w[7]=63;}
    for(size_t k=0;k<i::kLengths[channel]-1;++k)w[i::kLengths[channel]-1]=uint8_t(w[i::kLengths[channel]-1]+w[k]);
    return w;}
void views(){namespace i=hexapod_bridge::body_imu;namespace s=hexapod_bridge::sonar;namespace f=hexapod_bridge::flow;
    auto d=descriptor();d.streams[2]=d.streams[1];const auto p=packet(d);const auto b=bounds(d);
    s::View range;range.fresh=true;range.health="fresh_unqualified";range.age_upper_us=60000;
    range.sample.stream=d.streams[0];range.sample.sequence=1;range.sample.status=s::Status::Plausible;
    range.sample.pulse_ns=1000000;range.sample.distance_m=1000000*343./2e9;
    i::View imu;imu.peer_authenticated=true;imu.health="fresh_unqualified";imu.fresh[0]=imu.fresh[1]=true;
    imu.age_upper_us[0]=imu.age_upper_us[1]=20000;imu.sample.stream=d.streams[1];imu.sample.sequence=3;
    imu.sample.status=i::Status::Receiving;imu.sample.channel_sequence[0]=2;imu.sample.channel_sequence[1]=3;
    imu.sample.wire[0]=wire(0);imu.sample.wire[1]=wire(1);
    f::View flow;flow.flow_fresh=true;flow.health="fresh_unqualified";flow.flow_age_upper_us=15000;
    flow.sample.stream=d.streams[3];flow.sample.sequence=flow.sample.flow_sequence=4;
    flow.sample.status=f::Status::Receiving;flow.sample.protocol=f::Protocol::MspV2;flow.sample.raw_x=12;flow.sample.raw_y=-3;flow.sample.quality=80;
    const auto make=[&](){return n::prepareNativeViews(d,range,imu,flow,p.timing,1,1000000,b);};
    auto out=make();check(out.prepared,"native-shaped source views failed interval binding");
    check(out.original_payload.range_m==range.sample.distance_m,"beam distance changed into chassis height");
    check(out.original_payload.specific_force_sensor_mps2[2]>9.8&&out.original_payload.quaternion_vendor==std::array<double,4>{1,0,0,0},
        "raw SI or quaternion decoding changed frames");
    check(out.original_payload.flow_raw==std::array<double,2>{12,-3}&&out.original_payload.flow_quality==80,"native flow raw units/quality lost");
    auto receipt=p.timing;receipt[1].basis=t::Basis::HostChunkReceipt;receipt[1].earliest_end_us=receipt[1].latest_end_us;
    check(!n::prepareNativeViews(d,range,imu,flow,receipt,1,1000000,b).prepared,"view receipt invented acquisition bounds");
    imu.age_upper_us[0]=50001;check(make().error==n::IntervalError::SourceUnavailable,"transport-fresh 200 ms became fusion-fresh 50 ms");
    imu.age_upper_us[0]=20000;range.age_upper_us=150001;check(!make().prepared,"slow range age gate loosened");
    range.age_upper_us=60000;flow.flow_age_upper_us=50001;check(!make().prepared,"flow age gate loosened");flow.flow_age_upper_us=15000;
    imu.sample.recorded=true;check(make().error==n::IntervalError::SyntheticProvenance,"recorded PTY became native");imu.sample.recorded=false;
    imu.peer_authenticated=false;check(!make().prepared,"unauthenticated IMU accepted");imu.peer_authenticated=true;
    imu.sample.status=i::Status::SourceFault;check(!make().prepared,"fault status hidden by fresh flags");imu.sample.status=i::Status::Receiving;
    ++flow.sample.flow_sequence;++flow.sample.sequence;check(make().error==n::IntervalError::SourceIdentityMismatch,"flow timing attached to different sample");
    --flow.sample.flow_sequence;--flow.sample.sequence;d.evidence[size_t(n::Premise::TemporalErrorModel)].state=n::State::Unknown;
    check(make().error==n::IntervalError::Prerequisite,"decodable native bytes bypassed missing physical model");
}
}
int main(){try {
    views();
    const auto d=descriptor();const auto p=packet(d);const auto b=bounds();
    auto result=n::prepareNativeIntervals(d,p,b);
    check(result.prepared&&!result.native_qualified&&!result.uncertainty_qualified&&!result.control_authority,"interval preparation granted qualification");
    check(result.exposure_earliest_start_us==960000&&result.exposure_latest_end_us==990000,"exposure interval replaced by midpoint");
    check(result.maximum_separation_us==std::array<uint64_t,3>{50000,30000,30000},"worst-case time separation wrong");
    check(result.range_radius_m>=.011&&result.range_radius_m<.01100000001,"range error enclosure wrong");
    check(result.original_timing[3].basis==t::Basis::AcquisitionBoundsUnqualified&&result.original_timing[1].sequence==2,
        "interval/source provenance relabelled");
    check(result.original_payload.quaternion_vendor==p.payload.quaternion_vendor,"quaternion silently normalized");
    for(size_t i=0;i<n::kPremises;++i){auto bad=d;bad.evidence[i].state=n::State::Unknown;
        check(!n::prepareNativeIntervals(bad,p,b).prepared,"unknown native premise ignored");}
    auto missing=b;missing.evidence.state=n::State::Declared;
    check(n::prepareNativeIntervals(d,p,missing).error==n::IntervalError::MissingMotionBounds,"declared derivative became a supported law");
    for(size_t kind=0;kind<4;++kind){auto incompatible=b;
        if(kind==0)++incompatible.profile_revision;
        if(kind==1)++incompatible.source_epoch;
        if(kind==2)incompatible.clock_domain[0]^=1;
        if(kind==3)incompatible.streams[1][0]^=1;
        check(n::prepareNativeIntervals(d,p,incompatible).error==n::IntervalError::BoundsProfileMismatch,"old/unrelated motion bounds silently reused");
    }
    for(auto basis:{t::Basis::HostChunkReceipt,t::Basis::SyntheticExact,t::Basis::Unknown}) {
        auto bad=p;auto& stamp=bad.timing[1];stamp.basis=basis;stamp.earliest_end_us=stamp.latest_end_us;
        if(basis==t::Basis::Unknown)stamp.earliest_end_us=stamp.latest_end_us=0;
        check(!n::prepareNativeIntervals(d,bad,b).prepared,"receipt/synthetic timestamp passed as native acquisition");
    }
    auto bad=p;bad.epoch=2;check(!n::prepareNativeIntervals(d,bad,b).prepared,"reconnect reused interval profile");
    bad=p;bad.timing[1].clock_domain[0]=9;check(!n::prepareNativeIntervals(d,bad,b).prepared,"cross-clock interval accepted");
    bad=p;bad.timing[3].earliest_end_us=960000;bad.timing[3].latest_end_us=970000;
    check(n::prepareNativeIntervals(d,bad,b).error==n::IntervalError::ExposureTooOld,"old exposure start freshened to end");
    missing=b;missing.range_rate_mps=-1;check(!n::prepareNativeIntervals(d,p,missing).prepared,"negative bound accepted");
    missing=b;missing.range_rate_mps=std::numeric_limits<double>::max();
    check(n::prepareNativeIntervals(d,p,missing).error==n::IntervalError::UnboundedArithmetic,"overflow clipped to usable bound");
    bad=p;bad.payload.specific_force_sensor_mps2[1]=std::numeric_limits<double>::quiet_NaN();
    check(!n::prepareNativeIntervals(d,bad,b).prepared,"NaN native input accepted");
    bad=p;bad.payload.quaternion_vendor={};check(!n::prepareNativeIntervals(d,bad,b).prepared,"zero quaternion accepted");
    check(n::temporalRadius(0,50000,0)==0,"exact zero made into arbitrary uncertainty");
    // Changing motion, uncertain sample times and original noise: every target
    // time in the possible exposure must fit the declared deterministic bound.
    // This is an enclosure/property test, NOT a statistical coverage score.
    std::mt19937 random(0x51ac);std::uniform_real_distribution<double> u(0,1);
    for(unsigned trial=0;trial<1000;++trial){auto sample=p;
        const double range_t=.94+.01*u(random),imu_t=.98+.01*u(random),attitude_t=.98+.01*u(random);
        const auto range=[](double x){return .14+.01*std::sin(20*x);};
        const auto force=[](double x){return 9.80665+.1*std::sin(20*x);};
        const auto gyro=[](double x){return .025*std::sin(20*x);};
        sample.payload.range_m=range(range_t)+.001*(2*u(random)-1);
        const double angle=6.283185307179586*u(random),nx=std::cos(angle),ny=std::sin(angle);
        const double force_error=.01*(2*u(random)-1),gyro_error=.002*(2*u(random)-1);
        sample.payload.specific_force_sensor_mps2={nx*(force(imu_t)-9.80665+force_error),ny*(force(imu_t)-9.80665+force_error),9.80665};
        sample.payload.gyro_sensor_radps={nx*(gyro(imu_t)+gyro_error),ny*(gyro(imu_t)+gyro_error),0};
        const double yaw=3.141592653589793+.4*(attitude_t-.975);
        sample.payload.quaternion_vendor={std::cos(yaw/2),0,0,std::sin(yaw/2)};
        const auto out=n::prepareNativeIntervals(d,sample,b);check(out.prepared,"bounded changing input rejected");
        for(unsigned k=0;k<=20;++k){const double at=.96+.03*double(k)/20;
            check(std::abs(range(at)-sample.payload.range_m)<=out.range_radius_m,"range trajectory escaped enclosure");
            check(std::hypot(nx*(force(at)-9.80665)-sample.payload.specific_force_sensor_mps2[0],
                ny*(force(at)-9.80665)-sample.payload.specific_force_sensor_mps2[1])<=out.force_norm_radius_mps2,"force trajectory escaped norm enclosure");
            check(std::hypot(nx*gyro(at)-sample.payload.gyro_sensor_radps[0],ny*gyro(at)-sample.payload.gyro_sensor_radps[1])<=out.gyro_norm_radius_radps,
                "gyro trajectory escaped norm enclosure");
            check(.4*std::abs(at-attitude_t)<=out.attitude_rotation_radius_rad,"orientation escaped angular enclosure across Euler wrap");
        }
    }
    static_assert(!std::is_convertible_v<n::PreparedNativeIntervals,practical_observation_v1::body_flow::async::Input>);
    std::cout<<"native_interval_inputs checks="<<checks<<" no_midpoint=true control_authority=false native_qualified=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

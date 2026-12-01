#pragma once
#include "native_qualification_forward.hpp"
#include "observation/native_estimator_pipeline.hpp"
#include <vector>

namespace native_qualification {
namespace n=practical_native;
// Configuration and wire adaptation only. The forward generator above has no
// dependency on this file, the estimator, or the prior development fixtures.
inline n::NativeEstimatorModel candidate(bool wide,bool expanded=false){
    n::NativeEstimatorModel m;auto& d=m.descriptor;d.profile_revision=expanded?8:7;d.source_epoch=3;d.clock_domain[0]=1;
    for(unsigned k=0;k<4;++k)d.streams[k][0]=uint8_t(k+2);
    for(auto& e:d.evidence){e.state=n::State::Supported;e.artifact_sha256[0]=0xa1;}
    const auto support=[](n::Evidence& e,uint8_t id){e.state=n::State::Supported;e.artifact_sha256[0]=id;};
    auto& t=m.temporal;support(t.evidence,0xb1);t.profile_revision=d.profile_revision;t.source_epoch=d.source_epoch;t.clock_domain=d.clock_domain;t.streams=d.streams;
    t.force_rate_mps3=2.5;t.gyro_rate_radps2=.2;t.attitude_rate_radps=.15;t.range_rate_mps=.05;
    t.force_base_error_mps2=wide?.02:.01;t.gyro_base_error_radps=.001;t.attitude_base_error_rad=wide?.01:.004;t.range_base_error_m=wide?.003:.001;
    auto& g=m.geometry;support(g.evidence,0xc1);support(g.flat_horizontal_plane,0xc2);support(g.flow_calibration,0xc3);
    g.profile_revision=d.profile_revision;g.source_epoch=d.source_epoch;g.clock_domain=d.clock_domain;g.streams=d.streams;
    g.range_geometry=n::NativeRangeGeometry::RayOnHorizontalPlane;g.flow_geometry=n::NativeFlowGeometry::NormalizedPointFlowAngularIntegral;
    g.body_from_camera={0,1,0,0};g.raw_to_angular_integral={{{.001,0},{0,.001}}};g.flow_integral_error_rad={3e-6,3e-6};
    g.sonar_origin_body={.02,-.01,.015};g.camera_origin_body={.035,.01,.04};g.range_bias_m=.005;g.range_bias_error_m=.0005;g.planar_acceleration_bound_mps2=.05;
    auto& i=m.inertial;support(i.evidence,0xd1);support(i.gravity_evidence,0xd2);i.profile_revision=d.profile_revision;i.source_epoch=d.source_epoch;i.clock_domain=d.clock_domain;i.streams={d.streams[1],d.streams[2]};
    i.gravity_magnitude_mps2={9.80665,9.80665};i.imu_origin_body={.04,-.025,.04};i.angular_acceleration_bound_radps2=.2;i.bias_norm_error_mps2=.002;
    auto& v=m.vertical;v.descriptor=d;support(v.provider_evidence,0xe1);v.geometry_sha256=g.evidence.artifact_sha256;v.temporal_sha256=t.evidence.artifact_sha256;v.inertial_sha256=i.evidence.artifact_sha256;
    auto& init=v.initial;support(init.evidence,0xe2);init.profile_revision=d.profile_revision;init.source_epoch=d.source_epoch;init.clock_domain=d.clock_domain;init.time_us=970000;init.height_m={.17,.18};init.vertical_speed_mps={-.15,.15};
    if(expanded){g.imu_mount_angle_error_rad=g.sonar_mount_angle_error_rad=g.camera_mount_angle_error_rad=g.reference_angle_error_rad=.001;
        m.schedule=n::NativeEvaluationSchedule::AnalysisTickAndFlow;
        g.sonar_origin_error_m=g.camera_origin_error_m=i.imu_origin_error_m=.0005;i.gravity_magnitude_mps2={9.80565,9.80765};
        for(auto* e:{&g.evidence,&t.evidence,&i.evidence,&v.provider_evidence})e->artifact_sha256[1]=1;
        v.geometry_sha256=g.evidence.artifact_sha256;v.temporal_sha256=t.evidence.artifact_sha256;v.inertial_sha256=i.evidence.artifact_sha256;}
    return m;
}
struct Event {uint64_t arrival{},sequence{},actual_end{},nominal_end{};int role{};bool query{};};
inline Event event(const Scenario& s,unsigned cycle,unsigned role,bool simultaneous=false){
    Random r{s.seed^(uint64_t(cycle)*0x27d4eb2dULL)^(uint64_t(role+1)*0x85ebca6bULL)};
    const uint64_t end=990000+uint64_t(cycle)*10000;
    const uint64_t acquired=end-200-r.next()%1601,delay=simultaneous?0:r.next()%(s.expanded?8001:2001);
    return {end+delay,cycle,acquired,end,int(role),false};
}
inline std::vector<Event> events(const Scenario& s,unsigned cycles,bool simultaneous=false){
    std::vector<Event> out;for(unsigned cycle=1;cycle<=cycles;++cycle){
        for(unsigned role=0;role<4;++role){if(role==0&&cycle!=1&&cycle%10)continue;if(role==3&&cycle%2)continue;out.push_back(event(s,cycle,role,simultaneous));}
        out.push_back({990000+uint64_t(cycle)*10000+(simultaneous?0:(s.expanded?9000:5000)),cycle,0,0,-1,true});}
    std::stable_sort(out.begin(),out.end(),[](const Event& a,const Event& b){return a.arrival<b.arrival;});return out;
}
inline n::HistorySample measurement(const Scenario& s,const Event& e,const n::NativeEstimatorModel& m){
    n::HistorySample out;auto& stamp=out.timing;stamp.clock_domain=m.descriptor.clock_domain;stamp.stream=m.descriptor.streams.at(e.role);stamp.sequence=e.sequence;
    stamp.earliest_end_us=e.nominal_end-2000;stamp.latest_end_us=e.nominal_end;stamp.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
    stamp.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}.at(e.role);
    const double t=double(e.actual_end-m.vertical.initial.time_us)/1e6;const auto truth=s.truth(t);
    if(e.role==0)out.values[0]=s.range(t)+.005+s.range_error+s.range_wobble*std::sin(1.1*t);
    if(e.role==1){const auto f=s.specificForce(t),gyro=rotate(matrix(s.imu_mount),truth.omega,true);for(unsigned k=0;k<3;++k){out.values[k]=f[k]+s.force_bias[k];out.values[k+3]=gyro[k]+s.gyro_bias[k];}}
    if(e.role==2){const auto q=s.observedQuaternion(t);for(unsigned k=0;k<4;++k)out.values[k]=q[k];}
    if(e.role==3){const auto f=s.flowIntegral(t);out.values[0]=f[0]/.001;out.values[1]=f[1]/.001;stamp.integration_us=20000;out.quality=100;}
    return out;
}
inline std::array<double,2> heightExtrema(const Scenario& s,uint64_t start,uint64_t end,uint64_t origin=970000){
    const double l=double(start-origin)/1e6,u=double(end-origin)/1e6;double lo=std::min(s.truth(l).height,s.truth(u).height),hi=std::max(s.truth(l).height,s.truth(u).height);
    const double pi=std::acos(-1.);const long first=long(std::ceil((s.height_frequency*l+s.height_phase-pi/2)/pi));
    const long last=long(std::floor((s.height_frequency*u+s.height_phase-pi/2)/pi));
    for(long k=first;k<=last;++k){const double value=.174+s.height_amplitude*(k%2?-1:1);lo=std::min(lo,value);hi=std::max(hi,value);}return {lo,hi};
}
} // namespace native_qualification

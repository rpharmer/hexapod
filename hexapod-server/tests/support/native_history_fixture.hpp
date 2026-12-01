#pragma once
#include "observation/native_history.hpp"

namespace native_test {
namespace n=practical_native;namespace t=hexapod_bridge::timing;
// DECLARED SOFTWARE FIXTURE. Supported bits exercise the conditional API; these
// bytes/hashes are not evidence for the mounted physical sensors.
inline n::Descriptor descriptor(){n::Descriptor d;d.profile_revision=7;d.source_epoch=3;d.clock_domain[0]=1;
    for(size_t i=0;i<4;++i)d.streams[i][0]=uint8_t(i+2);
    for(auto& e:d.evidence){e.state=n::State::Supported;e.artifact_sha256[0]=0xaa;}return d;}
inline n::TemporalMotionBounds bounds(const n::Descriptor& d=descriptor()) {
    n::TemporalMotionBounds b;b.evidence.state=n::State::Supported;b.evidence.artifact_sha256[0]=0xbb;
    b.profile_revision=d.profile_revision;b.source_epoch=d.source_epoch;b.clock_domain=d.clock_domain;b.streams=d.streams;
    b.range_rate_mps=.02;b.force_rate_mps3=.4;b.gyro_rate_radps2=.1;b.attitude_rate_radps=.1;
    b.range_base_error_m=.001;b.force_base_error_mps2=.01;b.gyro_base_error_radps=.001;b.attitude_base_error_rad=.001;return b;
}
inline n::HistorySample sample(size_t role,uint64_t sequence=1,uint64_t end=990000,const n::Descriptor& d=descriptor()) {
    n::HistorySample s;s.timing.clock_domain=d.clock_domain;s.timing.stream=d.streams[role];s.timing.sequence=sequence;
    s.timing.earliest_end_us=end-2000;s.timing.latest_end_us=end;
    s.timing.basis=t::Basis::AcquisitionBoundsUnqualified;
    s.timing.role=std::array<t::Role,4>{t::Role::Sonar,t::Role::ImuRaw,t::Role::ImuQuaternion,t::Role::Flow}[role];
    if(role==0)s.values[0]=.174;
    if(role==1)s.values[2]=9.80665;
    if(role==2)s.values[0]=1;
    if(role==3){s.timing.integration_us=20000;s.quality=100;}
    return s;
}
inline n::HistoryView view(){const auto d=descriptor();n::NativeHistory<> history(d);
    for(size_t r=0;r<4;++r)history.insert(sample(r),d.source_epoch,1000000);
    return history.query(1000000,bounds(d));}
}

#pragma once
#include "native_geometry_fixture.hpp"
#include "observation/native_physical_observations.hpp"
#include "observation/native_vertical_provider.hpp"
namespace native_test {
inline n::NativeInertialProfile inertial(){const auto d=descriptor();n::NativeInertialProfile p;
    p.evidence.state=p.gravity_evidence.state=n::State::Supported;p.evidence.artifact_sha256[0]=0x12;p.gravity_evidence.artifact_sha256[0]=0x13;
    p.profile_revision=d.profile_revision;p.source_epoch=d.source_epoch;p.clock_domain=d.clock_domain;p.streams={d.streams[1],d.streams[2]};
    p.gravity_magnitude_mps2={9.80665,9.80665};return p;}
inline n::NativeVerticalSettings verticalSettings(){const auto d=descriptor();n::NativeVerticalSettings settings;
    settings.descriptor=d;settings.initial.evidence.state=settings.provider_evidence.state=n::State::Supported;
    settings.initial.evidence.artifact_sha256[0]=0x14;settings.provider_evidence.artifact_sha256[0]=0x15;
    settings.initial.profile_revision=d.profile_revision;settings.initial.source_epoch=d.source_epoch;settings.initial.clock_domain=d.clock_domain;
    settings.initial.time_us=970000;settings.initial.height_m={.17,.18};settings.initial.vertical_speed_mps={-.15,.15};
    settings.geometry_sha256=geometry().evidence.artifact_sha256;settings.temporal_sha256=bounds().evidence.artifact_sha256;settings.inertial_sha256=inertial().evidence.artifact_sha256;
    return settings;}
inline n::NativeAccelerationObservation acceleration(uint64_t sequence,uint64_t start,uint64_t end,double value=0){
    const auto d=descriptor();auto raw=sample(1,sequence,end),q=sample(2,sequence,end);raw.values[2]+=value;
    return n::projectNativeAcceleration(d,raw,q,d.source_epoch,end,start,end,bounds(),geometry(),inertial());}
inline n::NativeHeightObservation height(uint64_t sequence,uint64_t end,double value=.174){
    const auto d=descriptor();auto range=sample(0,sequence,end);range.values[0]=value;
    return n::projectNativeHeight(d,range,sample(2,sequence,end),d.source_epoch,end,bounds(),geometry());}
}

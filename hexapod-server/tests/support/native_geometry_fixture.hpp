#pragma once
#include "native_history_fixture.hpp"
#include "observation/native_history_worker.hpp"
namespace native_test {
inline n::NativeGeometryProfile geometry(){const auto d=descriptor();n::NativeGeometryProfile m;
    m.profile_revision=d.profile_revision;m.source_epoch=d.source_epoch;m.clock_domain=d.clock_domain;m.streams=d.streams;
    for(auto* evidence:{&m.evidence,&m.flat_horizontal_plane,&m.flow_calibration}){evidence->state=n::State::Supported;evidence->artifact_sha256[0]=0xcc;}
    m.range_geometry=n::NativeRangeGeometry::RayOnHorizontalPlane;m.flow_geometry=n::NativeFlowGeometry::NormalizedPointFlowAngularIntegral;
    m.body_from_camera={0,1,0,0};m.raw_to_angular_integral={{{.001,0},{0,.001}}};return m;}
inline n::NativeVerticalMotion verticalMotion(){const auto d=descriptor();n::NativeVerticalMotion v;
    v.profile_revision=d.profile_revision;v.source_epoch=d.source_epoch;v.clock_domain=d.clock_domain;
    v.evidence.state=n::State::Supported;v.evidence.artifact_sha256[0]=0xdd;
    v.earliest_start_us=1;v.latest_end_us=700000000;return v;}
inline n::async::Model workerModel(){return {descriptor(),bounds(),geometry(),verticalMotion()};}
}

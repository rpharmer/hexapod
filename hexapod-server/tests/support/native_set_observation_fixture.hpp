#pragma once
#include "native_set_observation.hpp"

namespace native_set_test {
inline hexapod::native_set_observation::Snapshot fixture(){
    namespace n=hexapod::native_set_observation;
    n::Snapshot o;o.context.profile_revision=8;o.context.source_epoch=3;o.context.clock_domain[0]=1;
    o.context.frame=n::Frame::ReviewedLocalGravityAligned;o.context.provenance=n::Provenance::DeclaredSyntheticModel;
    for(size_t r=0;r<4;++r){o.context.streams[r][0]=uint8_t(r+2);o.context.model_sha256[r][0]=uint8_t(r+1);}
    o.context.initial_prior_sha256[0]=7;o.evaluated_us=999000;o.completed_us=999500;o.sampled_us=1000000;
    const auto stamp=[&](size_t r,uint64_t lo,uint64_t hi){n::timing::Evidence e;e.clock_domain=o.context.clock_domain;e.stream=o.context.streams[r];e.sequence=12;
        e.earliest_end_us=lo;e.latest_end_us=hi;e.basis=n::timing::Basis::AcquisitionBoundsUnqualified;
        e.role=std::array<n::timing::Role,4>{n::timing::Role::Sonar,n::timing::Role::ImuRaw,n::timing::Role::ImuQuaternion,n::timing::Role::Flow}[r];if(r==3)e.integration_us=20000;return e;};
    o.height=n::HeightObservation{{.17,.18},{stamp(0,950000,952000),stamp(2,949000,951000)}};
    o.vertical=n::VerticalState{{.17,.18},{-.01,.01},999000,3,985000,986000,950000};
    n::PlanarExposure p;p.mean_velocity_mps={n::Interval{.01,.03},n::Interval{-.02,0}};
    p.support={stamp(0,950000,952000),stamp(1,985000,987000),stamp(2,984000,986000),stamp(3,984000,986000)};
    p.earliest_start_us=964000;p.latest_end_us=986000;p.oldest_fast_us=964000;p.oldest_range_us=950000;
    o.planar=p;o.reasons={n::Reason::Ready,n::Reason::Ready,n::Reason::Ready};return o;
}
} // namespace native_set_test

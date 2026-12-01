#pragma once
#include "native_observation_timing.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>

namespace hexapod::native_set_observation {
namespace timing=hexapod_bridge::timing;
using Hash=std::array<uint8_t,32>;
struct Interval {double lower{},upper{};};
enum class Frame:uint8_t {Unknown,ReviewedLocalGravityAligned};
enum class Provenance:uint8_t {Unknown,DeclaredSyntheticModel,NativeUnqualified};
enum class Reason:uint8_t {Ready,Disabled,MissingModel,MissingInput,Stale,DeadlineMiss,SourceFault,QueueLoss,Invalid};
// This is transport/display metadata, never model admission, a calibration
// certificate or a source selector. No point/covariance fields are provided.
struct Context {
    uint64_t profile_revision{},source_epoch{};
    timing::Id clock_domain{};std::array<timing::Id,4> streams{};
    // Geometry, temporal, inertial, vertical-provider; plus reviewed initial
    // h/v prior. Hashes identify evidence, not the truth of its claims.
    std::array<Hash,4> model_sha256{};Hash initial_prior_sha256{};
    Frame frame{Frame::Unknown};Provenance provenance{Provenance::Unknown};
};
struct HeightObservation {
    Interval height_m{};std::array<timing::Evidence,2> support{}; // range, attitude
};
struct VerticalState {
    Interval height_m{},speed_mps{};uint64_t analysis_us{},revision{};
    uint64_t raw_support_us{},attitude_support_us{},range_support_us{};
    // Support times are conservative freshness references, not invented
    // packet sequence IDs or a complete state-lineage certificate.
};
struct PlanarExposure {
    std::array<Interval,2> mean_velocity_mps{};
    std::array<timing::Evidence,4> support{};
    uint64_t earliest_start_us{},latest_end_us{},oldest_fast_us{},oldest_range_us{};
};
struct Snapshot {
    uint32_t schema_version{1};Context context{};
    uint64_t evaluated_us{},completed_us{},sampled_us{};
    std::optional<HeightObservation> height{};
    std::optional<VerticalState> vertical{};
    std::optional<PlanarExposure> planar{};
    std::array<Reason,3> reasons{Reason::Disabled,Reason::Disabled,Reason::Disabled};
    static constexpr bool observed_only=true,native_qualified=false,uncertainty_qualified=false,control_authority=false;
};
inline bool nonzero(const Hash& h){for(auto x:h)if(x)return true;return false;}
inline bool valid(Interval x){return std::isfinite(x.lower)&&std::isfinite(x.upper)&&x.lower<=x.upper;}
inline bool fresh(uint64_t time,uint64_t now,uint64_t maximum_age){return time&&time<=now&&now-time<=maximum_age;}
inline bool stamp(const Context& c,const timing::Evidence& e,size_t role,uint64_t evaluated){
    constexpr std::array<timing::Role,4> roles{timing::Role::Sonar,timing::Role::ImuRaw,timing::Role::ImuQuaternion,timing::Role::Flow};
    return role<4&&timing::valid(e)&&e.role==roles[role]&&e.clock_domain==c.clock_domain&&e.stream==c.streams[role]&&
        timing::nonzero(c.streams[role])&&e.basis==timing::Basis::AcquisitionBoundsUnqualified&&e.latest_end_us<=evaluated&&
        (role==3?e.integration_us>0:e.integration_us==0);
}
inline uint64_t separation(const timing::Evidence& a,const timing::Evidence& b){
    const auto difference=[](uint64_t x,uint64_t y){return x>y?x-y:y-x;};
    return std::max(difference(a.earliest_end_us,b.latest_end_us),difference(a.latest_end_us,b.earliest_end_us));
}
// Structural validation at an explicit time IN THE SNAPSHOT'S registered
// clock domain. A remote UI must not substitute its own unrelated uptime.
// This validates an observation envelope, not physical/calibration authority.
// Original-request queue deadlines remain the owned worker's obligation; a
// recent evaluation timestamp alone is not a queue-latency certificate.
inline bool validAt(const Snapshot& o,uint64_t now){
    if(o.schema_version!=1||uint8_t(o.context.frame)>1||uint8_t(o.context.provenance)>2||!now||
       !o.sampled_us||o.sampled_us>now||o.completed_us>o.sampled_us||o.evaluated_us>o.completed_us)return false;
    const std::array<bool,3> available{bool(o.height),bool(o.vertical),bool(o.planar)};
    bool any=false;for(size_t k=0;k<3;++k){if(uint8_t(o.reasons[k])>uint8_t(Reason::Invalid)||available[k]!=(o.reasons[k]==Reason::Ready))return false;any=any||available[k];}
    if(!any)return true;
    const auto& c=o.context;
    if(!c.profile_revision||!c.source_epoch||!timing::nonzero(c.clock_domain)||c.frame!=Frame::ReviewedLocalGravityAligned||
       c.provenance==Provenance::Unknown||!nonzero(c.model_sha256[0])||!nonzero(c.model_sha256[1])||!fresh(o.evaluated_us,now,50000))return false;
    if(o.height){const auto& h=*o.height;
        if(!valid(h.height_m)||h.height_m.lower<=0||!stamp(c,h.support[0],0,o.evaluated_us)||!stamp(c,h.support[1],2,o.evaluated_us)||
           !fresh(h.support[0].earliest_end_us,now,150000)||separation(h.support[0],h.support[1])>50000)return false;
        // Attitude may be old NOW while supporting an old range observation.
        // Requiring current-fast age here would silently change its semantics.
    }
    if(o.vertical){const auto& v=*o.vertical;
        if(!nonzero(c.model_sha256[2])||!nonzero(c.model_sha256[3])||!nonzero(c.initial_prior_sha256)||
           !timing::nonzero(c.streams[0])||!timing::nonzero(c.streams[1])||!timing::nonzero(c.streams[2])||
           !valid(v.height_m)||v.height_m.lower<=0||!valid(v.speed_mps)||!v.revision||v.analysis_us!=o.evaluated_us||
           v.raw_support_us>v.analysis_us||v.attitude_support_us>v.analysis_us||v.range_support_us>v.analysis_us||
           !fresh(v.raw_support_us,now,50000)||!fresh(v.attitude_support_us,now,50000)||!fresh(v.range_support_us,now,150000))return false;
    }
    if(o.planar){const auto& p=*o.planar;
        if(!nonzero(c.model_sha256[2])||!nonzero(c.model_sha256[3])||!nonzero(c.initial_prior_sha256)||
           !valid(p.mean_velocity_mps[0])||!valid(p.mean_velocity_mps[1]))return false;
        for(size_t r=0;r<4;++r)if(!stamp(c,p.support[r],r,o.evaluated_us))return false;
        const auto& flow=p.support[3];
        if(flow.earliest_end_us<=flow.integration_us||p.earliest_start_us!=flow.earliest_end_us-flow.integration_us||p.latest_end_us!=flow.latest_end_us||
           p.oldest_fast_us!=std::min({p.support[1].earliest_end_us,p.support[2].earliest_end_us,p.earliest_start_us})||
           p.oldest_range_us!=p.support[0].earliest_end_us||!fresh(p.oldest_fast_us,now,50000)||!fresh(p.oldest_range_us,now,150000))return false;
    }
    return true;
}
} // namespace hexapod::native_set_observation

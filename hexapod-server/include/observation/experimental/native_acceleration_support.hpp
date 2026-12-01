#pragma once
// Test-local multi-support proof. Retain every original projector result;
// never publish their intersection as though it came from one new sample.
#include "native_exposure_transport.hpp"
#include "observation/native_history.hpp"

namespace practical_native::experimental {
struct AccelerationSupportSpan {
    std::array<NativeAccelerationObservation,4> premises{};
    size_t count{};PhysicalError error{PhysicalError::Prerequisite};bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
struct AccelerationIntersection {
    std::array<NativeEnclosure,3> bounds{};PhysicalError error{PhysicalError::Prerequisite};bool available{};
};
inline AccelerationIntersection intersectAccelerationSupport(const Descriptor& d,const AccelerationSupportSpan& span,
    const Hash& inertial,const Hash& temporal,const NativeGeometryProfile& model,uint64_t now,bool planar_constraint){
    using namespace geometry_detail;AccelerationIntersection out;
    const auto reject=[&](PhysicalError x){out.error=x;return out;};
    if(!span.available||span.error!=PhysicalError::None||!span.count||span.count>4)return reject(PhysicalError::InvalidInput);
    if(!assessNativeOutput(d,NativeOutput::AccelerationObservation).prerequisites_supported)return out;
    if(!physical_detail::supported(model.evidence)||!physical_detail::modelIdentity(d,model,NativeOutput::AccelerationObservation)||
        !nonzero(inertial)||!nonzero(temporal))return reject(PhysicalError::ModelMismatch);
    if(planar_constraint&&(!std::isfinite(model.planar_acceleration_bound_mps2)||model.planar_acceleration_bound_mps2<0))return reject(PhysicalError::InvalidInput);
    const auto& first=span.premises[0];
    for(size_t k=0;k<span.count;++k){const auto& p=span.premises[k];
        if(!p.available||p.error!=PhysicalError::None||p.epoch!=d.source_epoch||p.geometry_sha256!=model.evidence.artifact_sha256||
            p.inertial_sha256!=inertial||p.temporal_sha256!=temporal)return reject(PhysicalError::Identity);
        if(!p.earliest_us||p.latest_us<=p.earliest_us||p.earliest_us!=first.earliest_us||p.latest_us!=first.latest_us||
            p.latest_us>p.evaluated_us||p.evaluated_us>now)return reject(PhysicalError::InvalidInput);
        for(size_t role=0;role<2;++role){if(!nativeStamp(d,p.evidence[role],role+1,p.epoch,now))return reject(PhysicalError::Identity);
            if(now-p.evidence[role].earliest_end_us>50000)return reject(PhysicalError::Stale);}
        for(size_t j=0;j<k;++j)if(sameTiming(p.evidence[0],span.premises[j].evidence[0])&&sameTiming(p.evidence[1],span.premises[j].evidence[1]))
            return reject(PhysicalError::Identity);
        for(size_t axis=0;axis<3;++axis){if(!valid(p.acceleration_local_mps2[axis]))return reject(PhysicalError::InvalidInput);
            out.bounds[axis]=k?exposure_detail::intersect(out.bounds[axis],p.acceleration_local_mps2[axis]):p.acceleration_local_mps2[axis];}
    }
    if(planar_constraint)for(size_t k=0;k<2;++k)out.bounds[k]=exposure_detail::intersect(out.bounds[k],{-model.planar_acceleration_bound_mps2,model.planar_acceleration_bound_mps2});
    for(const auto x:out.bounds)if(!valid(x))return reject(PhysicalError::GeometryDomain);
    out.available=true;out.error=PhysicalError::None;return out;
}
template<size_t Capacity> inline AccelerationSupportSpan buildAccelerationSupport(const Descriptor& d,const NativeHistory<Capacity>& history,
    uint64_t now,uint64_t start,uint64_t end,const TemporalMotionBounds& temporal,const NativeGeometryProfile& geometry,const NativeInertialProfile& inertial){
    AccelerationSupportSpan out;std::array<std::array<HistorySample,2>,2> chosen{};std::array<size_t,2> counts{};
    for(size_t role=0;role<2;++role){std::array<std::pair<uint64_t,size_t>,Capacity> order{};size_t count=0;
        for(size_t k=0;k<history.count(role+1);++k){const auto p=*history.at(role+1,k);
            if(p.timing.latest_end_us>now||now-p.timing.earliest_end_us>50000)continue;
            order[count++]={physical_detail::separation(p.timing,start,end),k};}
        std::sort(order.begin(),order.begin()+count);counts[role]=std::min(size_t(2),count);
        if(!counts[role]){out.error=PhysicalError::Stale;return out;}
        for(size_t k=0;k<counts[role];++k)chosen[role][k]=*history.at(role+1,order[k].second);
    }
    for(size_t raw=0;raw<counts[0];++raw)for(size_t attitude=0;attitude<counts[1];++attitude){
        const auto p=projectNativeAcceleration(d,chosen[0][raw],chosen[1][attitude],d.source_epoch,now,start,end,temporal,geometry,inertial);
        if(!p.available){out.error=p.error;return out;}out.premises[out.count++]=p;}
    out.available=true;out.error=PhysicalError::None;return out;
}
// Consume complete witnesses before making an INTERNAL numerical intersection.
// There is no public conversion to a falsely single-sample observation. Shared
// errors remain in every premise; intersection is not independent averaging.
inline TransportedVelocity solveWithAccelerationSupport(const Descriptor& d,const ExposureMean& flow,const Hash& inertial,
    const NativeGeometryProfile& model,const std::array<NativeEnclosure,2>& angle,std::span<const DeclaredFlowGeometrySpan> geometry,
    std::span<const AccelerationSupportSpan> support,uint64_t now,bool planar_constraint,bool contract_linear_system){
    TransportedVelocity invalid;invalid.original_flow=flow.flow;invalid.at_us=now;invalid.error=TransportError::Invalid;
    if(support.empty()||support.size()>64)return invalid;
    std::array<NativeAccelerationObservation,64> numerical{};
    for(size_t k=0;k<support.size();++k){const auto result=intersectAccelerationSupport(d,support[k],inertial,flow.temporal_sha256,model,now,planar_constraint);
        if(!result.available)return invalid;
        numerical[k]=support[k].premises[0];numerical[k].acceleration_local_mps2=result.bounds;}
    return solveIntegratedPointFlow(d,flow,inertial,angle,geometry,std::span<const NativeAccelerationObservation>{numerical.data(),support.size()},now,contract_linear_system);
}
} // namespace practical_native::experimental

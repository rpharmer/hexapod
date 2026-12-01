#pragma once
// Offline algebra boundary only. A budget is a necessary equation supplied
// by the existing point pipeline, NOT a new sensor or admission certificate.
#include "observation/experimental/native_exposure_transport.hpp"
namespace native_point_delayed {
namespace n=practical_native;namespace e=n::experimental;
struct Endpoint {
    std::array<n::NativeEnclosure,2> velocity_mps{};
    hexapod_bridge::timing::Evidence original_flow{};
    uint64_t estimate_earliest_us{},estimate_latest_us{},analysis_us{};
    bool available{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
inline Endpoint solve(const e::TransportedVelocity& point_result){
    using namespace n::geometry_detail;Endpoint out;
    const auto& flow=point_result.original_flow;const auto& b=point_result.algebra_budget;
    if(!point_result.available||point_result.error!=e::TransportError::None||!b.available||
       !hexapod_bridge::timing::valid(flow)||flow.role!=hexapod_bridge::timing::Role::Flow||
       flow.basis!=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified||!flow.integration_us||
       flow.latest_end_us>point_result.at_us||point_result.at_us-(flow.earliest_end_us-flow.integration_us)>50000)return out;
    for(const auto x:b.matrix)if(!valid(x))return out;
    std::array<Interval,2> rhs{};
    for(size_t k=0;k<2;++k){
        for(const auto x:{b.angle[k],b.offset[k],b.motion[k],b.after[k],point_result.local_velocity_mps[k]})if(!valid(x))return out;
        rhs[k]=b.angle[k]-b.offset[k]+b.motion[k];}
    const auto& a=b.matrix;const auto det=a[0]*a[3]-a[1]*a[2];
    if(!valid(det)||(det.lower<=0&&det.upper>=0))return out;
    std::array<Interval,2> endpoint{(a[3]*rhs[0]-a[1]*rhs[1])/det,(a[0]*rhs[1]-a[2]*rhs[0])/det};
    endpoint=e::exposure_detail::contractLinearSystem(a,rhs,endpoint);
    for(const auto x:endpoint)if(!valid(x))return out;
    // Solve A*v(end)=angle-offset+motion directly. Subtracting the interval
    // "after" from a current enclosure would double-count its uncertainty.
    out.velocity_mps=endpoint;out.original_flow=flow;out.estimate_earliest_us=flow.earliest_end_us;
    out.estimate_latest_us=flow.latest_end_us;out.analysis_us=point_result.at_us;out.available=true;
    return out;
}
inline Endpoint intersectHistory(std::span<const Endpoint> history,double component_acceleration){
    using namespace n::geometry_detail;Endpoint out;
    if(history.empty()||!std::isfinite(component_acceleration)||component_acceleration<0)return out;
    out=history.back();if(!out.available)return {};
    uint64_t previous_sequence=0;
    for(const auto& past:history){
        if(!past.available||past.original_flow.clock_domain!=out.original_flow.clock_domain||past.original_flow.stream!=out.original_flow.stream||
           !hexapod_bridge::timing::valid(past.original_flow)||past.original_flow.sequence<=previous_sequence||
           past.estimate_earliest_us!=past.original_flow.earliest_end_us||past.estimate_latest_us!=past.original_flow.latest_end_us||
           past.estimate_latest_us>out.estimate_latest_us||past.analysis_us>out.analysis_us||past.analysis_us<past.estimate_latest_us)return {};
        previous_sequence=past.original_flow.sequence;
        const auto distance=[](uint64_t a,uint64_t b){return a>b?a-b:b-a;};
        const auto age=std::max(distance(past.estimate_earliest_us,out.estimate_latest_us),distance(past.estimate_latest_us,out.estimate_earliest_us));
        if(age>1000000)return {}; // Offline bounded history only, not an unbounded filter.
        const auto radius=Interval{component_acceleration,component_acceleration}*e::exposure_detail::seconds(age);
        for(size_t k=0;k<2;++k){if(!valid(past.velocity_mps[k]))return {};
            out.velocity_mps[k]=e::exposure_detail::intersect(out.velocity_mps[k],past.velocity_mps[k]+Interval{-radius.upper,radius.upper});
            if(!valid(out.velocity_mps[k]))return {};}
    }
    return out;
}
} // namespace native_point_delayed

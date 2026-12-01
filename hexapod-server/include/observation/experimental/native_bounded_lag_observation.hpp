#pragma once
#include "control/native_set_observation_source.hpp"
#include "utils/observation_worker.hpp"

namespace practical_native::experimental {
namespace lag_transport=hexapod::native_set_observation;
// A range-time measurement, an analysis-time state and an exposure mean are
// different quantities. In particular, the exposure's end is NOT an endpoint
// velocity estimate. This view never supplies a current-state velocity field.
enum class EstimateMeaning:uint8_t {RangeAcquisition,AnalysisState,ExposureMean};
struct EstimateWindow {
    EstimateMeaning meaning{};
    uint64_t start_earliest_us{},start_latest_us{},end_earliest_us{},end_latest_us{};
    uint64_t availability_time_us{},age_lower_us{},age_upper_us{};
};
struct BoundedLagPolicy {
    // Explicit caller limits on the OLDEST contributing estimate time, not
    // permission to relax the source's existing freshness/deadline checks.
    std::array<uint64_t,3> maximum_age_us{};
};
struct BoundedLagObservation {
    lag_transport::Snapshot source{};
    uint64_t observed_at_us{};
    std::array<std::optional<EstimateWindow>,3> windows{};
    static constexpr bool observed_only=true,native_qualified=false,
        uncertainty_qualified=false,control_authority=false;
};
inline std::optional<BoundedLagObservation> boundedLagAt(
    const lag_transport::Snapshot& source,uint64_t now,const BoundedLagPolicy& policy){
    // Same registered clock only. No arrival-time -> acquisition-time coercion,
    // cache renewal, interval shrinkage, prediction or inference happens here.
    if(!lag_transport::validAt(source,now))return {};
    BoundedLagObservation out;out.source=source;out.observed_at_us=now;
    const auto retain=[&](size_t index,EstimateMeaning meaning,uint64_t slo,uint64_t shi,uint64_t elo,uint64_t ehi){
        if(!slo||slo>shi||elo>ehi||slo>elo||shi>ehi||ehi>source.evaluated_us||ehi>now)return false;
        if(!policy.maximum_age_us[index]||now-slo>policy.maximum_age_us[index])return false;
        out.windows[index]=EstimateWindow{meaning,slo,shi,elo,ehi,source.completed_us,now-ehi,now-slo};
        return true;
    };
    if(source.height){const auto& e=source.height->support[0];
        if(!retain(0,EstimateMeaning::RangeAcquisition,e.earliest_end_us,e.latest_end_us,e.earliest_end_us,e.latest_end_us)){
            out.source.height.reset();out.source.reasons[0]=lag_transport::Reason::Stale;}}
    if(source.vertical){const auto t=source.vertical->analysis_us;
        if(!retain(1,EstimateMeaning::AnalysisState,t,t,t,t)){
            out.source.vertical.reset();out.source.reasons[1]=lag_transport::Reason::Stale;}}
    if(source.planar){const auto& e=source.planar->support[3];
        if(!retain(2,EstimateMeaning::ExposureMean,e.earliest_end_us-e.integration_us,e.latest_end_us-e.integration_us,e.earliest_end_us,e.latest_end_us)){
            out.source.planar.reset();out.source.reasons[2]=lag_transport::Reason::Stale;}}
    return out;
}
// Adapts the existing owned, nonblocking observation cache. No second worker,
// runtime factory, hardware reader, control callback or wire change is added.
inline std::optional<BoundedLagObservation> boundedLagSnapshot(
    telemetry::INativeSetObservationSource& source,const server_shadow::WorkerClock& clock,const BoundedLagPolicy& policy)noexcept{
    if(!clock.read)return {};
    const auto snapshot=source.snapshot();
    // Read AFTER snapshot(): a real source may stamp sampled_us while copying
    // its cache. A caller's pre-call time would then falsely look regressed.
    return snapshot?boundedLagAt(*snapshot,clock.now(),policy):std::nullopt;
}
} // namespace practical_native::experimental

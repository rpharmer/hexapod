#pragma once
#include "native_vertical_provider.hpp"
#include "native_history_worker.hpp"

namespace practical_native {
enum class NativeEvaluationSchedule:uint8_t {EveryArrival,AnalysisTickAndFlow};
struct NativeEstimatorModel {
    Descriptor descriptor{};TemporalMotionBounds temporal{};NativeGeometryProfile geometry{};
    NativeInertialProfile inertial{};NativeVerticalSettings vertical{};
    // Explicit analysis scheduler only; admission and source faults are never
    // batched away. Default preserves the older per-arrival software API.
    NativeEvaluationSchedule schedule{NativeEvaluationSchedule::EveryArrival};
};
struct NativeEstimatorView {
    NativeHeightObservation height{};
    NativeVerticalView vertical{};
    NativeGeometryObservation flow{};
    HistoryStatistics history{};
    uint64_t evaluated_us{},flow_sequence{};bool new_flow_evidence{};
    static constexpr bool control_authority=false,native_qualified=false,uncertainty_qualified=false;
};
// Integrated software path only. No runtime/source factory registration, wire
// fields, active RobotState, motor callbacks, posterior mean or confidence claim.
class NativeEstimatorPipeline {
public:
    explicit NativeEstimatorPipeline(NativeEstimatorModel model):model_(model),history_(model.descriptor,HistoryAdmission::IdentityOnly),vertical_(model.vertical),
        analysis_origin_(model.vertical.initial.time_us){
        const auto& d=model.descriptor;const auto& v=model.vertical;
        if(uint8_t(model.schedule)>1||d.profile_revision!=v.descriptor.profile_revision||d.source_epoch!=v.descriptor.source_epoch||d.clock_domain!=v.descriptor.clock_domain||d.streams!=v.descriptor.streams||
           v.geometry_sha256!=model.geometry.evidence.artifact_sha256||v.temporal_sha256!=model.temporal.evidence.artifact_sha256||v.inertial_sha256!=model.inertial.evidence.artifact_sha256)sourceFault();
    }
    void sourceFault(){faulted_=true;history_.sourceFault();vertical_.sourceFault();}
    NativeEstimatorView process(const async::Input& input,uint64_t original_host_us,uint64_t now){
        NativeEstimatorView out;out.evaluated_us=now;
        if(faulted_||!original_host_us||now<original_host_us||now<last_now_||input.epoch!=model_.descriptor.source_epoch||uint8_t(input.kind)>2){sourceFault();out.vertical.status=VerticalStatus::SourceFault;return out;}
        last_now_=now;
        if(input.kind==async::Kind::SourceFault){sourceFault();out.vertical.status=VerticalStatus::SourceFault;return out;}
        if(input.kind==async::Kind::Evidence){
            const auto role=historyRole(input.sample.timing.role);
            if(!role||!nativeStamp(model_.descriptor,input.sample.timing,*role,input.epoch,original_host_us)){sourceFault();out.vertical.status=VerticalStatus::SourceFault;return out;}
            if(original_host_us-input.sample.timing.earliest_end_us<=(*role==0?150000:50000)){
                const auto inserted=history_.insert(input.sample,input.epoch,original_host_us);
                if(inserted!=HistoryError::None&&inserted!=HistoryError::Evicted&&inserted!=HistoryError::NotConfigured){sourceFault();out.vertical.status=VerticalStatus::SourceFault;return out;}}
        }
        // Preserve every original packet and validate it immediately, but do
        // not recompute the whole replay several times inside one analysis
        // period. A zero evaluation timestamp means admission only: workers
        // must NOT publish it or refresh an earlier result's timestamps.
        // Flow arrivals also evaluate immediately: delaying them until after
        // the next tick could exhaust the unchanged 50 ms whole-exposure age.
        if(model_.schedule==NativeEvaluationSchedule::AnalysisTickAndFlow&&input.kind==async::Kind::Evidence&&
           input.sample.timing.role!=hexapod_bridge::timing::Role::Flow)return {};
        for(size_t r=0;r<history_.count(0);++r){const auto range=history_.at(0,r);
            const auto attitude=history_.closest(2,range->timing.earliest_end_us,range->timing.latest_end_us);
            if(attitude){const auto value=projectNativeHeight(model_.descriptor,*range,*attitude,input.epoch,now,model_.temporal,model_.geometry,EvidenceUse::RetainedHistory);
                if(r+1==history_.count(0))out.height=value;
                if(value.available)vertical_.addHeight(value,now);}}
        // Arrival times are NOT numerical integration grid points. Otherwise
        // staggered raw/quaternion packets create permanently missing startup
        // spans and >32 proofs per lag. Canonically fill/revise fixed 10 ms
        // intervals, plus the current partial tail, using original source times.
        const auto replay_start=vertical_.replayStart();
        if(analysis_origin_&&replay_start>=analysis_origin_&&now>=replay_start){
            uint64_t start=analysis_origin_+(replay_start-analysis_origin_)/NativeVerticalProvider::kStepUs*NativeVerticalProvider::kStepUs;
            for(size_t count=0;start<now&&count<64;++count){
                const uint64_t end=std::min(now,start+NativeVerticalProvider::kStepUs);
                bool existing=false;
                for(size_t k=0;k<vertical_.accelerationCount();++k){const auto span=*vertical_.accelerationSpan(k);existing=existing||(span[0]==start&&span[1]==end);}
                if(end>replay_start){const auto raw=history_.closest(1,start,end),attitude=history_.closest(2,start,end);
                    const auto use=existing?EvidenceUse::RetainedHistory:EvidenceUse::CurrentObservation;
                    if(raw&&attitude){const auto proof=projectNativeAcceleration(model_.descriptor,*raw,*attitude,input.epoch,now,start,end,model_.temporal,model_.geometry,model_.inertial,use);
                        if(proof.available)vertical_.addAcceleration(proof,now,use);}}
                start=end;
            }
        }
        out.vertical=vertical_.advance(now);out.history=history_.statistics();
        const auto flow_history=history_.query(now,model_.temporal);
        if(flow_history.available&&out.vertical.available){const auto& span=flow_history.intervals;
            const auto velocity=vertical_.exposure(span.exposure_earliest_start_us,span.exposure_latest_end_us,now);
            const auto height=vertical_.exposureHeight(span.exposure_earliest_start_us,span.exposure_latest_end_us,now);
            out.flow=projectNativeGeometry(model_.descriptor,flow_history,model_.geometry,velocity,&height);
            out.flow_sequence=flow_history.flow_sequence;out.new_flow_evidence=out.flow.available&&out.flow_sequence!=last_flow_;
            if(out.flow.available)last_flow_=out.flow_sequence;
        }
        return out;
    }
private:
    const NativeEstimatorModel model_;NativeHistory<32> history_;NativeVerticalProvider vertical_;
    uint64_t analysis_origin_{},last_now_{},last_flow_{};bool faulted_{};
};
} // namespace practical_native

#pragma once
#include "relative_navigation_conditional_trajectory.hpp"
#include "utils/observation_worker.hpp"
#include "utils/observation_session.hpp"
#include <cstdio>

namespace test_local::relative_navigation::conditional_likelihood {
// Restricted observation/replay adapter only. Real receipt-time observations
// do not supply this model's known gyro/geometry/acquisition/noise contract.
struct ShadowEvent {
    enum class Kind { Plan, Prediction, Observation } kind{Kind::Prediction};
    ExposureKnot knot{};TrajectoryRecord observation{};
    uint64_t epoch{},stream{},calibration_revision{};
    std::array<CaptureSlot,4> slots{};size_t slot_count{};
};
struct ShadowPayload {
    std::array<double,6> mean{};
    std::array<std::array<double,6>,6> covariance{};
    std::array<double,9> gain_probability{};
    std::array<uint64_t,6> recent_sequences{};
    std::array<double,6> recent_fault_probability{};
    uint64_t epoch{},stream{},calibration_revision{},pose_time_us{},gyro_sequence{},flow_sequence{},moment_merges{},factor_applications{},cached_updates{},canonical_updates{};
    size_t components{},knots{},recent_count{};
    bool approximate_uncertified{true},confidence_qualified{},control_qualified{},event_error_certificate_available{};
    std::array<char,80> model_reason{};
};
template<size_t Capacity=16>using ShadowWorker=server_shadow::ObservationWorker<ShadowEvent,ShadowPayload,Capacity>;
enum class ShadowCaptureMode { FixedWindow, OrderedPerRecord };

template<size_t Capacity=16>
class ShadowProcessor final : public server_shadow::ReplayableObservationProcessor<ShadowEvent,ShadowPayload,Capacity> {
    ConditionalTrajectory filter_;
    const ShadowCaptureMode capture_mode_;const uint64_t calibration_revision_;
    struct PendingCapture {CaptureSlot slot{};TrajectoryRecord record{};bool received{};};
    std::array<PendingCapture,8> captures_{};size_t capture_count_{};
    std::array<TrajectoryRecord,8> committed_{};size_t committed_count_{},committed_next_{};
    uint64_t capture_stream_{},last_declared_sequence_{},last_declared_end_{},last_evidence_sequence_{};
    static bool identical(const TrajectoryRecord& a,const TrajectoryRecord& b){
        Record x,y;x.packet=a.packet;y.packet=b.packet;x.evidence=a.evidence;y.evidence=b.evidence;
        x.exogenous_missing_qualified=a.exogenous_missing_qualified;y.exogenous_missing_qualified=b.exogenous_missing_qualified;
        x.guard_rejected=a.guard_rejected;y.guard_rejected=b.guard_rejected;return sameRecord(x,y);
    }
    bool declareCapture(const ShadowEvent& e){
        if(e.slot_count!=1||e.epoch!=1||!e.stream||e.calibration_revision!=calibration_revision_||
            (capture_stream_&&e.stream!=capture_stream_)||capture_count_==captures_.size())return false;
        const auto& s=e.slots[0];
        if(!s.sequence||!s.start_us||s.end_us<=s.start_us||s.end_us-s.start_us>40000||
            s.sequence<=last_declared_sequence_||s.end_us<=last_declared_end_)return false;
        captures_[capture_count_++]={s,{},false};capture_stream_=e.stream;
        last_declared_sequence_=s.sequence;last_declared_end_=s.end_us;return true;
    }
    bool receiveCapture(const TrajectoryRecord& record,uint64_t host_us,std::stop_token stop){
        const auto& p=record.packet;
        if(!capture_stream_||p.stream!=capture_stream_||p.calibration_revision!=calibration_revision_||
            p.arrival_us<p.end_us||p.arrival_us>host_us)return false;
        for(size_t i=0;i<committed_count_;++i)if(committed_[i].packet.sequence==p.sequence)return identical(committed_[i],record);
        size_t at=0;while(at<capture_count_&&captures_[at].slot.sequence!=p.sequence)++at;
        if(at==capture_count_)return false;
        auto& c=captures_[at];if(c.slot.start_us!=p.start_us||c.slot.end_us!=p.end_us)return false;
        if(c.received)return identical(c.record,record);
        if(record.evidence==Evidence::RawRetained){
            if(!p.interval_qualified||!p.independent_camera_noise||!positiveNoise(p.camera_noise))return false;
            for(double value:p.mean_rate)if(!std::isfinite(value))return false;
        }else if(record.evidence!=Evidence::ExogenousMissing||!record.exogenous_missing_qualified||record.guard_rejected)return false;
        c.record=record;c.received=true;
        // Commit only a complete, predeclared prefix. Holding does not alter
        // receipt/acquisition times or convert a missing record into evidence.
        while(capture_count_&&captures_[0].received){
            if(stop.stop_requested())return true;
            const auto next=captures_[0];CapturePlan plan;plan.epoch=1;plan.stream=capture_stream_;plan.calibration_revision=calibration_revision_;
            plan.slots.push_back(next.slot);
            if(!filter_.beginWindow(plan)||!filter_.update(next.record,host_us))return false;
            if(next.record.evidence==Evidence::RawRetained)last_evidence_sequence_=next.record.packet.sequence;
            committed_[committed_next_]=next.record;committed_next_=(committed_next_+1)%committed_.size();
            committed_count_=std::min(committed_.size(),committed_count_+1);
            for(size_t i=1;i<capture_count_;++i)captures_[i-1]=captures_[i];
            --capture_count_;
        }
        return true;
    }
public:
    const ConditionalTrajectory& modelAudit()const{return filter_;}
    std::unique_ptr<server_shadow::ReplayableObservationProcessor<ShadowEvent,ShadowPayload,Capacity>> cloneCheckpoint()const override{
        return std::make_unique<ShadowProcessor>(*this);
    }
    ShadowProcessor(TrajectorySettings settings,const ExposureKnot& initial,const std::vector<Node>& prior,
        ShadowCaptureMode capture_mode=ShadowCaptureMode::FixedWindow):filter_(settings),capture_mode_(capture_mode),calibration_revision_(initial.calibration_revision){
        if((capture_mode!=ShadowCaptureMode::FixedWindow&&capture_mode!=ShadowCaptureMode::OrderedPerRecord)||
            !settings.approximate_fixed_lag||prior.size()>9||!filter_.start(initial,prior))
            throw std::invalid_argument("shadow requires declared approximate finite-prior model");
    }
    typename ShadowWorker<Capacity>::Processed process(const ShadowEvent& e,uint64_t host_us,std::stop_token stop)override{
        typename ShadowWorker<Capacity>::Processed out;if(stop.stop_requested())return out;
        switch(e.kind){
        case ShadowEvent::Kind::Plan:{
            if(capture_mode_==ShadowCaptureMode::OrderedPerRecord){out.accepted=declareCapture(e);break;}
            if(!e.slot_count||e.slot_count>e.slots.size()){out.accepted=false;return out;}
            CapturePlan plan;plan.epoch=e.epoch;plan.stream=e.stream;plan.calibration_revision=e.calibration_revision;
            plan.slots.assign(e.slots.begin(),e.slots.begin()+e.slot_count);out.accepted=filter_.beginWindow(plan);break;}
        case ShadowEvent::Kind::Prediction:out.accepted=filter_.predict(e.knot);break;
        case ShadowEvent::Kind::Observation:
            if(capture_mode_==ShadowCaptureMode::OrderedPerRecord)out.accepted=receiveCapture(e.observation,host_us,stop);
            else{out.accepted=filter_.update(e.observation,host_us);
                if(out.accepted&&e.observation.evidence==Evidence::RawRetained)last_evidence_sequence_=std::max(last_evidence_sequence_,e.observation.packet.sequence);}
            break;
        default:out.accepted=false;break;
        }
        if(!out.accepted||stop.stop_requested()||(capture_mode_==ShadowCaptureMode::OrderedPerRecord&&capture_count_))return out;
        const auto p=filter_.posterior(host_us);if(!p.computed)return out;
        if(!p.approximate_uncertified||p.confidence_qualified||p.control_qualified||std::isfinite(p.approximation_error_upper)){
            out.accepted=false;return out;
        }
        auto& value=out.value;const auto& state=filter_.audit();const auto& d=filter_.diagnostics();
        value.epoch=p.epoch;value.stream=p.stream;value.calibration_revision=p.calibration_revision;
        value.pose_time_us=state.knots.back().input.acquisition_us;value.gyro_sequence=state.knots.back().input.sequence;
        value.flow_sequence=last_evidence_sequence_;
        value.components=state.components.size();value.knots=state.knots.size();value.moment_merges=d.moment_merges;value.factor_applications=d.factor_applications;
        value.cached_updates=d.cached_updates;value.canonical_updates=d.canonical_updates;
        value.recent_count=state.recent_raw_sequences.size();
        std::copy(state.recent_raw_sequences.begin(),state.recent_raw_sequences.end(),value.recent_sequences.begin());
        for(const auto& c:state.components){const double w=std::exp(c.log_weight);const size_t first=c.mean.size()-6;
            value.gain_probability[c.node]+=w;
            for(size_t i=0;i<6;++i)value.mean[i]+=w*c.mean[first+i];
            for(size_t i=0;i<value.recent_count;++i)if(c.recent_faults&(1U<<(value.recent_count-1-i)))value.recent_fault_probability[i]+=w;
        }
        for(const auto& c:state.components){const double w=std::exp(c.log_weight);const size_t first=c.mean.size()-6;
            for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)value.covariance[i][j]+=w*(c.covariance[first+i][first+j]+
                (c.mean[first+i]-value.mean[i])*(c.mean[first+j]-value.mean[j]));}
        for(double x:value.mean)if(!std::isfinite(x)){out.accepted=false;return out;}
        if(!detail::covariancePsd(value.covariance,6)){out.accepted=false;return out;}
        std::snprintf(value.model_reason.data(),value.model_reason.size(),"%s",p.reason.c_str());
        out.computed=true;out.last_evidence_us=p.last_acquisition_us;return out;
    }
};
inline ShadowEvent shadowPlan(const CapturePlan& p){
    if(p.slots.empty()||p.slots.size()>4)throw std::invalid_argument("shadow capture plan bound");
    ShadowEvent e;e.kind=ShadowEvent::Kind::Plan;e.epoch=p.epoch;e.stream=p.stream;e.calibration_revision=p.calibration_revision;
    e.slot_count=p.slots.size();std::copy(p.slots.begin(),p.slots.end(),e.slots.begin());return e;
}
inline ShadowEvent shadowPrediction(const ExposureKnot& k){ShadowEvent e;e.kind=ShadowEvent::Kind::Prediction;e.knot=k;return e;}
inline ShadowEvent shadowObservation(const TrajectoryRecord& r){ShadowEvent e;e.kind=ShadowEvent::Kind::Observation;e.observation=r;return e;}
} // namespace test_local::relative_navigation::conditional_likelihood

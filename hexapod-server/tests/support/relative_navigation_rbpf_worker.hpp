#pragma once
#include "relative_navigation_nonlinear_rbpf_session.hpp"
#include "utils/observation_worker.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Synthetic/prequalified observation-only adapter. No hardware/RobotRuntime or
// inferred acquisition-time/noise contract is supplied by this test interface.
struct RbpfWindowEvent {
    BoundaryIdentity identity{};std::array<ExposureKnot,2> knots{};
    std::array<TrajectoryRecord,2> records{};std::array<CaptureSlot,2> captures{};
    bool pending_complete{};size_t pending_count{};std::array<CaptureSlot,16> pending{};
};
struct RbpfWorkerPayload {
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
    uint64_t epoch{},stream{},calibration_revision{},pose_time_us{},flow_sequence{},committed_windows{};
    size_t conditional_components{};bool approximate_uncertified{true},confidence_qualified{},control_qualified{};
};
template<size_t Capacity=4>class RbpfObservationWorker {
    using Core=server_shadow::ObservationWorker<RbpfWindowEvent,RbpfWorkerPayload,Capacity>;
    const BoundaryIdentity identity_;std::atomic<bool> identity_fenced_{};Core worker_;
public:
    using Processor=typename Core::Processor;using Processed=typename Core::Processed;
    using View=typename Core::View;using Statistics=typename Core::Statistics;
    explicit RbpfObservationWorker(std::unique_ptr<Processor> processor,server_shadow::WorkerSettings settings={},BoundaryIdentity identity={1,2,7}):
        identity_(identity),worker_(std::move(processor),settings){
        if(!identity.epoch||!identity.stream||!identity.calibration_revision)throw std::invalid_argument("RBPF worker identity");}
    server_shadow::Submission submit(const RbpfWindowEvent& event,uint64_t host){
        if(identity_fenced_.load())return server_shadow::Submission::Faulted;
        if(event.identity.epoch!=identity_.epoch||event.identity.stream!=identity_.stream||event.identity.calibration_revision!=identity_.calibration_revision){
            identity_fenced_.store(true);worker_.requestStop();return server_shadow::Submission::Faulted;}
        return worker_.submit(event,host);
    }
    View trySnapshot(){View out;
        if(!identity_fenced_.load())out=worker_.trySnapshot();
        if(identity_fenced_.load()){out={};out.reason=server_shadow::WorkerReason::SourceFault;}
        return out;
    }
    bool retryPending(){return !identity_fenced_.load()&&worker_.retryPending();}
    void requestStop()noexcept{worker_.requestStop();}void join(){worker_.join();}
    Statistics statistics()const{return worker_.statistics();}
    bool identityFenced()const{return identity_fenced_.load();}
    // This instance is ONE source generation. There is deliberately no reset
    // or in-place prior redraw. A new generation needs an explicit new owner.
};
template<size_t Capacity=4>class RbpfWindowProcessor final:public RbpfObservationWorker<Capacity>::Processor {
    CompactNonlinearRbpfSession session_;uint64_t last_raw_{};
    std::atomic<uint64_t> commits_{},refusals_{},summaries_{};
public:
    using Result=typename RbpfObservationWorker<Capacity>::Processed;
    RbpfWindowProcessor(const std::vector<SharedInputScenario>& prior,const ExposureKnot& initial,BoundaryIdentity identity,uint64_t stream_seed,size_t workers=6,unsigned analytic_labels=2):session_(true,workers,analytic_labels){
        if(!session_.start(prior,initial,identity,stream_seed))throw std::invalid_argument("invalid RBPF shadow model");
    }
    Result process(const RbpfWindowEvent& event,uint64_t original_host,std::stop_token stop)override{
        if(stop.stop_requested())return {};
        if(event.pending_count>16||(!event.pending_complete&&event.pending_count))return {false};
        CapturePlan plan;plan.epoch=event.identity.epoch;plan.stream=event.identity.stream;plan.calibration_revision=event.identity.calibration_revision;
        plan.slots.assign(event.captures.begin(),event.captures.end());
        CompactNonlinearRbpfSession::Frontier frontier;frontier.complete=event.pending_complete;
        for(size_t begin=0;begin<event.pending_count;begin+=4){auto pending=plan;
            pending.slots.assign(event.pending.begin()+begin,event.pending.begin()+std::min(begin+4,event.pending_count));frontier.unconsumed.push_back(std::move(pending));}
        const std::vector<ExposureKnot> knots(event.knots.begin(),event.knots.end());
        const std::vector<TrajectoryRecord> records(event.records.begin(),event.records.end());
        const auto update=session_.admit(plan,knots,records,original_host,event.pending_complete?&frontier:nullptr,stop);
        if(stop.stop_requested())return {};
        if(!update.committed){++refusals_;return {false};}
        ++commits_;for(const auto& record:records)if(record.evidence==Evidence::RawRetained)last_raw_=std::max(last_raw_,record.packet.end_us);
        CompactRbpfPosterior posterior;
        if(!session_.diagnosticPosterior(posterior)){++refusals_;return {false};}++summaries_;
        if(stop.stop_requested())return {};
        Result result;result.computed=last_raw_!=0;result.last_evidence_us=last_raw_;
        result.value.mean=posterior.mean;result.value.covariance=posterior.covariance;
        result.value.epoch=event.identity.epoch;result.value.stream=event.identity.stream;result.value.calibration_revision=event.identity.calibration_revision;
        result.value.pose_time_us=event.knots.back().acquisition_us;result.value.flow_sequence=event.records.back().packet.sequence;
        result.value.committed_windows=session_.committedWindows();result.value.conditional_components=posterior.parts.size();
        // `computed` here means numerical, NOT publishable. ObservationWorker
        // is the sole publication gate on this path, accounting for ORIGINAL
        // admission, queue wait, processing and summary at completion/snapshot.
        // Payload intentionally exposes only full moments, not the mixture CDF.
        return result;
    }
    uint64_t commits()const{return commits_.load();}uint64_t refusals()const{return refusals_.load();}uint64_t summaries()const{return summaries_.load();}
    // Lifecycle-owner diagnostics only, AFTER joining the observation worker.
    const CompactNonlinearRbpfSession& joinedSession()const{return session_;}
};
inline RbpfWindowEvent rbpfWindowEvent(const shared_coverage::Fixture& fixture,unsigned end,uint64_t time_offset=0){
    RbpfWindowEvent event;const auto plan=shared_coverage::plan(end),future=shared_coverage::plan(end+2);
    event.identity={plan.epoch,plan.stream,plan.calibration_revision};event.pending_complete=true;event.pending_count=2;
    for(size_t i=0;i<2;++i){event.knots[i]=shared_coverage::nominal(end-1+i);event.records[i]=fixture.records.at(end-2+i);
        event.captures[i]=plan.slots[i];event.pending[i]=future.slots[i];
        event.knots[i].acquisition_us+=time_offset;event.records[i].packet.start_us+=time_offset;
        event.records[i].packet.end_us+=time_offset;event.records[i].packet.arrival_us+=time_offset;
        event.captures[i].start_us+=time_offset;event.captures[i].end_us+=time_offset;
        event.pending[i].start_us+=time_offset;event.pending[i].end_us+=time_offset;}
    return event;
}
} // namespace test_local::relative_navigation::conditional_likelihood

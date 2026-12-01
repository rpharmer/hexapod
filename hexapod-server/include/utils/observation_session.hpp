#pragma once
#include "utils/observation_session_health.hpp"
#include <algorithm>
#include <shared_mutex>

namespace server_shadow {
struct SessionSettings {
    bool enabled{false};SessionSource source{SessionSource::None};uint64_t manifest_id{};
    WorkerSettings worker{};
};
enum class CheckpointResult { Advanced, Busy, Faulted, Disabled, Unavailable };
enum class RecoveryResult { Recovered, NotNeeded, Rejected, Disabled };
template<class Event,class Payload,size_t QueueCapacity=16>
class ReplayableObservationProcessor:public ObservationWorker<Event,Payload,QueueCapacity>::Processor {
public:
    // Quiescent clone of complete owned model/capture state; no prior redraw.
    virtual std::unique_ptr<ReplayableObservationProcessor> cloneCheckpoint()const=0;
};

// Server-side, observation-only lifecycle boundary. Replay cannot create lost
// source data: it repairs only worker-queue loss retained in this separate log.
// The single producer must PAUSE during checkpoint/recovery/stop. Those are
// joining/allocating management operations, never control-loop operations.
template<class Event,class Payload,size_t JournalCapacity=256,size_t QueueCapacity=16>
class ObservationSession final:public IObservationSessionHealthSource {
    static_assert(JournalCapacity>=1&&JournalCapacity<=4096);
public:
    using Worker=ObservationWorker<Event,Payload,QueueCapacity>;
    using ReplayableProcessor=ReplayableObservationProcessor<Event,Payload,QueueCapacity>;
    explicit ObservationSession(SessionSettings settings,std::unique_ptr<ReplayableProcessor> initial={})
        :settings_(settings){
        if(!settings_.enabled)return;
        if(!initial||!settings_.manifest_id||(settings_.source!=SessionSource::Synthetic&&settings_.source!=SessionSource::QualifiedReplay))
            throw std::invalid_argument("shadow session requires a declared synthetic/replay manifest; live input unsupported");
        checkpoint_=initial->cloneCheckpoint();
        if(!checkpoint_)throw std::invalid_argument("shadow processor requires a complete checkpoint");
        launch(std::move(initial));
    }
    ~ObservationSession(){stop();}
    ObservationSession(const ObservationSession&)=delete;ObservationSession& operator=(const ObservationSession&)=delete;

    Submission submit(const Event& event,uint64_t host_us){
        return submitImpl(event,host_us,0,false);
    }
    Submission submitRetained(const Event& event,uint64_t host_us,uint64_t original_admitted_us){
        return submitImpl(event,host_us,original_admitted_us,true);
    }
private:
    Submission submitImpl(const Event& event,uint64_t host_us,uint64_t original_admitted_us,bool retained){
        std::shared_lock lock(mutex_,std::try_to_lock);
        if(!lock.owns_lock()){history_lost_.store(true);return Submission::ProducerContention;}
        ProducerGuard producer(producing_);
        if(!producer.held){history_lost_.store(true);return Submission::ProducerContention;}
        if(!settings_.enabled||stopped_)return Submission::Stopped;
        if(history_lost_.load()||fault_!=SessionFault::None){history_lost_.store(true);return Submission::Faulted;}
        const auto terminal=worker_->statistics().terminal;
        if(terminal!=WorkerReason::NoEstimate){fault_=SessionFault::WorkerFault;history_lost_.store(true);return Submission::Faulted;}
        const uint64_t now=settings_.worker.clock.now();
        const uint64_t admitted=retained?original_admitted_us:now;
        if((retained&&(!admitted||admitted>now))||admitted<last_original_admitted_){
            fault_=SessionFault::ClockReversed;history_lost_.store(true);return Submission::Faulted;
        }
        if(!host_us||host_us<last_host_us_||now<last_clock_){fault_=SessionFault::ClockReversed;history_lost_.store(true);return Submission::Faulted;}
        if(journal_size_==JournalCapacity||last_sequence_==std::numeric_limits<uint64_t>::max()){
            fault_=SessionFault::JournalFull;history_lost_.store(true);return Submission::InputLost;
        }
        // Journal FIRST, including the event which the worker cannot retain.
        journal_[journal_size_++]={event,host_us};++last_sequence_;last_host_us_=host_us;last_clock_=now;last_original_admitted_=admitted;
        const auto result=retained?worker_->submitRetained(event,host_us,admitted):worker_->submit(event,host_us);
        if(result==Submission::InputLost||result==Submission::Faulted||result==Submission::ProducerContention)
            fault_=SessionFault::WorkerFault;
        return result;
    }
public:
    bool quiescent(){
        std::shared_lock lock(mutex_,std::try_to_lock);
        if(!lock.owns_lock()||!worker_||stopped_)return false;
        const auto s=worker_->statistics();return s.terminal==WorkerReason::NoEstimate&&s.processed==s.admitted&&!s.queued&&!s.in_flight&&!s.pending_retry;
    }
    bool retryPending(){
        std::shared_lock lock(mutex_,std::try_to_lock);
        return lock.owns_lock()&&settings_.enabled&&!stopped_&&!history_lost_.load()&&fault_==SessionFault::None&&worker_->retryPending();
    }
    typename Worker::View trySnapshot(){
        std::shared_lock lock(mutex_,std::try_to_lock);typename Worker::View view;
        if(!lock.owns_lock()){view.reason=WorkerReason::SnapshotBusy;return view;}
        if(!settings_.enabled||stopped_){view.reason=WorkerReason::Stopped;return view;}
        if(history_lost_.load()){view.reason=WorkerReason::InputLost;return view;}
        if(fault_!=SessionFault::None){view.reason=worker_->statistics().terminal;
            if(view.reason==WorkerReason::NoEstimate)view.reason=WorkerReason::SourceFault;
            return view;}
        view=worker_->trySnapshot();
        if(history_lost_.load()){view={};view.reason=WorkerReason::InputLost;}return view;
    }
    // Explicit notification from the transport/replay source: not repaired by
    // rewinding the worker. A genuinely missing gyro interval is also rejected
    // by the model on replay. Neither case permits resetting calibration priors.
    void noteInputLost()noexcept{history_lost_.store(true,std::memory_order_release);}

    CheckpointResult checkpoint(){
        std::lock_guard lock(mutex_);
        if(!settings_.enabled||stopped_)return CheckpointResult::Disabled;
        if(history_lost_.load()||fault_!=SessionFault::None)return CheckpointResult::Faulted;
        const auto stats=worker_->statistics();
        if(stats.terminal!=WorkerReason::NoEstimate){fault_=SessionFault::WorkerFault;return CheckpointResult::Faulted;}
        if(stats.queued||stats.pending_retry||stats.in_flight||stats.processed!=stats.admitted)return CheckpointResult::Busy;
        worker_->join();
        // Startup/affinity failure may have raced the pre-join statistics read.
        if(worker_->statistics().terminal!=WorkerReason::NoEstimate){fault_=SessionFault::WorkerFault;return CheckpointResult::Faulted;}
        try{
            auto next=active_->cloneCheckpoint();auto resumed=next?next->cloneCheckpoint():nullptr;
            if(!next||!resumed){fault_=SessionFault::CheckpointUnavailable;return CheckpointResult::Unavailable;}
            if(history_lost_.load()){fault_=SessionFault::InputHistoryLost;return CheckpointResult::Faulted;}
            launch(std::move(resumed));checkpoint_=std::move(next);journal_size_=0;checkpoint_sequence_=last_sequence_;++checkpoints_;
            return CheckpointResult::Advanced;
        }catch(...){fault_=SessionFault::LifecycleException;return CheckpointResult::Unavailable;}
    }
    RecoveryResult recover(){
        std::lock_guard lock(mutex_);
        if(!settings_.enabled||stopped_)return RecoveryResult::Disabled;
        const auto stats=worker_->statistics();
        if(history_lost_.load()){++attempts_;++rejected_;fault_=SessionFault::InputHistoryLost;return RecoveryResult::Rejected;}
        if(fault_==SessionFault::None&&stats.terminal==WorkerReason::NoEstimate)return RecoveryResult::NotNeeded;
        ++attempts_;worker_->join();
        const auto joined_terminal=worker_->statistics().terminal;
        // Retain failure accounting across generations; no stale publication is
        // transferred into the new worker, and replay uses ORIGINAL host times.
        try{
            if(joined_terminal==WorkerReason::ClockReversed||fault_==SessionFault::ClockReversed||settings_.worker.clock.now()<last_clock_)
                return rejectRecovery(SessionFault::ClockReversed);
            if(joined_terminal==WorkerReason::SchedulingUnavailable)return rejectRecovery(SessionFault::WorkerFault);
            auto candidate=checkpoint_->cloneCheckpoint();if(!candidate)return rejectRecovery(SessionFault::CheckpointUnavailable);
            for(size_t i=0;i<journal_size_;++i){
                ++replayed_;
                const auto& entry=journal_[i];const auto result=candidate->process(entry.event,entry.host_us,{});
                if(!result.accepted||(result.computed&&(!result.last_evidence_us||result.last_evidence_us>entry.host_us)))
                    return rejectRecovery(SessionFault::ReplayRejected);
            }
            if(history_lost_.load())return rejectRecovery(SessionFault::InputHistoryLost);
            launch(std::move(candidate));fault_=SessionFault::None;++recoveries_;return RecoveryResult::Recovered;
        }catch(...){return rejectRecovery(SessionFault::LifecycleException);}
    }
    void stop(){std::lock_guard lock(mutex_);if(worker_)worker_->join();stopped_=true;}
    SessionHealth snapshotHealth()override{
        std::shared_lock lock(mutex_,std::try_to_lock);SessionHealth h;h.enabled=settings_.enabled;
        h.source=settings_.source;h.manifest_id=settings_.manifest_id;h.journal_capacity=JournalCapacity;
        if(!lock.owns_lock()){h.state=SessionState::Busy;h.history_complete=!history_lost_.load();return h;}
        h.generation=generation_;h.checkpoint_sequence=checkpoint_sequence_;h.last_event_sequence=last_sequence_;
        h.recovery_attempts=attempts_;h.recoveries=recoveries_;h.rejected_recoveries=rejected_;h.checkpoints=checkpoints_;h.replayed_events=replayed_;
        h.journal_size=journal_size_;h.history_complete=!history_lost_.load();h.fault=fault_;
        if(!settings_.enabled)return h;
        auto view=worker_->trySnapshot();const auto stats=worker_->statistics();
        h.worker_reason=view.reason;h.processed=totals_.processed+stats.processed;h.publications=totals_.publications+stats.publications;
        h.overloads=totals_.overloads+stats.overloads;h.lost=totals_.lost+stats.lost;
        h.stale_completions=totals_.stale_completions+stats.stale_completions;
        h.pending_retry=stats.pending_retry;h.affinity_applied=stats.affinity_applied;
        h.max_processing_us=std::max(totals_.max_processing_us,stats.max_processing_us);
        h.result_sequence=view.result_sequence;h.source_time_us=view.source_time_us;h.age_us=view.age_us;
        if(stopped_)h.state=SessionState::Stopped;
        else if(history_lost_.load()||fault_!=SessionFault::None||stats.terminal!=WorkerReason::NoEstimate){
            h.state=SessionState::Faulted;if(history_lost_.load())h.fault=SessionFault::InputHistoryLost;
            else if(h.fault==SessionFault::None)h.fault=SessionFault::WorkerFault;
        }else{h.computed=view.computed;h.state=view.computed?SessionState::Running:SessionState::AwaitingEvidence;}
        return h;
    }
private:
    struct ProducerGuard {std::atomic_flag& flag;bool held;explicit ProducerGuard(std::atomic_flag& f):flag(f),held(!f.test_and_set(std::memory_order_acquire)){}~ProducerGuard(){if(held)flag.clear(std::memory_order_release);}};
    struct Entry {Event event{};uint64_t host_us{};};
    RecoveryResult rejectRecovery(SessionFault reason){fault_=reason;++rejected_;return RecoveryResult::Rejected;}
    void launch(std::unique_ptr<ReplayableProcessor> processor){
        auto* active=processor.get();auto next=std::make_unique<Worker>(std::move(processor),settings_.worker);
        if(worker_){const auto old=worker_->statistics();totals_.processed+=old.processed;totals_.publications+=old.publications;
            totals_.overloads+=old.overloads;totals_.lost+=old.lost;totals_.stale_completions+=old.stale_completions;
            totals_.max_processing_us=std::max(totals_.max_processing_us,old.max_processing_us);}
        worker_=std::move(next);active_=active;++generation_;
    }
    const SessionSettings settings_;std::shared_mutex mutex_;std::atomic<bool> history_lost_{};bool stopped_{};
    std::atomic_flag producing_=ATOMIC_FLAG_INIT;
    std::unique_ptr<ReplayableProcessor> checkpoint_;std::unique_ptr<Worker> worker_;ReplayableProcessor* active_{};
    std::array<Entry,JournalCapacity> journal_{};std::atomic<size_t> journal_size_{};
    std::atomic<uint64_t> last_sequence_{};uint64_t checkpoint_sequence_{},last_host_us_{},last_clock_{},last_original_admitted_{},generation_{},attempts_{},recoveries_{},rejected_{},checkpoints_{},replayed_{};
    std::atomic<SessionFault> fault_{SessionFault::None};SessionHealth totals_{};
};
} // namespace server_shadow

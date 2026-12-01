#pragma once
#include "utils/observation_session.hpp"
#include <condition_variable>

namespace server_shadow {
enum class ManagerPhase { Running, Checkpointing, AwaitingRecovery, Recovering, InputLost, Stopped };
struct ManagedSessionSettings {
    SessionSettings session{};
    size_t checkpoint_interval{128};
    std::chrono::microseconds poll_interval{500};
};
// One upstream producer, one management dispatcher, any number of readers.
// Source ingress never calls the solver, checkpoint, recovery or a waiting lock.
// Only declared synthetic/replay sources; no sensor/hardware/control interface.
template<class Event,class Payload,size_t IngressCapacity=32,size_t JournalCapacity=256,size_t QueueCapacity=16>
class ManagedObservationSession final:public IObservationSessionHealthSource {
    static_assert(IngressCapacity>=1&&IngressCapacity<=256&&JournalCapacity>=2);
public:
    using Session=ObservationSession<Event,Payload,JournalCapacity,QueueCapacity>;
    using Processor=typename Session::ReplayableProcessor;using View=typename Session::Worker::View;
    explicit ManagedObservationSession(ManagedSessionSettings settings,std::unique_ptr<Processor> processor={})
        :settings_(settings),session_(settings.session,std::move(processor)){
        if(!settings_.checkpoint_interval||settings_.checkpoint_interval>=JournalCapacity||
           settings_.poll_interval.count()<1||settings_.poll_interval.count()>10000)
            throw std::invalid_argument("invalid managed shadow checkpoint/poll bounds");
        if(settings_.session.enabled)thread_=std::thread([this]{run();});
    }
    ~ManagedObservationSession(){requestStop();join();}
    ManagedObservationSession(const ManagedObservationSession&)=delete;
    ManagedObservationSession& operator=(const ManagedObservationSession&)=delete;
    Submission submit(const Event& event,uint64_t host_us){
        if(!settings_.session.enabled||stopping_.load())return Submission::Stopped;
        Guard guard(producing_);if(!guard.held){lose();return Submission::ProducerContention;}
        if(lost_.load())return Submission::Faulted;
        const auto now=settings_.session.worker.clock.now();
        if(!host_us||!now||now<last_clock_||host_us<last_host_){lose();return Submission::Faulted;}
        last_clock_=now;last_host_=host_us;
        const auto tail=tail_.load(std::memory_order_relaxed),next=(tail+1)%(IngressCapacity+1);
        const auto head=head_.load(std::memory_order_acquire);
        if(next==head){lose();return Submission::InputLost;}
        entries_[tail]={event,host_us,now};tail_.store(next,std::memory_order_release);++admitted_;
        const auto depth=(next+IngressCapacity+1-head)%(IngressCapacity+1);size_t peak=peak_.load();while(peak<depth&&!peak_.compare_exchange_weak(peak,depth)){}
        wake_.notify_one();return Submission::Accepted;
    }
    // Recovery is requested explicitly. No automatic source-fault/prior reset.
    bool requestRecovery(){
        if(stopping_.load()||lost_.load()||phase_.load()!=ManagerPhase::AwaitingRecovery)return false;
        recover_requested_.store(true);wake_.notify_one();return true;
    }
    bool requestCheckpoint(){
        if(!settings_.session.enabled||stopping_.load()||lost_.load())return false;
        checkpoint_requested_.store(true);wake_.notify_one();return true;
    }
    void noteInputLost()noexcept{lose();}
    View trySnapshot(){
        View out;const auto epoch=barrier_.load(std::memory_order_acquire);
        if(!settings_.session.enabled||stopping_.load()){out.reason=WorkerReason::Stopped;return out;}
        if(lost_.load()){out.reason=WorkerReason::InputLost;return out;}
        if(phase_.load()!=ManagerPhase::Running){out.reason=WorkerReason::Pressure;return out;}
        out=session_.trySnapshot();
        if(epoch!=barrier_.load()||phase_.load()!=ManagerPhase::Running||stopping_.load()||lost_.load()){
            out={};out.reason=lost_.load()?WorkerReason::InputLost:WorkerReason::Pressure;
        }return out;
    }
    SessionHealth snapshotHealth()override{
        auto h=session_.snapshotHealth();h.managed=true;h.ingress_capacity=IngressCapacity;
        h.ingress_admitted=admitted_.load();h.ingress_forwarded=forwarded_.load();h.ingress_queued=depth();h.ingress_peak=peak_.load();h.ingress_lost=lost_count_.load();
        const auto phase=phase_.load();h.manager_phase=uint64_t(phase);h.manager_checkpoints=checkpoints_.load();h.manager_recoveries=recoveries_.load();h.max_checkpoint_us=max_checkpoint_us_.load();
        if(lost_.load()){h.computed=false;h.history_complete=false;h.state=SessionState::Faulted;h.fault=SessionFault::InputHistoryLost;}
        else if(stopping_.load()){h.computed=false;h.state=SessionState::Stopped;}
        else if(phase!=ManagerPhase::Running){h.computed=false;h.state=phase==ManagerPhase::AwaitingRecovery?SessionState::Faulted:SessionState::Busy;}
        return h;
    }
    void requestStop()noexcept{stopping_.store(true);++barrier_;wake_.notify_one();}
    void join(){requestStop();std::lock_guard lock(join_mutex_);if(thread_.joinable())thread_.join();else session_.stop();}
private:
    struct Entry {Event event{};uint64_t host_us{},admitted_us{};};
    struct Guard {std::atomic_flag& f;bool held;explicit Guard(std::atomic_flag& flag):f(flag),held(!f.test_and_set(std::memory_order_acquire)){}~Guard(){if(held)f.clear(std::memory_order_release);}};
    size_t depth()const{const auto head=head_.load(std::memory_order_acquire),tail=tail_.load(std::memory_order_acquire);return (tail+IngressCapacity+1-head)%(IngressCapacity+1);}
    void lose()noexcept{++lost_count_;lost_.store(true);++barrier_;session_.noteInputLost();wake_.notify_one();}
    void phase(ManagerPhase p){++barrier_;phase_.store(p,std::memory_order_release);}
    void wait(){std::unique_lock lock(wait_mutex_);wake_.wait_for(lock,settings_.poll_interval);}
    void run(){
        bool active=false;
        try{
            while(!stopping_.load()){
                if(lost_.load()){phase(ManagerPhase::InputLost);wait();continue;}
                const auto h=session_.snapshotHealth();
                if(h.state==SessionState::Faulted){
                    phase(ManagerPhase::AwaitingRecovery);
                    if(recover_requested_.exchange(false)){
                        phase(ManagerPhase::Recovering);
                        if(session_.recover()==RecoveryResult::Recovered){++recoveries_;active=false;phase(ManagerPhase::Running);}
                    }else wait();
                    continue;
                }
                if(active){
                    session_.retryPending();
                    if(!session_.quiescent()){wait();continue;}
                    active=false;
                }
                const bool requested=checkpoint_requested_.exchange(false);
                if(h.journal_size>=settings_.checkpoint_interval||requested){
                    phase(ManagerPhase::Checkpointing);const auto before=std::chrono::steady_clock::now();const auto result=session_.checkpoint();
                    const auto elapsed=uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-before).count());
                    uint64_t peak=max_checkpoint_us_.load();while(peak<elapsed&&!max_checkpoint_us_.compare_exchange_weak(peak,elapsed)){}
                    if(result==CheckpointResult::Advanced){++checkpoints_;phase(ManagerPhase::Running);}
                    else if(result==CheckpointResult::Busy){checkpoint_requested_=true;phase(ManagerPhase::Running);wait();}
                    continue;
                }
                const auto head=head_.load(std::memory_order_relaxed);
                if(head==tail_.load(std::memory_order_acquire)){wait();continue;}
                const auto entry=entries_[head];head_.store((head+1)%(IngressCapacity+1),std::memory_order_release);
                const auto result=session_.submitRetained(entry.event,entry.host_us,entry.admitted_us);
                if(result==Submission::Accepted||result==Submission::RetainedUnderPressure||result==Submission::InputLost){++forwarded_;active=true;}
                else phase(ManagerPhase::AwaitingRecovery);
            }
        }catch(...){lose();}
        session_.stop();phase(ManagerPhase::Stopped);
    }
    const ManagedSessionSettings settings_;Session session_;std::array<Entry,IngressCapacity+1> entries_{};
    std::atomic<size_t> head_{},tail_{},peak_{};std::atomic_flag producing_=ATOMIC_FLAG_INIT;
    uint64_t last_clock_{},last_host_{};
    std::atomic<uint64_t> admitted_{},forwarded_{},lost_count_{},checkpoints_{},recoveries_{},max_checkpoint_us_{},barrier_{};
    std::atomic<bool> lost_{},stopping_{},checkpoint_requested_{},recover_requested_{};
    std::atomic<ManagerPhase> phase_{ManagerPhase::Running};std::mutex wait_mutex_,join_mutex_;std::condition_variable wake_;std::thread thread_;
};
} // namespace server_shadow

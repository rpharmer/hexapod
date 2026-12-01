#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <semaphore>
#include <stdexcept>
#include <stop_token>
#include <thread>
#include <type_traits>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace server_shadow {
// Observation/diagnostics ONLY. No RobotState, hardware, estimator or control
// callback is accepted here. One producer; any number of snapshot readers.
enum class WorkerReason { NoEstimate, Ready, Stale, Pressure, InputLost,
    SourceFault, ProcessorException, ClockReversed, Stopped, SnapshotBusy, ProducerContention, SchedulingUnavailable };
enum class Submission { Accepted, RetainedUnderPressure, InputLost, Stopped, Faulted, ProducerContention };
struct WorkerClock {
    void* context{};
    uint64_t (*read)(void*) noexcept{[](void*) noexcept -> uint64_t {
        return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    }};
    uint64_t now()const noexcept{return read(context);}
};
struct WorkerSettings {
    uint64_t maximum_result_age_us{50000};WorkerClock clock{};
    // Explicit worker-thread-only Linux affinity; -1 preserves OS scheduling.
    // Pinning does not reserve a CPU or guarantee a deadline. A requested CPU
    // outside the inherited allowed set fails closed, without silent fallback.
    int affinity_cpu{-1};
};

template<class Event,class Payload,size_t Capacity=16>
class ObservationWorker {
    static_assert(Capacity>=1&&Capacity<=256);
    static_assert(std::is_trivially_copyable_v<Event>&&sizeof(Event)<=4096);
    static_assert(std::is_trivially_copyable_v<Payload>&&sizeof(Payload)<=2048);
public:
    struct Processed {bool accepted{true},computed{};uint64_t last_evidence_us{};Payload value{};};
    class Processor {
    public:
        virtual ~Processor()=default;
        // Must do bounded local work, cooperate with stop between work units,
        // and never perform unbounded I/O. Shutdown joins an in-flight call.
        virtual Processed process(const Event&,uint64_t original_host_us,std::stop_token)=0;
    };
    struct View {
        bool computed{},confidence_qualified{},control_qualified{};
        WorkerReason reason{WorkerReason::NoEstimate};
        uint64_t result_sequence{},source_time_us{},evaluated_host_us{},age_us{};
        Payload value{};
    };
    struct Statistics {
        uint64_t submissions{},admitted{},processed{},overloads{},retries{},lost{},publications{},stale_completions{},exceptions{},max_processing_us{};
        size_t queued{},peak_queued{};bool pending_retry{},in_flight{},running{},stopping{};
        uint64_t publication_barrier{};WorkerReason terminal{WorkerReason::NoEstimate};
        int affinity_cpu{-1};bool affinity_applied{};
    };
    explicit ObservationWorker(std::unique_ptr<Processor> processor,WorkerSettings settings={})
        :processor_(std::move(processor)),settings_(settings){
        if(!processor_||!settings_.clock.read||!settings_.maximum_result_age_us||settings_.maximum_result_age_us>1000000||settings_.affinity_cpu< -1)
            throw std::invalid_argument("invalid observation worker settings");
        thread_=std::thread([this]{run();});
    }
    ~ObservationWorker(){requestStop();join();}
    ObservationWorker(const ObservationWorker&)=delete;
    ObservationWorker& operator=(const ObservationWorker&)=delete;

    // No allocation, solver call, waiting lock or wait for queue space. A single
    // overflow item is retained verbatim. Before admitting another item, retry
    // that exact item; a second unretainable input is a sticky data-loss fence.
    Submission submit(const Event& event,uint64_t host_us){
        return submitImpl(event,host_us,0,false);
    }
    // Trusted in-process retention only, using the SAME monotonic clock as
    // this worker. Upstream waiting counts toward age; never renew admission.
    Submission submitRetained(const Event& event,uint64_t host_us,uint64_t original_admitted_us){
        return submitImpl(event,host_us,original_admitted_us,true);
    }
private:
    Submission submitImpl(const Event& event,uint64_t host_us,uint64_t original_admitted_us,bool retained){
        submissions_.fetch_add(1,std::memory_order_relaxed);ProducerGuard guard(producer_);
        if(!guard.held){lost_.fetch_add(1);fail(WorkerReason::ProducerContention);return Submission::ProducerContention;}
        if(terminal_.load(std::memory_order_acquire)!=WorkerReason::NoEstimate)return Submission::Faulted;
        if(stopping_.load(std::memory_order_acquire))return Submission::Stopped;
        const uint64_t now=settings_.clock.now();
        if(!host_us){fail(WorkerReason::SourceFault);return Submission::Faulted;}
        const uint64_t admitted=retained?original_admitted_us:now;
        if(retained&&(!admitted||admitted>now)){fail(WorkerReason::SourceFault);return Submission::Faulted;}
        if(admitted<last_original_admitted_){fail(WorkerReason::ClockReversed);return Submission::Faulted;}
        if(now<last_admission_clock_||host_us<last_host_us_){fail(WorkerReason::ClockReversed);return Submission::Faulted;}
        last_admission_clock_=now;last_host_us_=host_us;last_original_admitted_=admitted;
        if(pending_&&!retryLocked()){
            lost_.fetch_add(1);fail(WorkerReason::InputLost);return Submission::InputLost;
        }
        if(next_sequence_==std::numeric_limits<uint64_t>::max()){fail(WorkerReason::SourceFault);return Submission::Faulted;}
        Item item{event,host_us,admitted,next_sequence_++};admitted_.fetch_add(1);
        if(push(item))return Submission::Accepted;
        // The barrier is monotone. An old in-flight result can never undo it,
        // even if it finishes after pressure is detected or after a retry.
        barrier_.store(item.sequence,std::memory_order_release);
        pending_=item;pending_retry_.store(true,std::memory_order_release);overloads_.fetch_add(1);
        return Submission::RetainedUnderPressure;
    }
public:
    bool retryPending(){
        ProducerGuard guard(producer_);
        if(!guard.held){fail(WorkerReason::ProducerContention);return false;}
        if(stopping_.load(std::memory_order_acquire)||terminal_.load(std::memory_order_acquire)!=WorkerReason::NoEstimate)return false;
        return pending_&&retryLocked();
    }
    // Never waits for publication or processing. A busy copy is unavailable,
    // not a fallback to an old/freshened pose. Unavailable views clear payload.
    View trySnapshot(){
        View out;Sample sample;uint64_t now{};bool reversed{};
        {std::unique_lock lock(publication_mutex_,std::try_to_lock);
            if(!lock.owns_lock()){out.reason=WorkerReason::SnapshotBusy;return out;}
            sample=published_;now=settings_.clock.now();reversed=now<last_snapshot_clock_;
            if(!reversed)last_snapshot_clock_=now;}
        out.result_sequence=sample.sequence;out.source_time_us=sample.evidence_us;out.evaluated_host_us=sample.host_us;
        const auto terminal=terminal_.load(std::memory_order_acquire);
        if(terminal!=WorkerReason::NoEstimate){out.reason=terminal;return out;}
        if(stopping_.load(std::memory_order_acquire)){out.reason=WorkerReason::Stopped;return out;}
        if(reversed){fail(WorkerReason::ClockReversed);out.reason=WorkerReason::ClockReversed;return out;}
        if(sample.sequence<barrier_.load(std::memory_order_acquire)){out.reason=WorkerReason::Pressure;return out;}
        if(!sample.computed)return out;
        if(now<sample.admitted_us){fail(WorkerReason::ClockReversed);out.reason=WorkerReason::ClockReversed;return out;}
        out.age_us=age(sample,now);
        if(out.age_us>settings_.maximum_result_age_us){out.reason=WorkerReason::Stale;return out;}
        // Recheck fences after copying/age evaluation. A view is a snapshot,
        // not a lease guaranteeing no invalidation after this method returns.
        const auto final_terminal=terminal_.load(std::memory_order_acquire);
        if(final_terminal!=WorkerReason::NoEstimate){out.reason=final_terminal;return out;}
        if(stopping_.load(std::memory_order_acquire)){out.reason=WorkerReason::Stopped;return out;}
        if(sample.sequence<barrier_.load(std::memory_order_acquire)){out.reason=WorkerReason::Pressure;return out;}
        out.computed=true;out.reason=WorkerReason::Ready;out.value=sample.value;return out;
    }
    void requestStop()noexcept{
        // Do not request a std::stop_source here: registered stop callbacks
        // can take locks on the calling thread. This signal/publication fence
        // never runs a processor callback. join() performs cancellation.
        if(!stopping_.exchange(true,std::memory_order_acq_rel))wake_.release();
    }
    // Lifecycle operation, not a control-loop operation. Caller must own worker
    // lifetime; no concurrent destruction/submit, nor destruction in process().
    void join(){requestStop();std::lock_guard lock(join_mutex_);stop_.request_stop();if(thread_.joinable())thread_.join();}
    Statistics statistics()const{
        return {submissions_.load(),admitted_.load(),processed_.load(),overloads_.load(),retries_.load(),lost_.load(),
            publications_.load(),stale_.load(),exceptions_.load(),max_processing_.load(),depth(),peak_depth_.load(),
            pending_retry_.load(),in_flight_.load(),running_.load(),stopping_.load(),barrier_.load(),terminal_.load(),settings_.affinity_cpu,affinity_applied_.load()};
    }
private:
    struct Item {Event event{};uint64_t host_us{},admitted_us{},sequence{};};
    struct Sample {bool computed{};uint64_t host_us{},admitted_us{},evidence_us{},sequence{};Payload value{};};
    struct ProducerGuard {std::atomic_flag& flag;bool held;explicit ProducerGuard(std::atomic_flag& f):flag(f),held(!f.test_and_set(std::memory_order_acquire)){}~ProducerGuard(){if(held)flag.clear(std::memory_order_release);}};
    bool push(const Item& item){
        const size_t tail=tail_.load(std::memory_order_relaxed),next=(tail+1)%(Capacity+1),head=head_.load(std::memory_order_acquire);
        if(next==head)return false;
        items_[tail]=item;tail_.store(next,std::memory_order_release);
        const size_t queued=(next+Capacity+1-head)%(Capacity+1);size_t peak=peak_depth_.load();
        while(peak<queued&&!peak_depth_.compare_exchange_weak(peak,queued)){}
        wake_.release();return true;
    }
    bool retryLocked(){
        if(!push(*pending_))return false;
        // Preserve ORIGINAL admission and host times: retry cannot renew age.
        pending_.reset();pending_retry_.store(false,std::memory_order_release);retries_.fetch_add(1);return true;
    }
    size_t depth()const{
        const size_t head=head_.load(std::memory_order_acquire),tail=tail_.load(std::memory_order_acquire);
        return (tail+Capacity+1-head)%(Capacity+1);
    }
    uint64_t age(const Sample& sample,uint64_t now)const{
        const uint64_t source_age=sample.host_us-sample.evidence_us,elapsed=now-sample.admitted_us;
        return source_age>std::numeric_limits<uint64_t>::max()-elapsed?std::numeric_limits<uint64_t>::max():source_age+elapsed;
    }
    void fail(WorkerReason reason){
        auto expected=WorkerReason::NoEstimate;
        if(terminal_.compare_exchange_strong(expected,reason,std::memory_order_acq_rel))wake_.release();
    }
    void run(){
        running_.store(true,std::memory_order_release);uint64_t last_processing_clock=0;
        if(settings_.affinity_cpu>=0){
            bool applied=false;
#ifdef __linux__
            cpu_set_t allowed;CPU_ZERO(&allowed);
            if(settings_.affinity_cpu<CPU_SETSIZE&&sched_getaffinity(0,sizeof(allowed),&allowed)==0&&CPU_ISSET(settings_.affinity_cpu,&allowed)){
                cpu_set_t selected;CPU_ZERO(&selected);CPU_SET(settings_.affinity_cpu,&selected);
                applied=pthread_setaffinity_np(pthread_self(),sizeof(selected),&selected)==0;
            }
#endif
            affinity_applied_.store(applied,std::memory_order_release);
            if(!applied){fail(WorkerReason::SchedulingUnavailable);running_.store(false,std::memory_order_release);return;}
        }
        while(true){
            wake_.acquire();if(stopping_.load()||terminal_.load()!=WorkerReason::NoEstimate)break;
            const size_t head=head_.load(std::memory_order_relaxed);
            if(head==tail_.load(std::memory_order_acquire))continue;
            const Item item=items_[head];head_.store((head+1)%(Capacity+1),std::memory_order_release);in_flight_.store(true);
            const uint64_t before=settings_.clock.now();
            if(before<item.admitted_us||before<last_processing_clock){fail(WorkerReason::ClockReversed);in_flight_.store(false);break;}
            Processed result;
            try{result=processor_->process(item.event,item.host_us,stop_.get_token());}
            catch(...){processed_.fetch_add(1);exceptions_.fetch_add(1);fail(WorkerReason::ProcessorException);in_flight_.store(false);break;}
            processed_.fetch_add(1);const uint64_t now=settings_.clock.now();
            if(now<before){fail(WorkerReason::ClockReversed);in_flight_.store(false);break;}
            last_processing_clock=now;
            uint64_t peak=max_processing_.load();while(peak<now-before&&!max_processing_.compare_exchange_weak(peak,now-before)){}
            if(stopping_.load()){in_flight_.store(false);break;}
            if(!result.accepted){fail(WorkerReason::SourceFault);in_flight_.store(false);break;}
            if(result.computed&&(!result.last_evidence_us||result.last_evidence_us>item.host_us)){
                fail(WorkerReason::SourceFault);in_flight_.store(false);break;
            }
            if(result.computed&&terminal_.load()==WorkerReason::NoEstimate&&!stopping_.load()){
                Sample sample{true,item.host_us,item.admitted_us,result.last_evidence_us,item.sequence,result.value};
                if(age(sample,now)>settings_.maximum_result_age_us)stale_.fetch_add(1);
                {std::lock_guard lock(publication_mutex_);published_=sample;}publications_.fetch_add(1);
            }
            in_flight_.store(false);
        }
        running_.store(false,std::memory_order_release);
    }
    std::unique_ptr<Processor> processor_;const WorkerSettings settings_;
    std::array<Item,Capacity+1> items_{};std::atomic<size_t> head_{},tail_{},peak_depth_{};
    std::atomic_flag producer_=ATOMIC_FLAG_INIT;std::optional<Item> pending_;uint64_t next_sequence_{1},last_admission_clock_{},last_host_us_{},last_original_admitted_{};
    std::atomic<bool> pending_retry_{},in_flight_{},running_{},stopping_{},affinity_applied_{};
    std::atomic<uint64_t> barrier_{};std::atomic<WorkerReason> terminal_{WorkerReason::NoEstimate};
    std::atomic<uint64_t> submissions_{},admitted_{},processed_{},overloads_{},retries_{},lost_{},publications_{},stale_{},exceptions_{},max_processing_{};
    std::counting_semaphore<Capacity+4> wake_{0};std::stop_source stop_;std::mutex publication_mutex_,join_mutex_;Sample published_{};uint64_t last_snapshot_clock_{};std::thread thread_;
};
} // namespace server_shadow

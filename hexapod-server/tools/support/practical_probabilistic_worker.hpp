#pragma once
#include "practical_probabilistic_session.hpp"
#include "practical_probabilistic_publication.hpp"
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>
#if defined(__linux__)
#include <time.h>
#endif

// DEVELOPMENT ONLY. Bounded real asynchronous execution around the same filter.
// Results are snapshots + transport eligibility, NOT qualified observations.
// A future caller still must apply covariance/domain/publication/admission caps.
namespace practical_probabilistic {
class Worker {
public:
    static constexpr size_t QueueCapacity=64,ResultCapacity=16;
    enum class Outcome {Snapshot,Unavailable,DeadlineMiss};
    struct Result {
        uint64_t generation{},epoch{},query{},dequeued{},completed{},consumed{},compute_us{};
        Outcome outcome{Outcome::Unavailable};std::optional<State> state;
        Publication fresh;
        bool control_authority{false};
    };
    struct Stats {
        uint64_t resets{},processed{},cancelled{},overflows{},deadline_misses{},rejected{},compute_cpu_ns{};
        size_t queue_peak{},result_peak{},retained_peak{},applications_peak{};
    };
    struct Hooks {std::function<void()> before_query,after_query;}; // test/benchmark injection only
    using Clock=std::function<uint64_t()>;
    static uint64_t steadyNow(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
    static uint64_t threadCpuNow(){
#if defined(__linux__)
        timespec t{};if(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t)==0)return uint64_t(t.tv_sec)*1000000000+uint64_t(t.tv_nsec);
#endif
        return 0;
    }
private:
    enum class Kind {Reset,Event,Query};
    struct Job {
        Kind kind{};uint64_t generation{},epoch{},time{};Event event;
        SessionProfile profile{SessionProfile::UnknownPhysical};
    };
    Session session_;Clock clock_;Hooks hooks_;
    mutable std::mutex mutex_;std::condition_variable cv_;
    std::deque<Job> jobs_;std::deque<Result> results_;
    uint64_t generation_{};bool blocked_{true},stopping_{};
    size_t retained_{};Stats stats_;
    std::thread thread_;
    void revokeLocked(){
        blocked_=true;++generation_;stats_.cancelled+=jobs_.size()+results_.size();jobs_.clear();results_.clear();
    }
    bool post(Job job){
        std::lock_guard lock(mutex_);
        if(stopping_||blocked_)return false;
        if(jobs_.size()>=QueueCapacity||jobs_.size()+retained_>=256){++stats_.overflows;revokeLocked();cv_.notify_all();return false;}
        job.generation=generation_;jobs_.push_back(job);stats_.queue_peak=std::max(stats_.queue_peak,jobs_.size());cv_.notify_all();return true;
    }
    void loop(){
        for(;;){
            Job job;
            {
                std::unique_lock lock(mutex_);cv_.wait(lock,[&]{return stopping_||!jobs_.empty();});
                if(stopping_)return;
                job=jobs_.front();jobs_.pop_front();
            }
            Result result;bool emit=false,accepted=true;
            const auto wall_begin=std::chrono::steady_clock::now();
            const auto cpu_begin=threadCpuNow();
            try{
                if(job.kind!=Kind::Reset&&job.epoch!=session_.epoch()){accepted=false;session_.invalidate();}
                else if(job.kind==Kind::Reset)accepted=session_.reset(job.epoch,job.time,job.profile);
                else if(job.kind==Kind::Event)accepted=session_.submit(job.epoch,job.event);
                else{
                    emit=true;result.generation=job.generation;result.epoch=job.epoch;result.query=job.time;result.dequeued=clock_();
                    if(hooks_.before_query)hooks_.before_query();
                    if(result.dequeued<job.time||result.dequeued-job.time>50000)result.outcome=Outcome::DeadlineMiss;
                    else{
                        result.state=session_.snapshot(job.time);
                        result.outcome=result.state?Outcome::Snapshot:Outcome::Unavailable;
                    }
                    if(hooks_.after_query)hooks_.after_query();
                    result.completed=clock_();
                    if(result.completed<job.time||result.completed-job.time>50000){result.outcome=Outcome::DeadlineMiss;result.state.reset();}
                    if(result.state){
                        const auto& s=*result.state;
                        result.fresh=publication(job.time,result.completed,s.imu,s.range,s.flow,
                            session_.heightReady(job.time),session_.velocityReady(job.time),session_.tiltReady(job.time));
                    }
                }
            }catch(const std::exception&){accepted=false;result.state.reset();result.outcome=Outcome::Unavailable;}
            result.compute_us=uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-wall_begin).count());
            const auto cpu_end=threadCpuNow();
            {
                std::lock_guard lock(mutex_);++stats_.processed;
                if(cpu_end>=cpu_begin)stats_.compute_cpu_ns+=cpu_end-cpu_begin;
                if(!accepted)++stats_.rejected;
                if(job.generation!=generation_){++stats_.cancelled;cv_.notify_all();continue;}
                retained_=session_.retained();stats_.retained_peak=std::max(stats_.retained_peak,retained_);
                stats_.applications_peak=std::max(stats_.applications_peak,session_.applications());
                if(job.kind==Kind::Reset&&!accepted){revokeLocked();cv_.notify_all();continue;}
                if(session_.requiresRestart()&&job.kind!=Kind::Reset){revokeLocked();cv_.notify_all();continue;}
                if(emit){
                    if(result.outcome==Outcome::DeadlineMiss)++stats_.deadline_misses;
                    if(results_.size()>=ResultCapacity){++stats_.overflows;revokeLocked();cv_.notify_all();continue;}
                    results_.push_back(std::move(result));stats_.result_peak=std::max(stats_.result_peak,results_.size());
                }
                cv_.notify_all();
            }
        }
    }
public:
    explicit Worker(Model model,Clock clock=steadyNow,Hooks hooks={}):session_(model),clock_(std::move(clock)),hooks_(std::move(hooks)),thread_([this]{loop();}){}
    ~Worker(){shutdown();}
    Worker(const Worker&)=delete;Worker& operator=(const Worker&)=delete;
    void shutdown(){
        {std::lock_guard lock(mutex_);if(!stopping_){stopping_=true;revokeLocked();cv_.notify_all();}}
        if(thread_.joinable())thread_.join();
    }
    bool reset(uint64_t epoch,uint64_t start,SessionProfile profile){
        std::lock_guard lock(mutex_);if(stopping_)return false;
        revokeLocked();++stats_.resets;
        if(start>clock_()){++stats_.rejected;return false;}
        blocked_=false;retained_=0;
        jobs_.push_back({Kind::Reset,generation_,epoch,start,{},profile});
        stats_.queue_peak=std::max(stats_.queue_peak,jobs_.size());cv_.notify_all();return true;
    }
    bool submit(uint64_t epoch,const Event& event){
        if(event.delivered>clock_()){std::lock_guard lock(mutex_);++stats_.rejected;revokeLocked();cv_.notify_all();return false;}
        return post({Kind::Event,0,epoch,0,event,{}});
    }
    bool query(uint64_t epoch,uint64_t at){return post({Kind::Query,0,epoch,at,{},{}});}
    std::optional<Result> take(uint64_t maximum_wait_ms=1000){
        std::unique_lock lock(mutex_);cv_.wait_for(lock,std::chrono::milliseconds(maximum_wait_ms),[&]{return stopping_||blocked_||!results_.empty();});
        if(results_.empty())return std::nullopt;
        auto out=std::move(results_.front());results_.pop_front();out.consumed=clock_();
        if(out.consumed<out.completed||out.consumed<out.query||out.consumed-out.query>50000){
            if(out.outcome!=Outcome::DeadlineMiss)++stats_.deadline_misses;
            out.outcome=Outcome::DeadlineMiss;out.state.reset();out.fresh={};
        }else if(out.state){
            const auto& s=*out.state;
            out.fresh=publication(out.query,out.consumed,s.imu,s.range,s.flow,out.fresh.height,out.fresh.velocity,out.fresh.tilt);
        }
        return out;
    }
    Stats stats()const{std::lock_guard lock(mutex_);return stats_;}
    bool blocked()const{std::lock_guard lock(mutex_);return blocked_;}
};
} // namespace practical_probabilistic

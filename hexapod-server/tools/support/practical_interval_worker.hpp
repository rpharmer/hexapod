#pragma once
#include "practical_interval_session.hpp"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <thread>

namespace practical_interval {
// Separate, unqualified completed-interval backend. The pinned point worker is
// intentionally unchanged. No prediction, automatic fallback or control grant.
class Worker {
public:
    static constexpr size_t QueueCapacity=64,ResultCapacity=16;
    using Clock=std::function<uint64_t()>;
    using WallClock=std::chrono::steady_clock;
    struct Hooks {std::function<void()> before_query,after_query;};
    enum class Outcome {Snapshot,Unavailable,DeadlineMiss};
    struct Result {
        uint64_t generation{},epoch{},query{},dequeued{},completed{},consumed{};
        uint64_t data_ready{},max_assimilated{};
        WallClock::time_point published_wall{};
        Outcome outcome{Outcome::Unavailable};std::optional<Observation> observation;
    };
    struct Stats {
        uint64_t resets{},processed{},cancelled{},overflows{},deadline_misses{},rejected{};
        size_t queue_peak{},result_peak{},retained_peak{},applications_peak{};
    };
private:
    enum class Kind {Reset,Event,Query};
    struct Job {
        Kind kind{};uint64_t generation{},epoch{},clock_domain{},time{};p::Event event{};
        ImuSourceKind source{ImuSourceKind::Unknown};
        ImuAccelerationOperator op{ImuAccelerationOperator::Unknown};
        uint64_t data_ready{},max_assimilated{};
    };
    Session session_;Clock clock_;Hooks hooks_;
    mutable std::mutex mutex_;std::condition_variable cv_;std::deque<Job> jobs_;std::deque<Result> results_;
    uint64_t generation_{},maximum_epoch_{};bool blocked_{true},stopping_{};size_t retained_{};Stats stats_;std::thread thread_;
    static bool late(uint64_t at,uint64_t query){return at<query||at-query>50000;}
    void revokeLocked(){blocked_=true;++generation_;stats_.cancelled+=jobs_.size()+results_.size();jobs_.clear();results_.clear();}
    bool post(Job job){
        std::lock_guard lock(mutex_);if(stopping_||blocked_)return false;
        if(jobs_.size()>=QueueCapacity||jobs_.size()+retained_>=256){++stats_.overflows;revokeLocked();cv_.notify_all();return false;}
        job.generation=generation_;jobs_.push_back(job);stats_.queue_peak=std::max(stats_.queue_peak,jobs_.size());cv_.notify_all();return true;
    }
    void loop(){
        for(;;){
            Job job;
            {std::unique_lock lock(mutex_);cv_.wait(lock,[&]{return stopping_||!jobs_.empty();});if(stopping_)return;
                job=jobs_.front();jobs_.pop_front();}
            Result result;bool accepted=true,emit=false;
            try{
                if(job.kind==Kind::Reset)accepted=session_.reset(job.epoch,job.time,job.clock_domain,job.source,job.op);
                else if(job.epoch!=session_.epoch()){accepted=false;session_.sourceLost();}
                else if(job.kind==Kind::Event)accepted=session_.submit(job.epoch,job.clock_domain,job.event);
                else{
                    emit=true;result.generation=job.generation;result.epoch=job.epoch;result.query=job.time;result.dequeued=clock_();
                    result.data_ready=job.data_ready;result.max_assimilated=job.max_assimilated;
                    if(hooks_.before_query)hooks_.before_query();
                    if(!session_.hasUpdate(job.time))emit=false;
                    else if(late(result.dequeued,job.time))result.outcome=Outcome::DeadlineMiss;
                    else{result.observation=session_.snapshot(job.time);result.outcome=result.observation?Outcome::Snapshot:Outcome::Unavailable;}
                    if(hooks_.after_query)hooks_.after_query();
                    result.completed=clock_();
                    if(late(result.completed,job.time)){result.outcome=Outcome::DeadlineMiss;result.observation.reset();}
                }
            }catch(const std::exception&){accepted=false;session_.sourceLost();}
            std::lock_guard lock(mutex_);++stats_.processed;
            if(!accepted)++stats_.rejected;
            if(job.generation!=generation_){++stats_.cancelled;cv_.notify_all();continue;}
            retained_=session_.retained();stats_.retained_peak=std::max(stats_.retained_peak,retained_);
            stats_.applications_peak=std::max(stats_.applications_peak,session_.applications());
            if(!accepted||session_.requiresRestart()){revokeLocked();cv_.notify_all();continue;}
            if(emit){
                if(result.outcome==Outcome::DeadlineMiss)++stats_.deadline_misses;
                if(results_.size()>=ResultCapacity){++stats_.overflows;revokeLocked();cv_.notify_all();continue;}
                result.published_wall=WallClock::now();
                results_.push_back(std::move(result));stats_.result_peak=std::max(stats_.result_peak,results_.size());
            }
            cv_.notify_all();
        }
    }
public:
    Worker(p::Model model,Clock clock,Hooks hooks={}):session_(model),clock_(std::move(clock)),hooks_(std::move(hooks)){
        if(!clock_)throw std::invalid_argument("interval worker needs clock");
        thread_=std::thread([this]{loop();});
    }
    ~Worker(){shutdown();}
    Worker(const Worker&)=delete;Worker& operator=(const Worker&)=delete;
    void shutdown(){
        {std::lock_guard lock(mutex_);if(!stopping_){stopping_=true;revokeLocked();cv_.notify_all();}}
        if(thread_.joinable())thread_.join();
    }
    void invalidate(){std::lock_guard lock(mutex_);revokeLocked();cv_.notify_all();}
    bool reset(uint64_t epoch,uint64_t start,uint64_t domain,ImuSourceKind source,ImuAccelerationOperator op){
        std::lock_guard lock(mutex_);if(stopping_)return false;revokeLocked();++stats_.resets;
        const bool increasing=epoch>maximum_epoch_;maximum_epoch_=std::max(maximum_epoch_,epoch);
        if(!increasing||!start||start>clock_()||!domain||source!=ImuSourceKind::PhysicsSimulation||op!=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom){++stats_.rejected;return false;}
        blocked_=false;retained_=0;jobs_.push_back({Kind::Reset,generation_,epoch,domain,start,{},source,op});
        stats_.queue_peak=std::max(stats_.queue_peak,jobs_.size());cv_.notify_all();return true;
    }
    bool submit(uint64_t epoch,uint64_t domain,const p::Event& event){
        if(event.delivered>clock_()){std::lock_guard lock(mutex_);++stats_.rejected;revokeLocked();cv_.notify_all();return false;}
        return post({Kind::Event,0,epoch,domain,0,event});
    }
    bool query(uint64_t epoch,uint64_t at,uint64_t ready=0,uint64_t max_assimilated=0){
        if((ready&&(at>uint64_t(INT64_MAX)-20000||ready!=at+20000||clock_()<ready||max_assimilated>at))||(!ready&&max_assimilated)){
            std::lock_guard lock(mutex_);++stats_.rejected;revokeLocked();cv_.notify_all();return false;
        }
        Job job{Kind::Query,0,epoch,0,at};job.data_ready=ready;job.max_assimilated=max_assimilated;return post(job);
    }
    // Outer scheduler only. This neither consumes the result nor certifies it.
    std::optional<WallClock::time_point> waitForResult(uint64_t epoch,uint64_t query,WallClock::time_point deadline){
        std::unique_lock lock(mutex_);
        const auto generation=generation_;
        const auto find=[&]{return std::find_if(results_.begin(),results_.end(),[&](const Result& r){
            return r.generation==generation&&r.epoch==epoch&&r.query==query;
        });};
        cv_.wait_until(lock,deadline,[&]{return blocked_||stopping_||generation_!=generation||find()!=results_.end();});
        if(blocked_||stopping_||generation_!=generation||WallClock::now()>=deadline)return {};
        const auto it=find();
        if(it==results_.end())return {};
        return it->published_wall;
    }
    std::optional<Result> take(){
        std::lock_guard lock(mutex_);if(results_.empty()||blocked_)return {};
        auto out=std::move(results_.front());results_.pop_front();out.consumed=clock_();
        if(out.consumed<out.completed||late(out.consumed,out.query)){
            if(out.outcome!=Outcome::DeadlineMiss)++stats_.deadline_misses;
            out.outcome=Outcome::DeadlineMiss;out.observation.reset();
        }
        return out;
    }
    Stats stats()const{std::lock_guard lock(mutex_);return stats_;}
    bool blocked()const{std::lock_guard lock(mutex_);return blocked_;}
};
} // namespace practical_interval

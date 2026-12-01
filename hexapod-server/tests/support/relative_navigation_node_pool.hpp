#pragma once
#include <array>
#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <stop_token>
#include <thread>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. One coordinator, at most six persistent workers, one batch of at
// most twelve independent model populations. Not a control-thread API. There
// is no unbounded work queue, nested dispatch or implicit equation fallback.
class RbpfNodePool {
    const size_t worker_count_;
    std::mutex mutex_;std::condition_variable_any work_ready_;std::condition_variable batch_done_;
    std::function<bool(size_t)> work_;std::stop_token cancellation_;
    size_t count_{},remaining_{};uint64_t generation_{};
    std::array<bool,12> results_{};
    std::atomic_flag coordinator_=ATOMIC_FLAG_INIT;
    std::atomic<uint64_t> exceptions_{};
    std::vector<std::jthread> threads_; // Destroy/join before synchronization state.
    static size_t checked(size_t n){if(!n||n>6)throw std::invalid_argument("node pool worker bound");return n;}
    void loop(size_t worker,std::stop_token stopping){uint64_t seen=0;
        while(true){std::unique_lock lock(mutex_);
            if(!work_ready_.wait(lock,stopping,[&]{return generation_!=seen;}))return;
            seen=generation_;const size_t count=count_;const auto cancellation=cancellation_;lock.unlock();
            for(size_t index=worker;index<count;index+=worker_count_){
                if(cancellation.stop_requested())break;
                try{results_[index]=work_(index);}catch(...){results_[index]=false;exceptions_.fetch_add(1);}}
            lock.lock();if(!--remaining_)batch_done_.notify_one();
        }
    }
public:
    explicit RbpfNodePool(size_t count):worker_count_(checked(count)){
        threads_.reserve(count);for(size_t i=0;i<count;++i)threads_.emplace_back([this,i](std::stop_token stop){loop(i,stop);});
    }
    ~RbpfNodePool(){for(auto& thread:threads_)thread.request_stop();work_ready_.notify_all();}
    RbpfNodePool(const RbpfNodePool&)=delete;RbpfNodePool& operator=(const RbpfNodePool&)=delete;
    bool run(size_t count,std::function<bool(size_t)> work,std::stop_token cancellation={}){
        if(!count||count>12||!work||cancellation.stop_requested())return false;
        if(coordinator_.test_and_set(std::memory_order_acquire))return false;
        struct Guard {std::atomic_flag& flag;~Guard(){flag.clear(std::memory_order_release);}} guard{coordinator_};
        std::unique_lock lock(mutex_);work_=std::move(work);count_=count;remaining_=worker_count_;
        results_.fill(false);cancellation_=cancellation;++generation_;work_ready_.notify_all();
        batch_done_.wait(lock,[&]{return remaining_==0;});
        bool valid=!cancellation.stop_requested();for(size_t i=0;i<count;++i)valid=results_[i]&&valid;
        work_={};cancellation_={};return valid;
    }
    size_t workers()const{return worker_count_;}uint64_t exceptions()const{return exceptions_.load();}
};
} // namespace test_local::relative_navigation::conditional_likelihood

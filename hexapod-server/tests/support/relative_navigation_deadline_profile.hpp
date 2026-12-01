#pragma once
#include "relative_navigation_shadow_worker.hpp"
#include <chrono>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <time.h>
#endif

namespace test_local::relative_navigation::conditional_likelihood::deadline_probe {
inline uint64_t nanos(){return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
inline uint64_t cpuNanos(){
#ifdef __linux__
    timespec value{};if(clock_gettime(CLOCK_THREAD_CPUTIME_ID,&value))return 0;
    return uint64_t(value.tv_sec)*1000000000+uint64_t(value.tv_nsec);
#else
    return 0;
#endif
}
inline uint64_t processCpuNanos(){
#ifdef __linux__
    timespec value{};if(clock_gettime(CLOCK_PROCESS_CPUTIME_ID,&value))return 0;
    return uint64_t(value.tv_sec)*1000000000+uint64_t(value.tv_nsec);
#else
    return 0;
#endif
}
inline int allowedCpu(int excluded=-1){
#ifdef __linux__
    cpu_set_t mask;CPU_ZERO(&mask);if(sched_getaffinity(0,sizeof(mask),&mask))return -1;
    for(int i=0;i<CPU_SETSIZE;++i)if(i!=excluded&&CPU_ISSET(i,&mask))return i;
#else
    (void)excluded;
#endif
    return -1;
}
inline bool pinCurrentThread(int cpu){
#ifdef __linux__
    if(cpu<0||cpu>=CPU_SETSIZE)return false;
    cpu_set_t mask;CPU_ZERO(&mask);CPU_SET(cpu,&mask);return pthread_setaffinity_np(pthread_self(),sizeof(mask),&mask)==0;
#else
    (void)cpu;return false;
#endif
}
inline bool isPinned(int cpu){
#ifdef __linux__
    cpu_set_t mask;CPU_ZERO(&mask);return sched_getaffinity(0,sizeof(mask),&mask)==0&&CPU_COUNT(&mask)==1&&CPU_ISSET(cpu,&mask);
#else
    (void)cpu;return false;
#endif
}
struct Event {ShadowEvent value{};uint64_t admitted_ns{},scheduled_ns{};};
using Worker=server_shadow::ObservationWorker<Event,ShadowPayload,16>;
struct Sample {
    ShadowEvent::Kind kind{};double queue_us{},service_wall_us{},service_cpu_us{},response_us{},producer_late_us{};
    bool accepted{},computed{};
};
struct Trace {
    std::array<Sample,4096> samples{};size_t used{};bool overflow{},pinned{},cpu_supported{true};
    ShadowPayload last_computed{};
};
class Processor final:public Worker::Processor {
    ShadowProcessor<> inner_;Trace& trace_;int cpu_;bool initialized_{};
public:
    Processor(TrajectorySettings settings,const ExposureKnot& initial,const std::vector<Node>& prior,Trace& trace,int cpu)
        :inner_(settings,initial,prior,ShadowCaptureMode::OrderedPerRecord),trace_(trace),cpu_(cpu){}
    Worker::Processed process(const Event& e,uint64_t host,std::stop_token stop)override{
        if(!initialized_){trace_.pinned=isPinned(cpu_);initialized_=true;}
        if(!trace_.pinned)return {false,false,0,{}};
        const auto before=nanos(),cpu_before=cpuNanos();const auto result=inner_.process(e.value,host,stop);const auto cpu_after=cpuNanos(),after=nanos();
        trace_.cpu_supported&=cpu_before>0&&cpu_after>=cpu_before;
        if(trace_.used==trace_.samples.size())trace_.overflow=true;
        else trace_.samples[trace_.used++]={e.value.kind,double(before-e.admitted_ns)*.001,double(after-before)*.001,double(cpu_after-cpu_before)*.001,
            double(after-e.scheduled_ns)*.001,double(e.admitted_ns-e.scheduled_ns)*.001,result.accepted,result.computed};
        if(result.computed)trace_.last_computed=result.value;
        return {result.accepted,result.computed,result.last_evidence_us,result.value};
    }
};
struct Summary {double queue_p99_us{},wall_p99_us{},cpu_p99_us{},dispatch_p99_us{},response_p99_us{},response_max_us{},producer_late_max_us{};size_t samples{};};
inline double percentile(std::vector<double> values){if(values.empty())return 0;std::sort(values.begin(),values.end());return values[size_t(.99*(values.size()-1))];}
inline Summary summarize(const Trace& trace,ShadowEvent::Kind kind){
    Summary s;std::vector<double> queue,wall,cpu,dispatch,response;
    for(size_t i=0;i<trace.used;++i){const auto& v=trace.samples[i];if(v.kind!=kind)continue;++s.samples;queue.push_back(v.queue_us);wall.push_back(v.service_wall_us);cpu.push_back(v.service_cpu_us);
        dispatch.push_back(std::max(0.,v.service_wall_us-v.service_cpu_us));response.push_back(v.response_us);s.response_max_us=std::max(s.response_max_us,v.response_us);s.producer_late_max_us=std::max(s.producer_late_max_us,v.producer_late_us);}
    s.queue_p99_us=percentile(queue);s.wall_p99_us=percentile(wall);s.cpu_p99_us=percentile(cpu);s.dispatch_p99_us=percentile(dispatch);s.response_p99_us=percentile(response);return s;
}
} // namespace test_local::relative_navigation::conditional_likelihood::deadline_probe

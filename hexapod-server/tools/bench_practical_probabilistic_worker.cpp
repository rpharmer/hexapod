#include "support/practical_probabilistic_worker.hpp"
#include "support/practical_probabilistic_tilt.hpp"
#include <nlohmann/json.hpp>
#include <atomic>
#include <ctime>
#include <iostream>
#if defined(__linux__)
#include <sys/resource.h>
#endif

using Json=nlohmann::json;
namespace p=practical_probabilistic;
static uint64_t percentile(std::vector<uint64_t> a,double probability){
    if(a.empty())return 0;
    std::sort(a.begin(),a.end());return a[size_t(std::ceil(probability*a.size()))-1];
}
int main(int argc,char** argv){
    try{
        uint64_t duration=2000,load_count=0;bool tilt99=false;
        for(int i=1;i<argc;++i){
            const std::string arg=argv[i];
            if(arg=="--tilt-region-99"){if(tilt99)throw std::invalid_argument("duplicate tilt profile");tilt99=true;continue;}
            if(i+1>=argc)throw std::invalid_argument("missing argument");
            const std::string value=argv[++i];size_t end=0;const auto n=std::stoull(value,&end);if(end!=value.size()||value.empty()||value[0]=='-')throw std::invalid_argument("invalid unsigned argument");
            if(arg=="--duration-ms")duration=n;else if(arg=="--load-threads")load_count=n;else throw std::invalid_argument("unknown argument");
        }
        if(duration<500||duration>60000||duration%5||load_count>4)throw std::invalid_argument("duration 500..60000 ms in 5 ms units; load threads 0..4");
        p::Model model;for(auto& sd:model.persistent_sd)sd*=1.7;
        const std::array<double,9> common{.0004,-.0003,.0002,.0002,-.0001,.00015,.003,-.002,.001};
        for(size_t i=0;i<9;++i)for(size_t j=0;j<=i;++j){
            const double sd=i<3?.0007:i<6?.0008:.010;
            model.white[i][j]=model.white[j][i]=1.7*1.7*common[i]*common[j]+(i==j?sd*sd:0);
        }
        std::atomic<double> sink{};std::vector<std::jthread> loads;
        for(uint64_t i=0;i<load_count;++i)loads.emplace_back([&](std::stop_token stop){double x=.1;while(!stop.stop_requested()){for(unsigned k=0;k<10000;++k)x=std::sin(x)+1.0001;sink.store(x,std::memory_order_relaxed);}});
        p::Worker worker(model);const auto start=p::Worker::steadyNow();
        if(!worker.reset(1,start,p::SessionProfile::DeclaredSynthetic))throw std::runtime_error("initial reset rejected");
        std::vector<uint64_t> latencies,queues,query_compute;uint64_t missing=0,late=0,fresh=0,invalid=0;
        uint64_t tilt_regions=0,tilt_projection_cpu_ns=0,tilt_projection_failed=0;
        Json rows=Json::array();
        const auto cpu_start=std::clock();
        for(uint64_t k=0;k<=duration/5;++k){
            const auto q=start+k*5000;
            std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::microseconds(q)));
            const auto delivered=p::Worker::steadyNow();
            p::Event e;e.kind=p::Kind::Imu;e.sequence=k+1;e.start=e.end=q;e.delivered=delivered;e.values[8]=model.gravity;
            if(!worker.submit(1,e))++missing;
            if(k%20==0){auto range=e;range.kind=p::Kind::Range;range.sequence=k/20+1;range.values={};range.values[0]=.155;if(!worker.submit(1,range))++missing;}
            if(k&&k%4==0){auto flow=e;flow.kind=p::Kind::Flow;flow.sequence=k/4;flow.start=q-20000;flow.values={};if(!worker.submit(1,flow))++missing;}
            if(!worker.query(1,q)){++missing;continue;}
            const auto result=worker.take(1000);if(!result){++missing;continue;}
            const auto& r=*result;
            bool tilt_available=false;
            if(tilt99&&r.state&&r.fresh.tilt){
                const auto cpu_before=p::Worker::threadCpuNow();
                try{const auto region=p::tiltRegion(*r.state,.99);tilt_available=!region.control_authority&&!region.uncertainty_qualified;}
                catch(const std::exception&){++tilt_projection_failed;}
                const auto cpu_after=p::Worker::threadCpuNow();if(cpu_after>=cpu_before)tilt_projection_cpu_ns+=cpu_after-cpu_before;
            }
            // End-to-end observation deadline includes consumer-side projection.
            const auto observed=tilt99?p::Worker::steadyNow():r.consumed;
            const uint64_t latency=observed>=q?observed-q:0;
            latencies.push_back(latency);queues.push_back(r.dequeued>=q?r.dequeued-q:0);query_compute.push_back(r.compute_us);
            const bool worker_deadline=r.outcome==p::Worker::Outcome::DeadlineMiss;
            const bool deadline=worker_deadline||observed<q||latency>50000;
            late+=deadline;fresh+=!deadline&&r.fresh.height&&r.fresh.velocity&&r.fresh.tilt;
            // A projection finishing late is withheld, not published as fresh.
            tilt_available=tilt_available&&!deadline&&observed>=r.state->imu&&observed-r.state->imu<=50000;
            tilt_regions+=tilt_available;
            invalid+=bool((worker_deadline||r.epoch!=1||r.generation==0)&&r.state.has_value());
            invalid+=r.control_authority;
            rows.push_back({{"query_offset_us",q-start},{"query_to_consumption_us",latency},{"query_to_dequeue_us",queues.back()},{"query_compute_us",r.compute_us},
                            {"deadline_miss",deadline},{"transport_fresh_h_v_t",{!deadline&&r.fresh.height,!deadline&&r.fresh.velocity,!deadline&&r.fresh.tilt}},
                            {"state_present",!deadline&&r.state.has_value()},{"tilt99_available",tilt_available}});
        }
        const double wall=double(p::Worker::steadyNow()-start)*1e-6,process_cpu=double(std::clock()-cpu_start)/CLOCKS_PER_SEC;
        const auto stats=worker.stats();worker.shutdown();for(auto& load:loads)load.request_stop();loads.clear();
        uint64_t rss=0;
#if defined(__linux__)
        rusage usage{};if(getrusage(RUSAGE_SELF,&usage)==0)rss=uint64_t(usage.ru_maxrss)*1024;
#endif
        std::cout<<Json{{"scope","reference_host_test_local_worker_not_qualification"},{"duration_ms",duration},{"synthetic_cpu_load_threads",load_count},
            {"scheduled_queries",duration/5+1},{"consumed_queries",rows.size()},{"missing_or_rejected_posts",missing},{"deadline_misses",late},
            {"invalid_results",invalid},{"transport_fresh_queries",fresh},{"all_transport_deadlines_met",late==0&&missing==0},
            {"tilt_region_probability",tilt99?Json(.99):Json(nullptr)},{"tilt_regions_observed",tilt_regions},
            {"tilt_projection_failures",tilt_projection_failed},
            {"tilt_projection_cpu_percent_one_core",wall>0?100*double(tilt_projection_cpu_ns)*1e-9/wall:0},
            {"query_to_consumption_p99_us",percentile(latencies,.99)},{"query_to_dequeue_p99_us",percentile(queues,.99)},{"query_compute_p99_us",percentile(query_compute,.99)},
            {"worker_compute_cpu_percent_one_core",wall>0?100*double(stats.compute_cpu_ns)*1e-9/wall:0},
            {"worker_thread_cpu_measured",stats.compute_cpu_ns>0},{"process_cpu_percent_including_synthetic_load",wall>0?100*process_cpu/wall:0},
            {"process_peak_rss_bytes",rss},{"queue_peak",stats.queue_peak},{"result_peak",stats.result_peak},{"retained_peak",stats.retained_peak},{"applications_peak",stats.applications_peak},
            {"overflows",stats.overflows},{"rejected_events",stats.rejected},
            {"model",{{"persistent_sd",model.persistent_sd},{"white_covariance",model.white},{"range_sd_m",model.range_sd},{"range_bias_sd_m",model.range_bias_sd},{"flow_integral_sd_rad",model.flow_sd},{"accel_process_density",model.accel_process_density}}},
            {"rows",rows},{"limitations",{"in_process_synthetic_stationary_source","no_network_or_source_driver","transport_fresh_is_not_covariance_admission","not_sim_idle_or_sim_walk_load","not_Pi_timing"}},
            {"software_qualified",false},{"hardware_qualified",false},{"control_authority",false}}.dump(2)<<'\n';
        return 0;
    }catch(const std::exception& e){std::cerr<<"worker benchmark rejected: "<<e.what()<<'\n';return 2;}
}

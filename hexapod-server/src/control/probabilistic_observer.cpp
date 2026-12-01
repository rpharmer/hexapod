#include "observation/probabilistic_observer.hpp"
#include "observation/completed_endpoint_collection.hpp"
#include "../../tools/support/practical_probabilistic_worker.hpp"
#include "../../tools/support/practical_probabilistic_tilt.hpp"
#include "../../tools/support/practical_interval_worker.hpp"

namespace probabilistic_observer {
namespace p=practical_probabilistic;
namespace wire=probabilistic_observation;
namespace interval=practical_interval;
namespace {
// Adapt scheduling only. Point and interval equations/sessions remain separate.
class Backend {
    std::unique_ptr<p::Worker> point_;std::unique_ptr<interval::Worker> interval_;
public:
    struct Result:p::Worker::Result {bool completed_at_query{};uint64_t clock_domain{},input_revision{},data_ready{},max_assimilated{};};
    Backend(p::Model model,Observer::Clock clock,bool completed){
        if(completed)interval_=std::make_unique<interval::Worker>(model,std::move(clock));
        else point_=std::make_unique<p::Worker>(model,std::move(clock));
    }
    bool reset(const Message& m){return interval_?
        interval_->reset(m.epoch,m.start_us,m.clock_domain,m.imu_source,m.acceleration_operator):
        point_->reset(m.epoch,m.start_us,p::SessionProfile::DeclaredSynthetic);}
    void invalidate(uint64_t epoch,uint64_t now){
        if(interval_)interval_->invalidate();else point_->reset(epoch,now,p::SessionProfile::UnknownPhysical);
    }
    bool submit(uint64_t epoch,uint64_t domain,const p::Event& event){return interval_?interval_->submit(epoch,domain,event):point_->submit(epoch,event);}
    bool query(uint64_t epoch,uint64_t at,uint64_t ready=0,uint64_t max_assimilated=0){
        return interval_?interval_->query(epoch,at,ready,max_assimilated):!ready&&!max_assimilated&&point_->query(epoch,at);
    }
    bool blocked()const{return interval_?interval_->blocked():point_->blocked();}
    std::optional<std::chrono::steady_clock::time_point> waitForIntervalResult(
        uint64_t epoch,uint64_t query,std::chrono::steady_clock::time_point deadline){
        return interval_?interval_->waitForResult(epoch,query,deadline):std::nullopt;
    }
    p::Worker::Stats stats()const{
        if(point_)return point_->stats();
        const auto s=interval_->stats();p::Worker::Stats out;
        out.resets=s.resets;out.processed=s.processed;out.cancelled=s.cancelled;out.overflows=s.overflows;
        out.deadline_misses=s.deadline_misses;out.rejected=s.rejected;out.queue_peak=s.queue_peak;
        out.result_peak=s.result_peak;out.retained_peak=s.retained_peak;out.applications_peak=s.applications_peak;return out;
    }
    std::optional<Result> take(){
        Result out;
        if(point_){auto r=point_->take(0);if(!r)return {};static_cast<p::Worker::Result&>(out)=std::move(*r);return out;}
        auto r=interval_->take();if(!r)return {};
        out.generation=r->generation;out.epoch=r->epoch;out.query=r->query;out.dequeued=r->dequeued;out.completed=r->completed;out.consumed=r->consumed;
        out.data_ready=r->data_ready;out.max_assimilated=r->max_assimilated;
        out.outcome=r->outcome==interval::Worker::Outcome::DeadlineMiss?p::Worker::Outcome::DeadlineMiss:
            r->outcome==interval::Worker::Outcome::Snapshot?p::Worker::Outcome::Snapshot:p::Worker::Outcome::Unavailable;
        if(r->observation){const auto& o=*r->observation;out.state=o.state;out.clock_domain=o.clock_domain;out.completed_at_query=o.current_complete;
            out.input_revision=o.input_revision;
            out.fresh=p::publication(out.query,out.consumed,o.state.imu,o.state.range,o.state.flow,
                o.height_observable,o.velocity_observable,o.tilt_observable);}
        return out;
    }
};
}
struct Observer::Impl {
    Clock clock;std::shared_ptr<IInputSource> source;std::unique_ptr<Backend> worker;
    std::optional<CompletedEndpointCollection> collection;
    mutable std::mutex cache_mutex;wire::Snapshot cache;
    uint64_t epoch{},last_query{},last_interval_end{},interval_start{},interval_domain{},last_step{},input_requests{},queried_requests{},projection_deadline_misses{};
    bool active{},tilt99_enabled{},completed_interval{};
    Impl(Settings s,std::shared_ptr<IInputSource> input,Clock c):clock(std::move(c)),source(std::move(input)){
        if(!s.enabled)return;
        tilt99_enabled=s.tilt99_observation;cache.tilt99_enabled=tilt99_enabled;
        completed_interval=s.profile==Profile::DeclaredSyntheticCompletedInterval;cache.completed_interval=completed_interval;
        cache.health=wire::Health::Unsupported;
        if(s.collect_interval_endpoints){if(!completed_interval)return;collection.emplace();cache.collection_allowance_us=CompletedEndpointCollection::AllowanceUs;}
        if(!clock||!source||(!completed_interval&&s.profile!=Profile::DeclaredSyntheticPointImuFlowRange)||!s.model)return;
        const auto& in=*s.model;p::Model m;
        m.gravity=in.gravity;m.range_sd=in.range_sd;m.range_bias_sd=in.range_bias_sd;m.flow_sd=in.flow_sd;
        m.accel_process_density=in.accel_process_density;m.camera=in.camera;m.sonar=in.sonar;
        m.persistent_sd=in.persistent_sd;m.white=in.white;
        try{
            const auto now=clock();p::Filter validate(now,m);(void)validate;
            for(double v:m.camera)if(!std::isfinite(v)||std::abs(v)>.5)return;
            for(double v:m.sonar)if(!std::isfinite(v)||std::abs(v)>.5)return;
            worker=std::make_unique<Backend>(m,clock,completed_interval);cache.health=wire::Health::Waiting;
        }catch(const std::exception&){worker.reset();}
    }
    void store(wire::Snapshot out){
        out.tilt99_enabled=tilt99_enabled;
        out.completed_interval=completed_interval;
        out.collection_allowance_us=collection?CompletedEndpointCollection::AllowanceUs:0;
        if(worker){const auto stats=worker->stats();out.overflows=stats.overflows;out.deadline_misses=stats.deadline_misses+projection_deadline_misses;out.rejected=stats.rejected;out.resets=stats.resets;}
        std::lock_guard lock(cache_mutex);cache=out;
    }
    void revoke(wire::Health why,uint64_t now){
        // Unknown profile invalidates the generation synchronously, fencing any
        // in-flight result. Only an explicit increasing-epoch reset re-arms it.
        worker->invalidate(epoch,now);active=false;
        if(collection)collection->invalidate();
        wire::Snapshot out;out.epoch=epoch;out.sampled_us=now;out.health=why;store(out);
    }
    void step(bool bus_ok){
        if(!worker)return;
        const auto now=clock();
        if(completed_interval&&last_step&&now<last_step){revoke(wire::Health::RestartRequired,now);last_step=now;return;}
        last_step=now;
        if(!bus_ok){if(active)revoke(wire::Health::BusUnavailable,now);return;}
        bool source_drained=false;
        for(size_t i=0;i<16;++i){
            const auto message=source->tryTake(now);if(!message){source_drained=true;break;}
            if(message->type==Message::Type::End){revoke(wire::Health::Stopped,now);return;}
            if(message->type==Message::Type::SourceLost){revoke(wire::Health::RestartRequired,now);return;}
            if(message->type==Message::Type::Reset){
                if(message->epoch<=epoch||!message->start_us||message->start_us>now){revoke(wire::Health::RestartRequired,now);return;}
                epoch=message->epoch;last_query=last_interval_end=input_requests=queried_requests=0;
                interval_start=message->start_us;
                interval_domain=message->clock_domain;
                active=worker->reset(*message);
                if(collection&&active&&!collection->reset(interval_start))active=false;
                wire::Snapshot out;out.epoch=epoch;out.sampled_us=now;out.health=active?wire::Health::Waiting:wire::Health::RestartRequired;store(out);
                if(!active)return;
            }else if(message->type!=Message::Type::Event){revoke(wire::Health::RestartRequired,now);return;
            }else if(active){
                const auto& e=message->event;
                if(message->epoch!=epoch||size_t(e.kind)>2){revoke(wire::Health::RestartRequired,now);return;}
                p::Event event{p::Kind(e.kind),e.sequence,e.start_us,e.end_us,e.delivered_us,e.values};
                if(completed_interval&&(message->imu_source!=ImuSourceKind::PhysicsSimulation||
                   message->acceleration_operator!=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom)){
                    revoke(wire::Health::RestartRequired,now);return;
                }
                if(collection){
                    if(message->clock_domain!=interval_domain||!collection->submit(e,now)){revoke(wire::Health::RestartRequired,now);return;}
                }else if(!worker->submit(epoch,message->clock_domain,event)){revoke(wire::Health::RestartRequired,now);return;}
                if(completed_interval)++input_requests;
                if(completed_interval&&e.kind==Kind::Imu)last_interval_end=std::max(last_interval_end,e.end_us);
            }
        }
        const auto interval_anchor=last_interval_end?last_interval_end:interval_start;
        if(completed_interval&&active&&interval_anchor&&now>=interval_anchor&&now-interval_anchor>50000){
            revoke(wire::Health::RestartRequired,now);return;
        }
        // Consume before posting the next query: no wait, no held-result reuse.
        while(auto result=worker->take()){
            wire::Snapshot out;out.epoch=epoch;out.estimate_us=result->query;out.completed_us=result->completed;out.sampled_us=now;
            out.tilt99_enabled=tilt99_enabled;
            out.completed_interval=completed_interval;out.query_us=result->query;
            out.completed_at_query=result->completed_at_query;out.clock_domain=result->clock_domain;
            out.input_revision=result->input_revision;
            out.collection_allowance_us=collection?CompletedEndpointCollection::AllowanceUs:0;
            out.data_ready_us=result->data_ready;out.max_assimilated_end_us=result->max_assimilated;
            out.health=result->outcome==p::Worker::Outcome::DeadlineMiss?wire::Health::DeadlineMiss:wire::Health::Unavailable;
            if(result->state&&result->epoch==epoch){
                const auto& s=*result->state;const std::array<size_t,3> index{0,4,5};
                if(completed_interval)out.estimate_us=s.time;
                for(size_t i=0;i<3;++i){out.mean[i]=s.x[index[i]];for(size_t j=0;j<3;++j)out.covariance[i*3+j]=s.p[index[i]][index[j]];}
                out.imu_us=s.imu;out.range_us=s.range;out.flow_us=s.flow;
                const double major=.5*s.p[4][4]+.5*s.p[5][5]+std::hypot(.5*(s.p[4][4]-s.p[5][5]),s.p[4][5]);
                const bool domain=wire::finite(out)&&out.mean[0]>=.05&&out.mean[0]<=.35&&std::hypot(out.mean[1],out.mean[2])<=.25;
                out.height_available=domain&&result->fresh.height&&s.p[0][0]<=std::pow(.04/1.959963984540054,2);
                out.velocity_available=out.height_available&&result->fresh.velocity&&major<=.12*.12/5.99146454710798;
                if(tilt99_enabled&&result->fresh.tilt){
                    try{const auto region=p::tiltRegion(s,.99);out.tilt_rp=region.mean;
                        for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)out.tilt_covariance[i*2+j]=region.covariance[i][j];
                        out.tilt_available=true;
                    }catch(const std::exception&){out.tilt_available=false;}
                    // Projection is part of observation completion, not free time
                    // after the worker's deadline check.
                    out.completed_us=std::max(out.completed_us,clock());out.sampled_us=clock();
                }
                if(out.height_available||out.velocity_available||out.tilt_available)out.health=wire::Health::Ready;
                if(out.completed_us<out.estimate_us||out.completed_us-out.estimate_us>50000){
                    ++projection_deadline_misses;
                    out.height_available=out.velocity_available=out.tilt_available=false;out.health=wire::Health::DeadlineMiss;
                }
                wire::refresh(out,out.sampled_us);
            }
            store(out);
        }
        if(!active)return;
        if(worker->blocked()){active=false;auto out=snapshot(now);out.height_available=out.velocity_available=out.tilt_available=false;out.health=wire::Health::RestartRequired;store(out);return;}
        if(collection){
            // Never query a cutoff while unread due messages remain in the
            // source. Future acquisitions stay outside the worker until their
            // own endpoint, including when a host tick is slightly late.
            if(!source_drained)return;
            for(size_t n=0;n<4;++n){
                const auto group=collection->release(now);
                if(!group){if(collection->blocked())revoke(wire::Health::RestartRequired,now);return;}
                for(const auto& e:group->events){
                    p::Event event{p::Kind(e.kind),e.sequence,e.start_us,e.end_us,e.delivered_us,e.values};
                    if(!worker->submit(epoch,interval_domain,event)){revoke(wire::Health::RestartRequired,now);return;}
                }
                if(!worker->query(epoch,group->query,group->ready,group->max_assimilated)){
                    revoke(wire::Health::RestartRequired,now);return;
                }
                last_query=group->query;
            }
            return;
        }
        // A wall-clock estimator tick need not coincide with a source endpoint.
        // Query the new completed endpoint, never forecast to/retimestamp as now.
        // Completion/consumption and publication retain the ORIGINAL 50 ms expiry.
        const auto query_at=completed_interval?last_interval_end:now;
        const bool revised=completed_interval&&query_at==last_query&&input_requests>queried_requests;
        if(active&&query_at&&(query_at>last_query||revised)&&worker->query(epoch,query_at)){
            last_query=query_at;queried_requests=input_requests;
        }
    }
    wire::Snapshot snapshot(uint64_t now)const{
        std::unique_lock lock(cache_mutex,std::try_to_lock);
        if(!lock.owns_lock()){wire::Snapshot out;out.health=wire::Health::Unavailable;out.sampled_us=now;
            out.collection_allowance_us=collection?CompletedEndpointCollection::AllowanceUs:0;
            out.completed_interval=completed_interval;out.tilt99_enabled=tilt99_enabled;return out;}
        auto out=cache;wire::refresh(out,now);return out;
    }
};
Observer::Observer(Settings s,std::shared_ptr<IInputSource> input,Clock clock):impl_(std::make_unique<Impl>(s,std::move(input),std::move(clock))){}
Observer::~Observer()=default;
void Observer::step(bool bus_ok){impl_->step(bus_ok);}
wire::Snapshot Observer::snapshot(uint64_t now)const{return impl_->snapshot(now);}
bool Observer::hasWorker()const{return bool(impl_->worker);}
std::optional<std::chrono::steady_clock::time_point> Observer::waitForIntervalResult(
    uint64_t epoch,uint64_t query,std::chrono::steady_clock::time_point deadline){
    return impl_->worker?impl_->worker->waitForIntervalResult(epoch,query,deadline):std::nullopt;
}
} // namespace probabilistic_observer

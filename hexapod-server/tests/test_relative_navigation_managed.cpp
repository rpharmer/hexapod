#include "support/relative_navigation_managed_fixture.hpp"
#include "utils/managed_observation_session.hpp"
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace {
void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class P>void await(P p){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(45);
    while(!p()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("managed numerical timeout");std::this_thread::sleep_for(std::chrono::microseconds(100));}}
}
int main(){try{
    cl::ManagedReplayFixture f;f.steps=128;std::atomic<uint64_t> clock{f.time(0)};
    server_shadow::ManagedSessionSettings settings;settings.session.enabled=true;settings.session.source=server_shadow::SessionSource::Synthetic;
    settings.session.manifest_id=970101;settings.checkpoint_interval=23;
    settings.session.worker.clock={&clock,[](void* p)noexcept{return static_cast<std::atomic<uint64_t>*>(p)->load();}};
    auto audit=std::make_shared<cl::ManagedReplayAudit>();
    server_shadow::ManagedObservationSession<cl::ShadowEvent,cl::ShadowPayload,32,64> manager(settings,std::make_unique<cl::ManagedReplayProcessor>(f,audit));
    cl::ShadowProcessor<> reference(f.settings(),f.knot(0),f.prior(),cl::ShadowCaptureMode::OrderedPerRecord);
    for(unsigned i=1;i<=f.steps;++i){clock=f.time(i);
        for(const auto& e:{cl::shadowPlan(f.plan(i)),cl::shadowPrediction(f.knot(i)),cl::shadowObservation(f.record(i))}){
            require(manager.submit(e,f.time(i))==server_shadow::Submission::Accepted,"bounded ingress lost synthetic history");
            require(reference.process(e,f.time(i),{}).accepted,"uninterrupted numerical oracle rejected");}
        if(i%4==0)await([&]{const auto h=manager.snapshotHealth();require(h.history_complete,"history fence tripped");return h.ingress_forwarded==3*i;});
    }
    const auto before=manager.snapshotHealth().manager_checkpoints;require(manager.requestCheckpoint(),"final checkpoint request");
    await([&]{return manager.snapshotHealth().manager_checkpoints>before;});const auto snapshot=audit->snapshot();
    require(snapshot&&cl::sameManagedState(snapshot->audit(),reference.modelAudit().audit())&&
        cl::sameManagedState(snapshot->canonicalAnchorAudit(),reference.modelAudit().canonicalAnchorAudit()),"managed live/anchor Gaussian history differs");
    const auto h=manager.snapshotHealth();manager.requestStop();manager.join();
    require(h.ingress_admitted==384&&h.ingress_forwarded==384&&!h.ingress_lost&&!manager.trySnapshot().computed,"accounting/shutdown fence");
    std::cout<<"{\"case\":\"managed_numerical_replay\",\"steps\":128,\"events\":384,\"checkpoints\":"<<h.manager_checkpoints<<",\"model_and_anchor_exact\":true,\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

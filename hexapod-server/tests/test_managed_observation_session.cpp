#include "utils/managed_observation_session.hpp"
#include <iostream>

namespace {
using namespace server_shadow;unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
template<class P>void await(P p){const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(!p()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("managed session wait timed out");std::this_thread::yield();}}
struct Clock {std::atomic<uint64_t> now{1000000};ManagedSessionSettings settings(size_t interval=4){ManagedSessionSettings s;
    s.session.enabled=true;s.session.source=SessionSource::Synthetic;s.session.manifest_id=801;s.checkpoint_interval=interval;
    s.session.worker.clock={this,[](void* p)noexcept{return static_cast<Clock*>(p)->now.load();}};return s;}};
struct Event {uint64_t id{},evidence{1000000};bool reject{};};struct Payload {uint64_t id{},count{},digest{},host{};};
struct Audit {std::atomic<uint64_t> count{},digest{},host{},checkpoint_count{},checkpoint_digest{};};
struct Gate {std::mutex mutex;std::condition_variable cv;std::atomic<bool> entered{};bool released{};
    void block(){std::unique_lock lock(mutex);entered=true;cv.wait(lock,[this]{return released;});}
    void release(){{std::lock_guard lock(mutex);released=true;}cv.notify_all();}};
struct ReleaseOnExit {Gate& gate;~ReleaseOnExit(){gate.release();}};
class Processor final:public ReplayableObservationProcessor<Event,Payload,2> {
    uint64_t count_{},digest_{};Audit* audit_{};Gate* gate_{};std::atomic<bool>* fail_once_{};
public:
    Processor(Audit* audit=nullptr,Gate* gate=nullptr,std::atomic<bool>* fail_once=nullptr):audit_(audit),gate_(gate),fail_once_(fail_once){}
    std::unique_ptr<ReplayableObservationProcessor<Event,Payload,2>> cloneCheckpoint()const override{
        if(gate_&&count_==1&&!gate_->entered.load())gate_->block();
        if(audit_){audit_->checkpoint_count=count_;audit_->checkpoint_digest=digest_;}
        return std::make_unique<Processor>(*this);
    }
    ObservationWorker<Event,Payload,2>::Processed process(const Event& e,uint64_t host,std::stop_token)override{
        // Test-only execution failure, not a new model prior on replay.
        if(e.id==2&&fail_once_&&fail_once_->exchange(false))return {false,false,0,{}};
        ++count_;digest_=digest_*31+e.id;
        if(audit_){audit_->count=count_;audit_->digest=digest_;audit_->host=host;}
        return {!e.reject,true,e.evidence,{e.id,count_,digest_,host}};
    }
};
template<size_t Ingress=8>using Manager=ManagedObservationSession<Event,Payload,Ingress,8,2>;
uint64_t digest(unsigned count){uint64_t d=0;for(unsigned i=1;i<=count;++i)d=d*31+i;return d;}
void automatic(){Clock c;Audit audit;Manager<> m(c.settings(),std::make_unique<Processor>(&audit));
    std::atomic<bool> reader_bad{};std::jthread reader([&](std::stop_token stop){while(!stop.stop_requested()){
        const auto h=m.snapshotHealth();const auto v=m.trySnapshot();
        if(v.control_qualified||v.confidence_qualified||h.ingress_queued>8||h.ingress_peak>8)reader_bad=true;
        std::this_thread::yield();}});
    for(unsigned i=1;i<=96;++i){check(m.submit({i},1000000)==Submission::Accepted,"continuous source admits without calling lifecycle methods");
        await([&]{return m.snapshotHealth().processed>=i;});}
    const auto before=m.snapshotHealth().manager_checkpoints;check(m.requestCheckpoint(),"explicit final audit checkpoint request");
    await([&]{return m.snapshotHealth().manager_checkpoints>before;});const auto h=m.snapshotHealth();
    check(audit.checkpoint_count==96&&audit.checkpoint_digest==digest(96),"automatic checkpoint history equals uninterrupted oracle");
    check(h.history_complete&&h.ingress_admitted==96&&h.ingress_forwarded==96&&h.ingress_lost==0&&h.manager_checkpoints>=24,"bounded continuous operation rotates journal before fullness");
    check(!m.requestRecovery(),"healthy manager cannot authorize a future unrelated recovery");m.requestStop();m.join();check(!m.trySnapshot().computed,"stop fences manager publication");
    reader.request_stop();reader.join();check(!reader_bad,"concurrent reader cannot acquire authority or observe unbounded ingress");
}
void bufferedAge(){Clock c;Audit audit;Gate gate;Manager<4> m(c.settings(6),std::make_unique<Processor>(&audit,&gate));
    ReleaseOnExit release{gate};
    check(m.submit({1},1000000)==Submission::Accepted,"seed before slow checkpoint");await([&]{return m.trySnapshot().computed;});m.requestCheckpoint();await([&]{return gate.entered.load();});
    check(!m.trySnapshot().computed,"checkpoint fence hides pre-generation result");
    for(unsigned i=2;i<=4;++i)check(m.submit({i},1000000)==Submission::Accepted,"ingress retains inputs while checkpoint owns session lock");
    check(m.snapshotHealth().ingress_queued==3,"buffer bounded and visible while clone blocked");c.now=1060001;gate.release();
    await([&]{return m.snapshotHealth().processed>=4;});await([&]{return m.snapshotHealth().stale_completions>=3;});
    const auto v=m.trySnapshot();check(!v.computed&&v.value.count==0&&audit.host==1000000,"upstream wait counts toward freshness; original receipt time unchanged");
    check(m.submit({5,1060001},1060001)==Submission::Accepted,"new genuine raw evidence");
    Manager<4>::View fresh;await([&]{fresh=m.trySnapshot();return fresh.computed&&fresh.value.id==5;});
    check(fresh.value.count==5&&fresh.value.digest==digest(5)&&fresh.value.host==1060001,"buffered sequence processed once in order with learned state retained");
    check(!fresh.control_qualified&&!fresh.confidence_qualified,"managed service cannot acquire authority");
}
void overflow(){Clock c;Gate gate;Manager<2> m(c.settings(6),std::make_unique<Processor>(nullptr,&gate));
    ReleaseOnExit release{gate};
    m.submit({1},1000000);await([&]{return m.trySnapshot().computed;});m.requestCheckpoint();await([&]{return gate.entered.load();});
    check(m.submit({2},1000000)==Submission::Accepted&&m.submit({3},1000000)==Submission::Accepted,"fill bounded upstream retention");
    check(m.submit({4},1000000)==Submission::InputLost,"real upstream exhaustion cannot silently overwrite old input");
    auto h=m.snapshotHealth();check(!h.computed&&!h.history_complete&&h.ingress_lost==1&&h.ingress_queued==2,"actual lost input immediately invalidates history during checkpoint");
    check(!m.requestRecovery()&&!m.trySnapshot().computed,"no automatic or requested reset can invent exhausted ingress data");gate.release();m.join();
}
void recoveryAndDisabled(){Clock c;Manager<> m(c.settings(),std::make_unique<Processor>());
    m.submit({1,1000000,true},1000000);await([&]{return m.snapshotHealth().manager_phase==uint64_t(ManagerPhase::AwaitingRecovery);});
    check(m.snapshotHealth().recovery_attempts==0,"source fault never triggers automatic replay");check(m.requestRecovery(),"explicit management recovery request");
    await([&]{return m.snapshotHealth().rejected_recoveries==1;});check(!m.trySnapshot().computed,"deterministically invalid event remains rejected after replay");
    m.noteInputLost();check(!m.requestRecovery()&&!m.snapshotHealth().history_complete,"unknown source gap remains fenced");
    ManagedObservationSession<Event,Payload> disabled({});check(disabled.submit({1},1000000)==Submission::Stopped&&!disabled.trySnapshot().computed,"disabled manager starts no model or lifecycle thread");
}
void successfulRecovery(){Clock c;Audit audit;std::atomic<bool> once{true};Manager<> m(c.settings(6),std::make_unique<Processor>(&audit,nullptr,&once));
    check(m.submit({1},1000000)==Submission::Accepted,"recovery initial event");await([&]{return m.trySnapshot().computed;});
    check(m.submit({2},1000000)==Submission::Accepted,"journal retains transient execution failure");
    await([&]{return m.snapshotHealth().manager_phase==uint64_t(ManagerPhase::AwaitingRecovery);});
    check(m.submit({3},1000000)==Submission::Accepted,"ingress remains available while explicit recovery is awaited");
    check(m.snapshotHealth().ingress_queued==1&&m.snapshotHealth().recovery_attempts==0,"no automatic dispatch or recovery across failure");
    check(m.requestRecovery(),"owner explicitly authorizes complete-history replay");
    Manager<>::View v;await([&]{v=m.trySnapshot();return v.computed&&v.value.id==3;});const auto h=m.snapshotHealth();
    check(v.value.count==3&&v.value.digest==digest(3)&&v.value.host==1000000,"complete checkpoint/journal replay preserves learned history before retained ingress resumes");
    check(h.manager_recoveries==1&&h.recovery_attempts==1&&h.replayed_events==2&&h.ingress_lost==0,"one explicit recovery, no replay result publication or invented source input");
}
void retainedWorker(){Clock c;using W=ObservationWorker<Event,Payload,2>;W w(std::make_unique<Processor>(),c.settings().session.worker);
    c.now=1060001;check(w.submitRetained({1},1000000,1000000)==Submission::Accepted,"worker accepts verifiable older same-clock admission");
    await([&]{return w.statistics().publications==1;});check(w.trySnapshot().reason==WorkerReason::Stale,"retained worker admission cannot renew freshness");
    check(w.submitRetained({2},1060001,1060002)==Submission::Faulted,"future upstream admission fails closed");
    ObservationSession<Event,Payload,8,2> session(c.settings().session,std::make_unique<Processor>());
    check(session.submitRetained({1},1060001,1060001)==Submission::Accepted,"retained session clock floor");await([&]{return session.quiescent();});
    check(session.checkpoint()==CheckpointResult::Advanced,"retained clock floor survives worker replacement");
    check(session.submitRetained({2},1060001,1060000)==Submission::Faulted&&!session.trySnapshot().computed,"checkpoint cannot erase original-admission monotonicity");
}
}
int main(){try{automatic();bufferedAge();overflow();recoveryAndDisabled();successfulRecovery();retainedWorker();
    std::cout<<"{\"case\":\"managed_observation_session\",\"checks\":"<<checks<<",\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

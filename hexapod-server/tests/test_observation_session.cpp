#include "utils/observation_session.hpp"
#include <condition_variable>
#include <iostream>

namespace {
using namespace server_shadow;
unsigned checks{};
void check(bool ok,const char* message){++checks;if(!ok)throw std::runtime_error(message);}
template<class P>void await(P predicate){const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(!predicate()){if(std::chrono::steady_clock::now()>until)throw std::runtime_error("session wait timed out");std::this_thread::yield();}}
struct Clock {std::atomic<uint64_t> now{1000000};SessionSettings settings(){
    SessionSettings s;s.enabled=true;s.source=SessionSource::QualifiedReplay;s.manifest_id=73;
    s.worker.clock={this,[](void* p)noexcept{return static_cast<Clock*>(p)->now.load();}};return s;}};
struct Event {uint64_t id{},evidence{1000000};bool reject{},throws{};};
struct Payload {uint64_t count{},digest{},host{},id{};};
struct Gate {std::mutex mutex;std::condition_variable_any cv;std::atomic<bool> entered{};bool released{};
    void wait(std::stop_token stop){std::unique_lock lock(mutex);entered=true;cv.wait(lock,stop,[this]{return released;});}
    void release(){{std::lock_guard lock(mutex);released=true;}cv.notify_all();}};
template<size_t Queue=1>class Processor final:public ReplayableObservationProcessor<Event,Payload,Queue> {
    uint64_t count_{},digest_{};Gate* gate_;bool null_clone_{};
public:
    explicit Processor(Gate* gate=nullptr,bool null_clone=false):gate_(gate),null_clone_(null_clone){}
    std::unique_ptr<ReplayableObservationProcessor<Event,Payload,Queue>> cloneCheckpoint()const override{
        if(null_clone_&&count_)return {};
        return std::make_unique<Processor>(*this);
    }
    typename ObservationWorker<Event,Payload,Queue>::Processed process(const Event& e,uint64_t host,std::stop_token stop)override{
        if(gate_&&e.id==2&&!gate_->entered.load())gate_->wait(stop);
        if(stop.stop_requested())return {};
        if(e.throws)throw std::runtime_error("injected replay exception");
        ++count_;digest_=digest_*31+e.id;return {!e.reject,true,e.evidence,{count_,digest_,host,e.id}};
    }
};
template<size_t Journal=32,size_t Queue=1>using Session=ObservationSession<Event,Payload,Journal,Queue>;
template<class S>auto ready(S& s,uint64_t id){typename S::Worker::View v;await([&]{v=s.trySnapshot();return v.computed&&v.value.id==id;});return v;}
uint64_t digest(unsigned end){uint64_t value=0;for(unsigned i=1;i<=end;++i)value=value*31+i;return value;}
void disabledAndSources(){Session<> disabled({});
    check(disabled.submit({1},1000000)==Submission::Stopped&&!disabled.trySnapshot().computed,"disabled session has no worker or usable output");
    check(disabled.snapshotHealth().state==SessionState::Disabled&&disabled.recover()==RecoveryResult::Disabled,"disabled lifecycle explicit");
    Clock c;for(unsigned variant=0;variant<3;++variant){auto settings=c.settings();if(variant==0)settings.source=SessionSource::LiveUnsupported;
        if(variant==1)settings.manifest_id=0;
        if(variant==2)settings.source=SessionSource::None;
        bool rejected=false;try{Session<> s(settings,std::make_unique<Processor<>>());}catch(const std::invalid_argument&){rejected=true;}
        check(rejected,"undeclared or live source cannot activate this shadow model");}
}
void exactRecovery(){Clock c;Gate gate;Session<> s(c.settings(),std::make_unique<Processor<>>(&gate));
    check(s.recover()==RecoveryResult::NotNeeded,"healthy session never redraws/replays automatically");
    check(s.submit({1},1000000)==Submission::Accepted,"first real event");ready(s,1);
    check(s.submit({2},1000000)==Submission::Accepted,"held event");await([&]{return gate.entered.load();});
    check(s.checkpoint()==CheckpointResult::Busy,"checkpoint cannot copy a processor with in-flight work");
    check(s.submit({3},1000000)==Submission::Accepted,"one queue item");
    check(s.submit({4},1000000)==Submission::RetainedUnderPressure,"worker overflow retained");
    check(s.submit({5},1000000)==Submission::InputLost,"worker's second overflow retained separately in session journal");
    const auto fault=s.snapshotHealth();check(!s.trySnapshot().computed&&fault.history_complete&&fault.journal_size==5,"worker loss fences output but complete journal is recoverable");
    c.now=1060001;
    check(s.recover()==RecoveryResult::Recovered,"explicit complete-history replay repairs worker overflow");
    auto health=s.snapshotHealth();check(health.generation==2&&health.recoveries==1&&health.lost==1&&health.journal_size==5&&health.replayed_events==5,"recovery accounting preserves prior generation's loss");
    check(!s.trySnapshot().computed&&health.state==SessionState::AwaitingEvidence,"replayed old results are not republished with fresh admission time");
    check(s.submit({6},1060001)==Submission::Accepted,"fresh receipt containing old evidence");
    await([&]{return s.snapshotHealth().processed>=fault.processed+1;});
    await([&]{return s.snapshotHealth().publications>=2;});
    check(!s.trySnapshot().computed,"recovery and a new receipt cannot freshen the original raw evidence");
    await([&]{return !s.snapshotHealth().pending_retry;});
    check(s.submit({7,1060001},1060001)==Submission::Accepted,"new genuine evidence after replay");auto v=ready(s,7);
    check(v.value.count==7&&v.value.digest==digest(7)&&v.value.host==1060001,"each original event, including lost queue event, contributes exactly once");
    check(!v.control_qualified&&!v.confidence_qualified,"recovery confers no control/confidence authority");
    await([&]{return s.checkpoint()==CheckpointResult::Advanced;});health=s.snapshotHealth();
    check(health.checkpoint_sequence==7&&health.journal_size==0&&health.checkpoints==1&&health.generation==3,"quiescent checkpoint compacts journal without resetting model");
    check(!s.trySnapshot().computed,"checkpoint rotation cannot renew old evidence");
    for(unsigned i=8;i<=30;++i){check(s.submit({i,1060001},1060001)==Submission::Accepted,"post-checkpoint input");v=ready(s,i);
        check(v.value.count==i&&v.value.digest==digest(i),"checkpoint preserves all earlier learned state");
        await([&]{return s.checkpoint()==CheckpointResult::Advanced;});}
    check(s.snapshotHealth().journal_size==0&&s.snapshotHealth().last_event_sequence==30,"repeated bounded compaction retains global event identity");
    s.stop();check(!s.trySnapshot().computed&&s.snapshotHealth().state==SessionState::Stopped,"shutdown fences service output");
}
void stickyLoss(){Clock c;Session<4,8> s(c.settings(),std::make_unique<Processor<8>>());
    for(unsigned i=1;i<=4;++i){s.submit({i},1000000);ready(s,i);}
    check(s.submit({5},1000000)==Submission::InputLost,"bounded journal fails closed at capacity instead of evicting history");
    check(s.recover()==RecoveryResult::Rejected&&!s.snapshotHealth().history_complete&&!s.trySnapshot().computed,"journal exhaustion is not repaired by a fresh prior");
    Session<> external(c.settings(),std::make_unique<Processor<>>());external.submit({1},1000000);ready(external,1);external.noteInputLost();
    check(external.recover()==RecoveryResult::Rejected&&external.snapshotHealth().fault==SessionFault::InputHistoryLost,"actual source loss remains sticky unavailable");
    check(external.checkpoint()==CheckpointResult::Faulted,"checkpoint cannot erase missing source history");
}
void rejectedReplay(){for(unsigned variant=0;variant<4;++variant){Clock c;Session<> s(c.settings(),std::make_unique<Processor<>>());s.submit({1},1000000);ready(s,1);
    Event e{2};if(variant==0)e.reject=true;if(variant==1)e.throws=true;if(variant==2)e.evidence=1000001;if(variant==3)e.evidence=0;
    s.submit(e,1000000);await([&]{return s.snapshotHealth().state==SessionState::Faulted;});
    check(s.recover()==RecoveryResult::Rejected,"source/exception/future/zero evidence cannot become valid by replay");
    const auto h=s.snapshotHealth();check(h.rejected_recoveries==1&&h.journal_size==2&&h.generation==1&&!s.trySnapshot().computed,"failed candidate leaves checkpoint/journal unchanged and unpublished");}
    {Clock c;Session<> s(c.settings(),std::make_unique<Processor<>>(nullptr,true));s.submit({1},1000000);ready(s,1);
        CheckpointResult result{};await([&]{result=s.checkpoint();return result!=CheckpointResult::Busy;});
        check(result==CheckpointResult::Unavailable&&!s.trySnapshot().computed,"missing checkpoint clone fails closed after stopping old worker");}
    {Clock c;Session<> s(c.settings(),std::make_unique<Processor<>>());s.submit({1},1000000);ready(s,1);c.now=999999;
        check(s.submit({2},1000000)==Submission::Faulted&&s.recover()==RecoveryResult::Rejected,"clock reversal cannot be cleared by recovery");}
    {Clock c;Session<> s(c.settings(),std::make_unique<Processor<>>());s.submit({1},1000000);ready(s,1);c.now=1060000;s.trySnapshot();c.now=1040000;
        check(s.trySnapshot().reason==WorkerReason::ClockReversed&&s.recover()==RecoveryResult::Rejected,"snapshot-clock reversal cannot be hidden by replay above last admission time");}
    {Clock c;auto settings=c.settings();settings.worker.affinity_cpu=std::numeric_limits<int>::max();
        Session<> s(settings,std::make_unique<Processor<>>());await([&]{return s.snapshotHealth().state==SessionState::Faulted;});
        check(s.checkpoint()==CheckpointResult::Faulted&&s.recover()==RecoveryResult::Rejected&&s.snapshotHealth().generation==1,
            "unavailable scheduling cannot be erased by checkpoint/replay restart");}
}
void readers(){Clock c;Session<256,8> s(c.settings(),std::make_unique<Processor<8>>());std::atomic<bool> stop{};std::atomic<unsigned> observed{},bad{};
    std::jthread reader([&]{while(!stop.load()){const auto h=s.snapshotHealth();const auto v=s.trySnapshot();
        if(h.confidence_qualified||h.control_qualified||v.confidence_qualified||v.control_qualified)++bad;
        ++observed;}});
    for(unsigned i=1;i<=128;++i){check(s.submit({i},1000000)==Submission::Accepted,"health readers do not contend with producer or lose events");
        const auto v=ready(s,i);check(v.value.digest==digest(i),"concurrent diagnostic reads cannot change replay history");
        if(i%16==0)await([&]{return s.checkpoint()==CheckpointResult::Advanced;});}
    stop=true;reader.join();check(observed>0&&bad==0&&s.snapshotHealth().history_complete,"readers observe no authority and preserve complete bounded history");
    SessionHealth forged;forged.control_qualified=forged.confidence_qualified=true;
    const auto json=sessionHealthJson(forged);check(json.find("\"control_qualified\":false")!=std::string::npos&&json.find("\"confidence_qualified\":false")!=std::string::npos,"wire health cannot grant authority even from an external source");
}
}
int main(){try{disabledAndSources();exactRecovery();stickyLoss();rejectedReplay();readers();
    std::cout<<"{\"case\":\"observation_session\",\"checks\":"<<checks<<",\"qualified\":false}\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

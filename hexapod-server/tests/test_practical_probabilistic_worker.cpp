#include "support/practical_probabilistic_worker.hpp"
#include <atomic>
#include <iostream>

namespace p=practical_probabilistic;
static size_t checks=0;
static void check(bool v,const char* why){++checks;if(!v)throw std::runtime_error(why);}
template<class F>static void waitFor(F f){
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
    while(!f()){if(std::chrono::steady_clock::now()>end)throw std::runtime_error("test synchronization timeout");std::this_thread::sleep_for(std::chrono::milliseconds(1));}
}
static std::vector<p::Event> packets(uint64_t start,uint64_t k,double vx=0){
    const auto t=start+k*5000;p::Event imu;imu.kind=p::Kind::Imu;imu.sequence=k+1;imu.start=imu.end=imu.delivered=t;imu.values[8]=9.80665;
    std::vector<p::Event> out{imu};
    if(k%20==0){auto e=imu;e.kind=p::Kind::Range;e.sequence=k/20+1;e.values={};e.values[0]=.155;out.push_back(e);}
    if(k&&k%4==0){auto e=imu;e.kind=p::Kind::Flow;e.sequence=k/4;e.start=t-20000;e.values={};e.values[0]=vx/.18*.02;out.push_back(e);}
    return out;
}
struct Gate {
    std::mutex mutex;std::condition_variable cv;bool entered{},released{};unsigned calls{};
    void operator()(){std::unique_lock lock(mutex);if(++calls!=1)return;entered=true;cv.notify_all();cv.wait(lock,[&]{return released;});}
    void await(){std::unique_lock lock(mutex);if(!cv.wait_for(lock,std::chrono::seconds(3),[&]{return entered;}))throw std::runtime_error("gate timeout");}
    void release(){std::lock_guard lock(mutex);released=true;cv.notify_all();}
    ~Gate(){release();}
};
struct ReleaseGate {Gate& gate;~ReleaseGate(){gate.release();}};
int main(){
    try{
        constexpr uint64_t start=1000000;p::Model model;
        p::Session session(model);check(session.reset(1,start,p::SessionProfile::DeclaredSynthetic),"explicit initial epoch");
        const auto prior=session.snapshot(start);check(prior&&prior->x[4]==0&&prior->p[4][4]==.15*.15,"zero mean is a broad velocity prior, not observed rest");
        check(!session.velocityReady(start),"fresh epoch is not immediately ready");
        for(uint64_t k=0;k<=60;++k)for(const auto& e:packets(start,k))check(session.submit(1,e),"initial session packets");
        check(session.velocityReady(start+300000),"distinct fresh evidence initializes session");
        auto gap=packets(start,160).front();check(!session.submit(1,gap)&&session.requiresRestart(),"whole source gap requires explicit reset");
        check(!session.snapshot(start+800000),"quarantined state not returned");
        const auto restart=start+1000000;
        check(session.reset(2,restart,p::SessionProfile::DeclaredSynthetic),"new epoch restart after gap");
        const auto new_prior=session.snapshot(restart);check(new_prior&&new_prior->x[2]==0&&new_prior->p[4][4]==.15*.15,"new local gauge and broad prior, no inherited certainty");
        for(uint64_t k=0;k<=60;++k)for(const auto& e:packets(restart,k,.12))check(session.submit(2,e),"moving restart packets");
        const auto moving=session.snapshot(restart+300000);
        check(moving&&std::abs(moving->x[4]-.12)<.003&&session.velocityReady(restart+300000),"moving restart needs no stationary assumption");
        check(!session.reset(2,restart+400000,p::SessionProfile::DeclaredSynthetic),"epoch cannot be reused");
        check(!session.reset(3,restart+400000,p::SessionProfile::UnknownPhysical),"unknown physical profile rejected");
        check(!session.reset(4,start,p::SessionProfile::DeclaredSynthetic),"host clock cannot roll back");
        check(session.reset(5,restart+500000,p::SessionProfile::DeclaredSynthetic),"explicit supported epoch can resume");
        check(!session.submit(2,packets(restart+500000,0).front())&&session.requiresRestart(),"old source epoch cannot update new state");
        p::Session delayed(model);check(delayed.reset(1,start,p::SessionProfile::DeclaredSynthetic),"delayed-evidence reset");
        for(uint64_t k=0;k<=120;++k){
            for(const auto& e:packets(start,k))if(e.kind!=p::Kind::Range)check(delayed.submit(1,e),"delayed initialization fast evidence");
            if(k==38||k==58||k==78){auto e=packets(start,k-38).back();e.kind=p::Kind::Range;e.sequence=(k-38)/20+1;e.start=e.end=start+(k-38)*5000;e.delivered=start+k*5000;e.values={};e.values[0]=.155;check(delayed.submit(1,e),"old but in-lag initialization range");}
            if(k>=80&&k%20==0){auto e=packets(start,k)[1];check(delayed.submit(1,e),"fresh initialization range");}
            if(k==100)check(!delayed.heightReady(start+k*5000),"stale accepted ranges do not count as fresh recovery evidence");
        }
        check(delayed.heightReady(start+600000),"three actual fresh ranges initialize after stale history");

        std::atomic<uint64_t> now{start};
        p::Worker worker(model,[&]{return now.load();});check(worker.reset(1,start,p::SessionProfile::DeclaredSynthetic),"worker reset queued");
        p::Session oracle(model);check(oracle.reset(1,start,p::SessionProfile::DeclaredSynthetic),"synchronous oracle reset");
        uint64_t compute_peak=0;
        for(uint64_t k=0;k<=4000;++k){
            now=start+k*5000;
            for(const auto& e:packets(start,k,.12)){check(worker.submit(1,e),"async packet queued");check(oracle.submit(1,e),"sync packet");}
            check(worker.query(1,now),"async query queued");const auto result=worker.take();const auto direct=oracle.snapshot(now);
            check(result&&result->state&&direct,"real worker snapshot returned");
            check(result->state->x==direct->x&&result->state->p==direct->p,"threaded and synchronous estimates exactly agree");
            check(!result->control_authority,"worker has no authority");
            if(k>=60)check(result->fresh.height&&result->fresh.velocity&&result->fresh.tilt,"transport eligibility after reinitialization");
            compute_peak=std::max(compute_peak,result->compute_us);
        }
        check(worker.stats().retained_peak<=55&&worker.stats().applications_peak<=256,"async history/replay budgets");
        now=start+20100000;
        check(worker.query(2,now),"wrong-epoch query submitted");waitFor([&]{return worker.blocked();});check(!worker.take(1),"wrong-epoch query produces no result");
        worker.shutdown();check(!worker.query(1,now),"stopped worker rejects jobs");

        { // Missed deadline after dequeue, including time inside computation.
            now=start;p::Worker late(model,[&]{return now.load();},{{},[&]{now=start+50001;}});
            check(late.reset(1,start,p::SessionProfile::DeclaredSynthetic)&&late.query(1,start),"compute-overrun job");
            const auto r=late.take();check(r&&r->outcome==p::Worker::Outcome::DeadlineMiss&&!r->state&&!r->fresh.velocity,"late computed result withheld");
        }
        { // Queue delay before computation starts.
            now=start+50001;p::Worker late(model,[&]{return now.load();});
            check(late.reset(1,start,p::SessionProfile::DeclaredSynthetic)&&late.query(1,start),"queued stale query");
            const auto r=late.take();check(r&&r->outcome==p::Worker::Outcome::DeadlineMiss&&!r->state,"queue delay counts toward deadline");
        }
        { // A completed result cannot remain fresh in an unattended result queue.
            now=start;p::Worker delayed_consumer(model,[&]{return now.load();});
            check(delayed_consumer.reset(1,start,p::SessionProfile::DeclaredSynthetic)&&delayed_consumer.query(1,start),"queued consumer test");
            waitFor([&]{return delayed_consumer.stats().processed>=2;});now=start+50001;
            const auto r=delayed_consumer.take();check(r&&r->outcome==p::Worker::Outcome::DeadlineMiss&&!r->state,"consumer delay revokes expired snapshot");
        }
        { // Explicit restart fences in-flight work as well as pending/results.
            now=start;Gate gate;p::Worker fenced(model,[&]{return now.load();},{[&]{gate();},{}});ReleaseGate release{gate};
            check(fenced.reset(1,start,p::SessionProfile::DeclaredSynthetic)&&fenced.query(1,start),"old generation job");gate.await();
            now=restart;check(fenced.reset(2,restart,p::SessionProfile::DeclaredSynthetic)&&fenced.query(2,restart),"restart queued during old work");gate.release();
            const auto r=fenced.take();check(r&&r->epoch==2&&r->state&&!r->fresh.velocity,"only new-epoch initialized result returned");
            check(fenced.stats().cancelled>=1,"in-flight old generation counted cancelled");
        }
        { // Queue overflow is visible and fail-closed, not silent drop-and-use.
            now=start;Gate gate;p::Worker overloaded(model,[&]{return now.load();},{[&]{gate();},{}});ReleaseGate release{gate};
            check(overloaded.reset(1,start,p::SessionProfile::DeclaredSynthetic)&&overloaded.query(1,start),"overflow barrier");gate.await();
            bool overflow=false;for(size_t i=0;i<256;++i)if(!overloaded.submit(1,packets(start,0).front())){overflow=true;break;}
            gate.release();check(overflow&&overloaded.blocked()&&!overloaded.take(1),"overflow revokes outputs until reset");
            check(overloaded.stats().queue_peak<=p::Worker::QueueCapacity&&overloaded.stats().overflows==1,"queue capacity enforced");
            now=restart;check(overloaded.reset(2,restart,p::SessionProfile::DeclaredSynthetic)&&overloaded.query(2,restart),"explicit restart after overload");
            const auto r=overloaded.take();check(r&&r->epoch==2&&!r->fresh.velocity,"overload recovery cannot inherit confidence");
        }
        {
            now=start;p::Worker unread(model,[&]{return now.load();});check(unread.reset(1,start,p::SessionProfile::DeclaredSynthetic),"result overflow reset");
            for(size_t i=0;i<=p::Worker::ResultCapacity;++i){now=start+i*5000;check(unread.query(1,now),"unread result query");waitFor([&]{return unread.stats().processed>=i+2;});}
            check(unread.blocked()&&unread.stats().overflows==1&&!unread.take(1),"unread result overflow revokes queued outputs");
            check(unread.stats().result_peak<=p::Worker::ResultCapacity,"result queue bounded");
        }
        {
            now=start;p::Worker future(model,[&]{return now.load();});check(future.reset(1,start,p::SessionProfile::DeclaredSynthetic),"future test reset");
            auto e=packets(start,1).front();check(!future.submit(1,e)&&future.blocked(),"future delivery cannot be accepted as acquired evidence");
        }
        std::cout<<checks<<" lifecycle/real-thread/deadline/queue checks; compute peak "<<compute_peak<<" us (not Pi qualification)\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

#pragma once
#include "relative_navigation_shadow_worker.hpp"
#include <mutex>

namespace test_local::relative_navigation::conditional_likelihood {
// Declared synthetic stream only; not a decoder for physical sensor captures.
struct ManagedReplayFixture {
    uint64_t seed{970101};unsigned steps{64};
    uint64_t time(unsigned i)const{return 1000000+uint64_t(i)*20000;}
    ExposureKnot knot(unsigned i)const{
        auto triangle=[](unsigned n,unsigned period){const double f=double(n%period)/period;return f<.5?4*f-1:3-4*f;};
        ExposureKnot k;k.stream=1;k.sequence=i+2;k.acquisition_us=time(i);k.calibration_revision=7;
        k.mount.configured=k.acquisition_qualified=true;k.mount.position_m={.03,-.015,.01};
        k.roll=.01*triangle(i,24);k.pitch=.015*triangle(i,32);k.height_m=.17+.002*triangle(i,20);
        k.body_gyro={.01,.015,.12+.02*triangle(i,40)};k.known_world_acceleration={.15*triangle(i,30),.1*triangle(i,28),0};return k;
    }
    std::vector<Node> prior()const{
        std::vector<Node> result;const auto one=gaussianNodes(3);
        for(const auto& a:one)for(const auto& b:one){Node n;n.weight=a[1]*b[1];n.gain={.08*a[0],.02*a[0]+.06*b[0]};
            n.mean={.12,-.04,.003*a[0],-.002*b[0]};n.covariance[0][0]=n.covariance[1][1]=.0016;
            n.covariance[2][2]=.000225;n.covariance[3][3]=.000144;result.push_back(n);}return result;
    }
    TrajectorySettings settings()const{TrajectorySettings s;s.known_geometry_model_declared=true;s.maximum_knots=4;s.maximum_components=144;
        s.faults.declared=true;s.faults.probability=.15;s.approximate_fixed_lag=true;s.cache_chronological_updates=true;return s;}
    CapturePlan plan(unsigned i)const{CapturePlan p;p.epoch=1;p.stream=2;p.calibration_revision=7;p.slots.push_back({i,time(i>1?i-2:0),time(i)});return p;}
    TrajectoryRecord record(unsigned i)const{
        TrajectoryRecord r;auto& p=r.packet;p.stream=2;p.sequence=i;p.calibration_revision=7;
        p.start_us=time(i>1?i-2:0);p.end_us=p.arrival_us=time(i);p.interval_qualified=p.independent_camera_noise=true;
        const uint64_t bits=(seed+uint64_t(i)*6364136223846793005ULL)*1442695040888963407ULL;
        const double noise=(double(bits>>11)/9007199254740992.-.5)*.002;
        p.mean_rate={.5+.002*(i%17)+noise,.12-.001*(i%13)-noise};return r;
    }
};
inline bool sameManagedState(const TrajectoryState& a,const TrajectoryState& b){
    if(a.knots.size()!=b.knots.size()||a.components.size()!=b.components.size()||a.recent_raw_sequences!=b.recent_raw_sequences||
       a.log_evidence!=b.log_evidence||a.log_error_odds!=b.log_error_odds||a.moment_merges!=b.moment_merges||a.pruned_components!=b.pruned_components)return false;
    for(size_t i=0;i<a.knots.size();++i){const auto& x=a.knots[i].input;const auto& y=b.knots[i].input;
        if(a.knots[i].yaw!=b.knots[i].yaw||x.stream!=y.stream||x.sequence!=y.sequence||x.acquisition_us!=y.acquisition_us||x.calibration_revision!=y.calibration_revision||
           x.roll!=y.roll||x.pitch!=y.pitch||x.height_m!=y.height_m||x.vertical_velocity_mps!=y.vertical_velocity_mps||x.acquisition_qualified!=y.acquisition_qualified||
           x.body_gyro.x!=y.body_gyro.x||x.body_gyro.y!=y.body_gyro.y||x.body_gyro.z!=y.body_gyro.z||
           x.known_world_acceleration.x!=y.known_world_acceleration.x||x.known_world_acceleration.y!=y.known_world_acceleration.y||x.known_world_acceleration.z!=y.known_world_acceleration.z||
           x.mount.position_m!=y.mount.position_m||x.mount.x!=y.mount.x||x.mount.y!=y.mount.y||x.mount.configured!=y.mount.configured)return false;}
    for(size_t i=0;i<a.components.size();++i){const auto& x=a.components[i];const auto& y=b.components[i];
        if(x.node!=y.node||x.gain!=y.gain||x.log_weight!=y.log_weight||x.window_faults!=y.window_faults||x.recent_faults!=y.recent_faults||
           x.mean!=y.mean||x.covariance.n!=y.covariance.n||x.covariance.values!=y.covariance.values)return false;}return true;
}
struct ManagedReplayAudit {
    std::mutex mutex;std::shared_ptr<const ConditionalTrajectory> last;
    std::shared_ptr<const ConditionalTrajectory> snapshot(){std::lock_guard lock(mutex);return last;}
};
class ManagedReplayProcessor final:public server_shadow::ReplayableObservationProcessor<ShadowEvent,ShadowPayload> {
    ShadowProcessor<> inner_;std::shared_ptr<ManagedReplayAudit> audit_;
public:
    ManagedReplayProcessor(const ManagedReplayFixture& f,std::shared_ptr<ManagedReplayAudit> audit)
        :inner_(f.settings(),f.knot(0),f.prior(),ShadowCaptureMode::OrderedPerRecord),audit_(std::move(audit)){}
    std::unique_ptr<server_shadow::ReplayableObservationProcessor<ShadowEvent,ShadowPayload>> cloneCheckpoint()const override{
        if(audit_){std::lock_guard lock(audit_->mutex);audit_->last=std::make_shared<const ConditionalTrajectory>(inner_.modelAudit());}
        return std::make_unique<ManagedReplayProcessor>(*this);
    }
    ShadowWorker<>::Processed process(const ShadowEvent& e,uint64_t host,std::stop_token stop)override{return inner_.process(e,host,stop);}
};
} // namespace test_local::relative_navigation::conditional_likelihood

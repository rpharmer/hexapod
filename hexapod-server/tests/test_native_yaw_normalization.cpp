#include "gait_params.hpp"
#include "gait_scheduler.hpp"
#include "native_foot_tracking_screen.hpp"
#include "native_motion_tracking_screen.hpp"
#include <iostream>
#include <stdexcept>

static void check(bool v,const char* message){if(!v)throw std::runtime_error(message);}
static RobotState evidence(){
    RobotState s;s.valid=s.has_body_twist_state=s.has_imu=true;
    s.estimation_evidence.simulated=s.estimation_evidence.independent_body_gyro=true;
    s.imu.valid=true;s.imu.source=ImuSourceKind::PhysicsSimulation;
    auto& e=s.probabilistic_control;e.enabled=e.applied=e.velocity=true;e.epoch=1;e.consistent_samples=3;
    e.policy="native_atomic_completed_state_probe_v1";return s;
}
static double settled(RobotState s,const control_config::GaitConfig& cfg){
    GaitScheduler scheduler(cfg);SafetyState safety;safety.inhibit_motion=false;safety.torque_cut=false;
    MotionIntent intent;intent.gait=GaitType::TRIPOD;intent.requested_mode=RobotMode::STAND;
    intent.timestamp_us.value=1000000;s.timestamp_us=intent.timestamp_us;s.probabilistic_control.expires_at_us=2000000;
    scheduler.update(s,intent,safety,{});
    intent.requested_mode=RobotMode::WALK;intent.cmd_yaw_radps=AngularRateRadPerSec{.35};
    BodyTwist command;command.angular_radps.z=.35;GaitState out;
    for(unsigned i=1;i<=250;++i){
        intent.timestamp_us.value=1000000+5000*i;s.timestamp_us=intent.timestamp_us;
        s.probabilistic_control.expires_at_us=s.timestamp_us.value+50000;
        out=scheduler.update(s,intent,safety,command);
    }
    return out.stride_phase_rate_hz.value;
}
int main(){try{
    control_config::GaitConfig cfg;cfg.fallback_speed_mag=LinearRateMps{0};
    for(auto gait:{GaitType::TRIPOD,GaitType::RIPPLE,GaitType::WAVE}){
        const auto forward=buildTargetUnifiedGait(gait,cfg.nominal_planar_speed_mps,0,0,cfg,0,0,
                                                  GaitYawNormalization::Dimensionless);
        const auto old_forward=buildTargetUnifiedGait(gait,cfg.nominal_planar_speed_mps,0,0,cfg);
        check(forward.step_frequency_hz==old_forward.step_frequency_hz,"yaw units correction changed pure translation");
        for(double radius:{.03,.11,.35})for(double sign:{-1.,1.}){
            cfg.turn_nominal_radius_m=radius;
            const auto turn=buildTargetUnifiedGait(gait,0,0,sign*cfg.nominal_yaw_rate_radps,cfg,0,0,
                                                   GaitYawNormalization::Dimensionless);
            check(std::abs(turn.step_frequency_hz-forward.step_frequency_hz)<1e-12,
                  "equal normalized nominal rates have unequal cadence or depend on radius units");
        }
    }
    cfg.turn_nominal_radius_m=.11;
    const double corrected=buildAdaptiveTripodCrawlGait(0,0,.35,0,0,cfg,
        GaitYawNormalization::Dimensionless).step_frequency_hz;
    const double legacy=buildAdaptiveTripodCrawlGait(0,0,.35,0,0,cfg).step_frequency_hz;
    check(corrected>legacy,"normalization comparison did not expose suppressed yaw demand");
    check(nativeYawNormalizationSelected()&&nativeMotionPiSelected()&&nativeFootTrackingSelected(),
          "scheduler guard test needs explicit native selections");
    auto s=evidence();check(std::abs(settled(s,cfg)-corrected)<1e-12,"eligible native scheduler did not select corrected units");
    s.estimation_evidence.simulated=false;
    check(std::abs(settled(s,cfg)-legacy)<1e-12,"physical state selected native normalization");
    s=evidence();s.probabilistic_control.policy="simulation_statistical_mean_v1";
    check(std::abs(settled(s,cfg)-legacy)<1e-12,"unqualified point profile selected native normalization");
    s=evidence();s.probabilistic_control.applied=false;
    check(std::abs(settled(s,cfg)-legacy)<1e-12,"unapplied native feedback selected normalization");
    std::cout<<"dimensionless native yaw normalization checks passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

#include "native_set_control_aid.hpp"
#include "runtime_freshness_gate.hpp"
#include "support/native_set_observation_fixture.hpp"
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>

namespace n=hexapod::native_set_observation;
namespace {
unsigned checks{};
void check(bool yes,const char* why) { ++checks;if(!yes)throw std::runtime_error(why); }
bool near(double a,double b) { return std::abs(a-b)<1e-10; }
n::Snapshot fixture(uint64_t shift=0) {
    auto o=native_set_test::fixture();o.evaluated_us+=shift;o.completed_us+=shift;o.sampled_us+=shift;
    o.vertical->analysis_us+=shift;o.vertical->raw_support_us+=shift;
    o.vertical->attitude_support_us+=shift;o.vertical->range_support_us+=shift;o.vertical->revision+=shift;
    for(auto* output:{&o.height->support[0],&o.height->support[1],&o.planar->support[0],&o.planar->support[1],&o.planar->support[2],&o.planar->support[3]}){
        output->earliest_end_us+=shift;output->latest_end_us+=shift;output->sequence+=shift;
    }
    o.planar->earliest_start_us+=shift;o.planar->latest_end_us+=shift;
    o.planar->oldest_fast_us+=shift;o.planar->oldest_range_us+=shift;return o;
}
native_control::Settings settings() {
    native_control::Settings s;s.enabled=true;s.simulation.emplace();s.simulation->expected=fixture().context;
    s.simulation->point_velocity_frame=native_control::PointVelocityFrame::World;
    s.simulation->world_from_local_yaw_rad=s.simulation->ground_world_z_m=0;
    s.simulation->horizontal_acceleration_bound_mps2=s.simulation->vertical_acceleration_bound_mps2=0;
    return s;
}
RobotState base(uint64_t time=1000000) {
    RobotState r;r.bus_ok=r.valid=r.has_valid_flag=r.has_body_twist_state=true;
    r.estimation_evidence.simulated=true;r.timestamp_us={time};r.sample_id=9;
    r.body_twist_state.body_trans_m={1,2,.10};r.body_twist_state.body_trans_mps={.1,.1,.1};
    r.body_twist_state.twist_pos_rad={.1,.2,.3};r.voltage=12;r.current=1;
    r.foot_contacts.fill(true);return r;
}
RobotState step(native_control::SimulationIntervalAid& aid,uint64_t shift=0) {
    const auto r=base(1000000+shift);auto est=r;aid.apply(r,est,fixture(shift),{1000000+shift});return est;
}
void warm(native_control::SimulationIntervalAid& aid) { step(aid);step(aid,1000);check(step(aid,2000).native_set_control.applied,"three distinct outputs did not admit simulation aid"); }
}
int main(){try{
    native_control::SimulationIntervalAid off;auto raw=base(),est=raw;
    off.apply(raw,est,{},raw.timestamp_us);check(est.valid&&est.body_twist_state.body_trans_m.z==.1&&!est.native_set_control.enabled,"default altered base");
    auto s=settings();check(s.valid(),"declared settings invalid");
    s.simulation.reset();check(!s.valid(),"missing model allowed");s=settings();s.simulation->expected.provenance=n::Provenance::NativeUnqualified;
    check(!s.valid(),"native model admitted");s=settings();s.simulation->horizontal_acceleration_bound_mps2=-1;check(!s.valid(),"negative bound allowed");
    s=settings();s.recovery_samples=1;check(!s.valid(),"single publication allowed to arm");s=settings();
    s.simulation->max_planar_prediction_us=150001;check(!s.valid(),"prediction exceeded operating cap");s=settings();
    s.simulation->point_velocity_frame=native_control::PointVelocityFrame::Unknown;check(!s.valid(),"undeclared velocity frame accepted");s=settings();
    native_control::SimulationIntervalAid aid(s);
    auto one=step(aid);check(!one.valid&&!one.native_set_control.applied,"warmup promoted validity");
    auto repeated=step(aid);check(repeated.native_set_control.consistent_samples==1,"duplicate counted as new evidence");
    step(aid,1000);auto out=step(aid,2000);
    check(out.native_set_control.applied&&out.valid&&near(out.body_twist_state.body_trans_m.z,.16999),"height projection failed");
    check(near(out.body_twist_state.body_trans_mps.x,.03)&&near(out.body_twist_state.body_trans_mps.y,0)&&near(out.body_twist_state.body_trans_mps.z,.01),"velocity projection failed");
    check(out.body_twist_state.body_trans_m.x==1&&out.body_twist_state.body_trans_m.y==2&&out.body_twist_state.twist_pos_rad.z==.3,"invented XY/heading update");
    check(out.sample_id==9&&out.timestamp_us.value==1002000&&out.foot_contacts==raw.foot_contacts&&out.voltage==12,"changed sample/contacts/power");
    auto inside=base(1003000);inside.body_twist_state.body_trans_m.z=.175;inside.body_twist_state.body_trans_mps={.02,-.01,0};est=inside;
    aid.apply(inside,est,fixture(3000),inside.timestamp_us);
    check(est.body_twist_state.body_trans_m.z==.175&&est.body_twist_state.body_trans_mps.x==.02,"used midpoint rather than nearest existing point");
    check(!fixture().control_authority&&!fixture().native_qualified,"observation contract authority changed");

    const auto bad=[&](const char* name,auto mutate){native_control::SimulationIntervalAid local(settings());warm(local);
        auto r=base(1003000);auto e=r;std::optional<n::Snapshot> o=fixture(3000);TimePointUs now=r.timestamp_us;
        mutate(r,e,o,now);local.apply(r,e,o,now);check(!e.valid&&!e.native_set_control.applied,name);};
    bad("missing source accepted",[](auto&,auto&,auto& o,auto&){o.reset();});
    bad("missing vertical accepted",[](auto&,auto&,auto& o,auto&){o->vertical.reset();o->reasons[1]=n::Reason::MissingInput;});
    bad("missing flow accepted",[](auto&,auto&,auto& o,auto&){o->planar.reset();o->reasons[2]=n::Reason::MissingInput;});
    bad("epoch change accepted",[](auto&,auto&,auto& o,auto&){++o->context.source_epoch;});
    bad("hash change accepted",[](auto&,auto&,auto& o,auto&){++o->context.model_sha256[2][1];});
    bad("prior change accepted",[](auto&,auto&,auto& o,auto&){++o->context.initial_prior_sha256[0];});
    bad("clock identity change accepted",[](auto&,auto&,auto& o,auto&){++o->context.clock_domain[0];});
    bad("stream change accepted",[](auto&,auto&,auto& o,auto&){++o->context.streams[0][0];});
    bad("native provenance accepted",[](auto&,auto&,auto& o,auto&){o->context.provenance=n::Provenance::NativeUnqualified;});
    bad("invalid interval accepted",[](auto&,auto&,auto& o,auto&){o->vertical->height_m.lower=std::numeric_limits<double>::quiet_NaN();});
    bad("wide bounds accepted",[](auto&,auto&,auto& o,auto&){o->vertical->height_m.upper=1;});
    bad("stale accepted",[](auto& r,auto&,auto&,auto& now){r.timestamp_us.value+=100000;now=r.timestamp_us;});
    bad("clock reversal accepted",[](auto&,auto&,auto&,auto& now){now={1};});
    bad("bus loss accepted",[](auto& r,auto&,auto&,auto&){r.bus_ok=false;});
    bad("unqualified raw accepted",[](auto& r,auto&,auto&,auto&){r.estimation_evidence.simulated=false;});
    bad("invalid base promoted",[](auto&,auto& e,auto&,auto&){e.valid=false;});
    bad("different-time base accepted",[](auto&,auto& e,auto&,auto&){--e.timestamp_us.value;});
    bad("different-sample base accepted",[](auto&,auto& e,auto&,auto&){--e.sample_id;});
    bad("nonfinite base accepted",[](auto&,auto& e,auto&,auto&){e.body_twist_state.body_trans_mps.x=std::numeric_limits<double>::infinity();});
    bad("future observation accepted",[](auto& r,auto&,auto&,auto&){r.timestamp_us.value-=6000;});
    bad("old revision accepted",[](auto&,auto&,auto& o,auto&){o->vertical->revision=1;});
    bad("old flow accepted",[](auto&,auto&,auto& o,auto&){o->planar->support[3].sequence=1;});

    auto held=out;aid.busUnavailable(held);check(!held.valid&&held.timestamp_us.value==out.timestamp_us.value,"bus failure renewed time");
    check(!step(aid,4000).valid&&!step(aid,5000).valid&&step(aid,6000).valid,"fault recovery skipped new-evidence warmup");
    control_config::ControlConfig config;FreshnessPolicy policy(config.freshness);RuntimeFreshnessGate gate(policy);
    auto current=step(aid,7000);MotionIntent intent;intent.sample_id=1;intent.timestamp_us=current.timestamp_us;
    check(gate.evaluate(RuntimeFreshnessGate::EvaluationMode::StrictControl,current.timestamp_us,current,intent).estimator.valid,"fresh aid rejected");
    const TimePointUs expired{current.native_set_control.expires_at_us+1};intent.timestamp_us=expired;
    // Keep the base timestamp fresh to prove this is the independent evidence gate.
    current.timestamp_us=expired;
    for(auto mode:{RuntimeFreshnessGate::EvaluationMode::StrictControl,RuntimeFreshnessGate::EvaluationMode::SafetyLenient})
        check(!gate.evaluate(mode,expired,current,intent).estimator.valid,"consumer revived expired aid");

    auto coasting=settings();coasting.simulation->max_planar_prediction_us=50000;
    coasting.simulation->horizontal_acceleration_bound_mps2=.2;
    native_control::SimulationIntervalAid coast(coasting);warm(coast);
    auto previous=fixture(2000);auto tick=fixture(3000);tick.planar=previous.planar;
    raw=base(1003000);est=raw;coast.apply(raw,est,tick,raw.timestamp_us);
    check(est.native_set_control.planar_measurement_analysis_us==previous.evaluated_us,"analysis tick renewed old flow prediction horizon");
    auto stale=fixture(35000);stale.planar.reset();stale.reasons[2]=n::Reason::Stale;
    raw=base(1035000);est=raw;coast.apply(raw,est,stale,raw.timestamp_us);
    check(est.valid&&est.native_set_control.applied&&est.native_set_control.planar_predicted,"explicit bounded prediction unavailable");
    check(est.native_set_control.flow_sequence==previous.planar->support[3].sequence&&
          est.native_set_control.expires_at_us==previous.evaluated_us+50000,"prediction renewed measurement identity/deadline");
    check(est.native_set_control.planar_velocity_mps[0].upper>.043,"prediction did not grow uncertainty with elapsed time");
    raw=base(1036000);est=raw;stale=fixture(36000);stale.planar.reset();stale.reasons[2]=n::Reason::MissingInput;
    coast.apply(raw,est,stale,raw.timestamp_us);check(est.valid&&est.native_set_control.planar_predicted,"history-unavailable flow could not coast on valid vertical support");
    raw=base(1060000);est=raw;stale=fixture(60000);stale.planar.reset();stale.reasons[2]=n::Reason::Stale;
    coast.apply(raw,est,stale,raw.timestamp_us);check(!est.valid&&!est.native_set_control.applied,"prediction exceeded explicit horizon");
    native_control::SimulationIntervalAid faulted(coasting);warm(faulted);
    raw=base(1003000);est=raw;auto failed=fixture(3000);failed.planar.reset();failed.reasons[2]=n::Reason::SourceFault;
    faulted.apply(raw,est,failed,raw.timestamp_us);check(!est.valid,"prediction survived source fault");
    raw=base(1035000);est=raw;stale=fixture(35000);stale.planar.reset();stale.reasons[2]=n::Reason::Stale;
    faulted.apply(raw,est,stale,raw.timestamp_us);check(!est.valid,"faulted prediction cache resurrected");

    // PhysicsSimBridge stores translational velocity in body axes, while the
    // observer reports fixed gravity-aligned/world intervals. Include pitch
    // and roll: yaw-only conversion would still corrupt vertical velocity.
    for (const auto angle:std::array<Vec3,4>{{{0,0,1.5707963267948966},{.3,-.2,1.1},{-.2,.25,-2.3},{0,0,0}}}) {
        auto body_settings=settings();body_settings.simulation->point_velocity_frame=native_control::PointVelocityFrame::Body;
        native_control::SimulationIntervalAid body_aid(body_settings);
        RobotState result;
        for (unsigned k=0;k<3;++k) {
            auto r=base(1000000+k*1000);r.body_twist_state.twist_pos_rad=EulerAnglesRad3{angle};
            r.body_twist_state.body_trans_mps={.9,-.9,.9};result=r;
            body_aid.apply(r,result,fixture(k*1000),r.timestamp_us);
        }
        check(result.native_set_control.applied,"body-frame test never admitted");
        const auto rotation=Mat3::rotZ(angle.z)*Mat3::rotY(angle.y)*Mat3::rotX(angle.x);
        const std::array<n::Interval,3> world{result.native_set_control.planar_velocity_mps[0],result.native_set_control.planar_velocity_mps[1],result.native_set_control.vertical_velocity_mps};
        for (unsigned axis=0;axis<3;++axis) {
            double lo=0,hi=0;
            for (unsigned component=0;component<3;++component) {
                const double a=rotation.m[component][axis]*world[component].lower;
                const double b=rotation.m[component][axis]*world[component].upper;
                lo+=std::min(a,b);hi+=std::max(a,b);
            }
            const auto v=result.body_twist_state.body_trans_mps.raw();
            const double actual=axis==0?v.x:axis==1?v.y:v.z;
            check(actual>=lo-1e-12&&actual<=hi+1e-12,"world velocity written directly into body estimate");
        }
    }

    std::mt19937 rng(8345);std::uniform_real_distribution<double> random(-1,1);
    for(unsigned trial=0;trial<500;++trial){
        auto p=settings();auto& m=*p.simulation;m.world_from_local_yaw_rad=random(rng)*3.141592653589793;
        m.ground_world_z_m=random(rng);m.horizontal_acceleration_bound_mps2=.2;m.vertical_acceleration_bound_mps2=.4;
        native_control::SimulationIntervalAid a(p);warm(a);auto r=step(a,3000);const auto& d=r.native_set_control;
        check(d.applied,"bounded motion candidate rejected");
        const double dt=.001,elapsed=.036;
        for(int corner=0;corner<8;++corner){
            const double h=corner&1?.18:.17,v=corner&2?.01:-.01,az=corner&4?.4:-.4;
            const double truth=m.ground_world_z_m+h+v*dt+.5*az*dt*dt;
            check(truth>=d.height_m.lower&&truth<=d.height_m.upper,"height prediction lost corner");
        }
        const double x=.02+random(rng)*(.01+.2*elapsed),y=-.01+random(rng)*(.01+.2*elapsed);
        const double wx=std::cos(m.world_from_local_yaw_rad)*x-std::sin(m.world_from_local_yaw_rad)*y;
        const double wy=std::sin(m.world_from_local_yaw_rad)*x+std::cos(m.world_from_local_yaw_rad)*y;
        check(wx>=d.planar_velocity_mps[0].lower&&wx<=d.planar_velocity_mps[0].upper&&wy>=d.planar_velocity_mps[1].lower&&wy<=d.planar_velocity_mps[1].upper,"rotated current-velocity enclosure lost sample");
    }
    std::cout<<"native_set_control_aid checks="<<checks<<" hardware_io=false control_qualified=false\n";return 0;
}catch(const std::exception& e){std::cerr<<"checks="<<checks<<" "<<e.what()<<'\n';return 1;}}

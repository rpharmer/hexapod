#include "flow_velocity_aid.hpp"
#include "geometry_config.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
namespace f=hexapod_bridge::flow;
int checks=0;
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
double dot(const Vec3& a,const Vec3& b){return a.x*b.x+a.y*b.y+a.z*b.z;}
Vec3 vector(const std::array<double,3>& v){return {v[0],v[1],v[2]};}
struct Replay {
    server_flow::VelocityAidSettings settings;
    server_flow::VelocityAid aid;
    RobotState raw,estimated;
    f::View view;
    Vec3 truth{.1,.05,0},base{.02,0,0},gyro{},orientation{};
    double range_bias{0};
    uint64_t time{1000000},elapsed{0},flow_counter{0},last_capture{0},delay{20000};
    uint64_t updates{0},accepted{0};
    bool automatic{true};
    Replay(bool apply=true) {
        settings.enabled=settings.calibration_confirmed=settings.ground_reference_set=settings.rotation_model_confirmed=true;
        settings.apply_to_estimate=apply;aid=server_flow::VelocityAid{settings};
        raw.bus_ok=raw.valid=raw.has_valid_flag=raw.has_body_twist_state=raw.has_imu=true;
        raw.imu.valid=true;raw.imu.source=ImuSourceKind::PhysicsSimulation;
        raw.foot_contacts.fill(true);
        for(auto& c:raw.foot_contact_fusion){c.phase=ContactPhase::ConfirmedStance;c.confidence=1;}
        view.mount.configured=true;view.mount.position_m={0,0,.1};view.simulated=true;
        view.sample.stream[0]=7;view.sample.protocol=f::Protocol::IdealSim;view.sample.status=f::Status::Receiving;
        view.sample.quality=255;view.sample.range_quality=255;
    }
    void step(uint64_t dt=5000,RobotMode mode=RobotMode::WALK) {
        time+=dt;elapsed+=dt;raw.timestamp_us={time};raw.sample_id++;
        raw.imu.timestamp_us={time};raw.imu.gyro_radps=gyro;
        raw.body_twist_state.body_trans_m={truth.x*elapsed*1e-6,truth.y*elapsed*1e-6,.14};
        raw.body_twist_state.body_trans_mps=base;raw.body_twist_state.twist_pos_rad=orientation;
        if(automatic&&(!last_capture||time-last_capture>=20000)){
            last_capture=time;view.sample.sequence=view.sample.range_sequence=view.sample.flow_sequence=++flow_counter;
            BodyPose pose;pose.roll=AngleRad{orientation.x};pose.pitch=AngleRad{orientation.y};pose.yaw=AngleRad{orientation.z};
            const auto r=pose.rotationBodyToWorld();const auto mount=vector(view.mount.position_m),beam=vector(f::beam(view.mount));
            const double height=(.14+(r*mount).z)/(-(r*beam).z);
            const auto velocity=r.transpose()*truth+cross(gyro,mount);
            const auto image=velocity*(1/height)+cross(gyro,beam);
            view.sample.raw_x=int32_t(std::llround(100*dot(image,vector(view.mount.x))/settings.scale[0]));
            view.sample.raw_y=int32_t(std::llround(100*dot(image,vector(view.mount.y))/settings.scale[1]));
            view.sample.distance_m=height+range_bias;
        }
        view.flow_age_upper_us=view.range_age_upper_us=delay+time-last_capture;
        view.flow_fresh=view.range_fresh=*view.flow_age_upper_us<=f::kFreshAgeUs;
        view.health=view.flow_fresh?"fresh_unqualified":"stale";
        estimated=raw;aid.apply(raw,estimated,view,mode,{time});
        updates+=estimated.flow_velocity_aid.measurement_update;
        accepted+=estimated.flow_velocity_aid.accepted;
    }
    void run(int count=300,uint64_t dt=5000){for(int i=0;i<count;++i)step(dt);}
};
int main(){try{
    Replay a;a.run();
    check(a.accepted>30&&a.updates>20,"velocity aid never consumed moving flow");
    check(std::abs(a.estimated.body_twist_state.body_trans_mps.x-.1008)<.005,"forward velocity correction");
    check(std::abs(a.estimated.body_twist_state.body_trans_mps.y-.0504)<.005,"lateral velocity correction");
    check(a.estimated.body_twist_state.body_trans_mps.z==a.raw.body_twist_state.body_trans_mps.z,"invented vertical velocity");
    check(a.estimated.body_twist_state.body_trans_m.x==a.raw.body_twist_state.body_trans_m.x&&
          a.estimated.body_twist_state.twist_pos_rad.z==a.raw.body_twist_state.twist_pos_rad.z,"velocity aid became position/heading");
    check(a.estimated.sample_id==a.raw.sample_id&&a.estimated.timestamp_us.value==a.raw.timestamp_us.value,"sample validity renewed");
    check(a.estimated.estimation_evidence.planar_velocity_aided&&!a.estimated.estimation_evidence.planar_position_measured,"evidence promotion");
    check(a.estimated.flow_velocity_aid.covariance_diagonal_mps2[0]>0&&
          a.estimated.flow_velocity_aid.covariance_diagonal_mps2[1]>0,"invalid covariance");
    check(a.updates<a.elapsed/20000+1,"duplicated flow updates");
    Replay shadow(false);shadow.run();
    check(shadow.accepted>20&&shadow.estimated.body_twist_state.body_trans_mps.x==shadow.base.x&&
          !shadow.estimated.flow_velocity_aid.applied,"shadow changed estimate");
    Replay rotation;rotation.truth=rotation.base={0,0,0};rotation.gyro={.1,.15,.2};rotation.view.mount.position_m={.1,0,.1};rotation.run();
    check(rotation.accepted>20&&std::hypot(rotation.estimated.body_twist_state.body_trans_mps.x,
          rotation.estimated.body_twist_state.body_trans_mps.y)<.003,"image rotation/lever arm became motion");
    Replay tilted;tilted.orientation={.15,-.1,.6};tilted.truth={.1,-.05,.01};tilted.base={.02,0,.01};tilted.run();
    check(tilted.accepted>20&&std::abs(tilted.estimated.body_twist_state.body_trans_mps.x-.1)<.004&&
          std::abs(tilted.estimated.body_twist_state.body_trans_mps.y+.05)<.004,"tilted/yawed planar projection");
    Replay bias;bias.range_bias=-.035;bias.run();
    check(bias.accepted>20&&std::abs(bias.estimated.body_twist_state.body_trans_mps.x-a.estimated.body_twist_state.body_trans_mps.x)<1e-10,"TOF bias used as velocity scale");
    Replay bad_range;bad_range.range_bias=-.12;bad_range.run();
    check(bad_range.accepted==0,"obstructed/bad range admitted");
    Replay no_gyro;no_gyro.raw.imu.source=ImuSourceKind::ContactPlaneSynthetic;no_gyro.run();
    check(no_gyro.accepted==0&&std::string(no_gyro.estimated.flow_velocity_aid.reason)=="independent_body_gyro_unavailable","synthetic gyro promoted");
    Replay zero_quality;zero_quality.view.sample.quality=0;zero_quality.run();check(!zero_quality.accepted,"zero quality admitted");
    Replay msp(false);msp.view.simulated=false;msp.raw.imu.source=ImuSourceKind::PhysicalUnqualified;msp.view.sample.protocol=f::Protocol::MspV2;msp.run();
    check(!msp.accepted&&std::string(msp.estimated.flow_velocity_aid.reason)=="protocol_units_unverified","MSP units guessed");
    Replay physical;physical.view.simulated=false;physical.raw.imu.source=ImuSourceKind::PhysicalUnqualified;
    physical.view.sample.protocol=f::Protocol::Micolink;physical.run();
    check(!physical.accepted&&!physical.estimated.flow_velocity_aid.applied&&
          std::string(physical.estimated.flow_velocity_aid.reason)=="physical_activation_deferred","physical aiding bypassed launch guard");
    Replay unsupported;for(int i=0;i<4;++i)unsupported.raw.foot_contacts[i]=false;unsupported.run();check(!unsupported.accepted,"unsupported height admitted");
    Replay old;old.delay=150000;old.run();check(!old.accepted,"old flow admitted");
    Replay fast;fast.gyro={0,0,.6};fast.run();check(!fast.accepted,"fast gyro admitted");
    Replay duplicate;duplicate.run(100);const auto previous=duplicate.updates;
    duplicate.automatic=false;for(int i=0;i<10;++i)duplicate.step();
    check(duplicate.updates==previous,"same flow re-fused");
    duplicate.run(60);
    check(!duplicate.estimated.flow_velocity_aid.accepted&&std::hypot(duplicate.estimated.flow_velocity_aid.correction_world_mps.x,
         duplicate.estimated.flow_velocity_aid.correction_world_mps.y)<1e-12,"stale correction did not fade");
    Replay restart;restart.run(100);const auto before=restart.estimated.flow_velocity_aid.correction_world_mps;
    restart.view.sample.stream[0]++;restart.step();
    const auto after=restart.estimated.flow_velocity_aid.correction_world_mps;
    check(std::hypot(after.x-before.x,after.y-before.y)<=.00500001&&!restart.estimated.flow_velocity_aid.accepted,"source reset caused velocity jump");
    Replay invalid;invalid.run(100);invalid.raw.valid=false;invalid.step();
    check(!invalid.estimated.flow_velocity_aid.applied&&!invalid.estimated.valid,"invalid source promoted");
    Replay timing;timing.run(100);auto est=timing.raw;const auto prior=timing.raw.timestamp_us;
    timing.aid.apply(timing.raw,est,timing.view,RobotMode::WALK,{timing.time-1});
    check(!est.flow_velocity_aid.applied&&est.timestamp_us.value==prior.value,"clock reversal renewed authority");
    Replay outlier;outlier.truth={.5,0,0};outlier.base={0,0,0};outlier.run();check(!outlier.accepted,"large innovation admitted");
    Replay heading;heading.orientation={0,.5,0};heading.run();check(!heading.accepted,"tilted beam admitted");
    Replay ambiguous;ambiguous.delay=90000;ambiguous.run(100);
    ambiguous.base.x=.25;ambiguous.last_capture=0;ambiguous.step();
    check(!ambiguous.estimated.flow_velocity_aid.accepted&&
          std::string(ambiguous.estimated.flow_velocity_aid.reason)=="motion_time_ambiguous","delayed acceleration mapped to now");
    Replay future_gyro;future_gyro.run(100);
    auto future=future_gyro.raw;future.imu.timestamp_us={future_gyro.time+5000};auto future_est=future;
    future_gyro.aid.apply(future,future_est,future_gyro.view,RobotMode::WALK,{future_gyro.time+1});
    check(!future_est.flow_velocity_aid.accepted,"future gyro admitted");
    Replay disabled;disabled.aid=server_flow::VelocityAid{};disabled.run();
    check(!disabled.accepted&&disabled.estimated.body_twist_state.body_trans_mps.x==disabled.base.x,"default enabled fusion");
    for(uint64_t cadence:{5000,10000,20000}){
        Replay cadence_case;cadence_case.run(int(2000000/cadence),cadence);
        check(std::abs(cadence_case.estimated.body_twist_state.body_trans_mps.x-a.estimated.body_twist_state.body_trans_mps.x)<.001,"cadence dependent correction");
        check(cadence_case.estimated.flow_velocity_aid.temporal_span_mps<=.04,"ambiguous acquisition admitted");
    }
    Replay again;again.run();
    check(server_flow::velocityAidJson(a.estimated.flow_velocity_aid)==server_flow::velocityAidJson(again.estimated.flow_velocity_aid),"nondeterministic replay");
    std::cout<<"flow velocity unit/replay checks: "<<checks<<" updates="<<a.updates
             <<" final="<<a.estimated.body_twist_state.body_trans_mps.x<<','<<a.estimated.body_twist_state.body_trans_mps.y<<'\n';
    std::cout<<server_flow::velocityAidJson(a.estimated.flow_velocity_aid)<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

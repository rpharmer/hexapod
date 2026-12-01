#include "body_imu_shadow.hpp"
#include "flow_velocity_aid.hpp"
#include <iostream>
#include <stdexcept>
namespace i=hexapod_bridge::body_imu;
int checks=0;void check(bool value,const char* why){++checks;if(!value)throw std::runtime_error(why);}
i::Wire wire(size_t channel,int gyro_z=0){
    i::Wire w{};w[0]=0x7e;w[1]=0x23;w[2]=uint8_t(i::kLengths[channel]);w[3]=i::kKinds[channel];
    if(channel==0){w[9]=8;w[14]=uint8_t(gyro_z);w[15]=uint8_t(gyro_z>>8);}
    else{const float value=1;uint32_t bits;std::memcpy(&bits,&value,4);for(size_t b=0;b<4;++b)w[4+b]=uint8_t(bits>>(8*b));}
    for(size_t b=0;b<i::kLengths[channel]-1;++b)w[i::kLengths[channel]-1]=uint8_t(w[i::kLengths[channel]-1]+w[b]);
    return w;
}
Vec3 coupledReplay(uint64_t cadence){
    namespace f=hexapod_bridge::flow;
    server_imu::ShadowSettings s;s.enabled=s.position_enabled=s.mount_confirmed=s.quaternion_model_confirmed=s.bias_set=true;
    server_imu::BodyShadow imu(s);
    server_flow::VelocityAidSettings fs;fs.enabled=fs.calibration_confirmed=fs.ground_reference_set=fs.rotation_model_confirmed=true;
    server_flow::VelocityAid flow(fs);
    RobotState raw,base,copy,candidate,published;raw.bus_ok=raw.valid=raw.has_valid_flag=base.bus_ok=base.valid=base.has_body_twist_state=true;
    raw.foot_contacts.fill(true);base.foot_contacts.fill(true);base.body_twist_state.body_trans_m.z=.14;
    for(auto& foot:base.foot_contact_fusion){foot.phase=ContactPhase::ConfirmedStance;foot.confidence=1;}
    i::View iv;iv.peer_authenticated=true;iv.health="fresh_unqualified";iv.fresh[0]=iv.fresh[1]=true;
    iv.sample.recorded=true;iv.sample.stream[0]=4;iv.sample.status=i::Status::Receiving;
    f::View fv;fv.health="fresh_unqualified";fv.range_fresh=fv.flow_fresh=true;fv.mount.configured=true;fv.mount.position_m={.05,0,.1};
    fv.sample.stream[0]=7;fv.sample.status=f::Status::Receiving;fv.sample.distance_m=.205;fv.sample.quality=80;
    const Vec3 truth{.1,.05,0};const double rate=i::decode_channel(wire(0,94),0).values[5];
    uint64_t accepted=0;Vec3 result;
    for(uint64_t elapsed=cadence;elapsed<=3000000;elapsed+=cadence){
        const auto stamp=elapsed/20000*20000,sequence=stamp/20000+1,age=elapsed-stamp,now=2000000+elapsed;
        const bool rotating=stamp>=600000;
        iv.sample.sequence=sequence*2;iv.sample.channel_sequence[0]=sequence*2-1;iv.sample.channel_sequence[1]=sequence*2;
        iv.sample.wire[0]=wire(0,rotating?94:0);iv.sample.wire[1]=wire(1);iv.age_upper_us[0]=iv.age_upper_us[1]=age;
        const double yaw=rotating?rate*(stamp-600000+20000)*1e-6:0;
        const Vec3 body_velocity=Mat3::rotZ(-yaw)*truth;
        const Vec3 point_velocity=body_velocity+cross(Vec3{0,0,rotating?rate:0},Vec3{.05,0,.1});
        fv.sample.sequence=fv.sample.flow_sequence=fv.sample.range_sequence=sequence;
        fv.sample.raw_x=int32_t(std::round(point_velocity.x*100/.24));fv.sample.raw_y=int32_t(std::round(-point_velocity.y*100/.24));
        fv.flow_age_upper_us=fv.range_age_upper_us=age;
        raw.timestamp_us=base.timestamp_us={now};raw.sample_id=base.sample_id=elapsed/cadence;
        imu.prepare(raw,base,iv,RobotMode::STAND,{now},copy,candidate);
        flow.apply(copy,candidate,fv,RobotMode::STAND,{now});published=base;imu.finish(candidate,published);
        accepted+=candidate.flow_velocity_aid.accepted;
        if(published.body_imu_shadow.position_available)result=published.body_imu_shadow.velocity_world_mps;
        check(published.body_twist_state.body_trans_m.x==0&&published.body_twist_state.body_trans_mps.x==0&&!raw.has_imu,
            "coupled replay modified live state");
    }
    check(accepted>30,"coupled replay had no accepted velocity");
    check(std::hypot(result.x-truth.x,result.y-truth.y)<.003,"rotation/lever arm/bias compensation missed truth");
    check(published.body_imu_shadow.position_available&&published.body_imu_shadow.relative_position_m.x>.25,"position shadow did not integrate translation");
    std::cout<<"coupled recorded IMU/flow replay cadence_us="<<cadence<<" accepted="<<accepted<<" final_mps="<<result.x<<','<<result.y<<'\n';
    return result;
}
int main(){try{
    server_imu::ShadowSettings settings;settings.enabled=settings.position_enabled=settings.mount_confirmed=settings.quaternion_model_confirmed=settings.bias_set=true;
    settings.x={-1,0,0};settings.y={0,-1,0};check(settings.valid(),"proper mounting rejected");
    auto invalid=settings;invalid.y=invalid.x;check(!invalid.valid(),"nonorthogonal mapping accepted");
    invalid=settings;invalid.gyro_bias_body_radps[0]=.2;check(!invalid.valid(),"unbounded gyro bias");
    server_imu::BodyShadow shadow(settings);RobotState raw,base,copy,candidate,publication;
    raw.valid=base.valid=raw.bus_ok=base.bus_ok=raw.has_valid_flag=base.has_valid_flag=base.has_body_twist_state=true;
    raw.foot_contacts.fill(true);base.foot_contacts.fill(true);base.body_twist_state.body_trans_m.z=.14;
    for(auto& f:base.foot_contact_fusion){f.phase=ContactPhase::ConfirmedStance;f.confidence=1;}
    i::View view;view.peer_authenticated=true;view.health="fresh_unqualified";view.fresh[0]=view.fresh[1]=true;
    view.age_upper_us[0]=view.age_upper_us[1]=0;view.sample.stream[0]=5;view.sample.status=i::Status::Receiving;
    view.sample.wire[0]=wire(0);view.sample.wire[1]=wire(1);
    uint64_t now=1000000;
    auto prepare=[&](bool new_sample=true){now+=10000;raw.timestamp_us=base.timestamp_us={now};
        if(new_sample){view.sample.sequence+=2;view.sample.channel_sequence[0]=view.sample.sequence-1;view.sample.channel_sequence[1]=view.sample.sequence;}
        return shadow.prepare(raw,base,view,RobotMode::STAND,{now},copy,candidate);};
    check(!prepare()&&!prepare()&&prepare(),"three distinct alignment samples");
    check(copy.imu.valid&&copy.imu.source==ImuSourceKind::PhysicalUnqualified&&copy.imu.timestamp_us.value==now-30000,"mapped gyro provenance/time");
    check(!raw.has_imu&&base.body_twist_state.body_trans_mps.x==0,"shadow changed production state");
    candidate.flow_velocity_aid.enabled=candidate.flow_velocity_aid.accepted=true;candidate.flow_velocity_aid.correction_world_mps={.1,.05,0};publication=base;
    shadow.finish(candidate,publication);const auto initial=publication.body_imu_shadow;
    check(initial.position_available&&initial.relative_position_m.x==0&&initial.segment==1,"relative position origin");
    check(prepare(),"aligned sample");candidate.flow_velocity_aid.enabled=candidate.flow_velocity_aid.accepted=true;candidate.flow_velocity_aid.correction_world_mps={.1,.05,0};
    shadow.finish(candidate,publication);
    check(std::abs(publication.body_imu_shadow.relative_position_m.x-.001)<1e-12&&
        std::abs(publication.body_imu_shadow.relative_position_m.y-.0005)<1e-12,"relative position integration");
    const auto position=publication.body_imu_shadow.relative_position_m;
    shadow.finish(candidate,publication);check(publication.body_imu_shadow.relative_position_m.x==position.x&&publication.body_imu_shadow.segment==1,"duplicate integrated position");
    check(prepare(false)&&copy.imu.timestamp_us.value==now-40000,"duplicate gyro renewed timestamp");
    const auto angle=candidate.body_twist_state.twist_pos_rad.z;
    check(prepare(false)&&candidate.body_twist_state.twist_pos_rad.z==angle,"duplicate gyro integrated angle");
    view.sample.wire[0]=wire(0,188);check(prepare(),"bounded moving gyro");
    check(candidate.body_twist_state.twist_pos_rad.z>angle+.004,"relative yaw did not integrate body gyro");
    check(std::abs(candidate.body_twist_state.twist_pos_rad.x)<1e-12,"mount swapped gyro axis");
    view.sample.recorded=true;check(prepare()&&copy.imu.source==ImuSourceKind::Recorded,"recorded provenance lost");
    auto xy=wire(0);xy[10]=100;xy[11]=0;const uint16_t minus50=uint16_t(int16_t(-50));xy[12]=uint8_t(minus50);xy[13]=uint8_t(minus50>>8);xy[22]=0;
    for(size_t b=0;b<22;++b)xy[22]=uint8_t(xy[22]+xy[b]);
    view.sample.wire[0]=xy;check(prepare()&&copy.imu.gyro_radps.x<0&&copy.imu.gyro_radps.y>0,"rearward/rightward mounting gyro signs");
    view.age_upper_us[0]=21000;check(!prepare(),"unqualified timing accepted");
    shadow.finish(candidate,publication);check(!publication.body_imu_shadow.accepted&&!publication.body_imu_shadow.position_available,"stale retained shadow authority");
    view.age_upper_us[0]=0;view.sample.wire[0]=wire(0);view.sample.stream[0]=6;
    check(!prepare()&&!prepare()&&prepare(),"source restart retained alignment");
    view.peer_authenticated=false;check(!prepare(),"unauthenticated source mapped");view.peer_authenticated=true;
    shadow.busUnavailable(publication);check(!publication.body_imu_shadow.accepted&&std::string(publication.body_imu_shadow.reason)=="bus_unavailable","bus failure retained shadow");
    check(publication.body_twist_state.body_trans_mps.x==base.body_twist_state.body_trans_mps.x&&
        publication.body_twist_state.body_trans_m.x==base.body_twist_state.body_trans_m.x,"shadow altered live position/velocity");
    check(server_imu::bodyShadowJson(publication.body_imu_shadow).find("\"navigation_authority\":false")!=std::string::npos,"shadow claimed navigation");
    auto bias_settings=settings;bias_settings.gyro_bias_body_radps={.01,-.01,.005};server_imu::BodyShadow biased(bias_settings);
    view.sample.wire[0]=wire(0);
    for(int n=0;n<3;++n){now+=10000;raw.timestamp_us=base.timestamp_us={now};view.sample.sequence+=2;
        view.sample.channel_sequence[0]=view.sample.sequence-1;view.sample.channel_sequence[1]=view.sample.sequence;
        biased.prepare(raw,base,view,RobotMode::STAND,{now},copy,candidate);}
    check(copy.imu.valid&&std::abs(copy.imu.gyro_radps.x+.01)<1e-12&&std::abs(copy.imu.gyro_radps.y-.01)<1e-12&&
        std::abs(copy.imu.gyro_radps.z+.005)<1e-12,"declared body gyro bias not subtracted");
    const auto a=coupledReplay(5000),b=coupledReplay(10000),c=coupledReplay(20000);
    check(std::hypot(a.x-b.x,a.y-b.y)<.003&&std::hypot(b.x-c.x,b.y-c.y)<.003,"coupled shadow cadence dependence");
    std::cout<<"body IMU / relative odometry shadow checks: "<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

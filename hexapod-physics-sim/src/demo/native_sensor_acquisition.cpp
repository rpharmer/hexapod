#include "demo/native_sensor_acquisition.hpp"
#include <algorithm>

namespace minphys3d::demo {
NativeImageRate SampleNativeImageRate(const World& world,const HexapodSceneObjects& scene,
    const TerrainPatch& terrain,const std::array<double,3>& camera){
    NativeImageRate out;
    if(!acquisition::valid_mount(camera))return out;
    const auto& body=world.GetBody(scene.body);
    // C^-1 maps server body polar vectors into minphys body coordinates.
    const auto offset=Rotate(body.orientation,Vec3{camera[1],camera[2],-camera[0]});
    const auto x=Rotate(body.orientation,Vec3{0,0,-1});
    const auto y=Rotate(body.orientation,Vec3{-1,0,0});
    const auto beam=Rotate(body.orientation,Vec3{0,-1,0});
    bool dynamic=false;
    out.depth=CastSimSonarRay(world,scene,terrain,body.position+offset,beam,6,&dynamic);
    if(dynamic){out.validity=acquisition::Validity::DynamicHit;return out;}
    if(out.depth<0){out.validity=acquisition::Validity::NoEcho;out.depth=0;return out;}
    if(out.depth<.08||out.depth>6){out.validity=acquisition::Validity::OutOfRange;return out;}
    const auto apparent=body.velocity+Cross(body.angularVelocity,offset)+Cross(body.angularVelocity,beam)*out.depth;
    out.radians_per_second={Dot(apparent,x)/out.depth,Dot(apparent,y)/out.depth};
    if(!std::isfinite(out.radians_per_second[0])||!std::isfinite(out.radians_per_second[1]))return out;
    out.validity=acquisition::Validity::Valid;return out;
}
void NativeSensorSampler::resetExposure(){
    duration_=0;substeps_=0;integral_={};gap_={};
    flow_validity_=acquisition::Validity::Valid;min_depth_=std::numeric_limits<double>::infinity();max_depth_=0;
}
void NativeSensorSampler::invalidate(){
    active_=false;++generation_;latest_={};resetExposure();
}
void NativeSensorSampler::range(acquisition::Reply& r,const World& world,
    const HexapodSceneObjects& scene,const TerrainPatch& terrain)const{
    const auto& b=world.GetBody(scene.body);const auto& p=configuration_.sonar_m;
    bool dynamic=false;
    const double d=CastSimSonarRay(world,scene,terrain,b.position+Rotate(b.orientation,Vec3{p[1],p[2],-p[0]}),
        Rotate(b.orientation,Vec3{0,-1,0}),5,&dynamic);
    r.range=d<0?acquisition::Validity::NoEcho:dynamic?acquisition::Validity::DynamicHit:
        d<.02||d>4?acquisition::Validity::OutOfRange:acquisition::Validity::Valid;
    r.distance_m=d<0?0:d;
}
acquisition::Reply NativeSensorSampler::query(const acquisition::Query& q,uint32_t latest_step,
    const World& world,const HexapodSceneObjects& scene,const TerrainPatch& terrain){
    acquisition::Reply r;r.session=q.session;r.step=q.step;r.generation=generation_;r.boot=boot_;
    if(q.step!=latest_step){r.status=acquisition::Status::StaleStep;return r;}
    if(q.action==acquisition::Action::Start){
        // Start retries are idempotent only at their original acquisition step.
        if(active_&&configuration_.session==q.session){
            if(configuration_.step==q.step&&configuration_.sonar_m==q.sonar_m&&configuration_.camera_m==q.camera_m)return latest_;
            r.status=acquisition::Status::EpochMismatch;return r;
        }
        invalidate();configuration_=q;active_=true;elapsed_=0;
        latest_={};latest_.session=q.session;latest_.step=q.step;latest_.generation=generation_;latest_.boot=boot_;
        latest_.status=acquisition::Status::Ok;range(latest_,world,scene,terrain);return latest_;
    }
    if(q.boot!=boot_||q.generation!=generation_||q.session!=configuration_.session||
       q.sonar_m!=configuration_.sonar_m||q.camera_m!=configuration_.camera_m){
        r.status=acquisition::Status::EpochMismatch;return r;
    }
    if(!active_){r.status=acquisition::Status::NotStarted;return r;}
    return latest_;
}
void NativeSensorSampler::addSubstep(const NativeImageRate& before,const NativeImageRate& after,double dt){
    if(!active_)return;
    if(!std::isfinite(dt)||dt<=0||dt>.005||substeps_==UINT16_MAX){invalidate();return;}
    ++substeps_;duration_+=dt;
    for(const auto* sample:{&before,&after}){
        if(sample->validity!=acquisition::Validity::Valid)flow_validity_=sample->validity;
        else{
            min_depth_=std::min(min_depth_,sample->depth);max_depth_=std::max(max_depth_,sample->depth);
            for(double x:sample->radians_per_second)if(!std::isfinite(x))flow_validity_=acquisition::Validity::Invalid;
        }
    }
    if(flow_validity_!=acquisition::Validity::Valid)return;
    for(size_t i=0;i<2;++i){
        const double area=.5*dt*(before.radians_per_second[i]+after.radians_per_second[i]);
        integral_[i]+=area;gap_[i]+=area-dt*after.radians_per_second[i];
    }
}
void NativeSensorSampler::finishStep(uint32_t step,double dt,bool complete,
    const World& world,const HexapodSceneObjects& scene,const TerrainPatch& terrain){
    if(!active_)return;
    if(!complete||!std::isfinite(dt)||std::abs(dt-.005)>1e-8){invalidate();return;}
    elapsed_+=5000;
    latest_={};latest_.status=acquisition::Status::Ok;latest_.session=configuration_.session;
    latest_.boot=boot_;latest_.generation=generation_;latest_.step=step;latest_.endpoint_us=elapsed_;
    if(elapsed_%100000==0)range(latest_,world,scene,terrain);
    if(elapsed_%20000==0){
        if(std::abs(duration_-.02)>4e-8||!substeps_){invalidate();return;}
        latest_.flow=flow_validity_;latest_.flow_start_us=elapsed_-20000;latest_.flow_end_us=elapsed_;
        latest_.substeps=substeps_;latest_.image_motion_rad=integral_;latest_.trapezoid_minus_right_rad=gap_;
        latest_.min_depth_m=std::isfinite(min_depth_)?min_depth_:0;latest_.max_depth_m=max_depth_;
        resetExposure();
    }
}
} // namespace minphys3d::demo

#include "demo/native_sensor_acquisition.hpp"
#include <iostream>
#include <stdexcept>
using namespace minphys3d;using namespace minphys3d::demo;
namespace a=physics_sim::acquisition;
static unsigned checks{};
static void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
static void near(double x,double y,double tolerance,const char* why){check(std::abs(x-y)<tolerance,why);}
int main(){try{
    World world({0,0,0});HexapodSceneObjects scene;Body chassis;
    chassis.isStatic=true;chassis.shape=ShapeType::Box;chassis.halfExtents={.05,.05,.05};chassis.position={0,1,0};
    scene.body=world.CreateBody(chassis);Body plane;plane.isStatic=true;plane.shape=ShapeType::Plane;
    scene.plane=world.CreateBody(plane);TerrainPatch terrain;terrain.initialize(world,{0,0,0},0);
    auto& b=world.GetBody(scene.body);
    a::BootId boot{};boot[0]=7;NativeSensorSampler sampler(boot);
    a::Query q;q.session=13;q.step=20;q.sonar_m={.02,-.01,.015};q.camera_m={.035,.01,.04};
    a::Query decoded;check(a::decode_query(&q,sizeof(q),decoded),"valid query decode");
    auto bad=q;bad.version=2;check(!a::decode_query(&bad,sizeof(bad),decoded),"unknown version");
    bad=q;bad.camera_m[0]=NAN;check(!a::decode_query(&bad,sizeof(bad),decoded),"nonfinite mount");
    check(!a::decode_query(&q,sizeof(q)-1,decoded),"short query");
    auto r=sampler.query(q,20,world,scene,terrain);a::Reply decoded_reply;
    check(a::decode_reply(&r,sizeof(r),decoded_reply)&&r.endpoint_us==0&&r.range==a::Validity::Valid,"seed acquisition");
    near(r.distance_m,1.015,1e-6,"mounted sonar origin");
    check(sampler.query(q,20,world,scene,terrain).generation==r.generation,"start retry changed epoch");
    auto read=q;read.action=a::Action::Read;read.boot=boot;read.generation=r.generation;
    read.step=19;check(sampler.query(read,20,world,scene,terrain).status==a::Status::StaleStep,"stale step accepted");
    read.step=20;read.generation++;check(sampler.query(read,20,world,scene,terrain).status==a::Status::EpochMismatch,"stale epoch");
    read.generation--;
    // Constant acceleration: actual substep sampling integrates .2 -> .6 m/s.
    // Endpoint-only sampling would instead report .6*.02/depth.
    for(unsigned step=1;step<=4;++step){
        for(unsigned sub=0;sub<5;++sub){
            const double t=(5*(step-1)+sub)*.001;b.velocity={0,0,-(.2+20*t)};
            const auto before=SampleNativeImageRate(world,scene,terrain,q.camera_m);
            b.velocity={0,0,-(.2+20*(t+.001))};
            const auto after=SampleNativeImageRate(world,scene,terrain,q.camera_m);
            sampler.addSubstep(before,after,.001);
        }
        sampler.finishStep(20+step,.005,true,world,scene,terrain);read.step=20+step;
        r=sampler.query(read,read.step,world,scene,terrain);
        check(a::decode_reply(&r,sizeof(r),decoded_reply)&&r.endpoint_us==step*5000,"step acquisition timestamps");
        check((r.flow!=a::Validity::Absent)==(step==4),"flow cadence");
    }
    check(r.flow==a::Validity::Valid&&r.substeps==20&&r.flow_start_us==0&&r.flow_end_us==20000,"exposure not accumulated");
    near(r.image_motion_rad[0],.008/1.04,1e-8,"changing-motion exposure integral");
    near(r.image_motion_rad[1],0,1e-12,"lateral image sign");
    check(std::abs(r.image_motion_rad[0]-.012/1.04)>.003,"endpoint rate relabelled exposure");
    check(r.trapezoid_minus_right_rad[0]<0,"quadrature diagnostic missing");
    // Rotation/lever arm use the same polar/axial convention as the IMU.
    b.velocity={};b.angularVelocity={.1,0,0};auto rate=SampleNativeImageRate(world,scene,terrain,{0,0,0});
    near(rate.radians_per_second[0],.1,1e-9,"rotation apparent image rate");
    b.angularVelocity={0,.5,0};rate=SampleNativeImageRate(world,scene,terrain,{.2,0,0});
    near(rate.radians_per_second[1],.1,1e-9,"camera lever arm rate");b.angularVelocity={};
    // One invalid substep poisons the whole exposure, not only the last sample.
    for(unsigned step=5;step<=8;++step){
        NativeImageRate good;good.validity=a::Validity::Valid;good.depth=1;
        auto invalid=good;if(step==5)invalid.validity=a::Validity::NoEcho;
        sampler.addSubstep(invalid,good,.005);sampler.finishStep(20+step,.005,true,world,scene,terrain);
    }
    read.step=28;r=sampler.query(read,28,world,scene,terrain);
    check(r.flow==a::Validity::NoEcho,"invalid exposure healed at endpoint");
    // An aborted or wrong-cadence step cannot retain a stale exposure.
    sampler.finishStep(29,.005,false,world,scene,terrain);read.step=29;
    check(sampler.query(read,29,world,scene,terrain).status==a::Status::EpochMismatch,"partial step retained epoch");
    q.step=30;q.session++;
    r=sampler.query(q,30,world,scene,terrain);read=q;read.action=a::Action::Read;read.boot=boot;read.generation=r.generation;
    sampler.finishStep(31,.002,true,world,scene,terrain);read.step=31;
    check(sampler.query(read,31,world,scene,terrain).status==a::Status::EpochMismatch,"wrong cadence accepted");
    sampler.invalidate();q.step=32;q.session++;r=sampler.query(q,32,world,scene,terrain);
    read=q;read.action=a::Action::Read;read.boot=boot;read.generation=r.generation;
    for(unsigned step=1;step<=20;++step){NativeImageRate good;good.validity=a::Validity::Valid;good.depth=1;
        sampler.addSubstep(good,good,.005);sampler.finishStep(32+step,.005,true,world,scene,terrain);}
    read.step=52;r=sampler.query(read,52,world,scene,terrain);
    check(r.range==a::Validity::Valid&&r.endpoint_us==100000&&a::decode_reply(&r,sizeof(r),decoded_reply),"10Hz native sonar missing");
    auto malformed=r;malformed.flow_start_us++;check(!a::decode_reply(&malformed,sizeof(r),decoded_reply),"bad exposure duration");
    malformed=r;malformed.image_motion_rad[0]=NAN;check(!a::decode_reply(&malformed,sizeof(r),decoded_reply),"nonfinite exposure");
    // Static/dynamic obstructions are measured, never replaced by true height.
    Body obstruction;obstruction.isStatic=true;obstruction.shape=ShapeType::Sphere;obstruction.radius=.1;
    obstruction.position={0,.6,0};const auto id=world.CreateBody(obstruction);world.Step(.001,1);
    rate=SampleNativeImageRate(world,scene,terrain,{0,0,0});near(rate.depth,.3,.003,"occlusion ignored");
    world.GetBody(id).isStatic=false;rate=SampleNativeImageRate(world,scene,terrain,{0,0,0});
    check(rate.validity==a::Validity::DynamicHit,"moving surface admitted");
    std::cout<<"native sensor acquisition checks="<<checks<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

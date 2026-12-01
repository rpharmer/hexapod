#include "demo/matrix_lidar_sim.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace minphys3d;using namespace minphys3d::demo;
namespace f=hexapod_bridge::flow;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
int main(){try{
    World world({0,0,0});HexapodSceneObjects scene;
    Body chassis;chassis.isStatic=true;chassis.shape=ShapeType::Box;chassis.halfExtents={.05,.05,.05};chassis.position={0,1,0};
    scene.body=world.CreateBody(chassis);
    Body plane;plane.isStatic=true;plane.shape=ShapeType::Plane;scene.plane=world.CreateBody(plane);
    TerrainPatch terrain;terrain.initialize(world,{0,0,0},0);
    f::Mount mount;mount.configured=true;
    auto s=SampleMountedSimFlow(world,scene,terrain,mount);
    check(s.quality==255&&std::abs(s.distance_m-1)<.001&&s.raw_x==0&&s.raw_y==0,"static ideal flow");
    auto& body=world.GetBody(scene.body);body.velocity={0,0,-.2};
    s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.raw_x==20&&s.raw_y==0,"forward translation");
    body.velocity={.1,0,0};s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.raw_x==0&&s.raw_y==-10,"sensor lateral sign");
    body.velocity={};body.angularVelocity={.1,0,0};
    s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.raw_x==10,"rotation did not induce image motion");
    body.angularVelocity={0,.5,0};mount.position_m={.2,0,0};
    s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.raw_y==10,"offset sensor yaw lever arm");
    body.angularVelocity={};mount.position_m={0,0,0};
    const double a=3.14159265358979323846/12;body.orientation={std::cos(a),std::sin(a),0,0};
    s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.distance_m>1&&s.raw_x==0&&s.raw_y==0,"tilted beam range");
    body.orientation={};body.position.y=.07;s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.quality==0,"below flow working height");
    body.position.y=7;s=SampleMountedSimFlow(world,scene,terrain,mount);check(s.quality==0,"beyond range");
    body.position.y=1;
    Body obstruction;obstruction.isStatic=true;obstruction.shape=ShapeType::Sphere;obstruction.radius=.1;obstruction.position={0,.6,0};
    world.CreateBody(obstruction);world.Step(.001,1);
    s=SampleMountedSimFlow(world,scene,terrain,mount);check(std::abs(s.distance_m-.3)<.003,"obstruction relabelled floor");
    world.GetBody(world.GetBodyCount()-1).isStatic=false;
    s=SampleMountedSimFlow(world,scene,terrain,mount);
    check(s.quality==0&&s.flow_status==255&&s.distance_m>0,"dynamic obstruction given stationary flow");
    const auto pose=world.GetBody(scene.body).position;s=SampleMountedSimFlow(world,scene,terrain,mount);
    check(Length(world.GetBody(scene.body).position-pose)==0,"observation moved body");
    std::cout<<"ideal flow static/translation/rotation/offset/tilt/range/obstruction checks passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

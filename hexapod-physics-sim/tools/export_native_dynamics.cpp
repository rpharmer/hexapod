// W0/W1 offline candidate-state export. No server, hardware, contact solve or
// simulation integration. Reuses the production scene/tree through its API.
#include "minphys3d/demo/pinocchio_hexapod.hpp"
#include "hexapod_dynamics_constants.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#if !defined(_WIN32)
extern char** environ;
#endif

using namespace minphys3d;
using namespace minphys3d::demo;
namespace {
void need(bool v,const char* why){if(!v)throw std::runtime_error(why);}
template<class T> void array(const T& values){
    std::cout<<'[';bool first=true;for(const auto& v:values){
        if(!first)std::cout<<',';
        first=false;
        need(std::isfinite(double(v)),"nonfinite export datum");std::cout<<v;
    }std::cout<<']';
}
void vec(Vec3 v){array(std::array<double,3>{v.x,v.y,v.z});}
void matrix(const std::vector<std::vector<double>>& m){
    std::cout<<'[';for(std::size_t k=0;k<m.size();++k){if(k)std::cout<<',';array(m[k]);}std::cout<<']';
}
double component(Vec3 v,int k){return k==0?v.x:(k==1?v.y:v.z);}
}
int main(int argc,char** argv){try{
    need((argc==2||argc==3)&&(std::string(argv[1])=="--development-only"||std::string(argv[1])=="--self-test"),
         "usage: export_native_dynamics --development-only [--grounded-rest] | --self-test");
    const bool grounded=argc==3;
    need(!grounded||std::string(argv[2])=="--grounded-rest","unknown candidate-pose option");
#if !defined(_WIN32)
    for(char** env=environ;*env;++env){const std::string item(*env);
        need(item.rfind("HEXAPOD_PINOCCHIO_",0)!=0&&item.rfind("HEXAPOD_SERVO_TORQUE_SCALE=",0)!=0,
             "unset Pinocchio/servo experiment overrides before nominal model export");}
#endif
    World world({0,-9.80665,0});
    const auto scene=BuildHexapodScene(world);
    std::array<std::uint32_t,18> joints{};
    for(std::size_t leg=0;leg<6;++leg){
        joints[3*leg]=scene.legs[leg].bodyToCoxaJoint;
        joints[3*leg+1]=scene.legs[leg].coxaToFemurJoint;
        joints[3*leg+2]=scene.legs[leg].femurToTibiaJoint;
    }
    PinocchioHexapodModel model(world,scene,joints);
    std::vector<double> q,v,zero(model.velocitySize(),0),free;
    need(model.readState(world,q,v),"cannot read production tree");
    double groundShift=0;
    if(grounded){
        double lo=1,hi=-1;
        for(const auto& leg:scene.legs){const auto& b=world.GetBody(leg.tibia);
            for(const auto& child:b.compoundChildren)if(child.shape==ShapeType::Sphere){
                const double gap=(b.position+Rotate(b.orientation,child.localPosition)).y-child.radius;
                lo=std::min(lo,gap);hi=std::max(hi,gap);}}
        need(hi>=lo&&hi-lo<1e-12,"rest feet not coplanar; cannot create translated candidate");
        groundShift=-.5*(lo+hi);q[1]+=groundShift;
        need(model.writeState(world,q,v)&&model.readState(world,q,v),"cannot form grounded candidate");
    }
    need(model.computeFreeAcceleration(q,v,zero,free),"free acceleration unavailable");
    const auto nv=v.size();need(nv==24&&q.size()==25&&model.jointCount()==18,"unexpected production tree dimensions");
    need(std::all_of(v.begin(),v.end(),[](double x){return x==0;}),"rest candidate must be stationary");
    std::vector<std::vector<double>> inverse(nv,std::vector<double>(nv)),bodyJ(6,std::vector<double>(nv));
    std::array<std::vector<std::vector<double>>,6> footJ;
    std::array<Vec3,6> points{};std::array<double,6> radii{};
    for(std::size_t leg=0;leg<6;++leg){
        const auto& tibia=world.GetBody(scene.legs[leg].tibia);unsigned spheres=0;
        for(const auto& child:tibia.compoundChildren)if(child.shape==ShapeType::Sphere){
            ++spheres;radii[leg]=child.radius;
            points[leg]=tibia.position+Rotate(tibia.orientation,child.localPosition)-Vec3{0,child.radius,0};
        }
        need(spheres==1,"expected exactly one tibia contact sphere");
        footJ[leg].assign(3,std::vector<double>(nv));
    }
    double denseError=0,symmetry=0,twistError=0,footTwistError=0,freefallError=0;
    for(std::size_t col=0;col<nv;++col){
        auto unit=zero;unit[col]=1;std::vector<double> aba,dense;
        need(model.computeFreeAcceleration(q,v,unit,aba)&&model.computeDenseAcceleration(q,v,unit,dense),"ABA/dense oracle unavailable");
        for(std::size_t row=0;row<nv;++row){inverse[row][col]=aba[row]-free[row];
            denseError=std::max(denseError,std::abs(aba[row]-dense[row])/std::max(1.0,std::abs(dense[row])));}
        Vec3 linear,angular;
        need(model.computeLinkWorldTwist(q,unit,scene.body,linear,angular),"chassis twist unavailable");
        for(int a=0;a<3;++a){bodyJ[a][col]=component(linear,a);bodyJ[3+a][col]=component(angular,a);}
        for(std::size_t leg=0;leg<6;++leg){
            const auto id=scene.legs[leg].tibia;
            need(model.computeLinkWorldTwist(q,unit,id,linear,angular),"foot twist unavailable");
            const auto pointVelocity=linear+Cross(angular,points[leg]-world.GetBody(id).position);
            for(int a=0;a<3;++a)footJ[leg][a][col]=component(pointVelocity,a);
        }
    }
    for(std::size_t row=0;row<nv;++row)for(std::size_t col=0;col<nv;++col)
        symmetry=std::max(symmetry,std::abs(inverse[row][col]-inverse[col][row])/std::max({1.0,std::abs(inverse[row][col]),std::abs(inverse[col][row])}));
    auto combined=zero;for(std::size_t k=0;k<nv;++k)combined[k]=.03125*double(int(k%5)-2);
    need(model.writeState(world,q,combined),"candidate twist write failed");
    for(int a=0;a<3;++a){double predicted=0;for(std::size_t k=0;k<nv;++k)predicted+=bodyJ[a][k]*combined[k];
        twistError=std::max(twistError,std::abs(predicted-component(world.GetBody(scene.body).velocity,a)));}
    for(std::size_t leg=0;leg<6;++leg){const auto& b=world.GetBody(scene.legs[leg].tibia);
        const Vec3 actual=b.velocity+Cross(b.angularVelocity,points[leg]-b.position);
        for(int a=0;a<3;++a){double predicted=0;for(std::size_t k=0;k<nv;++k)predicted+=footJ[leg][a][k]*combined[k];
            footTwistError=std::max(footTwistError,std::abs(predicted-component(actual,a)));}}
    for(int a=0;a<6;++a){double predicted=0;for(std::size_t k=0;k<nv;++k)predicted+=bodyJ[a][k]*free[k];
        freefallError=std::max(freefallError,std::abs(predicted-(a==1?-9.80665:0)));}
    need(model.writeState(world,q,v),"rest restore failed");
    need(denseError<1e-9&&symmetry<1e-9&&twistError<1e-12&&footTwistError<1e-12&&freefallError<1e-9,"model mapping/oracle check failed");
    const auto& chassis=world.GetBody(scene.body);
    std::cout<<std::setprecision(17)<<"{\"schema_version\":1,\"kind\":\"W0_nominal_rest_dynamics_not_physical_evidence\","
       "\"frame\":\"sim_world_Y_up\",\"tangent\":\"Pinocchio_LOCAL_linear_then_angular_then_wire_joints\","
       "\"native_vector_from_sim\":[[0,0,-1],[1,0,0],[0,1,0]],"
       "\"pose_scope\":\"one_known_nominal_rest_candidate_not_unknown_joint_history\",\"ground_shift_sim_y_m\":"<<groundShift<<','<<
       "\"actuator_scope\":\"nominal_6V_model_not_physical_supply_calibration\","
       "\"joint_position_limits_available\":false,\"nq\":"<<q.size()<<",\"nv\":"<<nv<<",\"q\":";
    array(q);std::cout<<",\"v\":";array(v);std::cout<<",\"free_acceleration\":";array(free);
    std::cout<<",\"inverse_mass\":";matrix(inverse);std::cout<<",\"chassis_world_jacobian\":";matrix(bodyJ);
    std::cout<<",\"chassis_position_sim_m\":";vec(chassis.position);
    std::cout<<",\"bodies\":[";bool first=true;double totalMass=0;
    for(auto id:scene.body_ids){if(id==scene.plane)continue;const auto& b=world.GetBody(id);totalMass+=b.mass;
        if(!first)std::cout<<',';
        first=false;
        std::cout<<"{\"id\":"<<id<<",\"mass_kg\":"<<b.mass<<",\"position_sim_m\":";vec(b.position);
        std::cout<<",\"inverse_inertia_local\":[";for(int a=0;a<3;++a){if(a)std::cout<<',';array(b.invInertiaLocal.m[a]);}std::cout<<"]}";
    }
    std::cout<<"],\"total_mass_kg\":"<<totalMass<<",\"plane_static_friction\":"<<world.GetBody(scene.plane).staticFriction<<",\"joints\":[";
    for(std::size_t k=0;k<18;++k){if(k)std::cout<<',';const auto& j=world.GetServoJoint(joints[k]);
        std::cout<<"{\"wire\":"<<k<<",\"q_index\":"<<7+k<<",\"v_index\":"<<6+k<<",\"parent_body\":"<<j.a
          <<",\"child_body\":"<<j.b<<",\"axis_parent\":";vec(j.localAxisA);
        std::cout<<",\"stall_torque_nm\":"<<j.maxServoTorque<<",\"no_load_speed_radps\":"<<j.maxServoSpeed<<'}';
    }
    std::cout<<"],\"foot_candidates\":[";
    for(std::size_t leg=0;leg<6;++leg){if(leg)std::cout<<',';
        std::cout<<"{\"leg_index\":"<<leg<<",\"body_id\":"<<scene.legs[leg].tibia<<",\"point_sim_m\":";vec(points[leg]);
        std::cout<<",\"sphere_radius_m\":"<<radii[leg]<<",\"ground_gap_m\":"<<points[leg].y
                 <<",\"static_friction\":"<<world.GetBody(scene.legs[leg].tibia).staticFriction
                 <<",\"jacobian_sim_world\":";matrix(footJ[leg]);std::cout<<'}';}
    std::cout<<"],\"checks\":{\"dense_ABA_relative_error\":"<<denseError<<",\"inverse_mass_symmetry_relative_error\":"<<symmetry
             <<",\"chassis_twist_error\":"<<twistError<<",\"foot_point_twist_error\":"<<footTwistError
             <<",\"freefall_acceleration_error\":"<<freefallError<<"},\"physical_calibration\":false,\"observer_invoked\":false,"
               "\"control_admission\":false,\"physical_operations\":false}\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

// W1/W2 test-local articulated history. No hardware, server or estimator.
#include "minphys3d/demo/pinocchio_hexapod.hpp"
#include <algorithm>
#include <array>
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
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
template<class T> void array(const T& values){
    std::cout<<'[';bool first=true;
    for(const auto& value:values){if(!first)std::cout<<',';first=false;
        need(std::isfinite(double(value)),"nonfinite capture value");std::cout<<+value;}
    std::cout<<']';
}
void vec(Vec3 value){array(std::array<double,3>{value.x,value.y,value.z});}
void matrix(const std::vector<std::vector<double>>& value){
    std::cout<<'[';for(std::size_t i=0;i<value.size();++i){if(i)std::cout<<',';array(value[i]);}std::cout<<']';
}
void substeps(const std::vector<PinocchioHexapodModel::AcceptedSubstep>& samples){
    std::cout<<'[';
    for(std::size_t k=0;k<samples.size();++k){
        if(k)std::cout<<',';
        const auto& s=samples[k];
        std::cout<<"{\"dt_s\":"<<s.dt<<",\"q_before\":";array(s.qBefore);
        std::cout<<",\"v_before\":";array(s.vBefore);std::cout<<",\"q_after\":";array(s.qAfter);
        std::cout<<",\"v_after\":";array(s.vAfter);std::cout<<",\"torques_nm\":";array(s.torques);
        std::cout<<",\"free_velocity\":";array(s.freeVelocity);std::cout<<",\"targets_rad\":";array(s.targets);
        std::cout<<",\"effective_inertias\":";array(s.effectiveInertias);
        std::cout<<",\"gravity_world\":";vec(s.gravityWorld);
        std::cout<<",\"position_gain_scale\":"<<s.positionGainScale<<",\"damping_gain_scale\":"<<s.dampingGainScale
            <<",\"energy_before_j\":"<<s.energyBefore<<",\"energy_after_j\":"<<s.energyAfter
            <<",\"compliant_contact\":"<<(s.compliantContact?"true":"false")<<",\"contacts\":[";
        for(std::size_t j=0;j<s.contacts.size();++j){
            if(j)std::cout<<',';
            const auto& c=s.contacts[j];
            std::cout<<"{\"id\":"<<c.id<<",\"joint1\":"<<c.joint1<<",\"joint2\":"<<c.joint2
                <<",\"point_world\":";vec(c.pointWorld);std::cout<<",\"normal_world\":";vec(c.normalWorld);
            std::cout<<",\"contact_frame_row_major\":";array(c.contactFrameRowMajor);
            std::cout<<",\"impulse_contact\":";array(c.impulseContact);
            std::cout<<",\"friction\":"<<c.friction<<",\"restitution\":"<<c.restitution
                <<",\"penetration_m\":"<<c.penetration<<'}';
        }
        std::cout<<"]}";
    }
    std::cout<<']';
}
double component(Vec3 v,int k){return k==0?v.x:(k==1?v.y:v.z);}
}
int main(int argc,char** argv){try{
    const bool journal=argc==9&&std::string(argv[8])=="--accepted-substeps";
    need((argc==8||journal)&&std::string(argv[1])=="--development-only"&&std::string(argv[2])=="--scenario"
         &&std::string(argv[4])=="--steps"&&std::string(argv[6])=="--dt-us",
         "usage: capture_native_dynamics_window --development-only --scenario freefall|stand|joint-motion|tripod-stroke --steps N --dt-us N [--accepted-substeps]");
    const std::string scenario=argv[3];
    need(scenario=="freefall"||scenario=="stand"||scenario=="joint-motion"||scenario=="tripod-stroke","unknown capture scenario");
    const auto integer=[](const char* raw){std::size_t end=0;const auto x=std::stoi(raw,&end);
        need(end==std::string(raw).size(),"invalid integer argument");return x;};
    const int steps=integer(argv[5]),dtUs=integer(argv[7]);
    need(steps>0&&steps<=1000&&dtUs>=1000&&dtUs<=10000,"capture effort bounds exceeded");
    const double dt=dtUs*1e-6;
    need(scenario!="freefall"||steps*dt<=.1,"freefall positive control limited to 100 ms");
#if !defined(_WIN32)
    for(char** env=environ;*env;++env){const std::string item(*env);
        need(item.rfind("HEXAPOD_PINOCCHIO_",0)!=0&&item.rfind("HEXAPOD_SERVO_TORQUE_SCALE=",0)!=0,
             "unset Pinocchio/servo experiment overrides before nominal capture");}
#endif
    World world({0,-9.80665,0});const auto scene=BuildHexapodScene(world);
    std::array<std::uint32_t,18> joints{};
    for(std::size_t leg=0;leg<6;++leg){joints[3*leg]=scene.legs[leg].bodyToCoxaJoint;
        joints[3*leg+1]=scene.legs[leg].coxaToFemurJoint;joints[3*leg+2]=scene.legs[leg].femurToTibiaJoint;}
    PinocchioHexapodModel model(world,scene,joints);model.setCommandInterval(dt);
    model.enableAcceptedSubstepJournal(journal);
    // A lockstep twin does not run the intervening matrix/Jacobian/energy
    // audits. Its state must agree: instrumentation must not change the plant.
    World plainWorld({0,-9.80665,0});const auto plainScene=BuildHexapodScene(plainWorld);
    PinocchioHexapodModel plainModel(plainWorld,plainScene,joints);plainModel.setCommandInterval(dt);
    std::vector<double> q,v,zero(24,0);need(model.readState(world,q,v),"initial read failed");
    if(scenario=="freefall"){q[1]+=.5;need(model.writeState(world,q,v),"freefall raise failed");
        need(model.synchronizeAfterExternalCorrection(world),"freefall baseline sync failed");}
    if(scenario=="freefall")
        need(plainModel.writeState(plainWorld,q,v)&&plainModel.synchronizeAfterExternalCorrection(plainWorld),"twin baseline sync failed");
    ProximalSolverSettings settings;settings.maxIterations=24;
    std::array<double,18> initialTargets{},zeroAngles{};
    for(std::size_t i=0;i<18;++i){initialTargets[i]=world.GetServoJoint(joints[i]).targetAngle;zeroAngles[i]=initialTargets[i]-q[7+i];}
    std::array<double,18> stall{},speed{};
    for(std::size_t i=0;i<18;++i){stall[i]=world.GetServoJoint(joints[i]).maxServoTorque;speed[i]=world.GetServoJoint(joints[i]).maxServoSpeed;}
    std::array<double,18> liftDelta{},strokeDelta{};
    if(scenario=="tripod-stroke"){
        // Build small test-local Cartesian displacements from the actual tree,
        // rather than guessing mirrored joint signs. This is not production IK.
        for(std::size_t leg=0;leg<6;++leg){
            const auto& body=world.GetBody(scene.legs[leg].tibia);Vec3 point{};
            unsigned spheres=0;
            for(const auto& child:body.compoundChildren)if(child.shape==ShapeType::Sphere){
                point=body.position+Rotate(body.orientation,child.localPosition)-Vec3{0,child.radius,0};++spheres;}
            need(spheres==1,"expected one contact sphere per leg");
            std::array<Vec3,3> columns{};
            for(std::size_t j=0;j<3;++j){auto unit=zero;unit[6+3*leg+j]=1;Vec3 linear,angular;
                need(model.computeLinkWorldTwist(q,unit,scene.legs[leg].tibia,linear,angular),"tripod target Jacobian failed");
                columns[j]=linear+Cross(angular,point-body.position);}
            const bool lifted=leg==0||leg==3||leg==4;
            const Vec3 wanted=lifted?Vec3{0,.030,0}:Vec3{0,0,.012};
            const auto c12=Cross(columns[1],columns[2]);const double det=Dot(columns[0],c12);
            need(std::abs(det)>1e-8,"singular tripod target Jacobian");
            const std::array<double,3> delta{Dot(wanted,c12)/det,Dot(columns[0],Cross(wanted,columns[2]))/det,
                                           Dot(columns[0],Cross(columns[1],wanted))/det};
            for(std::size_t j=0;j<3;++j){need(std::abs(delta[j])<.7,"tripod target step outside test effort bound");
                (lifted?liftDelta:strokeDelta)[3*leg+j]=delta[j];}
        }
    }
    std::cout<<std::setprecision(17)
       <<"{\"schema_version\":"<<(journal?3:2)<<",\"kind\":\""
       <<(journal?"W2_simulated_articulated_substep_window_header":"W2_simulated_articulated_window_header")
       <<"\",\"scenario\":\""<<scenario
       <<"\",\"frame\":\"sim_world_Y_up\",\"tangent\":\"Pinocchio_LOCAL_linear_then_angular_then_wire_joints\","
         "\"model_source_sha256\":\""<<NATIVE_WINDOW_MODEL_SHA256<<"\",\"steps\":"<<steps<<",\"dt_us\":"<<dtUs
       <<",\"initial_q\":";array(q);std::cout<<",\"initial_v\":";array(v);
    std::cout<<",\"wire_zero_angles_rad\":";array(zeroAngles);
    std::cout<<",\"stall_torque_nm\":";array(stall);std::cout<<",\"no_load_speed_radps\":";array(speed);
    std::cout<<",\"initial_state_contract\":{\"simulation_truth\":true,\"physical_encoder_measurement\":false,"
       "\"physical_joint_bounds_known\":false,\"physical_model_discrepancy_bounded\":false},"
       "\"sensor_equations_joined\":false,\"nominal_actuator_voltage_v\":6,\"rail_observed\":false,"
       "\"max_linear_speed_mps\":2,\"max_angular_speed_radps\":10,\"solver_mode\":1,\"solver_iterations\":24,"
       "\"control_admission\":false,\"physical_operations\":false}\n";
    unsigned healthy=0,recovered=0,rejected=0;
    for(int index=0;index<steps;++index){
        need(model.readState(world,q,v),"pre-state read failed");
        auto targets=initialTargets;
        if(scenario=="joint-motion")targets[5]+=.02*std::sin(6.283185307179586*index*dt/.25);
        if(scenario=="tripod-stroke"){
            const auto smooth=[](double x){x=std::clamp(x,0.,1.);return x*x*(3-2*x);};
            const double t=index*dt,lift=smooth((t-.10)/.15)-smooth((t-.80)/.15);
            const double stroke=smooth((t-.35)/.20)-smooth((t-.65)/.15);
            for(std::size_t j=0;j<18;++j)targets[j]+=lift*liftDelta[j]+stroke*strokeDelta[j];
        }
        need(model.applyServoTargets(world,targets),"target application failed");
        PinocchioHexapodModel::MechanicalEnergyBreakdown energyBefore,energyAfter;
        need(model.computeMechanicalEnergyBreakdown(world,q,v,energyBefore),"pre-step energy failed");
        std::vector<Vec3> oldPositions;
        for(auto id:scene.body_ids)oldPositions.push_back(world.GetBody(id).position);
        ProximalStepDiagnostics diagnostics;
        const bool accepted=model.stepProximal(world,dt,settings,diagnostics);
        std::vector<PinocchioHexapodModel::AcceptedSubstep> journalSamples;
        const bool journalComplete=journal&&model.debugLastAcceptedSubsteps(journalSamples);
        if(journal)need(journalComplete==accepted,"accepted chain journal incomplete or falsely present");
        if(diagnostics.status==ProximalStepStatus::Healthy&&accepted)++healthy;
        else if(diagnostics.status==ProximalStepStatus::RecoveredRetry&&accepted)++recovered;
        else ++rejected;
        std::vector<double> nextQ,nextV;
        need(model.readState(world,nextQ,nextV),"post-state read failed");
        need(model.computeMechanicalEnergyBreakdown(world,nextQ,nextV,energyAfter),"post-step energy failed");
        std::vector<double> postLinear,postAngular;
        for(auto id:scene.body_ids){if(id==scene.plane)continue;Vec3 linear,angular;
            need(model.computeLinkWorldTwist(nextQ,nextV,id,linear,angular),"post-step link twist failed");
            postLinear.push_back(std::sqrt(Dot(linear,linear)));postAngular.push_back(std::sqrt(Dot(angular,angular)));}
        PinocchioHexapodModel::ServoBalanceSample balance;
        const bool haveBalance=accepted&&model.debugLastServoBalance(balance);
        std::vector<double> tau=zero,free,applied;
        for(std::size_t i=0;i<18;++i)tau[6+i]=haveBalance?balance.appliedTorques[i]:0;
        need(model.computeFreeAcceleration(q,v,zero,free)&&model.computeFreeAcceleration(q,v,tau,applied),"ABA capture failed");
        std::vector<std::vector<double>> inverse(24,std::vector<double>(24));
        double oracleError=0;
        for(std::size_t col=0;col<24;++col){auto unit=zero;unit[col]=1;std::vector<double> a,dense;
            need(model.computeFreeAcceleration(q,v,unit,a)&&model.computeDenseAcceleration(q,v,unit,dense),"dense capture oracle failed");
            for(std::size_t row=0;row<24;++row){inverse[row][col]=a[row]-free[row];
                oracleError=std::max(oracleError,std::abs(a[row]-dense[row])/std::max(1.,std::abs(dense[row])));}}
        std::cout<<"{\"kind\":\"transition\",\"index\":"<<index<<",\"time_us\":"<<index*dtUs<<",\"q\":";array(q);
        std::cout<<",\"v\":";array(v);std::cout<<",\"q_next\":";array(nextQ);std::cout<<",\"v_next\":";array(nextV);
        std::cout<<",\"targets_rad\":";array(targets);std::cout<<",\"torques_nm\":";array(tau);
        std::cout<<",\"free_acceleration\":";array(free);std::cout<<",\"applied_acceleration\":";array(applied);
        std::cout<<",\"inverse_mass\":";matrix(inverse);
        std::cout<<",\"leg_contact_count\":";array(diagnostics.legContactCount);
        std::cout<<",\"leg_normal_impulse_ns\":";array(diagnostics.legNormalImpulse);
        std::size_t unsupportedManifolds=0;
        for(const auto& manifold:world.DebugManifolds()){
            if(manifold.a==scene.plane||manifold.b==scene.plane)continue;
            bool adjacent=false;
            for(auto id:joints){const auto& j=world.GetServoJoint(id);
                if((j.a==manifold.a&&j.b==manifold.b)||(j.a==manifold.b&&j.b==manifold.a))adjacent=true;}
            if(!adjacent)++unsupportedManifolds;
        }
        std::cout<<",\"unrepresented_nonadjacent_manifolds\":"<<unsupportedManifolds;
        std::cout<<",\"post_link_linear_speed_mps\":";array(postLinear);
        std::cout<<",\"post_link_angular_speed_radps\":";array(postAngular);
        std::cout<<",\"energy_before_j\":"<<energyBefore.generalizedKinetic+energyBefore.potential
            <<",\"energy_after_j\":"<<energyAfter.generalizedKinetic+energyAfter.potential
            <<",\"kinetic_oracle_residual_j\":"<<std::abs(energyAfter.generalizedKinetic-energyAfter.bodyKinetic-energyAfter.armatureKinetic);
        std::cout<<",\"dense_ABA_relative_error\":"<<oracleError<<",\"accepted\":"<<(accepted?"true":"false")
            <<",\"status\":"<<unsigned(diagnostics.status)<<",\"failure_reason\":"<<unsigned(diagnostics.failureReason)
            <<",\"retries\":"<<diagnostics.retries<<",\"last_balance_present\":"<<(haveBalance?"true":"false")
            <<",\"last_balance_dt_s\":"<<(haveBalance?balance.subDt:0)<<",\"detected_contacts\":[";
        bool first=true;
        for(const auto& manifold:world.DebugManifolds()){
            const bool aPlane=manifold.a==scene.plane,bPlane=manifold.b==scene.plane;
            if(!aPlane&&!bPlane)continue;
            const auto body=aPlane?manifold.b:manifold.a;
            const auto positionIt=std::find(scene.body_ids.begin(),scene.body_ids.end(),body);
            need(positionIt!=scene.body_ids.end(),"unexpected independently dynamic contact");
            const Vec3 normal=aPlane?manifold.normal:-1.*manifold.normal;
            const auto oldPosition=oldPositions[std::size_t(positionIt-scene.body_ids.begin())];
            int legIndex=-1;
            for(std::size_t leg=0;leg<6;++leg)if(scene.legs[leg].tibia==body)legIndex=int(leg);
            for(const auto& contact:manifold.contacts){
                if(!first)std::cout<<',';
                first=false;
                std::vector<std::vector<double>> jacobian(3,std::vector<double>(24));
                for(std::size_t col=0;col<24;++col){auto unit=zero;unit[col]=1;Vec3 linear,angular;
                    need(model.computeLinkWorldTwist(q,unit,body,linear,angular),"contact Jacobian unavailable");
                    const auto pointV=linear+Cross(angular,contact.point-oldPosition);
                    for(int axis=0;axis<3;++axis)jacobian[axis][col]=component(pointV,axis);}
                std::cout<<"{\"body_id\":"<<body<<",\"leg_index\":"<<legIndex
                    <<",\"manifold_pair_key\":"<<manifold.pairKey()<<",\"manifold_type\":"<<unsigned(manifold.manifoldType)
                    <<",\"contact_key\":"<<contact.key<<",\"feature_key\":"<<contact.featureKey
                    <<",\"persistence_age\":"<<contact.persistenceAge<<",\"point_sim_m\":";vec(contact.point);
                std::cout<<",\"normal_sim\":";vec(normal);std::cout<<",\"penetration_m\":"<<contact.penetration
                    <<",\"friction\":"<<.5*(world.GetBody(body).dynamicFriction+world.GetBody(scene.plane).dynamicFriction)
                    <<",\"jacobian_sim_world\":";matrix(jacobian);std::cout<<'}';
            }
        }
        std::cout<<"],\"reported_contact_constraints\":"<<diagnostics.contactConstraintCount
            <<",\"reported_energy_delta_j\":"<<diagnostics.mechanicalEnergyDelta
            <<",\"reported_actuator_work_j\":"<<diagnostics.actuatorWork
            <<",\"preintegration_linear_speed_mps\":"<<diagnostics.preIntegrationLinearSpeed
            <<",\"preintegration_angular_speed_radps\":"<<diagnostics.preIntegrationAngularSpeed;
        need(plainModel.applyServoTargets(plainWorld,targets),"twin target failed");
        ProximalStepDiagnostics plainDiagnostics;
        const bool plainAccepted=plainModel.stepProximal(plainWorld,dt,settings,plainDiagnostics);
        std::vector<double> plainQ,plainV;need(plainModel.readState(plainWorld,plainQ,plainV),"twin read failed");
        double twinError=0;
        for(std::size_t k=0;k<q.size();++k)twinError=std::max(twinError,std::abs(plainQ[k]-nextQ[k]));
        for(std::size_t k=0;k<v.size();++k)twinError=std::max(twinError,std::abs(plainV[k]-nextV[k]));
        if(!(twinError<1e-12&&plainAccepted==accepted&&plainDiagnostics.status==diagnostics.status)){
            std::cerr<<"twin disagreement scenario="<<scenario<<" step="<<index<<" error="<<twinError<<'\n';
            throw std::runtime_error("matrix/energy capture changed the uninstrumented trajectory");
        }
        if(journal){
            std::cout<<",\"accepted_substeps_complete\":"<<(journalComplete?"true":"false")
                <<",\"accepted_substeps\":";substeps(journalSamples);
        }
        std::cout<<",\"uninstrumented_twin_state_error\":"<<twinError
            <<",\"control_admission\":false,\"physical_operations\":false}\n";
    }
    std::cout<<"{\"kind\":\"complete\",\"steps\":"<<steps<<",\"healthy\":"<<healthy<<",\"recovered\":"<<recovered
        <<",\"rejected\":"<<rejected<<",\"control_admission\":false,\"physical_operations\":false}\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

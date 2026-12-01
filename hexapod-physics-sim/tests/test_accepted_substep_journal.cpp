#include "minphys3d/demo/pinocchio_hexapod.hpp"
#include "demo/accepted_substep_trace.hpp"
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <sstream>
using namespace minphys3d;
using namespace minphys3d::demo;
namespace {
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
}
int main(){try{
    World world({0,-9.80665,0});const auto scene=BuildHexapodScene(world);
    std::array<std::uint32_t,18> ids{};
    for(std::size_t k=0;k<6;++k){ids[3*k]=scene.legs[k].bodyToCoxaJoint;
        ids[3*k+1]=scene.legs[k].coxaToFemurJoint;ids[3*k+2]=scene.legs[k].femurToTibiaJoint;}
    PinocchioHexapodModel model(world,scene,ids);
    std::vector<PinocchioHexapodModel::AcceptedSubstep> log(1);
    need(!model.debugLastAcceptedSubsteps(log)&&log.empty(),"journal not default-off");
    model.enableAcceptedSubstepJournal(true);
    std::vector<double> q,v;need(model.readState(world,q,v),"initial read");
    ProximalSolverSettings settings;settings.maxIterations=24;
    ProximalStepDiagnostics diagnostics;
    need(model.stepProximal(world,.001,settings,diagnostics),"positive-control step");
    need(model.debugLastAcceptedSubsteps(log)&&log.size()==1,"healthy chain unavailable");
    need(log[0].qBefore==q&&log[0].vBefore==v&&log[0].dt==.001,"pre-state/duration changed");
    need(log[0].qAfter.size()==25&&log[0].vAfter.size()==24&&log[0].torques.size()==24
         &&log[0].freeVelocity.size()==24,"journal dimensions");
    for(std::size_t k=0;k<6;++k)need(log[0].torques[k]==0,"base torque is not actuator torque");
    need(std::isfinite(log[0].energyBefore)&&std::isfinite(log[0].energyAfter),"energy journal");
    std::ostringstream trace;
    WriteAcceptedSubstepTrace(trace,17,2,true,true,log);
    need(trace.str().find("\"sequence_id\":17,\"outer_substep\":2")!=std::string::npos
         &&trace.str().find("\"complete\":true,\"samples\":[{")!=std::string::npos
         &&trace.str().find("\"free_velocity\":[")!=std::string::npos,"committed trace lost provenance/state");
    for(int kind=0;kind<2;++kind){
        std::ostringstream denied;
        WriteAcceptedSubstepTrace(denied,18,0,kind==0,kind==1,log);
        need(denied.str().find("\"complete\":false,\"samples\":[]")!=std::string::npos,
             "trace serialized an unavailable or held chain");
    }
    need(!model.stepProximal(world,std::numeric_limits<double>::quiet_NaN(),settings,diagnostics),"invalid dt accepted");
    need(!model.debugLastAcceptedSubsteps(log)&&log.empty(),"invalid step reused old journal");
    need(model.stepProximal(world,.001,settings,diagnostics)&&model.debugLastAcceptedSubsteps(log),"second healthy chain");
    need(model.synchronizeAfterExternalCorrection(world),"external sync failed");
    need(!model.debugLastAcceptedSubsteps(log)&&log.empty(),"external correction reused old journal");
    model.enableAcceptedSubstepJournal(false);
    need(model.stepProximal(world,.001,settings,diagnostics),"disabled journal changed plant");
    need(!model.debugLastAcceptedSubsteps(log)&&log.empty(),"disabled journal available");
    model.enableAcceptedSubstepJournal(true);
    need(model.readState(world,q,v),"read before fault");v[0]=100.;
    need(model.writeState(world,q,v),"raw speed injection");
    need(!model.stepProximal(world,.001,settings,diagnostics)
         &&diagnostics.status==ProximalStepStatus::HeldLastGood,"speed injection did not hold");
    need(!model.debugLastAcceptedSubsteps(log)&&log.empty(),"held step published attempted chain");
    std::cout<<"accepted-substep journal controls passed\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

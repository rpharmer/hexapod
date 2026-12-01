#include "observation/probabilistic_replay_source.hpp"
#include "probabilistic_control_settings.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>

namespace p=probabilistic_observer;
static unsigned checks{};
static void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
int main(int argc,char** argv){try{
    const bool interval=argc==3&&std::string(argv[2])=="--interval";
    if(argc!=2&&!interval)throw std::invalid_argument("public inputs.json [--interval] required");
    const auto profile=interval?p::Profile::DeclaredSyntheticCompletedInterval:p::Profile::DeclaredSyntheticPointImuFlowRange;
    p::ReplayInputSource source(argv[1],profile);
    check(!source.supportsSimulationControl(),"uncoupled file replay grants simulation control");
    auto observation=source.settings();observation.tilt99_observation=true;
    probabilistic_control::Settings control;control.enabled=control.height=control.velocity=control.tilt=true;
    control.velocity_frame=probabilistic_control::VelocityFrame::Body;control.world_from_local_yaw_rad=control.ground_world_z_m=0;
    control.expected_model=probabilistic_control::qualifiedSyntheticModel();
    check(control.valid(observation)==!interval,"point admission changed or interval inherited it");
    if(source.settings().profile!=profile)throw std::runtime_error("unsupported settings");
    std::ifstream in(argv[1]);const auto j=nlohmann::json::parse(in);
    constexpr uint64_t host=100000000;const auto original=source.originalStartUs();
    const auto reset=source.tryTake(host);check(reset&&reset->type==p::Message::Type::Reset&&reset->start_us==host,"explicit same-clock reset");
    for(const auto& packet:j.at("events")){
        const auto due=host+(packet.at("delivered_us").get<uint64_t>()-original);
        const auto got=source.tryTake(due);check(got&&got->type==p::Message::Type::Event,"lost/reordered replay packet");
        const auto& e=got->event;
        if(interval)check(got->clock_domain==1&&got->imu_source==ImuSourceKind::PhysicsSimulation&&
            got->acceleration_operator==ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom,"lost interval operator/domain");
        check(e.sequence==packet.at("sequence").get<uint64_t>(),"sequence changed");
        check(e.start_us-host==packet.at("acquired_start_us").get<uint64_t>()-original&&
              e.end_us-host==packet.at("acquired_end_us").get<uint64_t>()-original&&e.delivered_us==due,"timestamp/exposure changed");
        for(size_t i=0;i<packet.at("values").size();++i)check(e.values[i]==packet.at("values")[i].get<double>(),"packet value changed");
    }
    const auto duration=interval?j.at("queries_us").back().get<uint64_t>()-original:12000000;
    auto end=source.tryTake(host+duration+200001);check(end&&end->type==p::Message::Type::End&&!source.tryTake(host+duration+300000),"replay silently looped or stayed live");
    p::ReplayInputSource pressure(argv[1],profile);pressure.tryTake(host);
    const auto loss=pressure.tryTake(host+2000000);check(loss&&loss->type==p::Message::Type::SourceLost&&!pressure.tryTake(host+2000001),"backlog silently dropped");
    p::ReplayInputSource reversed(argv[1],profile);reversed.tryTake(host);
    check(reversed.tryTake(host-1)->type==p::Message::Type::SourceLost,"clock rollback accepted");
    std::cout<<"replay source checks="<<checks<<" control_authority=false\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}

#pragma once
#include "observation/probabilistic_observer.hpp"
#include <nlohmann/json.hpp>
#include <filesystem>
#include <fstream>
#include <stdexcept>

// Test harness only. Owns a copy of actual delivered sensor messages, never
// scoring truth. The replay's strict input schema has no truth fields.
class NativeAcquisitionRecording final:public probabilistic_observer::IInputSource {
public:
    explicit NativeAcquisitionRecording(std::shared_ptr<probabilistic_observer::IInputSource> input):input_(std::move(input)){}
    std::optional<probabilistic_observer::Message> tryTake(uint64_t now)noexcept override{
        auto m=input_->tryTake(now);if(!m)return {};
        try{if(messages.size()>=4096)throw std::runtime_error("capture capacity");messages.push_back(*m);}
        catch(...){failed=true;return probabilistic_observer::Message{probabilistic_observer::Message::Type::SourceLost};}
        return m;
    }
    nlohmann::json inputs(const probabilistic_observer::Model& model,const std::string& trial)const{
        namespace o=probabilistic_observer;using J=nlohmann::json;
        if(failed||messages.empty()||messages.front().type!=o::Message::Type::Reset)throw std::runtime_error("incomplete native recording");
        J events=J::array(),queries=J::array();
        for(const auto& m:messages){
            if(m.type==o::Message::Type::Reset){if(&m!=&messages.front())throw std::runtime_error("capture crossed epoch");continue;}
            if(m.type!=o::Message::Type::Event||m.epoch!=1||m.clock_domain!=7||
               m.imu_source!=ImuSourceKind::PhysicsSimulation||m.acceleration_operator!=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom)
                throw std::runtime_error("capture source integrity");
            const auto& e=m.event;const auto kind=e.kind==o::Kind::Imu?"imu":e.kind==o::Kind::Range?"range":"flow";
            J values=J::array();for(size_t k=0;k<(e.kind==o::Kind::Imu?9:e.kind==o::Kind::Range?1:2);++k)values.push_back(e.values[k]);
            events.push_back({{"kind",kind},{"sequence",e.sequence},{"epoch",m.epoch},{"acquired_start_us",e.start_us},
                {"acquired_end_us",e.end_us},{"delivered_us",e.delivered_us},{"values",values}});
            if(e.kind==o::Kind::Imu)queries.push_back(e.end_us);
        }
        return {{"schema","practical-interval-development-v1"},{"profile_id","world_mean_imu_endpoint_body_reconstruction_v1"},
            {"frame","local_gravity_aligned_initial_heading"},{"epoch",1},{"trial",trial},{"start_us",messages.front().start_us},
            {"gravity_mps2",model.gravity},{"camera_m",model.camera},{"sonar_m",model.sonar},
            {"model",{{"range_sd",model.range_sd},{"range_bias_sd",model.range_bias_sd},{"flow_sd",model.flow_sd},
                {"accel_process_density",model.accel_process_density},{"persistent_sd",model.persistent_sd},{"white",model.white}}},
            {"events",events},{"queries_us",queries}};
    }
    static void save(const std::filesystem::path& path,const nlohmann::json& value){
        if(std::filesystem::exists(path))throw std::runtime_error("capture file already exists");
        std::ofstream out(path);out<<value.dump()<<'\n';if(!out)throw std::runtime_error("capture write failed");
    }
    std::vector<probabilistic_observer::Message> messages;bool failed{};
private:std::shared_ptr<probabilistic_observer::IInputSource> input_;
};

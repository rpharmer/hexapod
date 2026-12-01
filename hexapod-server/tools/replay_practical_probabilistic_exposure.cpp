// Frozen exposure projector on the SAME public causal stream as the current
// filter. No reference, candidate state, zero-velocity pseudo-observation or
// future packet is available here. This is a diagnostic reference, not fusion.
#include "observation/practical_v1/practical_joint_geometry.hpp"
#include "support/practical_probabilistic_json.hpp"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <deque>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using Json=nlohmann::json;
namespace g=practical_observation_v1::joint;
struct Packet {std::string kind;uint64_t sequence{},start{},end{},delivered{};std::array<double,9> values{};};
static uint64_t integer(const Json& x){if(!x.is_number_unsigned())throw std::runtime_error("unsigned integer required");return x.get<uint64_t>();}
int main(){
    Json profile;std::deque<Packet> packets;uint64_t query=0,delivery=0;std::array<char,65536> line{};
    try{
        while(std::cin.getline(line.data(),line.size())){
            const auto message=practical_probabilistic::parse_message(line.data());const std::string type=message.at("type");
            if(type=="stop")return 0;
            if(type=="configure"){
                if(!profile.is_null())throw std::runtime_error("duplicate configuration");
                profile=message.at("profile");
                if(profile.at("schema")!="practical-probabilistic-development-trial-v1"||profile.at("profile_id")!="declared_point_imu_integrated_flow_range_v1"||profile.at("frame")!="local_gravity_aligned_initial_heading"||integer(profile.at("epoch"))!=1)
                    throw std::runtime_error("unsupported profile");
                continue;
            }
            if(profile.is_null())throw std::runtime_error("configure first");
            if(type=="event"){
                const auto& e=message.at("event");Packet p;p.kind=e.at("kind");p.sequence=integer(e.at("sequence"));p.start=integer(e.at("acquired_start_us"));p.end=integer(e.at("acquired_end_us"));p.delivered=integer(e.at("delivered_us"));
                if(integer(e.at("epoch"))!=1||p.delivered<delivery||p.delivered<p.end||p.end<p.start)throw std::runtime_error("invalid event chronology");
                const size_t count=p.kind=="imu"?9:p.kind=="range"?1:p.kind=="flow"?2:0;
                if(!count||e.at("values").size()!=count)throw std::runtime_error("invalid event kind/shape");
                for(size_t i=0;i<count;++i){p.values[i]=e.at("values").at(i).get<double>();if(!std::isfinite(p.values[i]))throw std::runtime_error("nonfinite packet");}
                delivery=p.delivered;packets.push_back(p);if(packets.size()>256)throw std::runtime_error("reference history capacity");continue;
            }
            if(type!="query")throw std::runtime_error("unsupported message");
            const auto now=integer(message.at("query_us"));if((query&&now<=query)||delivery>now)throw std::runtime_error("noncausal query");query=now;
            std::erase_if(packets,[&](const Packet& p){return now>p.end&&now-p.end>200000;});
            const auto latest=[&](const std::string& kind,uint64_t at)->const Packet*{
                const Packet* best=nullptr;
                for(const auto& p:packets)if(p.kind==kind&&p.end<=at&&(!best||p.end>best->end))best=&p;
                return best;
            };
            Json observation=nullptr;
            // Delay a projection, rather than borrow not-yet-delivered context.
            // Select the most recent constructible full exposure, not a future
            // IMU interpolant. All segment contexts use acquisition-time hold.
            std::vector<const Packet*> flows;
            for(const auto& p:packets)if(p.kind=="flow"&&p.end<=now)flows.push_back(&p);
            std::sort(flows.begin(),flows.end(),[](auto a,auto b){return a->end>b->end;});
            for(const auto* f:flows){
                if(f->end-f->start!=20000||now-f->end>50000)continue;
                const auto* range=latest("range",f->start);if(!range||now-range->end>150000)continue;
                g::Bundle b;b.sequence=f->sequence;b.epoch=1;b.exposure_end_us=f->end;b.segment_count=4;
                b.mean[g::Range]=range->values[0];b.mean[g::ScaleX]=b.mean[g::ScaleY]=1;
                const auto& mounts=profile.at("mounts");
                for(size_t i=0;i<3;++i){b.mean[g::SonarX+i]=mounts.at("sonar_origin_m").at(i);b.mean[g::CameraX+i]=mounts.at("camera_origin_m").at(i);}
                b.sonar_axis=mounts.at("beam_body").get<g::Vector>();b.camera_x=mounts.at("camera_x_body").get<g::Vector>();b.camera_y=mounts.at("camera_y_body").get<g::Vector>();
                const auto& noise=profile.at("context_noise_model");
                // Same prospectively declared support envelope, not a regime
                // label or estimated current state. One held range is common.
                b.covariance[g::Range][g::Range]=.007071067811865476*.007071067811865476+.0017*.0017;
                for(size_t i=0;i<6;++i){const double sd=1.7*noise.at("persistent_sd").at(i).get<double>();b.covariance[g::Roll+i][g::Roll+i]=sd*sd;}
                // An independent diagnostic assumption, NOT observed rest.
                b.covariance[g::VerticalVelocity][g::VerticalVelocity]=.05*.05;
                for(size_t i=0;i<2;++i){b.mean[g::FlowX+i]=f->values[i]/.02;b.covariance[g::FlowX+i][g::FlowX+i]=std::pow(noise.at("flow_integral_white_sd_rad").get<double>()/.02,2);}
                bool complete=true;uint64_t oldest=now;
                for(size_t k=0;k<4;++k){
                    const uint64_t midpoint=f->start+k*5000+2500;const auto* imu=latest("imu",midpoint);
                    if(!imu||midpoint-imu->end>5000){complete=false;break;}
                    oldest=std::min(oldest,imu->end);auto& s=b.segments[k];s.duration_us=5000;
                    for(size_t i=0;i<6;++i)s.offset[1+i]=imu->values[i];
                    for(size_t i=0;i<6;++i)for(size_t j=0;j<=i;++j){
                        const double value=noise.at("white_covariance").at(i).at(j).get<double>()+(1.7*1.7-1)*noise.at("white_loading").at(i).at(0).get<double>()*noise.at("white_loading").at(j).at(0).get<double>();
                        s.covariance[1+i][1+j]=s.covariance[1+j][1+i]=value;
                    }
                }
                if(!complete)continue;
                const auto result=g::project(b);
                observation={{"kind","constant_world_velocity_exposure_fit"},{"sequence",f->sequence},{"start_us",f->start},{"end_us",f->end},{"time_us",result.time_us},{"last_range_us",range->end},{"oldest_context_us",oldest},
                             {"valid",result.valid},{"reason",result.reason},{"mean_h_vx_vy",result.valid?Json(result.mean):Json(nullptr)},{"covariance_h_vx_vy",result.valid?Json(result.covariance):Json(nullptr)}};
                break;
            }
            std::cout<<Json{{"trial",profile.at("trial")},{"epoch",1},{"query_us",now},{"observation",observation},{"diagnostics",{{"retained",packets.size()},{"control_authority",false},{"software_qualified",false}}}}.dump()<<'\n';
        }
        throw std::runtime_error("missing stop/overlong input");
    }catch(const std::exception& e){std::cerr<<"frozen exposure reference rejected: "<<e.what()<<'\n';return 2;}
}

#include "support/practical_interval_imu.hpp"
#include "support/practical_interval_session.hpp"
#include "support/practical_probabilistic_publication.hpp"
#include "support/practical_probabilistic_json.hpp"
#include "support/practical_probabilistic_tilt.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>

namespace p=practical_probabilistic;namespace i=practical_interval;using Json=nlohmann::json;
void keys(const Json& j,std::initializer_list<const char*> expected){
    if(!j.is_object()||j.size()!=expected.size())throw std::runtime_error("unknown/missing interval fields");
    for(auto k:expected)if(!j.contains(k))throw std::runtime_error("missing interval field");
}
uint64_t number(const Json& j){
    if(!j.is_number_unsigned()||j.get<uint64_t>()>uint64_t(INT64_MAX)-1000000)
        throw std::runtime_error("unsigned bounded interval time required");
    return j.get<uint64_t>();
}
int main(int argc,char** argv){try{
    const bool forward=argc==3&&std::string(argv[2])=="--forward-mean-diagnostic";
    const bool completed=argc==3&&std::string(argv[2])=="--completed-endpoint-qualification";
    if(argc!=2&&!forward&&!completed)throw std::runtime_error("usage: replay_practical_interval_imu INPUTS.json [--forward-mean-diagnostic|--completed-endpoint-qualification]");
    std::ifstream input(argv[1],std::ios::binary|std::ios::ate);
    if(!input||input.tellg()<0||input.tellg()>32*1024*1024)throw std::runtime_error("interval input size/path");
    input.seekg(0);const std::string bytes((std::istreambuf_iterator<char>(input)),{});const auto j=p::parse_message(bytes.c_str());
    keys(j,{"schema","profile_id","frame","epoch","trial","start_us","gravity_mps2","camera_m","sonar_m","model","events","queries_us"});
    if(j.at("schema")!="practical-interval-development-v1"||j.at("profile_id")!=i::kProfile||
       j.at("frame")!="local_gravity_aligned_initial_heading"||number(j.at("epoch"))!=1||
       !j.at("trial").is_string()||j.at("trial").get<std::string>().empty())throw std::runtime_error("unsupported interval profile");
    const auto start=number(j.at("start_us"));p::Model model;
    model.gravity=j.at("gravity_mps2").get<double>();model.camera=j.at("camera_m").get<p::V3>();model.sonar=j.at("sonar_m").get<p::V3>();
    const auto& m=j.at("model");keys(m,{"range_sd","range_bias_sd","flow_sd","accel_process_density","persistent_sd","white"});
    model.range_sd=m.at("range_sd");model.range_bias_sd=m.at("range_bias_sd");model.flow_sd=m.at("flow_sd");
    model.accel_process_density=m.at("accel_process_density");model.persistent_sd=m.at("persistent_sd").get<decltype(model.persistent_sd)>();
    model.white=m.at("white").get<decltype(model.white)>();
    i::Filter interval(start,model);p::Filter point(start,model);
    i::Session collected(model);
    if(completed&&!collected.reset(1,start,1,ImuSourceKind::PhysicsSimulation,ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom))
        throw std::runtime_error("completed endpoint session reset");
    const auto& packets=j.at("events");const auto& queries=j.at("queries_us");
    if(!packets.is_array()||packets.empty()||packets.size()>10000||!queries.is_array()||queries.empty()||queries.size()>4000)
        throw std::runtime_error("interval replay capacity");
    std::vector<p::Event> events;uint64_t delivered=0;
    for(const auto& packet:packets){
        keys(packet,{"kind","sequence","epoch","acquired_start_us","acquired_end_us","delivered_us","values"});
        p::Event e;const auto kind=packet.at("kind").get<std::string>();
        if(kind=="imu")e.kind=p::Kind::Imu;else if(kind=="range")e.kind=p::Kind::Range;else if(kind=="flow")e.kind=p::Kind::Flow;
        else throw std::runtime_error("unsupported interval event");
        e.sequence=number(packet.at("sequence"));e.start=number(packet.at("acquired_start_us"));
        e.end=number(packet.at("acquired_end_us"));e.delivered=number(packet.at("delivered_us"));
        const size_t n=e.kind==p::Kind::Imu?9:e.kind==p::Kind::Range?1:2;
        if(number(packet.at("epoch"))!=1||e.delivered<delivered||!packet.at("values").is_array()||packet.at("values").size()!=n)
            throw std::runtime_error("interval epoch/order/dimensions");
        for(size_t a=0;a<n;++a){e.values[a]=packet.at("values").at(a).get<double>();
            if(!std::isfinite(e.values[a]))throw std::runtime_error("nonfinite interval input");}
        delivered=e.delivered;events.push_back(e);
    }
    size_t at=0;uint64_t previous=0,max_assimilated=0;std::vector<p::Event> pending;
    for(const auto& query:queries){const uint64_t q=number(query);
        if(q<start||q-start>20000000||(q-start)%5000||q<=previous)throw std::runtime_error("interval query schedule");
        previous=q;const auto begin=std::chrono::steady_clock::now();
        const uint64_t ready=q+(completed?20000:0);
        while(at<events.size()&&events[at].delivered<=ready){auto e=events[at++];
            if(completed){pending.push_back(e);if(pending.size()>64)throw std::runtime_error("completed endpoint holdback capacity");continue;}
            if(forward&&e.kind==p::Kind::Imu)e.start=e.end;
            const bool ok=forward?point.submit(e):interval.submit(e);
            if(!ok)throw std::runtime_error(forward?point.lastError():interval.lastError());
        }
        if(completed){
            for(auto it=pending.begin();it!=pending.end();){
                if(it->end>q){++it;continue;}
                auto e=*it;it=pending.erase(it);
                // Original arrival remains in inputs.json. Processing may be
                // later, never earlier; neither acquisition endpoint is changed.
                if(e.delivered>ready)throw std::runtime_error("measurement released before arrival");
                e.delivered=ready;max_assimilated=std::max(max_assimilated,e.end);
                if(!collected.submit(1,1,e))throw std::runtime_error("completed endpoint input rejected");
            }
        }
        Json out{{"trial",j.at("trial")},{"epoch",1},{"query_us",q},{"profile_id",i::kProfile},
            {"candidate_operator",forward?"interval_mean_misfed_to_point_diagnostic":"completed_interval_reconstruction"},
            {"tilt_region_probability",.99},
            {"control_authority",false},{"uncertainty_qualified",false},{"software_qualified",false},
            {"physical_qualified",false},{"joint_package_admission",false},{"available",false}};
        if(completed)out["hardware_qualified"]=false;
        try{
            const auto observation=completed?collected.snapshot(q):std::optional<i::Observation>{};
            if(completed&&(!observation||!observation->current_complete))throw std::runtime_error("completed endpoint unavailable");
            const auto s=completed?observation->state:forward?point.snapshot(q):interval.snapshot(q);
            const bool fast=s.imu&&s.imu<=s.time&&q-s.imu<=50000;
            const bool range=s.range&&s.range<=s.time&&q-s.range<=150000,flow=s.flow&&s.flow<=s.time&&q-s.flow<=50000;
            const double major=.5*(s.p[4][4]+s.p[5][5])+std::hypot(.5*(s.p[4][4]-s.p[5][5]),s.p[4][5]);
            out["estimate_us"]=s.time;out["mean_h_vx_vy"]={s.x[0],s.x[4],s.x[5]};
            if(completed)out["position_xy_m"]={s.x[2],s.x[3]};
            const std::array<size_t,3> index{0,4,5};Json covariance=Json::array();
            for(auto a:index){Json row=Json::array();for(auto b:index)row.push_back(s.p[a][b]);covariance.push_back(row);}
            out["covariance_h_vx_vy"]=covariance;const auto tilt=p::tiltRegion(s,.99);
            out["tilt_rp_rad"]=tilt.mean;out["tilt_covariance_rp"]=tilt.covariance;
            out["available"]=q-start>=250000&&fast&&range&&flow&&s.p[0][0]<=std::pow(.04/1.959963984540054,2)&&
                major<=.12*.12/5.99146454710798&&s.x[0]>=.05&&s.x[0]<=.35&&std::hypot(s.x[4],s.x[5])<=.25;
            out["last_fast_us"]=s.imu;out["last_range_us"]=s.range;out["last_flow_us"]=s.flow;
            if(completed){const auto fresh=p::publication(q,ready,s.imu,s.range,s.flow,
                    observation->height_observable,observation->velocity_observable,observation->tilt_observable);
                out["available"]=out["available"].get<bool>()&&fresh.height&&fresh.velocity&&fresh.tilt;}
        }catch(const std::exception& error){out["reason"]=error.what();}
        out["compute_us"]=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count();
        out["events_consumed"]=at;out["retained"]=completed?collected.retained():forward?point.retained():interval.retained();
        out["last_replay_applications"]=completed?collected.applications():forward?point.applications():interval.applications();
        if(completed){out["collection_allowance_us"]=20000;out["data_ready_us"]=ready;
            out["completed_us"]=ready+out["compute_us"].get<uint64_t>();out["pending_events"]=pending.size();
            out["max_assimilated_end_us"]=max_assimilated;
            if(out["completed_us"].get<uint64_t>()-q>50000)out["available"]=false;}
        std::cout<<out.dump()<<'\n';
    }
    if(at!=events.size()||!pending.empty())throw std::runtime_error("events remain after final query");
    return 0;
}catch(const std::exception& e){std::cerr<<"interval development rejected: "<<e.what()<<'\n';return 2;}}

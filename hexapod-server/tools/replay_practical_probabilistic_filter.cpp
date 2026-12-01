#include "support/practical_probabilistic_filter.hpp"
#include "support/practical_probabilistic_publication.hpp"
#include "support/practical_probabilistic_json.hpp"
#include "support/practical_probabilistic_tilt.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <iostream>
#include <memory>
#include <set>
#include <string>

using Json=nlohmann::json;
namespace p=practical_probabilistic;
static void keys(const Json& value,std::initializer_list<const char*> expected){
    if(!value.is_object()||value.size()!=expected.size())throw std::runtime_error("unknown/missing fields");
    for(auto key:expected)if(!value.contains(key))throw std::runtime_error("missing field");
}
static uint64_t number(const Json& value){if(!value.is_number_unsigned()||value.get<uint64_t>()>INT64_MAX)throw std::runtime_error("unsigned 63-bit integer required");return value.get<uint64_t>();}
static p::V3 v3(const Json& a){if(!a.is_array()||a.size()!=3)throw std::runtime_error("3-vector required");return a.get<p::V3>();}
int main(int argc,char** argv){
    std::unique_ptr<p::Filter> filter;Json profile;uint64_t last_query=0,events=0,rejected=0,pending_compute=0;std::array<char,65536> buffer{};
    try{
        const bool tilt99=argc==2&&std::string(argv[1])=="--tilt-region-99";
        if(argc!=1&&!tilt99)throw std::runtime_error("only explicit --tilt-region-99 is supported");
        while(std::cin.getline(buffer.data(),buffer.size())){
            const auto message=p::parse_message(buffer.data());const auto type=message.at("type").get<std::string>();
            if(type=="stop"){keys(message,{"type"});return 0;}
            if(type=="configure"){
                keys(message,{"type","profile"});if(filter)throw std::runtime_error("duplicate configuration");profile=message.at("profile");
                keys(profile,{"schema","trial","epoch","frame","profile_id","trial_start_us","duration_us","query_period_us","mounts","gravity_mps2","context_noise_model"});
                if(profile.at("schema")!="practical-probabilistic-development-trial-v1"||profile.at("profile_id")!="declared_point_imu_integrated_flow_range_v1"||profile.at("frame")!="local_gravity_aligned_initial_heading"||number(profile.at("epoch"))!=1)
                    throw std::runtime_error("unsupported profile/frame");
                if(number(profile.at("duration_us"))!=12000000||number(profile.at("query_period_us"))!=5000)throw std::runtime_error("unsupported schedule");
                if(number(profile.at("trial_start_us"))>uint64_t(INT64_MAX)-12050000||!profile.at("trial").is_string()||profile.at("trial").get<std::string>().empty())throw std::runtime_error("unsupported trial identity/start");
                const auto& mounts=profile.at("mounts");
                keys(mounts,{"imu_origin_m","camera_origin_m","sonar_origin_m","camera_x_body","camera_y_body","beam_body"});
                keys(profile.at("context_noise_model"),{"order","white_loading","white_covariance","persistent_sd","range_white_sd_m","range_persistent_sd_m","flow_integral_white_sd_rad"});
                if(v3(mounts.at("imu_origin_m"))!=p::V3{}||v3(mounts.at("camera_x_body"))!=p::V3{1,0,0}||v3(mounts.at("camera_y_body"))!=p::V3{0,-1,0}||v3(mounts.at("beam_body"))!=p::V3{0,0,-1})throw std::runtime_error("unsupported mount");
                p::Model model;model.camera=v3(mounts.at("camera_origin_m"));model.sonar=v3(mounts.at("sonar_origin_m"));model.gravity=profile.at("gravity_mps2").get<double>();
                model.white=profile.at("context_noise_model").at("white_covariance").get<decltype(model.white)>();
                model.persistent_sd=profile.at("context_noise_model").at("persistent_sd").get<decltype(model.persistent_sd)>();
                // Prospective v1 support envelope: generator's persistent-
                // error regime is 1.7x nominal, NOT inferred from its truth.
                // One common white latent also has 1.7x scale in that regime.
                for(auto& sd:model.persistent_sd)sd*=1.7;
                const auto& loading=profile.at("context_noise_model").at("white_loading");
                for(size_t i=0;i<9;++i)for(size_t j=0;j<=i;++j){
                    model.white[i][j]+=(1.7*1.7-1)*loading.at(i).at(0).get<double>()*loading.at(j).at(0).get<double>();
                    model.white[j][i]=model.white[i][j];
                }
                filter=std::make_unique<p::Filter>(number(profile.at("trial_start_us")),model);continue;
            }
            if(!filter)throw std::runtime_error("configure first");
            if(type=="event"){
                keys(message,{"type","event"});const auto& e=message.at("event");
                keys(e,{"kind","sequence","epoch","acquired_start_us","acquired_end_us","delivered_us","values"});
                const std::string kind=e.at("kind");p::Event event;
                if(kind=="imu")event.kind=p::Kind::Imu;else if(kind=="range")event.kind=p::Kind::Range;else if(kind=="flow")event.kind=p::Kind::Flow;else throw std::runtime_error("unsupported event");
                if(number(e.at("epoch"))!=1)throw std::runtime_error("wrong epoch");
                event.sequence=number(e.at("sequence"));event.start=number(e.at("acquired_start_us"));event.end=number(e.at("acquired_end_us"));event.delivered=number(e.at("delivered_us"));
                const size_t count=event.kind==p::Kind::Imu?9:event.kind==p::Kind::Range?1:2;
                if(!e.at("values").is_array()||e.at("values").size()!=count)throw std::runtime_error("event dimensions");
                for(size_t i=0;i<count;++i)event.values[i]=e.at("values").at(i).get<double>();
                const auto begin=std::chrono::steady_clock::now();
                ++events;if(!filter->submit(event))++rejected;
                pending_compute+=uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count());
                continue;
            }
            if(type!="query")throw std::runtime_error("unsupported message");
            keys(message,{"type","query_us"});const auto q=number(message.at("query_us"));
            const auto start=number(profile.at("trial_start_us"));
            if(q<start||q-start>12000000||(q-start)%5000)throw std::runtime_error("query outside schedule");
            if(q<=last_query)throw std::runtime_error("nonmonotonic query");
            last_query=q;
            const auto begin=std::chrono::steady_clock::now();
            Json out{{"trial",profile.at("trial")},{"epoch",1},{"query_us",q},{"estimate_us",q},
                     {"frame",profile.at("frame")},{"profile_id",profile.at("profile_id")},{"kind","current_prediction"}};
            Json aux{{"trial",profile.at("trial")},{"epoch",1},{"query_us",q}};
            uint64_t last_flow=0;
            try{
                const auto s=filter->snapshot(q);
                last_flow=s.flow;
                const auto fresh=[&](uint64_t t,uint64_t limit){return t&&t<=q&&q-t<=limit;};
                const bool base=fresh(s.imu,50000)&&fresh(s.range,150000)&&q-number(profile.at("trial_start_us"))>=250000;
                const bool h=base&&filter->heightHealthy(q)&&s.p[0][0]<=std::pow(.04/1.959963984540054,2);
                const double major=.5*s.p[4][4]+.5*s.p[5][5]+std::hypot(.5*(s.p[4][4]-s.p[5][5]),s.p[4][5]);
                const bool velocity=base&&filter->velocityHealthy(q)&&fresh(s.flow,50000)&&major<=.12*.12/5.99146454710798;
                const char* waiting=q-start<250000?"initializing":"unavailable";
                out["status"]={{"height",h?"valid":waiting},{"velocity",velocity?"valid":waiting}};
                out["last_fast_us"]=s.imu;out["last_range_us"]=s.range;
                out["mean_h_vx_vy"]={s.x[0],s.x[4],s.x[5]};
                const std::array<size_t,3> indices{0,4,5};Json cov=Json::array();
                for(auto i:indices){Json row=Json::array();for(auto j:indices)row.push_back(s.p[i][j]);cov.push_back(row);}out["covariance_h_vx_vy"]=cov;
                const auto angle=p::attitude(s);aux["tilt_rp_rad"]={angle[0],angle[1]};aux["position_xy_m"]={s.x[2],s.x[3]};
                std::array<p::Vector,2> j{};
                for(size_t k=0;k<p::N;++k){auto a=s,b=s;a.x[k]+=1e-6;b.x[k]-=1e-6;const auto ar=p::attitude(a),br=p::attitude(b);for(size_t i=0;i<2;++i)j[i][k]=(ar[i]-br[i])/2e-6;}
                std::array<std::array<double,2>,2> tilt_cov{};
                for(size_t i=0;i<2;++i)for(size_t k=0;k<=i;++k){for(size_t a=0;a<p::N;++a)for(size_t b=0;b<p::N;++b)tilt_cov[i][k]+=j[i][a]*s.p[a][b]*j[k][b];tilt_cov[k][i]=tilt_cov[i][k];}
                const double tilt_major=.5*tilt_cov[0][0]+.5*tilt_cov[1][1]+std::hypot(.5*(tilt_cov[0][0]-tilt_cov[1][1]),tilt_cov[0][1]);
                const double tilt_limit=5*std::acos(-1.)/180;
                aux["tilt_covariance_rp"]=tilt_cov;aux["tilt_status"]=filter->tiltHealthy(q)&&fresh(s.imu,50000)&&std::isfinite(tilt_major)&&tilt_major>=0&&tilt_major<=tilt_limit*tilt_limit/5.99146454710798?"valid":"unavailable";
                if(tilt99){
                    // Separate explicit test profile. No mean/state/noise change;
                    // this contour must never be interpreted as the old 95% one.
                    try{
                        const auto region=p::tiltRegion(s,.99);
                        aux["tilt_rp_rad"]=region.mean;aux["tilt_covariance_rp"]=region.covariance;
                        aux["tilt_status"]=filter->tiltHealthy(q)?"valid":"unavailable";
                    }catch(const std::exception&){aux["tilt_rp_rad"]=nullptr;aux["tilt_covariance_rp"]=nullptr;aux["tilt_status"]="unavailable";}
                }
            }catch(const std::exception&){
                out["status"]={{"height","unavailable"},{"velocity","unavailable"}};out["kind"]="none";out["last_fast_us"]=0;out["last_range_us"]=0;
                out["mean_h_vx_vy"]=nullptr;out["covariance_h_vx_vy"]=nullptr;aux["tilt_rp_rad"]=nullptr;aux["position_xy_m"]=nullptr;
                aux["tilt_covariance_rp"]=nullptr;aux["tilt_status"]="unavailable";
            }
            if(tilt99){aux["tilt_region_probability"]=.99;aux["tilt_region_chi2_limit"]=-2*std::log1p(-.99);aux["tilt_region_profile"]="nominal_gaussian_99_not_certified_coverage";}
            const auto compute=uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count());
            const auto completed=q+compute+pending_compute;
            out["completed_us"]=completed;
            const auto ready=p::publication(q,completed,out.at("last_fast_us").get<uint64_t>(),out.at("last_range_us").get<uint64_t>(),last_flow,
                                            out.at("status").at("height")=="valid",out.at("status").at("velocity")=="valid",aux.at("tilt_status")=="valid");
            if(!ready.height&&out["status"]["height"]=="valid")out["status"]["height"]="unavailable";
            if(!ready.velocity&&out["status"]["velocity"]=="valid")out["status"]["velocity"]="unavailable";
            if(!ready.tilt&&aux["tilt_status"]=="valid")aux["tilt_status"]="unavailable";
            out["last_fast_us"]=ready.fast;
            std::cout<<Json{{"estimate",out},{"auxiliary",aux},{"diagnostics",{{"events",events},{"rejected_events",rejected},{"last_rejection",filter->lastError()},{"retained",filter->retained()},{"last_replay_applications",filter->applications()},{"query_compute_us",compute},{"event_compute_since_previous_query_us",pending_compute},{"last_flow_us",last_flow},{"persistent_sd_multiplier",1.7},{"range_white_sd_m",filter->model().range_sd},{"range_bias_sd_m",filter->model().range_bias_sd},{"control_authority",false}}}}.dump()<<'\n';
            pending_compute=0;
        }
        throw std::runtime_error("missing stop or overlong input");
    }catch(const std::exception& error){std::cerr<<"test-local replay rejected: "<<error.what()<<'\n';return 2;}
}

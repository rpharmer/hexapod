#include "observation/probabilistic_replay_source.hpp"
#include "../../tools/support/practical_probabilistic_json.hpp"
#include "../../tools/support/practical_probabilistic_filter.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <openssl/evp.h>
#include <set>
#include <sstream>

namespace probabilistic_observer {
namespace {
using Json=nlohmann::json;
void keys(const Json& j,std::initializer_list<const char*> names){
    if(!j.is_object()||j.size()!=names.size())throw std::invalid_argument("replay has unknown/missing fields");
    for(auto name:names)if(!j.contains(name))throw std::invalid_argument("replay missing field");
}
uint64_t number(const Json& j){
    if(!j.is_number_unsigned()||j.get<uint64_t>()>uint64_t(INT64_MAX))throw std::invalid_argument("replay requires unsigned 63-bit time/identity");
    return j.get<uint64_t>();
}
double scalar(const Json& j){
    if(!j.is_number()||!std::isfinite(j.get<double>()))throw std::invalid_argument("replay requires finite numbers");
    return j.get<double>();
}
template<size_t N>std::array<double,N> vector(const Json& j){
    if(!j.is_array()||j.size()!=N)throw std::invalid_argument("replay vector dimension");
    std::array<double,N> out{};for(size_t i=0;i<N;++i)out[i]=scalar(j[i]);return out;
}
}
struct ReplayInputSource::Impl {
    Settings config;std::string identity,digest;uint64_t original{},origin{},last_now{},duration{};
    std::vector<Event> events;size_t cursor{};bool ended{};
    void interval(const Json& j){
        keys(j,{"schema","profile_id","frame","epoch","trial","start_us","gravity_mps2","camera_m","sonar_m","model","events","queries_us"});
        if(j.at("schema")!="practical-interval-development-v1"||j.at("profile_id")!="world_mean_imu_endpoint_body_reconstruction_v1"||
           j.at("frame")!="local_gravity_aligned_initial_heading"||number(j.at("epoch"))!=1||
           !j.at("trial").is_string()||j.at("trial").get<std::string>().empty())throw std::invalid_argument("unsupported completed-interval replay contract");
        config.enabled=true;config.profile=Profile::DeclaredSyntheticCompletedInterval;config.model.emplace();auto& m=*config.model;
        identity=j.at("trial");original=number(j.at("start_us"));
        m.gravity=scalar(j.at("gravity_mps2"));m.camera=vector<3>(j.at("camera_m"));m.sonar=vector<3>(j.at("sonar_m"));
        const auto& model=j.at("model");keys(model,{"range_sd","range_bias_sd","flow_sd","accel_process_density","persistent_sd","white"});
        m.range_sd=scalar(model.at("range_sd"));m.range_bias_sd=scalar(model.at("range_bias_sd"));m.flow_sd=scalar(model.at("flow_sd"));
        m.accel_process_density=scalar(model.at("accel_process_density"));m.persistent_sd=vector<9>(model.at("persistent_sd"));
        const auto& white=model.at("white");if(!white.is_array()||white.size()!=9)throw std::invalid_argument("interval covariance dimension");
        for(size_t a=0;a<9;++a)m.white[a]=vector<9>(white[a]);
        for(const auto& v:{m.camera,m.sonar})for(double x:v)if(std::abs(x)>.5)throw std::invalid_argument("interval mount domain");
        practical_probabilistic::Model validation;validation.gravity=m.gravity;validation.camera=m.camera;validation.sonar=m.sonar;
        validation.range_sd=m.range_sd;validation.range_bias_sd=m.range_bias_sd;validation.flow_sd=m.flow_sd;
        validation.accel_process_density=m.accel_process_density;validation.persistent_sd=m.persistent_sd;validation.white=m.white;
        practical_probabilistic::Filter validate(1,validation);(void)validate;
        const auto& queries=j.at("queries_us");
        if(!original||original>uint64_t(INT64_MAX)-20200000||!queries.is_array()||queries.empty()||queries.size()>4000)
            throw std::invalid_argument("interval schedule bounds");
        for(size_t a=0;a<queries.size();++a)if(number(queries[a])!=original+a*5000)throw std::invalid_argument("interval query cadence");
        duration=(queries.size()-1)*5000;
        const auto& packets=j.at("events");if(!packets.is_array()||packets.empty()||packets.size()>10000)throw std::invalid_argument("interval packet capacity");
        std::array<std::set<uint64_t>,3> ids;uint64_t delivery=original;
        for(const auto& packet:packets){
            keys(packet,{"kind","sequence","epoch","acquired_start_us","acquired_end_us","delivered_us","values"});Event e;
            if(packet.at("kind")=="imu")e.kind=Kind::Imu;else if(packet.at("kind")=="range")e.kind=Kind::Range;
            else if(packet.at("kind")=="flow")e.kind=Kind::Flow;else throw std::invalid_argument("unknown interval kind");
            e.sequence=number(packet.at("sequence"));e.start_us=number(packet.at("acquired_start_us"));e.end_us=number(packet.at("acquired_end_us"));e.delivered_us=number(packet.at("delivered_us"));
            if(number(packet.at("epoch"))!=1||!e.sequence||!ids[size_t(e.kind)].insert(e.sequence).second||e.start_us<original||e.end_us<e.start_us||
               e.end_us>original+duration||e.delivered_us<e.end_us||e.delivered_us-e.end_us>200000||e.delivered_us<delivery)
                throw std::invalid_argument("interval identity/time/order");
            const auto period=e.kind==Kind::Imu?5000ULL:e.kind==Kind::Range?100000ULL:20000ULL;
            const bool seed=e.kind==Kind::Imu&&e.start_us==original&&e.end_us==original;
            if((e.end_us-original)%period||e.sequence!=(e.end_us-original)/period+(e.kind==Kind::Flow?0:1)||
               (e.kind==Kind::Imu&&!seed&&e.end_us-e.start_us!=5000)||
               (e.kind==Kind::Range&&e.start_us!=e.end_us)||
               (e.kind==Kind::Flow&&(e.end_us<original+20000||e.end_us-e.start_us!=20000)))
                throw std::invalid_argument("interval acquisition convention");
            const auto& values=packet.at("values");const size_t count=e.kind==Kind::Imu?9:e.kind==Kind::Range?1:2;
            if(!values.is_array()||values.size()!=count)throw std::invalid_argument("interval value dimension");
            for(size_t a=0;a<count;++a)e.values[a]=scalar(values[a]);
            events.push_back(e);delivery=e.delivered_us;
        }
    }
    Message tag(Message message)const{
        if(config.profile==Profile::DeclaredSyntheticCompletedInterval){message.clock_domain=1;message.imu_source=ImuSourceKind::PhysicsSimulation;
            message.acceleration_operator=ImuAccelerationOperator::PhysicsWorldMeanEndpointBodyAtCom;}
        return message;
    }
    explicit Impl(const std::string& path,Profile expected){
        if(expected!=Profile::DeclaredSyntheticPointImuFlowRange&&expected!=Profile::DeclaredSyntheticCompletedInterval)
            throw std::invalid_argument("explicit supported replay profile required");
        const size_t maximum_bytes=(expected==Profile::DeclaredSyntheticCompletedInterval?32:8)*1024*1024;
        if(!std::filesystem::is_regular_file(path)||std::filesystem::file_size(path)>maximum_bytes)
            throw std::invalid_argument("replay needs a regular public input file within the selected profile's size limit");
        std::ifstream file(path,std::ios::binary);std::string text(maximum_bytes+1,'\0');
        file.read(text.data(),text.size());text.resize(size_t(file.gcount()));
        if(text.empty()||text.size()>maximum_bytes||text.find('\0')!=std::string::npos)throw std::invalid_argument("replay file unreadable/oversized/embedded NUL");
        unsigned char hash[EVP_MAX_MD_SIZE];unsigned int hash_size=0;
        if(EVP_Digest(text.data(),text.size(),hash,&hash_size,EVP_sha256(),nullptr)!=1)throw std::runtime_error("replay checksum failure");
        std::ostringstream hex;hex<<std::hex<<std::setfill('0');for(unsigned i=0;i<hash_size;++i)hex<<std::setw(2)<<unsigned(hash[i]);digest=hex.str();
        const auto j=practical_probabilistic::parse_message(text.c_str());
        if(expected==Profile::DeclaredSyntheticCompletedInterval){interval(j);return;}
        keys(j,{"schema","trial","epoch","frame","profile_id","trial_start_us","duration_us","query_period_us","mounts","gravity_mps2","context_noise_model","events","queries_us"});
        if(j.at("schema")!="practical-probabilistic-development-trial-v1"||j.at("frame")!="local_gravity_aligned_initial_heading"||
           j.at("profile_id")!="declared_point_imu_integrated_flow_range_v1"||number(j.at("epoch"))!=1||!j.at("trial").is_string()||j.at("trial").get<std::string>().empty())
            throw std::invalid_argument("unsupported replay schema/profile/frame/epoch");
        identity=j.at("trial");original=number(j.at("trial_start_us"));duration=number(j.at("duration_us"));
        if(!original||original>uint64_t(INT64_MAX)-12200000||duration!=12000000||number(j.at("query_period_us"))!=5000)
            throw std::invalid_argument("unsupported replay duration/cadence/start");
        const auto& queries=j.at("queries_us");
        if(!queries.is_array()||queries.size()!=2401)throw std::invalid_argument("replay query schedule");
        for(size_t i=0;i<queries.size();++i)if(number(queries[i])!=original+i*5000)throw std::invalid_argument("replay query order");
        const auto& mount=j.at("mounts");keys(mount,{"imu_origin_m","camera_origin_m","sonar_origin_m","camera_x_body","camera_y_body","beam_body"});
        if(vector<3>(mount.at("imu_origin_m"))!=std::array<double,3>{}||vector<3>(mount.at("camera_x_body"))!=std::array<double,3>{1,0,0}||
           vector<3>(mount.at("camera_y_body"))!=std::array<double,3>{0,-1,0}||vector<3>(mount.at("beam_body"))!=std::array<double,3>{0,0,-1})
            throw std::invalid_argument("unsupported replay mount axes");
        config.enabled=true;config.profile=Profile::DeclaredSyntheticPointImuFlowRange;config.model.emplace();auto& model=*config.model;
        model.camera=vector<3>(mount.at("camera_origin_m"));model.sonar=vector<3>(mount.at("sonar_origin_m"));model.gravity=scalar(j.at("gravity_mps2"));
        for(const auto& v:{model.camera,model.sonar})for(double x:v)if(std::abs(x)>.5)throw std::invalid_argument("replay mount origin out of domain");
        const auto& noise=j.at("context_noise_model");
        keys(noise,{"order","white_loading","white_covariance","persistent_sd","range_white_sd_m","range_persistent_sd_m","flow_integral_white_sd_rad"});
        if(noise.at("order")!=Json::array({"roll","pitch","yaw","gyro_x","gyro_y","gyro_z","specific_force_x","specific_force_y","specific_force_z"}))
            throw std::invalid_argument("unsupported replay context order");
        const auto& loading=noise.at("white_loading");const auto& covariance=noise.at("white_covariance");
        if(!loading.is_array()||loading.size()!=9||!covariance.is_array()||covariance.size()!=9)throw std::invalid_argument("replay covariance dimension");
        std::array<std::array<double,10>,9> l{};
        for(size_t i=0;i<9;++i){l[i]=vector<10>(loading[i]);model.white[i]=vector<9>(covariance[i]);}
        for(size_t i=0;i<9;++i)for(size_t k=0;k<9;++k){
            double expected=0;for(size_t n=0;n<10;++n)expected+=l[i][n]*l[k][n];
            if(std::abs(expected-model.white[i][k])>1e-12*std::max(1e-30,std::abs(expected)))throw std::invalid_argument("replay loading/covariance mismatch");
        }
        // Same prospective noise envelope as the existing frozen candidate:
        // no truth/regime selection, per-trial fitting or learned correction.
        model.persistent_sd=vector<9>(noise.at("persistent_sd"));
        for(auto& sd:model.persistent_sd){if(sd<0)throw std::invalid_argument("negative replay prior");sd*=1.7;}
        for(size_t i=0;i<9;++i)for(size_t k=0;k<=i;++k){model.white[i][k]+=(1.7*1.7-1)*l[i][0]*l[k][0];model.white[k][i]=model.white[i][k];}
        model.range_sd=std::sqrt(2.)*scalar(noise.at("range_white_sd_m"));model.range_bias_sd=1.7*scalar(noise.at("range_persistent_sd_m"));
        model.flow_sd=scalar(noise.at("flow_integral_white_sd_rad"));
        if(model.gravity<9||model.gravity>10||model.range_sd<=0||model.range_bias_sd<0||model.flow_sd<=0)throw std::invalid_argument("replay noise/gravity domain");
        const auto& packets=j.at("events");if(!packets.is_array()||packets.empty()||packets.size()>4096)throw std::invalid_argument("replay packet budget");
        std::array<std::set<uint64_t>,3> ids;uint64_t delivery=original;
        for(const auto& packet:packets){
            keys(packet,{"kind","sequence","epoch","acquired_start_us","acquired_end_us","delivered_us","values"});Event e;
            if(packet.at("kind")=="imu")e.kind=Kind::Imu;else if(packet.at("kind")=="range")e.kind=Kind::Range;else if(packet.at("kind")=="flow")e.kind=Kind::Flow;else throw std::invalid_argument("unknown replay packet");
            e.sequence=number(packet.at("sequence"));e.start_us=number(packet.at("acquired_start_us"));e.end_us=number(packet.at("acquired_end_us"));e.delivered_us=number(packet.at("delivered_us"));
            if(number(packet.at("epoch"))!=1||!e.sequence||!ids[size_t(e.kind)].insert(e.sequence).second||e.start_us<original||e.end_us<e.start_us||
               e.end_us>original+duration||e.delivered_us<e.end_us||e.delivered_us-e.end_us>200000||e.delivered_us<delivery)
                throw std::invalid_argument("replay packet identity/time/order");
            if((e.kind==Kind::Flow&&(e.end_us-e.start_us!=20000||(e.end_us-original)%20000))||
               (e.kind!=Kind::Flow&&e.start_us!=e.end_us))throw std::invalid_argument("replay acquisition/exposure convention");
            const size_t count=e.kind==Kind::Imu?9:e.kind==Kind::Range?1:2;
            const auto& values=packet.at("values");if(!values.is_array()||values.size()!=count)throw std::invalid_argument("replay packet value dimensions");
            for(size_t i=0;i<count;++i)e.values[i]=scalar(values[i]);
            events.push_back(e);delivery=e.delivered_us;
        }
    }
    std::optional<Message> take(uint64_t now){
        if(ended)return {};
        if(!now||now<last_now||now>uint64_t(INT64_MAX)-duration-200000){ended=true;return Message{Message::Type::SourceLost,1,0,{}};}
        last_now=now;
        if(!origin){origin=now;return tag({Message::Type::Reset,1,origin,{}});}
        const uint64_t source_now=original+(now-origin);
        const auto due=std::upper_bound(events.begin()+cursor,events.end(),source_now,[](uint64_t t,const Event& e){return t<e.delivered_us;});
        if(size_t(due-(events.begin()+cursor))>64){ended=true;return Message{Message::Type::SourceLost,1,0,{}};}
        if(cursor<events.size()&&events[cursor].delivered_us<=source_now){
            auto e=events[cursor++];const auto map=[&](uint64_t t){return origin+(t-original);};
            e.start_us=map(e.start_us);e.end_us=map(e.end_us);e.delivered_us=map(e.delivered_us);
            return tag({Message::Type::Event,1,0,e});
        }
        if(source_now>original+duration+200000){ended=true;return Message{Message::Type::End,1,0,{}};}
        return {};
    }
};
ReplayInputSource::ReplayInputSource(const std::string& path,Profile expected):impl_(std::make_unique<Impl>(path,expected)){}
ReplayInputSource::~ReplayInputSource()=default;
Settings ReplayInputSource::settings()const{return impl_->config;}
const std::string& ReplayInputSource::trial()const{return impl_->identity;}
const std::string& ReplayInputSource::inputSha256()const{return impl_->digest;}
uint64_t ReplayInputSource::originalStartUs()const{return impl_->original;}
std::optional<Message> ReplayInputSource::tryTake(uint64_t now)noexcept{
    try{return impl_->take(now);}catch(...){impl_->ended=true;return Message{Message::Type::SourceLost,1,0,{}};}
}
} // namespace probabilistic_observer

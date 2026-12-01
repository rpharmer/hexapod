#pragma once
#include "native_set_observation.hpp"
#include <nlohmann/json.hpp>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace hexapod::native_set_observation {
namespace parse_detail {
using Json=nlohmann::json;
inline void require(bool condition){if(!condition)throw std::invalid_argument("invalid native-set observation envelope");}
inline void keys(const Json& value,std::initializer_list<std::string_view> names){
    require(value.is_object()&&value.size()==names.size());for(auto key:names)require(value.contains(std::string(key)));
}
inline uint64_t integer(const Json& x){require(x.is_number_unsigned());return x.get<uint64_t>();}
inline std::string string(const Json& x){require(x.is_string());return x.get<std::string>();}
inline void literal(const Json& x,std::string_view expected){require(string(x)==expected);}
inline void falseFlag(const Json& x){require(x.is_boolean()&&!x.get<bool>());}
template<size_t N>inline std::array<uint8_t,N> hex(const Json& x){
    const auto text=string(x);require(text.size()==2*N);std::array<uint8_t,N> out{};
    const auto nibble=[](char c){if(c>='0'&&c<='9')return int(c-'0');if(c>='a'&&c<='f')return int(c-'a'+10);throw std::invalid_argument("noncanonical hex identifier");};
    for(size_t k=0;k<N;++k)out[k]=uint8_t(16*nibble(text[2*k])+nibble(text[2*k+1]));
    return out;
}
inline Interval interval(const Json& x){
    require(x.is_array()&&x.size()==2&&x[0].is_number()&&x[1].is_number());Interval out{x[0].get<double>(),x[1].get<double>()};require(valid(out));return out;
}
inline Reason reason(const Json& x){const auto text=string(x);constexpr std::array<std::string_view,9> names{"ready","disabled","missing_model","missing_input","stale","deadline_miss","source_fault","queue_loss","invalid"};
    for(size_t k=0;k<names.size();++k)if(text==names[k])return Reason(k);
    throw std::invalid_argument("unknown availability reason");}
inline timing::Evidence stamp(const Json& x){
    keys(x,{"version","clock_domain","stream","sequence","role","basis","earliest_end_us","latest_end_us","integration_us"});timing::Evidence e;
    require(integer(x["version"])==timing::kVersion);e.clock_domain=hex<16>(x["clock_domain"]);e.stream=hex<16>(x["stream"]);e.sequence=integer(x["sequence"]);
    const auto role=string(x["role"]);e.role=role=="sonar"?timing::Role::Sonar:role=="imu_raw"?timing::Role::ImuRaw:role=="imu_quaternion"?timing::Role::ImuQuaternion:timing::Role::Flow;
    require(role=="sonar"||role=="imu_raw"||role=="imu_quaternion"||role=="flow");literal(x["basis"],"acquisition_bounds_unqualified");e.basis=timing::Basis::AcquisitionBoundsUnqualified;
    e.earliest_end_us=integer(x["earliest_end_us"]);e.latest_end_us=integer(x["latest_end_us"]);const auto integration=integer(x["integration_us"]);
    require(integration<=timing::kMaxIntegrationUs);e.integration_us=uint32_t(integration);require(timing::valid(e));return e;
}
template<size_t N>inline std::array<timing::Evidence,N> stamps(const Json& x){require(x.is_array()&&x.size()==N);std::array<timing::Evidence,N> out{};for(size_t k=0;k<N;++k)out[k]=stamp(x[k]);return out;}
inline Context context(const Json& x){
    keys(x,{"profile_revision","source_epoch","clock_domain","streams","model_sha256","initial_prior_sha256","frame","provenance"});Context c;
    c.profile_revision=integer(x["profile_revision"]);c.source_epoch=integer(x["source_epoch"]);c.clock_domain=hex<16>(x["clock_domain"]);
    require(x["streams"].is_array()&&x["streams"].size()==4&&x["model_sha256"].is_array()&&x["model_sha256"].size()==4);
    for(size_t k=0;k<4;++k){c.streams[k]=hex<16>(x["streams"][k]);c.model_sha256[k]=hex<32>(x["model_sha256"][k]);}
    c.initial_prior_sha256=hex<32>(x["initial_prior_sha256"]);
    const auto frame=string(x["frame"]);require(frame=="unknown"||frame=="reviewed_local_gravity_aligned");c.frame=frame=="unknown"?Frame::Unknown:Frame::ReviewedLocalGravityAligned;
    const auto provenance=string(x["provenance"]);require(provenance=="unknown"||provenance=="declared_synthetic_model"||provenance=="native_unqualified");
    c.provenance=provenance=="unknown"?Provenance::Unknown:provenance=="declared_synthetic_model"?Provenance::DeclaredSyntheticModel:Provenance::NativeUnqualified;return c;
}
inline Snapshot decode(const Json& j){
    keys(j,{"schema_version","role","active_estimate","native_qualified","uncertainty_qualified","control_authority","evaluated_us","completed_us","sampled_us","context",
            "height_reason","height_observation","vertical_reason","vertical_state","planar_reason","planar_exposure"});
    require(integer(j["schema_version"])==1);literal(j["role"],"observed");
    for(const auto key:{"active_estimate","native_qualified","uncertainty_qualified","control_authority"})falseFlag(j[key]);
    Snapshot o;o.evaluated_us=integer(j["evaluated_us"]);o.completed_us=integer(j["completed_us"]);o.sampled_us=integer(j["sampled_us"]);o.context=context(j["context"]);
    o.reasons={reason(j["height_reason"]),reason(j["vertical_reason"]),reason(j["planar_reason"])};
    if(!j["height_observation"].is_null()){const auto& h=j["height_observation"];keys(h,{"meaning","height_m","support"});literal(h["meaning"],"range_interval_height_enclosure");o.height=HeightObservation{interval(h["height_m"]),stamps<2>(h["support"])};}
    if(!j["vertical_state"].is_null()){const auto& v=j["vertical_state"];keys(v,{"meaning","representation","analysis_us","revision","height_m","speed_mps","raw_support_us","attitude_support_us","range_support_us"});
        literal(v["meaning"],"analysis_time_vertical_state");literal(v["representation"],"marginal_outer_enclosures");
        o.vertical=VerticalState{interval(v["height_m"]),interval(v["speed_mps"]),integer(v["analysis_us"]),integer(v["revision"]),integer(v["raw_support_us"]),integer(v["attitude_support_us"]),integer(v["range_support_us"])};}
    if(!j["planar_exposure"].is_null()){const auto& p=j["planar_exposure"];keys(p,{"meaning","representation","mean_velocity_mps","earliest_start_us","latest_end_us","oldest_fast_us","oldest_range_us","support"});
        literal(p["meaning"],"whole_exposure_mean_velocity_enclosure");literal(p["representation"],"axis_aligned_outer_enclosure");
        require(p["mean_velocity_mps"].is_array()&&p["mean_velocity_mps"].size()==2);PlanarExposure flow;
        flow.mean_velocity_mps={interval(p["mean_velocity_mps"][0]),interval(p["mean_velocity_mps"][1])};flow.support=stamps<4>(p["support"]);
        flow.earliest_start_us=integer(p["earliest_start_us"]);flow.latest_end_us=integer(p["latest_end_us"]);flow.oldest_fast_us=integer(p["oldest_fast_us"]);flow.oldest_range_us=integer(p["oldest_range_us"]);o.planar=flow;}
    require(validAt(o,o.sampled_us));return o;
}
} // namespace parse_detail

// Strict, bounded and UNWIRED. Parsing cannot select a producer, make the
// observation active, qualify its physical model or refresh original times.
// Consistency is checked at the sender's recorded sample time; a remote UI's
// separate receive-age timeout is not a replacement acquisition timestamp.
inline std::optional<Snapshot> parseObservation(std::string_view bytes)noexcept{
    try{
        if(bytes.empty()||bytes.size()>16384||bytes.find('\0')!=std::string_view::npos)return {};
        using Json=parse_detail::Json;std::vector<std::unordered_set<std::string>> objects;size_t events=0;
        const auto callback=[&](int depth,Json::parse_event_t event,Json& value){
            parse_detail::require(depth<=12&&++events<=2048);
            if(event==Json::parse_event_t::object_start)objects.emplace_back();
            else if(event==Json::parse_event_t::key){parse_detail::require(!objects.empty()&&objects.back().size()<32&&objects.back().insert(value.get<std::string>()).second);}
            else if(event==Json::parse_event_t::object_end){parse_detail::require(!objects.empty());objects.pop_back();}
            return true;};
        return parse_detail::decode(Json::parse(bytes.begin(),bytes.end(),callback));
    }catch(...){return {};}
}
} // namespace hexapod::native_set_observation

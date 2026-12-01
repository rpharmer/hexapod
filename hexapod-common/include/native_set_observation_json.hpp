#pragma once
#include "native_set_observation.hpp"
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>

namespace hexapod::native_set_observation {
namespace json_detail {
template<size_t N>inline std::string hex(const std::array<uint8_t,N>& bytes){std::string out;out.reserve(2*N);for(auto b:bytes){out+="0123456789abcdef"[b>>4];out+="0123456789abcdef"[b&15];}return out;}
inline const char* reason(Reason r){constexpr std::array<const char*,9> names{"ready","disabled","missing_model","missing_input","stale","deadline_miss","source_fault","queue_loss","invalid"};return names[size_t(r)];}
inline void interval(std::ostream& out,Interval x){out<<'['<<x.lower<<','<<x.upper<<']';}
inline void stamp(std::ostream& out,const timing::Evidence& e){
    const char* role=e.role==timing::Role::Sonar?"sonar":e.role==timing::Role::ImuRaw?"imu_raw":e.role==timing::Role::ImuQuaternion?"imu_quaternion":"flow";
    out<<"{\"version\":"<<e.version<<",\"clock_domain\":\""<<hex(e.clock_domain)<<"\",\"stream\":\""<<hex(e.stream)<<"\",\"sequence\":"<<e.sequence
       <<",\"role\":\""<<role<<"\",\"basis\":\"acquisition_bounds_unqualified\",\"earliest_end_us\":"<<e.earliest_end_us
       <<",\"latest_end_us\":"<<e.latest_end_us<<",\"integration_us\":"<<e.integration_us<<'}';
}
template<size_t N>inline void stamps(std::ostream& out,const std::array<timing::Evidence,N>& values){out<<'[';for(size_t k=0;k<N;++k){if(k)out<<',';stamp(out,values[k]);}out<<']';}
} // namespace json_detail

// Unwired telemetry fragment only: no publisher, producer, setting or control
// callback is registered by including this file. Validation does not admit a
// physical model; all authority flags are forced false in the serialized text.
inline std::optional<std::string> serialize(const Snapshot& o,uint64_t now){
    if(!validAt(o,now))return {};
    using namespace json_detail;const auto& c=o.context;
    std::ostringstream out;out.imbue(std::locale::classic());out<<std::setprecision(17)<<std::showpoint;
    out<<"{\"schema_version\":1,\"role\":\"observed\",\"active_estimate\":false,\"native_qualified\":false,\"uncertainty_qualified\":false,\"control_authority\":false"
       <<",\"evaluated_us\":"<<o.evaluated_us<<",\"completed_us\":"<<o.completed_us<<",\"sampled_us\":"<<o.sampled_us
       <<",\"context\":{\"profile_revision\":"<<c.profile_revision<<",\"source_epoch\":"<<c.source_epoch<<",\"clock_domain\":\""<<hex(c.clock_domain)<<"\",\"streams\":[";
    for(size_t r=0;r<4;++r)out<<(r?",":"")<<'"'<<hex(c.streams[r])<<'"';
    out<<"],\"model_sha256\":[";for(size_t r=0;r<4;++r)out<<(r?",":"")<<'"'<<hex(c.model_sha256[r])<<'"';
    out<<"],\"initial_prior_sha256\":\""<<hex(c.initial_prior_sha256)<<"\",\"frame\":\""<<(c.frame==Frame::ReviewedLocalGravityAligned?"reviewed_local_gravity_aligned":"unknown")
       <<"\",\"provenance\":\""<<(c.provenance==Provenance::DeclaredSyntheticModel?"declared_synthetic_model":c.provenance==Provenance::NativeUnqualified?"native_unqualified":"unknown")<<"\"}";
    out<<",\"height_reason\":\""<<reason(o.reasons[0])<<"\",\"height_observation\":";
    if(o.height){out<<"{\"meaning\":\"range_interval_height_enclosure\",\"height_m\":";interval(out,o.height->height_m);out<<",\"support\":";stamps(out,o.height->support);out<<'}';}else out<<"null";
    out<<",\"vertical_reason\":\""<<reason(o.reasons[1])<<"\",\"vertical_state\":";
    if(o.vertical){const auto& v=*o.vertical;
        out<<"{\"meaning\":\"analysis_time_vertical_state\",\"representation\":\"marginal_outer_enclosures\",\"analysis_us\":"<<v.analysis_us<<",\"revision\":"<<v.revision<<",\"height_m\":";
        interval(out,v.height_m);out<<",\"speed_mps\":";interval(out,v.speed_mps);
        out<<",\"raw_support_us\":"<<v.raw_support_us<<",\"attitude_support_us\":"<<v.attitude_support_us<<",\"range_support_us\":"<<v.range_support_us<<'}';
    }else out<<"null";
    out<<",\"planar_reason\":\""<<reason(o.reasons[2])<<"\",\"planar_exposure\":";
    if(o.planar){const auto& p=*o.planar;
        out<<"{\"meaning\":\"whole_exposure_mean_velocity_enclosure\",\"representation\":\"axis_aligned_outer_enclosure\",\"mean_velocity_mps\":[";
        interval(out,p.mean_velocity_mps[0]);out<<',';interval(out,p.mean_velocity_mps[1]);out<<"],\"earliest_start_us\":"<<p.earliest_start_us<<",\"latest_end_us\":"<<p.latest_end_us
           <<",\"oldest_fast_us\":"<<p.oldest_fast_us<<",\"oldest_range_us\":"<<p.oldest_range_us<<",\"support\":";stamps(out,p.support);out<<'}';
    }else out<<"null";
    out<<'}';auto result=out.str();if(result.size()>16384)return {};return result;
}
} // namespace hexapod::native_set_observation

#include "visualiser/robot/optical_flow_observation.hpp"
#include "visualiser/parsing/json_extract.hpp"
#include <algorithm>
#include <cmath>
#include <sstream>
namespace visualiser::robot {
namespace {
std::optional<std::array<float,2>> pairField(std::string_view p,std::string_view key){
    const auto array=visualiser::parsing::ExtractArrayField(p,key);
    if(!array)return std::nullopt;
    std::istringstream in{std::string(*array)};std::array<float,2> result{};char comma;
    if(!(in>>result[0]>>comma>>result[1])||comma!=','||!std::isfinite(result[0])||!std::isfinite(result[1]))return std::nullopt;
    in>>std::ws;if(!in.eof())return std::nullopt;return result;
}
}
bool ParseOpticalFlow(std::string_view packet,OpticalFlowState& state,double now){
    using namespace visualiser::parsing;state={};
    const auto object=ExtractObjectField(packet,"optical_flow_observation");
    if(!object||!std::isfinite(now)||now<0)return false;
    const auto p=*object;
    const auto health=ExtractStringField(p,"health"),source=ExtractStringField(p,"provenance");
    const auto protocol=ExtractStringField(p,"protocol"),units=ExtractStringField(p,"raw_units");
    const auto rf=ExtractBoolField(p,"range_fresh"),ff=ExtractBoolField(p,"flow_fresh");
    const auto mounted=ExtractBoolField(p,"mount_configured");
    if(ExtractDoubleField(p,"schema_version")!=1||ExtractStringField(p,"sensor")!="mtf02p"||
       ExtractStringField(p,"frame")!="sensor_unmapped"||ExtractBoolField(p,"qualified_for_control")!=false||
       ExtractStringField(p,"observed_axes")!="sensor_xy"||ExtractBoolField(p,"vertical_velocity_observed")!=false||
       ExtractBoolField(p,"timing_qualified")!=false||ExtractBoolField(p,"gyro_compensated")!=false||
       !health||!source||!protocol||!units||!rf||!ff||!mounted)return false;
    const std::array<const char*,7> allowed{"waiting","fresh_unqualified","stale","fault","stopped","disconnected","protocol_error"};
    if(std::none_of(allowed.begin(),allowed.end(),[&](auto s){return s==*health;})||
       (*source!="simulated"&&*source!="physical_unqualified")||
       (*protocol!="micolink"&&*protocol!="msp-v2"&&*protocol!="ideal-sim")||
       ((*source=="simulated")!=(*protocol=="ideal-sim"))||
       *units!=(*protocol=="msp-v2"?"unverified_msp_motion":"cm_s_at_1m"))return false;
    OpticalFlowState next;next.health=*health;next.protocol=*protocol;next.units=*units;
    next.simulated=*source=="simulated";next.received_ms=now;next.mount_configured=*mounted;
    next.range_fresh=*rf;next.flow_fresh=*ff;
    if((*rf||*ff)!=(*health=="fresh_unqualified"))return false;
    if(*rf){
        const auto r=ExtractDoubleField(p,"range_m"),age=ExtractDoubleField(p,"range_age_upper_us");
        if(!r||!age||!std::isfinite(*r)||*r<0||*r>4294967.295||!std::isfinite(*age)||*age<0||*age>200000)return false;
        next.range_m=*r;next.range_age_ms=*age/1000;
    }else if(ExtractDoubleField(p,"range_m"))return false;
    if(*ff){
        const auto raw=pairField(p,"flow_raw");
        const auto q=ExtractDoubleField(p,"flow_quality"),age=ExtractDoubleField(p,"flow_age_upper_us");
        if(!raw||!q||!age||!std::isfinite((*raw)[0])||!std::isfinite((*raw)[1])||
           !std::isfinite(*q)||*q<0||*q>255||std::floor(*q)!=*q||!std::isfinite(*age)||*age<0||*age>200000)return false;
        next.raw=*raw;next.quality=*q;next.flow_age_ms=*age/1000;
    }else if(ExtractArrayField(p,"flow_raw")||ExtractDoubleField(p,"flow_quality"))return false;
    if(ExtractArrayField(p,"velocity_candidate_sensor_mps")){
        const auto candidate=pairField(p,"velocity_candidate_sensor_mps");
        if(!candidate)return false;
        if(!*ff||!*rf||*protocol=="msp-v2"||!next.quality||*next.quality<=0||*next.range_m<.08||*next.range_m>6||
           !std::isfinite((*candidate)[0])||!std::isfinite((*candidate)[1]))return false;
        for(size_t i=0;i<2;++i)
            if(std::abs((*candidate)[i]-(*next.raw)[i]*(*next.range_m)/100)>1e-4)return false;
        next.candidate=*candidate;
    }
    if(*mounted){
        const auto pos=ExtractFloat3Field(p,"mount_position_m"),x=ExtractFloat3Field(p,"sensor_x_body"),y=ExtractFloat3Field(p,"sensor_y_body");
        if(!pos||!x||!y)return false;
        double xx=0,yy=0,xy=0;
        for(size_t i=0;i<3;++i){if(!std::isfinite((*pos)[i])||std::abs((*pos)[i])>1||!std::isfinite((*x)[i])||!std::isfinite((*y)[i]))return false;
            xx+=(*x)[i]*(*x)[i];yy+=(*y)[i]*(*y)[i];xy+=(*x)[i]*(*y)[i];}
        if(std::abs(xx-1)>1e-5||std::abs(yy-1)>1e-5||std::abs(xy)>1e-5)return false;
    }
    if(const auto aid=ExtractObjectField(packet,"flow_velocity_aid")){
        const auto shadow=ExtractBoolField(*aid,"shadow"),accepted=ExtractBoolField(*aid,"accepted"),
            applied=ExtractBoolField(*aid,"applied"),update=ExtractBoolField(*aid,"measurement_update");
        const auto reason=ExtractStringField(*aid,"reason"),gyro=ExtractStringField(*aid,"gyro_source");
        const auto correction=pairField(*aid,"correction_world_mps"),variance=pairField(*aid,"covariance_diagonal_mps2");
        const auto span=ExtractDoubleField(*aid,"temporal_span_mps");
        if(ExtractDoubleField(*aid,"schema_version")!=1||ExtractBoolField(*aid,"enabled")!=true||
           ExtractBoolField(*aid,"experimental")!=true||ExtractStringField(*aid,"scope")!="world_planar_velocity_only"||
           ExtractStringField(*aid,"covariance_scope")!="conditional_velocity_error_not_full_state"||
           ExtractBoolField(*aid,"uncertainty_qualified")!=false||!shadow||!accepted||!applied||!update||
           !reason||reason->size()>48||reason->find_first_not_of("abcdefghijklmnopqrstuvwxyz_")!=std::string::npos||
           !gyro||!correction||!variance||(*variance)[0]<0||(*variance)[1]<0||
           std::hypot((*correction)[0],(*correction)[1])>.200001||!span||!std::isfinite(*span)||*span<0||
           (*shadow&&*applied)||(*update&&!*accepted))return false;
        if(*accepted&&(ExtractBoolField(*aid,"independent_gyro")!=true||
            ExtractDoubleField(*aid,"support_count").value_or(0)<3||
            ExtractDoubleField(*aid,"distinct_consistent_samples")!=3||*span>.040001))return false;
        next.aid_enabled=true;next.aid_shadow=*shadow;next.aid_accepted=*accepted;next.aid_applied=*applied;
        next.aid_update=*update;next.aid_reason=*reason;next.gyro_source=*gyro;
        next.correction=*correction;next.conditional_variance=*variance;next.temporal_span_mps=*span;
    }
    next.valid=true;state=next;return true;
}
bool ParseEstimationEvidence(std::string_view packet,EstimationEvidenceState& state){
    using namespace visualiser::parsing;state={};
    const auto e=ExtractObjectField(packet,"estimation_evidence");if(!e)return false;
    if(ExtractDoubleField(*e,"schema_version")!=1||ExtractBoolField(*e,"full_state_covariance_available")!=false)return false;
    EstimationEvidenceState next;
    const std::array<std::pair<const char*,bool*>,8> fields{{
        {"contact_plane_proxy",&next.proxy},{"simulated",&next.simulated},{"planar_position_measured",&next.position},
        {"planar_velocity_measured",&next.velocity},{"heading_measured",&next.heading},
        {"planar_velocity_aided",&next.aided},{"independent_body_gyro",&next.gyro},
        {"full_state_covariance_available",&next.valid}}};
    for(const auto& [key,target]:fields){const auto value=ExtractBoolField(*e,key);if(!value)return false;*target=*value;}
    const auto count=ExtractDoubleField(*e,"command_echo_legs");
    if(!count||!std::isfinite(*count)||*count<0||*count>6||std::floor(*count)!=*count)return false;
    next.command_echo_legs=int(*count);next.valid=true;state=next;return true;
}
}

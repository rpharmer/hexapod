#include "visualiser/robot/body_imu_shadow.hpp"
#include "visualiser/parsing/json_extract.hpp"
#include <sstream>
#include <algorithm>
#include <cmath>
namespace visualiser::robot {
namespace {
bool vector(std::string_view p,const char* name,std::array<float,3>& result){
    const auto a=visualiser::parsing::ExtractArrayField(p,name);if(!a)return false;
    std::istringstream in{std::string(*a)};char c,d;
    if(!(in>>result[0]>>c>>result[1]>>d>>result[2])||c!=','||d!=',')return false;
    in>>std::ws;return in.eof()&&std::all_of(result.begin(),result.end(),[](float x){return std::isfinite(x)&&std::abs(x)<=1000;});
}
}
bool ParseBodyImuShadow(std::string_view packet,BodyImuShadowState& output,double now){
    using namespace visualiser::parsing;output={};if(!std::isfinite(now)||now<0)return false;
    BodyImuShadowState s;s.received_ms=now;
    if(const auto observation=ExtractObjectField(packet,"body_imu_observation")){
        const auto p=*observation;const auto health=ExtractStringField(p,"health"),provenance=ExtractStringField(p,"provenance");
        const auto peer=ExtractBoolField(p,"peer_authenticated");
        if(ExtractDoubleField(p,"schema_version")!=2||ExtractStringField(p,"sensor")!="yahboom"||
           ExtractStringField(p,"frame")!="sensor_unmapped"||ExtractBoolField(p,"qualified_for_control")!=false||
           ExtractBoolField(p,"timing_qualified")!=false||!peer||!health||!provenance)return false;
        const std::array<const char*,7> allowed{"waiting","fresh_unqualified","stale","fault","stopped","disconnected","protocol_error"};
        if(std::none_of(allowed.begin(),allowed.end(),[&](auto x){return x==*health;})||
           (*provenance!="physical_unqualified"&&*provenance!="recorded"))return false;
        s.valid=s.observed=true;s.health=*health;s.peer_authenticated=*peer;s.recorded=*provenance=="recorded";
    }
    if(const auto shadow=ExtractObjectField(packet,"body_imu_shadow")){
        const auto p=*shadow;const auto enabled=ExtractBoolField(p,"enabled"),accepted=ExtractBoolField(p,"accepted"),
            attitude=ExtractBoolField(p,"attitude_available"),position=ExtractBoolField(p,"relative_position_available"),recorded=ExtractBoolField(p,"recorded");
        const auto reason=ExtractStringField(p,"reason");const auto age=ExtractDoubleField(p,"gyro_age_upper_us"),segment=ExtractDoubleField(p,"position_segment");
        if(ExtractDoubleField(p,"schema_version")!=1||ExtractBoolField(p,"shadow_only")!=true||
           ExtractBoolField(p,"qualified_for_control")!=false||ExtractBoolField(p,"timing_qualified")!=false||
           ExtractBoolField(p,"navigation_authority")!=false||ExtractBoolField(p,"absolute_heading_available")!=false||
           ExtractBoolField(p,"full_state_covariance_available")!=false||!enabled||!accepted||!attitude||!position||!recorded||!reason||!age||!segment||
           !std::isfinite(*age)||*age<0||*age>3600000000.0||!std::isfinite(*segment)||*segment<0||*segment>9e15||std::floor(*segment)!=*segment)return false;
        if(!vector(p,"gyro_body_radps",s.gyro)||!vector(p,"relative_orientation_rad",s.orientation)||
           !vector(p,"relative_position_m",s.relative_position)||!vector(p,"velocity_world_mps",s.velocity))return false;
        if(*accepted&&(!*enabled||!*attitude||*age>50000))return false;
        if(*position&&(!*accepted||!*attitude))return false;
        if(reason->size()>64||reason->find_first_not_of("abcdefghijklmnopqrstuvwxyz_")!=std::string::npos)return false;
        s.valid=true;s.enabled=*enabled;s.accepted=*accepted;s.attitude=*attitude;s.position=*position;s.recorded=*recorded;
        s.reason=*reason;s.gyro_age_ms=*age*.001;s.segment=uint64_t(*segment);
    }
    output=s;return s.valid;
}
}

// E25 standalone test-only projector. No app/worker, devices or truth inputs.
#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_force_exposure.hpp"
#include "native_e25_source_manifest.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <cfenv>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
namespace n=practical_native;namespace e=n::experimental;using Json=nlohmann::json;
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
std::string read(const std::string& path){std::ifstream file(path,std::ios::binary);need(bool(file),"missing input");return {(std::istreambuf_iterator<char>(file)),{}};}
std::string sha(const std::string& bytes){std::array<unsigned char,32> d{};unsigned count{};need(EVP_Digest(bytes.data(),bytes.size(),d.data(),&count,EVP_sha256(),nullptr)==1&&count==32,"digest failed");
    std::ostringstream out;out<<std::hex<<std::setfill('0');for(auto x:d)out<<std::setw(2)<<unsigned(x);return out.str();}
n::Hash hash(const std::string& value){need(value.size()==64,"invalid hash");n::Hash result{};for(size_t k=0;k<32;++k)result[k]=uint8_t(std::stoul(value.substr(2*k,2),nullptr,16));return result;}
double number(const Json& value){need(value.is_number(),"nonnumeric model");const double result=value.get<double>();need(std::isfinite(result)&&result>=0,"invalid model number");return result;}
Json run(const Json& input,const Json& policy,const Json& norm_policy){const bool two=input.contains("projection_anchor_rule"),refined=input.contains("force_norm_refinement_sha256");
    const uint64_t revision=refined?1226:1225;const std::string declaration=refined?NATIVE_E29_POLICY_SHA256:NATIVE_E25_POLICY_SHA256;
    need(!two||input.at("projection_anchor_rule")=="both_observed_endpoints","unknown anchor rule");
    need(input.size()==size_t((two?11:10)+(refined?1:0))&&input.at("kind")=="E25_force_projection_inputs_not_qualification"&&input.at("profile_revision")==revision&&
    input.at("declaration_sha256")==declaration,"input schema/profile/declaration");
    bool approved=false;for(const auto& row:policy.at("approved_full_force_reports"))approved=approved||
        (row.at("source_trace_sha256")==input.at("source_trace_sha256")&&row.at("report_sha256")==input.at("force_report_sha256"));
    need(approved,"unapproved full force report");
    if(refined){need(norm_policy.at("profile_revision")==1226&&norm_policy.at("inherits_declaration_sha256")==NATIVE_E25_POLICY_SHA256&&
        norm_policy.at("control_admission")==false,"norm refinement declaration mismatch");
        bool allowed=false;for(const auto& row:norm_policy.at("approved_norm_reports"))allowed=allowed||
            (row.at("source_trace_sha256")==input.at("source_trace_sha256")&&row.at("force_report_sha256")==input.at("force_report_sha256")&&
             row.at("norm_report_sha256")==input.at("force_norm_refinement_sha256")&&row.at("global_force_norm_cap_mps2")==input.at("force_norm_bound_mps2"));
        need(allowed,"unapproved refined source cap");}
    auto m=native_qualification::candidate(false,true);auto& d=m.descriptor;
    d.profile_revision=m.geometry.profile_revision=m.temporal.profile_revision=m.inertial.profile_revision=m.vertical.initial.profile_revision=revision;
    m.vertical.descriptor=d;const auto identity=hash(sha(input.at("declaration_sha256").get<std::string>()+input.at("force_report_sha256").get<std::string>()));
    for(auto& evidence:d.evidence)evidence.artifact_sha256=identity;
    for(auto* evidence:{&m.geometry.evidence,&m.temporal.evidence,&m.inertial.evidence,&m.inertial.gravity_evidence})evidence->artifact_sha256=identity;
    const auto& bounds=input.at("motion_bounds");m.temporal.attitude_rate_radps=number(bounds.at("attitude_rate_radps"));
    m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=number(bounds.at("gyro_rate_radps2"));
    m.temporal.force_rate_mps3=number(bounds.at("force_rate_mps3"));m.temporal.range_rate_mps=number(bounds.at("range_rate_mps"));
    m.geometry.planar_acceleration_bound_mps2=number(bounds.at("planar_component_acceleration_mps2"));
    m.vertical.descriptor=d;m.vertical.geometry_sha256=m.geometry.evidence.artifact_sha256;
    m.vertical.temporal_sha256=m.temporal.evidence.artifact_sha256;m.vertical.inertial_sha256=m.inertial.evidence.artifact_sha256;
    const Json geometry{{"imu_origin_body_m",m.inertial.imu_origin_body},{"body_from_imu_wxyz",m.geometry.body_from_imu},
        {"local_from_vendor_wxyz",m.geometry.local_from_vendor}};need(input.at("geometry")==geometry,"force source geometry changed");
    e::ForceExposureContract c;c.descriptor=d;c.stream[0]=91;c.declaration_sha256=hash(declaration);
    c.geometry_sha256=m.geometry.evidence.artifact_sha256;c.temporal_sha256=m.temporal.evidence.artifact_sha256;c.inertial_sha256=m.inertial.evidence.artifact_sha256;
    c.semantics=e::ForceExposureSemantics::UniformSensorAxisIntegral;c.units=e::ForceExposureUnits::MetresPerSecond;
    c.integral_norm_error_mps=number(policy.at("integral_norm_error_mps"));c.true_specific_force_norm_bound_mps2=number(input.at("force_norm_bound_mps2"));
    c.maximum_duration_us=10000;c.maximum_age_us=50000;e::ForceExposureSession session(c,m);
    Json rows=Json::array();uint64_t last_end=0,sequence=0;
    for(const auto& row:input.at("observations")){const auto start=row.at("start_us").get<uint64_t>(),end=row.at("end_us").get<uint64_t>();
        need(end==start+5000&&(!last_end||start==last_end),"force source gap/order");
        e::SpecificForceExposure p;p.stream=c.stream;p.clock_domain=d.clock_domain;p.declaration_sha256=c.declaration_sha256;p.profile_revision=d.profile_revision;p.epoch=d.source_epoch;
        p.start_us=start;p.end_us=end;p.received_us=end+2000;p.sequence=++sequence;p.semantics=c.semantics;p.units=c.units;
        need(row.at("sensor_axis_integral_mps").size()==3&&row.at("attitude_wxyz").size()==4,"force/attitude dimensions");
        for(size_t j=0;j<3;++j){need(row.at("sensor_axis_integral_mps")[j].is_number(),"nonnumeric force");p.sensor_axis_integral_mps[j]=row.at("sensor_axis_integral_mps")[j];}
        n::HistorySample q;auto& stamp=q.timing;stamp.stream=d.streams[2];stamp.clock_domain=d.clock_domain;stamp.sequence=row.at("attitude_sequence");
        stamp.role=hexapod_bridge::timing::Role::ImuQuaternion;stamp.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;stamp.earliest_end_us=stamp.latest_end_us=start;
        for(size_t j=0;j<4;++j){need(row.at("attitude_wxyz")[j].is_number(),"nonnumeric attitude");q.values[j]=row.at("attitude_wxyz")[j];}
        const auto value=session.process(p,q,p.received_us);Json result{{"sequence",sequence},{"start_us",start},{"end_us",end},{"available",value.available}};
        if(value.available){Json delta=Json::array();for(auto x:value.local_delta_velocity_mps)delta.push_back({x.lower,x.upper});result["local_delta_velocity_mps"]=delta;
            result["rotation_error_mps"]=value.changing_rotation_error_mps;}
        if(two){need(row.at("end_attitude_wxyz").size()==4,"end attitude dimensions");
            auto qend=q;qend.timing.sequence=row.at("end_attitude_sequence");qend.timing.earliest_end_us=qend.timing.latest_end_us=end;
            for(size_t j=0;j<4;++j){need(row.at("end_attitude_wxyz")[j].is_number(),"nonnumeric end attitude");qend.values[j]=row.at("end_attitude_wxyz")[j];}
            const auto both=e::projectForceExposureAnchors(c,p,q,qend,m,p.received_us);
            result["available"]=value.available&&both.available;result["anchor_count"]=2;
            if(result.at("available")==true){Json delta=Json::array(),ending=Json::array();
                for(const auto x:both.local_delta_velocity_mps)delta.push_back({x.lower,x.upper});
                for(const auto x:both.anchors[1].local_delta_velocity_mps)ending.push_back({x.lower,x.upper});
                result["start_anchor_delta_velocity_mps"]=result.at("local_delta_velocity_mps");
                result["end_anchor_delta_velocity_mps"]=ending;result["local_delta_velocity_mps"]=delta;
                result["end_rotation_error_mps"]=both.anchors[1].changing_rotation_error_mps;
            }else result.erase("local_delta_velocity_mps");}
        rows.push_back(result);last_end=end;
    }
    return {{"kind","E25_force_projections_not_qualification"},{"profile_revision",revision},{"rows",rows},{"control_authority",false},{"physical_operations",false},
        {"native_qualified",false},{"uncertainty_qualified",false},
        {"lift_model",{{"attitude_base_error_rad",m.temporal.attitude_base_error_rad},{"reference_angle_error_rad",m.geometry.reference_angle_error_rad},
            {"imu_mount_angle_error_rad",m.geometry.imu_mount_angle_error_rad},{"camera_mount_angle_error_rad",m.geometry.camera_mount_angle_error_rad},
            {"attitude_rate_radps",m.temporal.attitude_rate_radps},{"imu_origin_body_m",m.inertial.imu_origin_body},
            {"imu_origin_error_m",m.inertial.imu_origin_error_m},{"camera_origin_body_m",m.geometry.camera_origin_body},
            {"camera_origin_error_m",m.geometry.camera_origin_error_m},{"body_from_imu_wxyz",m.geometry.body_from_imu},
            {"body_from_camera_wxyz",m.geometry.body_from_camera},{"accelerometer_bias_sensor",m.inertial.accelerometer_bias_sensor},
            {"bias_norm_error_mps2",m.inertial.bias_norm_error_mps2},
            {"gravity_magnitude_mps2",{m.inertial.gravity_magnitude_mps2.lower,m.inertial.gravity_magnitude_mps2.upper}}}},
        {"projection_anchor_rule",two?"both_observed_endpoints":"start_observation"},
        {"compiled_source_sha256",Json::parse(native_e25_source_manifest)}};
}
int main(int argc,char** argv){try{need(argc==3&&std::string(argv[1])=="--development-only","usage: project_native_gait_force --development-only INPUT.json");
    need(std::numeric_limits<double>::is_iec559&&std::fegetround()==FE_TONEAREST,"unsupported arithmetic");
    const auto policy=read(NATIVE_E25_POLICY_PATH);need(sha(policy)==NATIVE_E25_POLICY_SHA256,"declaration changed; rebuild");const auto bytes=read(argv[2]);
    const auto norm_policy=read(NATIVE_E29_POLICY_PATH);need(sha(norm_policy)==NATIVE_E29_POLICY_SHA256,"norm declaration changed; rebuild");
    auto output=run(Json::parse(bytes),Json::parse(policy),Json::parse(norm_policy));output["input_sha256"]=sha(bytes);std::cout<<output.dump()<<'\n';return 0;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

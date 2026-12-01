// Read-only C6 prerequisite audit. Finite differences can DISPROVE membership
// in a frozen motion envelope; passing them cannot prove inter-sample bounds,
// sensor calibration, error coverage, estimator accuracy or control admission.
#include "support/native_qualification_adapter.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace q=native_qualification;
namespace {
using Json=nlohmann::json;
void need(bool yes,const char* why){if(!yes)throw std::runtime_error(why);}
q::Vec vector(const Json& row,const char* name){const auto& value=row.at(name);need(value.is_array()&&value.size()==3,"bad trace vector shape");
    q::Vec out;for(size_t k=0;k<3;++k){need(value[k].is_number(),"nonnumeric trace vector");out[k]=value[k].get<double>();need(std::isfinite(out[k]),"nonfinite trace vector");}return out;}
q::Mat matrix(const q::Vec& a){return q::matrix(q::product(q::product(q::axisQuaternion({0,0,1},a[2]),q::axisQuaternion({0,1,0},a[1])),q::axisQuaternion({1,0,0},a[0])));}
double componentMax(const q::Vec& a){return std::max({std::abs(a[0]),std::abs(a[1]),std::abs(a[2])});}
q::Vec difference(q::Vec a,q::Vec b,double dt){for(size_t k=0;k<3;++k)a[k]=(a[k]-b[k])/dt;return a;}
std::string hash(const std::string& bytes){std::array<unsigned char,32> value{};unsigned size{};
    need(EVP_Digest(bytes.data(),bytes.size(),value.data(),&size,EVP_sha256(),nullptr)==1&&size==32,"trace hash failed");
    std::ostringstream out;out<<std::hex<<std::setfill('0');for(auto x:value)out<<std::setw(2)<<unsigned(x);return out.str();}
Json audit(std::istream& in){
    need(std::string(NATIVE_DOMAIN_MODEL_SOURCE_SHA256)=="5adb63fcfed7cf85161beb51d0e3cd1b716bb8628f197d6b65689e3c19da0aa9",
         "frozen profile source changed; explicit domain review required");
    const auto model=q::candidate(false,true);std::string line;need(bool(std::getline(in,line)),"empty trace");const auto header=Json::parse(line);
    need(header.at("schema_version").is_number_unsigned()&&header.at("schema_version")==1&&header.at("dt_us").is_number_unsigned()&&
        header.at("kind")=="C5_plant_truth_not_native_packets"&&header.at("point_velocity_frame")=="body","unsupported trace header");
    const auto step=header.at("dt_us").get<uint64_t>();need(step>0,"zero trace timestep");
    uint64_t rows=0,last_time=0,last_sequence=0;std::optional<Json> previous;
    std::array<double,5> peaks{};std::array<uint64_t,5> violations{},worst_time{};
    const std::array<double,5> limits{model.geometry.planar_acceleration_bound_mps2,model.temporal.force_rate_mps3,
        model.temporal.gyro_rate_radps2,model.temporal.attitude_rate_radps,model.temporal.range_rate_mps};
    const auto range=[&](const Json& row){const auto r=matrix(vector(row,"rpy_rad"));
        const auto origin=q::rotate(r,model.geometry.sonar_origin_body),axis=q::rotate(r,{0,0,-1});
        need(axis[2]<0,"sonar ray is not downward");return (vector(row,"position_world_m")[2]+origin[2])/(-axis[2]);};
    while(std::getline(in,line)){
        need(!line.empty(),"empty trace row");const auto row=Json::parse(line);
        need(row.at("time_us").is_number_unsigned()&&row.at("sequence").is_number_unsigned(),"invalid trace identity type");
        const uint64_t time=row.at("time_us").get<uint64_t>(),sequence=row.at("sequence").get<uint64_t>();
        need(time&&sequence&&(!rows||(time>last_time&&time-last_time==step&&sequence>last_sequence)),"duplicate/reordered/nonuniform trace identity");
        for(const auto field:{"position_world_m","velocity_world_mps","rpy_rad","gyro_body_radps","specific_force_body_mps2"})(void)vector(row,field);
        need(row.at("imu_valid").is_boolean()&&row.at("imu_valid").get<bool>(),"trace lacks valid inertial truth");
        if(previous){const double dt=double(time-last_time)*1e-6;
            const auto acceleration=difference(vector(row,"velocity_world_mps"),vector(*previous,"velocity_world_mps"),dt);
            const auto jerk=difference(vector(row,"specific_force_body_mps2"),vector(*previous,"specific_force_body_mps2"),dt);
            const auto alpha=difference(vector(row,"gyro_body_radps"),vector(*previous,"gyro_body_radps"),dt);
            const auto a=matrix(vector(*previous,"rpy_rad")),b=matrix(vector(row,"rpy_rad"));double trace=0;
            for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k)trace+=a[k][i]*b[k][i];
            const double rate=std::acos(std::clamp((trace-1)*.5,-1.,1.))/dt;
            const std::array<double,5> values{std::max(std::abs(acceleration[0]),std::abs(acceleration[1])),componentMax(jerk),componentMax(alpha),rate,std::abs(range(row)-range(*previous))/dt};
            for(size_t k=0;k<5;++k){if(values[k]>peaks[k]){peaks[k]=values[k];worst_time[k]=time;}violations[k]+=values[k]>limits[k]+1e-9;}
        }
        ++rows;previous=row;last_time=time;last_sequence=sequence;
    }
    need(rows>=2,"insufficient trace rows");Json result{{"schema_version",1},{"kind","C6_necessary_domain_audit_only"},{"rows",rows},
        {"frozen_profile_revision",8},{"model_source_sha256",NATIVE_DOMAIN_MODEL_SOURCE_SHA256},{"observer_invoked",false},
        {"native_control_admitted",false},{"a_pass_is_not_domain_or_calibration_proof",true}};
    const std::array<const char*,5> names{"planar_component_acceleration_mps2","specific_force_component_rate_mps3","gyro_component_rate_radps2","attitude_rate_radps","sonar_range_rate_mps"};
    bool ruled_out=false;for(size_t k=0;k<5;++k){const bool direct_kinematics=k==0||k==3||k==4;
        result["premises"][names[k]]={{"declared_bound",limits[k]},{"direct_kinematic_disproof_check",direct_kinematics},
        {"finite_difference_peak",peaks[k]},{"violating_spans",violations[k]},{"worst_time_us",worst_time[k]}};
        ruled_out=ruled_out||(direct_kinematics&&violations[k]);}
    result["inertial_rates_are_signal_diagnostics_not_sensor_model_proofs"]=true;
    result["frozen_motion_domain_ruled_out"]=ruled_out;return result;
}
std::string fixture(double acceleration,double force_rate=0,double angular_rate=0){std::ostringstream out;
    out<<Json{{"schema_version",1},{"kind","C5_plant_truth_not_native_packets"},{"point_velocity_frame","body"},{"dt_us",5000}}.dump()<<'\n';
    for(unsigned k=1;k<=5;++k){const double t=k*.005;out<<Json{{"time_us",uint64_t(1000000+k*5000)},{"sequence",k},
        {"position_world_m",{0,0,.14}},{"velocity_world_mps",{acceleration*t,0,0}},{"rpy_rad",{0,0,angular_rate*t}},
        {"gyro_body_radps",{0,0,angular_rate}},{"specific_force_body_mps2",{force_rate*t,0,9.80665}},{"imu_valid",true}}.dump()<<'\n';}return out.str();}
void selfTest(){for(const auto& item:std::array<std::array<double,4>,5>{{{0,0,0,0},{.04,0,0,0},{.1,0,0,1},{0,3,0,0},{0,0,.2,1}}}){
        std::istringstream in(fixture(item[0],item[1],item[2]));const auto result=audit(in);need(result["frozen_motion_domain_ruled_out"]==bool(item[3]),"domain audit classification failed");}
    {std::istringstream in(fixture(0,3));const auto result=audit(in);need(result["premises"]["specific_force_component_rate_mps3"]["violating_spans"].get<unsigned>()>0,"inertial signal diagnostic was lost");}
    auto bad=fixture(0);const auto position=bad.find("1010000");need(position!=std::string::npos,"bad fixture");bad.replace(position,7,"1005000");
    bool rejected=false;try{std::istringstream in(bad);(void)audit(in);}catch(const std::exception&){rejected=true;}need(rejected,"duplicate timestamp accepted");
    for(unsigned variant=0;variant<7;++variant){
        std::istringstream original(fixture(0));std::string header,line;std::getline(original,header);std::getline(original,line);auto first=Json::parse(line);
        if(variant==0)first["velocity_world_mps"]=Json::array({0,0});
        if(variant==1)first["specific_force_body_mps2"][0]=nullptr;
        if(variant==2)first["imu_valid"]=false;
        if(variant==3)first["sequence"]=0;
        if(variant==4)first["velocity_world_mps"][0]="0";
        if(variant==5){auto h=Json::parse(header);h["dt_us"]=5000.5;header=h.dump();}
        if(variant==6){auto h=Json::parse(header);h["schema_version"]=2;header=h.dump();}
        std::ostringstream changed;changed<<header<<'\n'<<first.dump()<<'\n'<<original.rdbuf();
        bool failed=false;try{std::istringstream input(changed.str());(void)audit(input);}catch(const std::exception&){failed=true;}
        need(failed,"malformed trace accepted by domain audit");
    }
    std::cout<<"native_physics_domain_audit self-test passed; no observer/control admission\n";
}
}
int main(int argc,char** argv){try{if(argc==2&&std::string(argv[1])=="--self-test"){selfTest();return 0;}
    std::vector<std::filesystem::path> paths;
    if(argc==3&&std::string(argv[1])=="--prefix"){
        const std::filesystem::path prefix=argv[2];const auto directory=prefix.has_parent_path()?prefix.parent_path():std::filesystem::path{"."};
        for(const auto& entry:std::filesystem::directory_iterator(directory))
            if(entry.is_regular_file()&&entry.path().extension()==".jsonl"&&entry.path().filename().string().starts_with(prefix.filename().string()))paths.push_back(entry.path());
        std::sort(paths.begin(),paths.end());need(!paths.empty(),"no traces match the explicit prefix");
    }else{need(argc==2,"usage: audit_native_physics_domain TRACE.jsonl | --prefix PREFIX | --self-test");paths.emplace_back(argv[1]);}
    bool ruled_out=false;
    for(const auto& path:paths){std::ifstream file(path,std::ios::binary);need(bool(file),"trace cannot be opened");
        const std::string bytes((std::istreambuf_iterator<char>(file)),{});std::istringstream input(bytes);auto result=audit(input);
        result["trace_path"]=path.string();result["trace_sha256"]=hash(bytes);std::cout<<result.dump()<<'\n';
        ruled_out=ruled_out||result["frozen_motion_domain_ruled_out"].get<bool>();}
    return ruled_out?1:0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}

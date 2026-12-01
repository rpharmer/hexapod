// E22 test-local finite-window replay. No device I/O or runtime selection.
#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_force_exposure_flow.hpp"
#include "native_e22_source_manifest.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <cfenv>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
namespace n=practical_native;namespace e=n::experimental;using Json=nlohmann::json;
void require(bool value,const char* why){if(!value)throw std::runtime_error(why);}
std::string read(const std::string& filename){std::ifstream file(filename,std::ios::binary);require(bool(file),"cannot read input");std::ostringstream bytes;bytes<<file.rdbuf();return bytes.str();}
std::string sha(const std::string& bytes){std::array<unsigned char,32> value{};unsigned length{};
    require(EVP_Digest(bytes.data(),bytes.size(),value.data(),&length,EVP_sha256(),nullptr)==1&&length==32,"digest failed");
    std::ostringstream text;text<<std::hex<<std::setfill('0');for(auto x:value)text<<std::setw(2)<<unsigned(x);return text.str();}
template<size_t N>std::array<double,N> vector(const Json& value){require(value.is_array()&&value.size()==N,"vector dimension");std::array<double,N> result{};
    for(size_t j=0;j<N;++j){require(value[j].is_number(),"nonnumeric vector");result[j]=value[j].get<double>();require(std::isfinite(result[j]),"nonfinite vector");}return result;}
n::Hash hash(const std::string& text){require(text.size()==64,"hash dimension");n::Hash h{};for(size_t k=0;k<h.size();++k)h[k]=uint8_t(std::stoul(text.substr(2*k,2),nullptr,16));return h;}
n::NativeEstimatorModel model(const Json& spec){auto m=native_qualification::candidate(false,true);
    m.descriptor.profile_revision=m.temporal.profile_revision=m.geometry.profile_revision=m.inertial.profile_revision=1224;
    m.vertical.descriptor=m.descriptor;m.vertical.initial.profile_revision=1224;
    m.geometry.planar_acceleration_bound_mps2=spec.at("body_acceleration_bound_mps2");m.temporal.force_rate_mps3=spec.at("force_rate_bound_mps3");
    m.temporal.attitude_rate_radps=spec.at("attitude_rate_bound_radps");m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=spec.at("angular_acceleration_bound_radps2");
    m.temporal.range_rate_mps=spec.at("range_rate_bound_mps");
    require(m.temporal.force_base_error_mps2==spec.at("raw_force_error_mps2")&&m.temporal.gyro_base_error_radps==spec.at("raw_gyro_error_radps")&&
        m.temporal.attitude_base_error_rad==spec.at("attitude_error_rad")&&m.temporal.range_base_error_m==spec.at("range_error_m")&&
        m.geometry.flow_integral_error_rad[0]==spec.at("flow_integral_error_rad"),"base measurement errors changed");return m;}
n::HistorySample sample(const n::NativeEstimatorModel& m,const Json& point,size_t role){n::HistorySample s;auto& t=s.timing;const auto at=point.at("time_us").get<uint64_t>();
    t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[role];t.sequence=(at-1000000)/5000+1;t.earliest_end_us=t.latest_end_us=at;
    t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;t.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,
        hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
    if(role==0)s.values[0]=vector<1>(point.at("range"))[0];
    if(role==1){const auto force=vector<3>(point.at("force")),gyro=vector<3>(point.at("gyro"));for(size_t j=0;j<3;++j){s.values[j]=force[j];s.values[j+3]=gyro[j];}}
    if(role==2){const auto q=vector<4>(point.at("quaternion"));for(size_t j=0;j<4;++j)s.values[j]=q[j];}
    return s;
}
Json run(const Json& input,const Json& spec){require(input.size()==7&&input.at("kind")=="E22_changing_axis_exposure_measurements_not_qualification"&&
    input.at("profile_revision")==1224&&input.at("declaration_sha256")==NATIVE_E22_POLICY_SHA256,"measurement identity/schema");
    const auto m=model(spec);const auto& d=m.descriptor;
    const Json geometry{{"gravity_mps2",9.80665},{"imu_origin_body_m",m.inertial.imu_origin_body},{"sonar_origin_body_m",m.geometry.sonar_origin_body},
        {"camera_origin_body_m",m.geometry.camera_origin_body},{"body_from_imu_wxyz",m.geometry.body_from_imu},{"body_from_sonar_wxyz",m.geometry.body_from_sonar},
        {"body_from_camera_wxyz",m.geometry.body_from_camera},{"range_bias_m",m.geometry.range_bias_m}};
    require(input.at("geometry")==geometry,"source geometry mismatch");
    require(input.at("samples").size()==25&&input.at("exposures").size()==24&&input.at("flows").size()==6,"missing/extra input");
    std::map<uint64_t,Json> points;uint64_t expected=1000000;
    for(const auto& point:input.at("samples")){require(point.size()==5&&point.at("time_us")==expected,"sample chronology/schema");
        for(size_t role=0;role<3;++role)require(n::validSample(sample(m,point,role)),"invalid point sample");
        points.emplace(expected,point);expected+=5000;}
    e::ForceExposureContract c;c.descriptor=d;c.stream[0]=91;c.declaration_sha256=hash(NATIVE_E22_POLICY_SHA256);
    c.geometry_sha256=m.geometry.evidence.artifact_sha256;c.temporal_sha256=m.temporal.evidence.artifact_sha256;c.inertial_sha256=m.inertial.evidence.artifact_sha256;
    c.semantics=e::ForceExposureSemantics::UniformSensorAxisIntegral;c.units=e::ForceExposureUnits::MetresPerSecond;
    c.maximum_duration_us=10000;c.maximum_age_us=50000;c.integral_norm_error_mps=spec.at("force_integral_norm_error_mps");c.true_specific_force_norm_bound_mps2=spec.at("force_norm_bound_mps2");
    std::map<uint64_t,e::SpecificForceExposure> exposures;e::ForceExposureSession session(c,m);expected=1000000;
    for(const auto& row:input.at("exposures")){require(row.size()==3&&row.at("start_us")==expected&&row.at("end_us")==expected+5000,"exposure chronology/schema");
        e::SpecificForceExposure p;p.stream=c.stream;p.clock_domain=d.clock_domain;p.declaration_sha256=c.declaration_sha256;p.profile_revision=d.profile_revision;p.epoch=d.source_epoch;
        p.sequence=(expected-1000000)/5000+1;p.start_us=expected;p.end_us=expected+5000;p.received_us=p.end_us+2000;p.semantics=c.semantics;p.units=c.units;
        p.sensor_axis_integral_mps=vector<3>(row.at("sensor_axis_integral_mps"));
        require(session.process(p,sample(m,points.at(expected),2),p.received_us).available,"exposure source fault");exposures.emplace(expected,p);expected+=5000;}
    Json queries=Json::array();std::vector<double> costs;expected=1020000;
    for(const auto& row:input.at("flows")){const auto start_time=std::chrono::steady_clock::now();require(row.size()==2&&row.at("end_us")==expected,"flow chronology/schema");
        const uint64_t end=expected,start=end-20000,now=end+2000;
        auto flow=sample(m,points.at(end),3);flow.timing.integration_us=20000;flow.quality=100;const auto raw=vector<2>(row.at("raw"));for(size_t axis=0;axis<2;++axis)flow.values[axis]=raw[axis];
        e::ExposureMean identity;identity.available=true;identity.flow=flow.timing;identity.epoch=d.source_epoch;identity.geometry_sha256=c.geometry_sha256;identity.temporal_sha256=c.temporal_sha256;
        std::array<n::NativeEnclosure,2> angle{};for(size_t axis=0;axis<2;++axis){const double value=flow.values[axis]*.001;angle[axis]=n::geometry_detail::enclose(value,m.geometry.flow_integral_error_rad[axis]);}
        n::NativeVerticalMotion v;v.evidence=m.temporal.evidence;v.profile_revision=d.profile_revision;v.source_epoch=d.source_epoch;v.clock_domain=d.clock_domain;
        v.earliest_start_us=start;v.latest_end_us=now;const auto vertical=vector<2>(spec.at("vertical_velocity_interval_mps"));v.local_vertical_velocity_mps={vertical[0],vertical[1]};
        n::NativeExposureHeight h;h.evidence=v.evidence;h.profile_revision=d.profile_revision;h.source_epoch=d.source_epoch;h.clock_domain=d.clock_domain;h.geometry_sha256=c.geometry_sha256;
        h.earliest_start_us=start;h.latest_end_us=now;const auto height=vector<2>(spec.at("height_interval_m"));h.body_height_m={height[0],height[1]};
        std::vector<e::ForceExposureCell> cells;
        for(uint64_t cursor=start;cursor<end;cursor+=5000){e::ForceExposureCell cell;cell.exposure=exposures.at(cursor);
            cell.raw_start=sample(m,points.at(cursor),1);cell.raw_end=sample(m,points.at(cursor+5000),1);
            cell.attitude_start=sample(m,points.at(cursor),2);cell.attitude_end=sample(m,points.at(cursor+5000),2);
            const auto range=sample(m,points.at(1000000+((cursor-1000000)/100000)*100000),0);
            const std::array<n::HistorySample,4> support{range,cell.raw_start,cell.attitude_start,flow};
            cell.geometry=e::projectSharedBodyFlowSpan(d,support,d.source_epoch,now,cursor,cursor+5000,m.temporal,m.geometry,v,h);cells.push_back(cell);}
        const auto tail=n::projectNativeAcceleration(d,sample(m,points.at(end),1),sample(m,points.at(end),2),d.source_epoch,now,end,now,m.temporal,m.geometry,m.inertial);
        const auto out=e::solveForceExposureFlow(m,c,identity,angle,cells,std::span<const n::NativeAccelerationObservation>{&tail,1},now);
        Json query{{"now_us",now},{"available",out.available}};
        if(out.available){for(const auto& pair:std::array<std::pair<const char*,e::TransportedVelocity>,2>{{{"instantaneous",out.instantaneous},{"with_exposure",out.with_exposure}}}){
                Json intervals=Json::array();for(const auto x:pair.second.local_velocity_mps)intervals.push_back({x.lower,x.upper});query[pair.first]=intervals;}}
        queries.push_back(query);costs.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start_time).count());expected+=20000;}
    std::sort(costs.begin(),costs.end());return {{"kind","E22_changing_exposure_replay_not_qualification"},{"queries",queries},{"compute_p99_us",costs.back()},
        {"control_authority",false},{"native_qualified",false},{"uncertainty_qualified",false},{"hardware_io",false}};
}
unsigned negatives(const Json& input,const Json& spec){unsigned count=0;
    for(unsigned k=0;k<7;++k){auto bad=input;
        if(k==0)bad["profile_revision"]=1205;
        if(k==1)bad["samples"][1]["time_us"]=1000000;
        if(k==2)bad["exposures"][0]["end_us"]=1005001;
        if(k==3)bad["declaration_sha256"]=std::string(64,'0');
        if(k==4)bad["geometry"]["imu_origin_body_m"]=std::array<double,3>{};
        if(k==5)bad["reference_velocity"]=std::array<double,2>{};
        if(k==6)bad["flows"].erase(0);
        bool rejected=false;try{(void)run(bad,spec);}catch(const std::exception&){rejected=true;}require(rejected,"malformed source accepted");++count;
    }return count;
}
int main(int argc,char** argv){try{require(argc==2,"usage: replay_native_changing_exposure measurements.json");
    require(std::numeric_limits<double>::is_iec559&&std::fegetround()==FE_TONEAREST,"unsupported arithmetic");
    const auto policy=read(NATIVE_E22_POLICY_PATH);require(sha(policy)==NATIVE_E22_POLICY_SHA256,"policy changed; rebuild");const auto spec=Json::parse(policy);
    const auto bytes=read(argv[1]);const auto input=Json::parse(bytes);auto result=run(input,spec);result["measurement_sha256"]=sha(bytes);
    result["negative_replay_checks"]=negatives(input,spec);result["compiled_source_sha256"]=Json::parse(native_e22_source_manifest);
    std::cout<<result.dump()<<'\n';return 0;}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}

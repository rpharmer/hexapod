// Offline point-input replay. No truth input, force-span producer or device I/O.
#include "support/native_qualification_adapter.hpp"
#include "support/native_point_delayed.hpp"
#include "observation/experimental/native_integrated_pipeline.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <chrono>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
namespace n=practical_native;namespace e=n::experimental;namespace d=native_point_delayed;using J=nlohmann::json;
namespace {
void need(bool value,const char* why){if(!value)throw std::invalid_argument(why);}
std::string bytes(const std::string& name){std::ifstream f(name,std::ios::binary);need(bool(f),"missing input");return {(std::istreambuf_iterator<char>(f)),{}};}
std::string sha(const std::string& data){std::array<unsigned char,32> out{};unsigned length{};
    need(EVP_Digest(data.data(),data.size(),out.data(),&length,EVP_sha256(),nullptr)==1&&length==32,"SHA failed");
    std::ostringstream s;s<<std::hex<<std::setfill('0');for(auto x:out)s<<std::setw(2)<<unsigned(x);return s.str();}
double number(const J& v){need(v.is_number(),"expected number");const auto x=v.get<double>();need(std::isfinite(x)&&x>=0,"invalid model cap");return x;}
n::NativeEstimatorModel model(const J& contract,const std::string& digest){
    need(contract.at("schema_version")==1&&contract.at("kind")=="declared_point_input_delayed_development_not_physical_qualification"&&
        contract.at("control_authority")==false&&contract.at("physical_operations")==false&&contract.at("precise_force_span_observations")==false&&
        contract.at("fixed_latency_or_timing_qualified_for_physical_sensors")==false&&contract.at("measurement_errors_from_expanded_frozen_adapter")==true&&
        contract.at("current_width_gate_mps_unchanged")==.12,"unsupported contract/scope");
    auto m=native_qualification::candidate(false,true);const auto revision=contract.at("profile_revision").get<uint64_t>();need(revision!=0,"zero revision");
    m.descriptor.profile_revision=m.temporal.profile_revision=m.geometry.profile_revision=m.inertial.profile_revision=m.vertical.initial.profile_revision=revision;
    need(contract.at("source_epoch")==m.descriptor.source_epoch,"source epoch changed");
    m.vertical.initial.time_us=contract.at("initial_time_us");
    const auto interval=[](const J& j){need(j.is_array()&&j.size()==2&&j[0].is_number()&&j[1].is_number(),"invalid initial interval");
        n::NativeEnclosure x{j[0],j[1]};need(n::geometry_detail::valid(x),"nonfinite initial interval");return x;};
    m.vertical.initial.height_m=interval(contract.at("initial_height_m"));m.vertical.initial.vertical_speed_mps=interval(contract.at("initial_vertical_speed_mps"));
    const auto& b=contract.at("motion_bounds");m.temporal.attitude_rate_radps=number(b.at("attitude_rate_radps"));
    m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=number(b.at("angular_acceleration_radps2"));
    m.temporal.force_rate_mps3=number(b.at("force_rate_mps3"));m.temporal.range_rate_mps=number(b.at("range_rate_mps"));
    m.geometry.planar_acceleration_bound_mps2=number(b.at("body_component_acceleration_mps2"));
    n::Hash identity{};for(size_t k=0;k<32;++k)identity[k]=uint8_t(std::stoul(digest.substr(2*k,2),nullptr,16));
    for(auto& proof:m.descriptor.evidence)proof.artifact_sha256=identity;
    for(auto* proof:{&m.temporal.evidence,&m.geometry.evidence,&m.inertial.evidence,&m.inertial.gravity_evidence,&m.vertical.provider_evidence,&m.vertical.initial.evidence})proof->artifact_sha256=identity;
    m.vertical.descriptor=m.descriptor;m.vertical.geometry_sha256=m.geometry.evidence.artifact_sha256;m.vertical.temporal_sha256=m.temporal.evidence.artifact_sha256;m.vertical.inertial_sha256=m.inertial.evidence.artifact_sha256;
    return m;
}
n::HistorySample packet(const J& p,const n::NativeEstimatorModel& m){
    need(p.is_object()&&p.size()==10&&p.at("type")=="packet","unexpected packet schema");
    for(const auto key:{"sequence","earliest_end_us","latest_end_us","integration_us","quality","acquired_us","arrival_us"})
        need(p.at(key).is_number_unsigned(),"packet times/IDs must be unsigned integers");
    need(p.at("quality").get<uint64_t>()<=255&&p.at("integration_us").get<uint64_t>()<=40000,"packet integer narrowing");
    const std::array<std::string,4> roles{"sonar","imu_raw","imu_quaternion","flow"};const auto it=std::find(roles.begin(),roles.end(),p.at("role").get<std::string>());
    need(it!=roles.end(),"unknown role");const size_t role=size_t(it-roles.begin());n::HistorySample s;auto& t=s.timing;
    t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[role];t.sequence=p.at("sequence");t.earliest_end_us=p.at("earliest_end_us");t.latest_end_us=p.at("latest_end_us");
    t.integration_us=p.at("integration_us");t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
    t.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
    s.quality=p.at("quality");need(p.at("values").is_array()&&p.at("values").size()==6,"packet value dimensions");
    for(size_t k=0;k<6;++k){need(p.at("values")[k].is_number(),"nonnumeric packet");s.values[k]=p.at("values")[k];}
    const uint64_t actual=p.at("acquired_us"),arrival=p.at("arrival_us");
    need(actual>=t.earliest_end_us&&actual<=t.latest_end_us&&t.latest_end_us<=arrival&&n::validSample(s),"invalid packet acquisition/values");return s;
}
J intervals(const std::array<n::NativeEnclosure,2>& x){J a=J::array();for(const auto v:x)a.push_back({v.lower,v.upper});return a;}
J replay(const std::string& packet_bytes,const J& contract,const std::string& contract_sha){
    need(sha(packet_bytes)==contract.at("packets_sha256").get<std::string>(),"packet checksum mismatch");
    const auto m=model(contract,contract_sha);e::NativeIntegratedPipeline observer(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,{1000,true});
    std::istringstream input(packet_bytes);std::string line;need(bool(std::getline(input,line)),"missing header");const auto header=J::parse(line);
    need(header.at("kind")=="E1_synthetic_native_packets_not_qualification"&&header.at("schema_version")==2&&header.at("source_trace_sha256")==contract.at("source_trace_sha256")&&
        header.at("imu_sample_semantics")=="instantaneous_reconstructed_trajectory_not_physical_IMU"&&
        header.at("flow_semantics")=="negative_normalized_point_image_integral_20000us_not_physical_MTF_calibration"&&
        header.at("physical_calibration")==false&&header.at("control_admission")==false,"unsupported physical/measurement contract");
    const J geometry{{"body_from_camera_wxyz",m.geometry.body_from_camera},{"body_from_imu_wxyz",m.geometry.body_from_imu},{"body_from_sonar_wxyz",m.geometry.body_from_sonar},
        {"camera_origin_body_m",m.geometry.camera_origin_body},{"imu_origin_body_m",m.inertial.imu_origin_body},{"sonar_origin_body_m",m.geometry.sonar_origin_body},
        {"gravity_mps2",9.80665},{"range_bias_m",m.geometry.range_bias_m},{"raw_to_angular_integral",.001}};
    need(header.at("geometry")==geometry,"geometry changed");
    const size_t retained=contract.at("retained_flow_count");need(retained>=1&&retained<=32,"invalid history bound");
    std::vector<d::Endpoint> history;
    J queries=J::array();uint64_t last_arrival=0,packets=0,flow_count=0;size_t ready=0,history_ready=0;double endpoint_width=0,current_width=0,history_width=0;std::vector<double> costs;
    while(std::getline(input,line)){const auto row=J::parse(line);const auto s=packet(row,m);const uint64_t arrival=row.at("arrival_us");need(arrival>=last_arrival,"arrival reversal");last_arrival=arrival;++packets;
        const auto begin=std::chrono::steady_clock::now();const auto view=observer.process({s,m.descriptor.source_epoch},arrival,arrival);
        if(s.timing.role!=hexapod_bridge::timing::Role::Flow)continue;
        ++flow_count;const auto endpoint=d::solve(view.current_planar);J q{{"sequence",s.timing.sequence},{"analysis_time_us",arrival},
            {"logical_replay_availability_us",arrival},{"estimate_earliest_us",s.timing.earliest_end_us},{"estimate_latest_us",s.timing.latest_end_us},
            {"original_flow",row},{"available",endpoint.available},{"current_available",view.current_planar.available},
            {"source_fault",view.observations.vertical.status==n::VerticalStatus::SourceFault},{"span_error",unsigned(view.span_error)}};
        if(endpoint.available){++ready;q["endpoint_velocity_mps"]=intervals(endpoint.velocity_mps);q["current_velocity_mps"]=intervals(view.current_planar.local_velocity_mps);
            q["after_increment_mps"]=intervals(view.current_planar.algebra_budget.after);
            for(size_t k=0;k<2;++k){endpoint_width=std::max(endpoint_width,endpoint.velocity_mps[k].upper-endpoint.velocity_mps[k].lower);
                current_width=std::max(current_width,view.current_planar.local_velocity_mps[k].upper-view.current_planar.local_velocity_mps[k].lower);}}
        // Retain original independent endpoints, not repeatedly narrowed
        // summaries. The same global body acceleration cap bridges time.
        history.push_back(endpoint);if(history.size()>retained)history.erase(history.begin());
        const auto combined=d::intersectHistory(history,m.geometry.planar_acceleration_bound_mps2);
        q["history_available"]=combined.available;q["history_sequences"]=J::array();
        for(const auto& old:history)q["history_sequences"].push_back(old.original_flow.sequence);
        if(combined.available){++history_ready;q["history_endpoint_velocity_mps"]=intervals(combined.velocity_mps);
            for(const auto x:combined.velocity_mps)history_width=std::max(history_width,x.upper-x.lower);}
        queries.push_back(q);costs.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count());
    }
    need(packets==contract.at("packet_count")&&flow_count==contract.at("flow_count"),"truncated packet/query schedule");
    std::sort(costs.begin(),costs.end());return {{"schema_version",1},{"kind","declared_point_delayed_replay_not_native_qualification"},{"contract_sha256",contract_sha},
        {"angular_model",{{"attitude_base_error_rad",m.temporal.attitude_base_error_rad},{"reference_angle_error_rad",m.geometry.reference_angle_error_rad},
            {"imu_mount_angle_error_rad",m.geometry.imu_mount_angle_error_rad},{"camera_mount_angle_error_rad",m.geometry.camera_mount_angle_error_rad},
            {"attitude_rate_radps",m.temporal.attitude_rate_radps},{"imu_origin_body_m",m.inertial.imu_origin_body},{"imu_origin_error_m",m.inertial.imu_origin_error_m},
            {"camera_origin_body_m",m.geometry.camera_origin_body},{"camera_origin_error_m",m.geometry.camera_origin_error_m},
            {"body_from_imu_wxyz",m.geometry.body_from_imu},{"body_from_camera_wxyz",m.geometry.body_from_camera},
            {"accelerometer_bias_sensor",m.inertial.accelerometer_bias_sensor},{"bias_norm_error_mps2",m.inertial.bias_norm_error_mps2},
            {"gravity_magnitude_mps2",{m.inertial.gravity_magnitude_mps2.lower,m.inertial.gravity_magnitude_mps2.upper}}}},
        {"packets_sha256",sha(packet_bytes)},{"source_trace_sha256",contract.at("source_trace_sha256")},{"queries",queries},{"packets",packets},{"flow_queries",flow_count},
        {"available",ready},{"unavailable",flow_count-ready},{"history_available",history_ready},{"max_history_endpoint_full_width_mps",history_width},
        {"retained_flow_count",retained},{"max_endpoint_full_width_mps",endpoint_width},{"max_current_full_width_mps",current_width},
        {"point_analysis_compute_p99_us",costs.at(size_t(.99*double(costs.size()-1)))},{"precise_force_span_observations",false},{"truth_read",false},
        {"physical_input_contract_satisfied",false},{"timing_is_logical_replay_not_measured_deadline",true},{"native_qualified",false},{"control_authority",false}};
}
void selfTest(){
    e::TransportedVelocity p;p.available=p.algebra_budget.available=true;p.error=e::TransportError::None;p.at_us=1032000;
    auto& f=p.original_flow;f.clock_domain[0]=1;f.stream[0]=2;f.sequence=1;f.earliest_end_us=1029500;f.latest_end_us=1030000;f.integration_us=20000;
    f.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;f.role=hexapod_bridge::timing::Role::Flow;
    p.algebra_budget.matrix={n::NativeEnclosure{.02,.02},{0,0},{0,0},{.02,.02}};p.algebra_budget.angle={n::NativeEnclosure{.002,.002},{-.004,-.004}};
    p.algebra_budget.after={n::NativeEnclosure{-.03,.04},{-.05,.06}};p.local_velocity_mps={n::NativeEnclosure{.07,.14},{-.25,-.14}};
    const auto out=d::solve(p);need(out.available&&out.estimate_earliest_us==1029500&&out.estimate_latest_us==1030000&&out.analysis_us==1032000,"endpoint timing lost");
    need(out.velocity_mps[0].lower<=.1&&out.velocity_mps[0].upper>=.1&&out.velocity_mps[1].lower<=-.2&&out.velocity_mps[1].upper>=-.2,"endpoint algebra failed");
    auto past=out;past.estimate_earliest_us-=20000;past.estimate_latest_us-=20000;past.analysis_us-=20000;
    past.original_flow.earliest_end_us=past.estimate_earliest_us;past.original_flow.latest_end_us=past.estimate_latest_us;
    auto latest=out;latest.original_flow.sequence=2;latest.velocity_mps={n::NativeEnclosure{-1,1},{-1,1}};
    const std::array<d::Endpoint,2> history{past,latest};const auto combined=d::intersectHistory(history,1);
    need(combined.available&&combined.velocity_mps[0].lower<.08&&combined.velocity_mps[0].upper>.12&&combined.velocity_mps[0].upper<.121,"history acceleration/time uncertainty lost");
    auto wrong=history;wrong[0].original_flow.stream[0]++;need(!d::intersectHistory(wrong,1).available,"cross-stream history accepted");
    need(!d::intersectHistory(history,-1).available,"negative acceleration bound accepted");
    unsigned rejected=0;
    for(unsigned k=0;k<8;++k){auto bad=p;if(k==0)bad.available=false;if(k==1)bad.algebra_budget.available=false;
        if(k==2)bad.original_flow.basis=hexapod_bridge::timing::Basis::HostChunkReceipt;
        if(k==3)bad.original_flow.integration_us=0;
        if(k==4)bad.at_us=1029000;
        if(k==5)bad.algebra_budget.matrix[3]={0,0};
        if(k==6)bad.algebra_budget.motion[0]={NAN,NAN};
        if(k==7)bad.at_us=1100000;
        need(!d::solve(bad).available,"bad endpoint proof accepted");++rejected;}
    std::cout<<J{{"endpoint_unit_passed",true},{"negative_controls",rejected},{"control_authority",false}}.dump()<<'\n';
}
}
int main(int argc,char** argv){try{
    if(argc==2&&std::string(argv[1])=="--self-test"){selfTest();return 0;}
    need(argc==7&&std::string(argv[1])=="--packets"&&std::string(argv[3])=="--contract"&&std::string(argv[5])=="--motion-declaration",
        "usage: replay_native_point_delayed --self-test | --packets FILE --contract FILE --motion-declaration FILE");
    const auto contract_bytes=bytes(argv[4]);const auto contract=J::parse(contract_bytes);const auto declaration_bytes=bytes(argv[6]);
    need(sha(declaration_bytes)==contract.at("motion_declaration_sha256").get<std::string>(),"motion declaration checksum mismatch");
    const auto declaration=J::parse(declaration_bytes);need(declaration.at("source_trace_sha256")==contract.at("source_trace_sha256"),"motion source mismatch");
    const auto& b=declaration.at("continuous_reference_bounds");const auto& c=contract.at("motion_bounds");
    need(c.at("attitude_rate_radps")==b.at("attitude_rate_radps")&&c.at("angular_acceleration_radps2")==b.at("gyro_rate_radps2")&&
        c.at("force_rate_mps3")==b.at("force_rate_mps3")&&c.at("range_rate_mps")==b.at("range_rate_mps")&&
        c.at("body_component_acceleration_mps2")==b.at("planar_component_acceleration_mps2"),"declared motion cap changed");
    auto report=replay(bytes(argv[2]),contract,sha(contract_bytes));report["motion_declaration_sha256"]=sha(declaration_bytes);
    std::cout<<std::setprecision(17)<<report.dump()<<'\n';return 0;
}catch(const std::exception& ex){std::cerr<<ex.what()<<'\n';return 1;}}

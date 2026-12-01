// D3 negative-control experiment: actual existing observer on independent
// gait packets with EXPLICIT new full-span development motion premises.
// Reference truth is read only by this scorer and never passed to the observer.
#include "support/native_qualification_adapter.hpp"
#include "observation/experimental/native_integrated_pipeline.hpp"
#include "observation/experimental/native_geometry_counterfactual.hpp"
#include "support/native_rotation_graph.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <sstream>

namespace n=practical_native;
namespace {
using Json=nlohmann::json;
void need(bool b,const char* why){if(!b)throw std::runtime_error(why);}
std::string read(const std::filesystem::path& p){std::ifstream in(p,std::ios::binary);need(bool(in),"missing input");return {(std::istreambuf_iterator<char>(in)),{}};}
std::string hash(const std::string& bytes){std::array<unsigned char,32> d{};unsigned size{};
    need(EVP_Digest(bytes.data(),bytes.size(),d.data(),&size,EVP_sha256(),nullptr)==1&&size==32,"SHA256 failed");
    std::ostringstream o;o<<std::hex<<std::setfill('0');for(auto x:d)o<<std::setw(2)<<unsigned(x);return o.str();}
n::Hash hashBytes(const std::string& text){need(text.size()==64,"invalid digest");n::Hash b{};for(size_t k=0;k<32;++k)b[k]=uint8_t(std::stoul(text.substr(2*k,2),nullptr,16));return b;}
double number(const Json& o,const char* key){need(o.at(key).is_number(),"nonnumeric setting");const double x=o.at(key).get<double>();need(std::isfinite(x)&&x>=0,"invalid setting");return x;}
// Diagnostic counterfactuals only. Replacing one box by its midpoint is NOT a
// physical bound, sensor improvement, independent variance or scored estimate.
double counterfactualWidth(n::experimental::IntegratedFlowBudget budget,unsigned frozen){
    namespace e=n::experimental;using I=n::NativeEnclosure;
    const auto point=[](I x){const double c=e::exposure_detail::center(x);return I{c,c};};
    if(frozen==1)for(auto& x:budget.matrix)x=point(x);
    if(frozen==2)for(auto& x:budget.offset)x=point(x);
    if(frozen==3)for(auto& x:budget.motion)x=point(x);
    if(frozen==4)for(auto& x:budget.after)x=point(x);
    const auto& A=budget.matrix;const auto determinant=A[0]*A[3]-A[1]*A[2];
    need(n::geometry_detail::valid(determinant)&&!(determinant.lower<=0&&determinant.upper>=0),"counterfactual matrix domain");
    std::array<I,2> b{};for(size_t k=0;k<2;++k)b[k]=budget.angle[k]-budget.offset[k]+budget.motion[k];
    std::array<I,2> x{(A[3]*b[0]-A[1]*b[1])/determinant,(A[0]*b[1]-A[2]*b[0])/determinant};
    x=e::exposure_detail::contractLinearSystem(A,b,x);double width=0;
    for(size_t k=0;k<2;++k){x[k]=x[k]+budget.after[k];need(n::geometry_detail::valid(x[k]),"invalid counterfactual interval");width=std::max(width,x[k].upper-x[k].lower);}return width;
}
Json coupledState(const n::experimental::CoupledBodyMotionIntegral& p){
    const auto box=[](auto values){Json result=Json::array();for(const auto x:values)result.push_back({x.lower,x.upper});return result;};
    Json nodes=Json::array(),edges=Json::array();
    for(size_t k=0;k<=p.count;++k){const auto at=k==p.count?p.equation.original_flow.latest_end_us:p.original_geometry[k].body.equation.start_us;
        nodes.push_back({{"time_us",at},{"body",box(p.body_increment[k])},{"IMU",box(p.imu_increment[k])},{"lever",box(p.lever_velocity[k])}});}
    for(size_t k=0;k<p.count;++k){const auto& g=p.original_geometry[k].body.equation;const auto dt=n::experimental::exposure_detail::seconds(g.end_us-g.start_us);
        std::array<n::NativeEnclosure,2> a{},b{},i{};
        for(size_t axis=0;axis<2;++axis){a[axis]=n::experimental::exposure_detail::intersect(p.original_acceleration[k].body_premise.acceleration_local_mps2[axis],{-p.original_body_acceleration_cap_mps2,p.original_body_acceleration_cap_mps2});
            b[axis]=a[axis]*dt;i[axis]=p.original_acceleration[k].imu_acceleration_mps2[axis]*dt;
            if(p.original_impulses)i[axis]=n::experimental::exposure_detail::intersect(i[axis],(*p.original_impulses)[k].delta_velocity_mps[axis]);}
        edges.push_back({{"dt_s",{dt.lower,dt.upper}},{"body_a",box(a)},{"body_delta",box(b)},{"IMU_delta",box(i)},{"A",box(g.matrix_rad_per_m)}});}
    return {{"nodes",nodes},{"edges",edges}};
}
Json horizonFrame(const n::experimental::CoupledBodyMotionIntegral& p,const n::experimental::TransportedVelocity& solved,const n::NativeEstimatorModel& model){
    namespace e=n::experimental;using I=n::NativeEnclosure;
    const auto box=[](auto values){Json result=Json::array();for(const auto x:values)result.push_back({x.lower,x.upper});return result;};
    auto data=coupledState(p);const auto& budget=solved.algebra_budget;const auto& A=budget.matrix;
    const auto det=A[0]*A[3]-A[1]*A[2];std::array<I,2> rhs{};
    for(size_t k=0;k<2;++k)rhs[k]=budget.angle[k]-budget.offset[k]+budget.motion[k];
    std::array<I,2> endpoint{(A[3]*rhs[0]-A[1]*rhs[1])/det,(A[0]*rhs[1]-A[2]*rhs[0])/det};
    endpoint=e::exposure_detail::contractLinearSystem(A,rhs,endpoint);
    Json support=Json::array();std::map<std::pair<unsigned,uint64_t>,Json> unique;
    const auto retain=[&](const auto& stamp){Json row{{"role",unsigned(stamp.role)},{"stream",stamp.stream},{"sequence",stamp.sequence},
        {"earliest_end_us",stamp.earliest_end_us},{"latest_end_us",stamp.latest_end_us}};
        const auto key=std::pair{unsigned(stamp.role),stamp.sequence};const auto [where,added]=unique.emplace(key,row);
        need(added||where->second==row,"conflicting original support identity in horizon dump");};
    for(size_t k=0;k<p.count;++k){for(const auto& s:p.original_geometry[k].body.original_support)retain(s);
        for(const auto& s:p.original_acceleration[k].body_premise.evidence)retain(s);}
    for(size_t k=0;k<=p.count;++k)for(const auto& s:p.original_levers[k].source.evidence)retain(s);
    for(const auto& [key,value]:unique)support.push_back(value);
    data["kind"]="E8_exposure";data["sequence"]=p.equation.original_flow.sequence;
    data["earliest_end_us"]=p.equation.original_flow.earliest_end_us;data["latest_end_us"]=p.equation.original_flow.latest_end_us;
    data["integration_us"]=p.equation.original_flow.integration_us;data["evaluated_us"]=p.equation.evaluated_us;
    data["angle"]=box(budget.angle);data["offset"]=box(budget.offset);data["body_endpoint"]=box(endpoint);
    data["motion"]=box(budget.motion);data["after"]=box(budget.after);data["current_velocity"]=box(solved.local_velocity_mps);
    data["support"]=support;data["profile_revision"]=model.descriptor.profile_revision;data["epoch"]=p.equation.epoch;
    data["clock_domain"]=p.equation.original_flow.clock_domain;data["geometry_sha256"]=p.equation.geometry_sha256;
    data["temporal_sha256"]=p.equation.temporal_sha256;data["inertial_sha256"]=p.equation.inertial_sha256;return data;
}
n::NativeEstimatorModel model(const Json& h,const Json& policy,uint64_t first){
    const auto period=policy.at("raw_and_attitude_period_us").get<uint64_t>();
    need((period==10000&&policy.at("profile_revision")==1002)||(period==5000&&policy.at("profile_revision")==1003),"unsupported cadence/profile pair");
    if(period==5000)need(h.at("schema_version")==2&&h.at("kind")=="E1_synthetic_native_packets_not_qualification"&&
        h.at("raw_and_attitude_period_us")==period,"200 Hz input schema/cadence mismatch");
    auto m=native_qualification::candidate(false,true);const auto revision=policy.at("profile_revision").get<uint64_t>();
    auto& d=m.descriptor;auto& t=m.temporal;auto& g=m.geometry;auto& i=m.inertial;auto& v=m.vertical;auto& init=v.initial;
    const auto identity=hashBytes(hash(h.dump()+policy.dump()));d.profile_revision=t.profile_revision=g.profile_revision=i.profile_revision=init.profile_revision=revision;
    for(auto& e:d.evidence)e.artifact_sha256=identity;
    for(auto* e:{&t.evidence,&g.evidence,&g.flat_horizontal_plane,&g.flow_calibration,&i.evidence,&i.gravity_evidence,&v.provider_evidence,&init.evidence})e->artifact_sha256=identity;
    const auto& b=h.at("development_motion_envelope");t.force_rate_mps3=number(b,"force_rate_mps3");t.gyro_rate_radps2=i.angular_acceleration_bound_radps2=number(b,"gyro_rate_radps2");
    t.attitude_rate_radps=number(b,"attitude_rate_radps");t.range_rate_mps=number(b,"range_rate_mps");g.planar_acceleration_bound_mps2=number(b,"planar_component_acceleration_mps2");
    t.force_base_error_mps2=number(policy,"force_base_error_mps2");t.gyro_base_error_radps=number(policy,"gyro_base_error_radps");
    t.attitude_base_error_rad=number(policy,"attitude_base_error_rad");t.range_base_error_m=number(policy,"range_base_error_m");
    v.descriptor=d;v.geometry_sha256=g.evidence.artifact_sha256;v.temporal_sha256=t.evidence.artifact_sha256;v.inertial_sha256=i.evidence.artifact_sha256;
    init.time_us=first;init.height_m={policy.at("initial_height_m")[0].get<double>(),policy.at("initial_height_m")[1].get<double>()};
    init.vertical_speed_mps={policy.at("initial_vertical_speed_mps")[0].get<double>(),policy.at("initial_vertical_speed_mps")[1].get<double>()};
    // The rest is the retained declared synthetic geometry/error model. Check
    // every locked quantity rather than silently using different JSON values.
    need(policy.at("flow_integral_error_rad")==Json(g.flow_integral_error_rad)&&number(policy,"mount_angle_error_rad")==g.imu_mount_angle_error_rad&&
        number(policy,"origin_error_m")==g.camera_origin_error_m&&number(policy,"range_bias_error_m")==g.range_bias_error_m&&
        number(policy,"accelerometer_bias_norm_error_mps2")==i.bias_norm_error_mps2,"development policy/model error mismatch");
    need(number(policy,"mount_angle_error_rad")==g.sonar_mount_angle_error_rad&&number(policy,"mount_angle_error_rad")==g.camera_mount_angle_error_rad&&
        number(policy,"mount_angle_error_rad")==g.reference_angle_error_rad&&number(policy,"origin_error_m")==g.sonar_origin_error_m&&
        number(policy,"origin_error_m")==i.imu_origin_error_m&&policy.at("gravity_interval_mps2")==Json::array({i.gravity_magnitude_mps2.lower,i.gravity_magnitude_mps2.upper})&&
        policy.at("fast_observation_max_age_us")==50000&&policy.at("range_max_age_us")==150000&&policy.at("flow_exposure_us")==20000&&
        policy.at("range_period_us")==100000&&policy.at("flow_period_us")==20000&&
        policy.at("delivery_delay_us")==2000&&policy.at("acquisition_uncertainty_us")==0,"unsupported development contract values");
    const auto& geometry=h.at("geometry");
    need(geometry.at("imu_origin_body_m")==Json(i.imu_origin_body)&&geometry.at("sonar_origin_body_m")==Json(g.sonar_origin_body)&&
        geometry.at("camera_origin_body_m")==Json(g.camera_origin_body)&&geometry.at("body_from_imu_wxyz")==Json(g.body_from_imu)&&
        geometry.at("body_from_sonar_wxyz")==Json(g.body_from_sonar)&&geometry.at("body_from_camera_wxyz")==Json(g.body_from_camera)&&
        geometry.at("range_bias_m")==g.range_bias_m&&geometry.at("raw_to_angular_integral")==.001,"packet/model geometry mismatch");
    return m;
}
n::NativeEstimatorModel sourceClosureModel(const n::NativeEstimatorModel& original,const Json& closure,const std::string& identity_text,uint64_t revision){
    need(revision&&revision!=original.descriptor.profile_revision,"source declaration requires a new profile identity");
    for(const auto* key:{"reference_raw_position_and_quaternion_C2_verified","normalized_reference_C2_verified",
            "all_instantaneous_sensor_numeric_budgets_pass","flow_quadrature_error_certified","full_packet_motion_contract_certified","zero_injected_noise_point_source_only"})
        need(closure.at(key).is_boolean()&&closure.at(key).get<bool>(),"incomplete source closure proof");
    for(const auto* key:{"control_admission","physical_operations","runtime_selection_changed","original_limits_changed","reference_is_unrecorded_physical_truth"})
        need(closure.at(key).is_boolean()&&!closure.at(key).get<bool>(),"invalid source closure scope");
    need(closure.at("numeric_witness_scoring").at("all_numeric_witnesses_pass")==true&&
        closure.at("numeric_witness_scoring").at("misses").empty()&&
        closure.at("numeric_witness_scoring").at("witnesses_used_to_form_enclosures")==false,"source witnesses failed/used as constraints");
    need(closure.at("reference")=="exact_rational_Hermite_integer_us_knots_shared_binary64_endpoint_datums_normalized_quaternion","unsupported continuous source definition");
    auto m=original;const auto identity=hashBytes(hash(identity_text));
    const auto& b=closure.at("continuous_reference_bounds");
    m.temporal.force_rate_mps3=number(b,"force_rate_mps3");
    m.temporal.gyro_rate_radps2=m.inertial.angular_acceleration_bound_radps2=number(b,"gyro_rate_radps2");
    m.temporal.attitude_rate_radps=number(b,"attitude_rate_radps");m.temporal.range_rate_mps=number(b,"range_rate_mps");
    m.geometry.planar_acceleration_bound_mps2=number(b,"planar_component_acceleration_mps2");
    m.descriptor.profile_revision=m.geometry.profile_revision=m.temporal.profile_revision=m.inertial.profile_revision=m.vertical.initial.profile_revision=revision;
    for(auto& e:m.descriptor.evidence)e.artifact_sha256=identity;
    for(auto* e:{&m.geometry.evidence,&m.geometry.flat_horizontal_plane,&m.geometry.flow_calibration,&m.inertial.evidence,&m.inertial.gravity_evidence,
                &m.temporal.evidence,&m.vertical.provider_evidence,&m.vertical.initial.evidence})e->artifact_sha256=identity;
    m.vertical.descriptor=m.descriptor;m.vertical.geometry_sha256=identity;m.vertical.temporal_sha256=identity;m.vertical.inertial_sha256=identity;
    return m;
}
Json validateSourceReport(const std::filesystem::path& report_path,const Json& h,const std::string& packet_bytes,const std::string& truth_bytes){
    const auto policy_bytes=read(NATIVE_SOURCE_CLOSURE_POLICY_PATH);
    need(hash(policy_bytes)==NATIVE_SOURCE_CLOSURE_POLICY_SHA256,"source closure declaration changed after configure");
    const auto policy=Json::parse(policy_bytes);const auto bytes=read(report_path);const auto closure=Json::parse(bytes);
    bool approved=false;for(const auto& entry:policy.at("approved_source_reports"))approved=approved||
        (entry.at("source_trace_sha256")==h.at("source_trace_sha256")&&entry.at("report_sha256")==hash(bytes));
    need(approved,"source report is not pinned by the explicit development declaration");
    need(closure.at("kind")=="E12c_continuous_source_and_numeric_residual_not_qualification"&&closure.at("schema_version")==1&&
        closure.at("source_trace_sha256")==h.at("source_trace_sha256")&&closure.at("unchanged_policy_sha256")==NATIVE_GAIT_FAST_DEVELOPMENT_POLICY_SHA256,
        "source closure policy/source mismatch");
    const auto& witnesses=closure.at("numeric_witness_scoring");
    need(witnesses.at("packets_sha256")==hash(packet_bytes)&&witnesses.at("truth_sha256")==hash(truth_bytes),"source closure witness inputs mismatch");
    return closure;
}
double composedSourceAcceleration(const Json& closure,const Json& position){
    need(position.at("kind")=="E12_independent_position_enclosure_not_qualification"&&position.at("schema_version")==1&&
        position.at("position_arithmetic_enclosure_verified")==true&&position.at("coefficient_formation_verified")==true&&
        position.at("control_admission")==false&&position.at("physical_operations")==false,"invalid position source proof");
    for(const auto* key:{"source_trace_sha256","forward_source_sha256","generator_source_sha256"})
        need(position.at(key)==closure.at(key),"source proof composition identity mismatch");
    // For the SAME u and actual coefficients: |a_ref| <= |a_float|+|a_ref-a_float|.
    // Use the pre-time numerical error, not a fitted endpoint/sample error.
    const double bound=std::nextafter(number(position,"planar_evaluated_acceleration_mps2")+
        number(closure.at("numerical_residual_norm_bounds"),"acceleration"),std::numeric_limits<double>::infinity());
    need(std::isfinite(bound)&&bound>=0,"source proof composition overflow");return bound;
}
Json referenceMotionBounds(const Json& closure,const Json& motion){
    need(motion.at("kind")=="E14_exact_reference_motion_enclosure_not_qualification"&&motion.at("schema_version")==1&&
        motion.at("reference")==closure.at("reference"),"invalid exact reference motion proof");
    for(const auto* key:{"source_trace_sha256","forward_source_sha256","generator_source_sha256","export_payload_sha256"})
        need(motion.at(key)==closure.at(key),"reference motion proof identity mismatch");
    for(const auto* key:{"exact_reference_coefficients_enclosed_directly","normalized_reference_C2_verified",
            "all_noncommuting_lever_derivative_terms_retained","numeric_packet_budgets_reused_without_widening"})
        need(motion.at(key)==true,"incomplete reference motion proof");
    for(const auto* key:{"control_admission","physical_operations","runtime_selection_changed","physical_motion_qualified",
            "original_model_bound","per_window_truth_fitted_bounds","witnesses_used_to_form_enclosures","observer_invoked"})
        need(motion.at(key)==false,"invalid reference motion proof scope");
    need(number(motion,"minimum_raw_quaternion_norm")>.5&&motion.at("segment_count")==closure.at("segment_count"),
        "incomplete reference motion domain");
    auto result=closure.at("continuous_reference_bounds");
    for(const auto* key:{"force_rate_mps3","gyro_rate_radps2","attitude_rate_radps","range_rate_mps","planar_component_acceleration_mps2"})
        result[key]=std::min(number(result,key),number(motion.at("continuous_reference_bounds"),key));
    return result;
}
Json replay(const std::filesystem::path& packets,const std::filesystem::path& truth,const Json& policy,bool integrated,bool constrained,bool contracted,bool reuse_same_time,bool fine,bool multiple,bool imu_point,bool recenter,bool shared_gyro,bool shared_height,bool coupled_motion,bool integrated_impulse,uint64_t analysis_period,const std::optional<std::filesystem::path>& dump,const std::optional<std::filesystem::path>& horizon_dump,bool exact_geometry,const std::optional<std::filesystem::path>& source_report,const std::optional<std::filesystem::path>& position_report,const std::optional<std::filesystem::path>& motion_report,const std::optional<std::filesystem::path>& rotation_dump){
    const auto bytes=read(packets),reference_bytes=read(truth);std::istringstream input(bytes),reference(reference_bytes);std::string line;
    const auto imu_period_us=policy.at("raw_and_attitude_period_us").get<uint64_t>();const bool fast=imu_period_us==5000;
    need(bool(std::getline(input,line)),"empty packet input");const auto h=Json::parse(line);
    need(h.at("kind")== (fast?"E1_synthetic_native_packets_not_qualification":"D2_synthetic_native_packets_not_qualification")&&h.at("schema_version")==unsigned(fast?2:1),"unsupported packet schema/rate mismatch");
    need(bool(std::getline(reference,line)),"empty reference input");const auto th=Json::parse(line);
    need(th.at("kind")== (fast?"E1_reference_truth_never_an_observer_input":"D2_reference_truth_never_an_observer_input")&&th.at("schema_version")==h.at("schema_version")&&th.at("source_trace_sha256")==h.at("source_trace_sha256")&&
        th.at("development_motion_envelope")==h.at("development_motion_envelope"),"packet/truth identity mismatch");
    if(fast)need(th.at("raw_and_attitude_period_us")==h.at("raw_and_attitude_period_us"),"truth cadence mismatch");
    std::map<uint64_t,Json> truth_by_time;while(std::getline(reference,line)){const auto row=Json::parse(line);need(truth_by_time.emplace(row.at("time_us").get<uint64_t>(),row).second,"duplicate truth time");}
    need(!truth_by_time.empty(),"no truth rows");const auto original_model=model(h,policy,truth_by_time.begin()->first);auto m=original_model;
    Json source_closure,position_composition,motion_composition;
    if(source_report){source_closure=validateSourceReport(*source_report,h,bytes,reference_bytes);
        const auto source_policy_bytes=read(NATIVE_SOURCE_CLOSURE_POLICY_PATH);
        auto revised=Json::parse(source_policy_bytes).at("profile_revision_200Hz").get<uint64_t>();
        auto effective=source_closure;std::string extra_identity;
        if(position_report){const auto composition_policy=read(NATIVE_SOURCE_COMPOSED_POLICY_PATH);
            need(hash(composition_policy)==NATIVE_SOURCE_COMPOSED_POLICY_SHA256,"composed source policy changed after configure");
            const auto position_bytes=read(*position_report);const auto position=Json::parse(position_bytes);bool approved=false;
            const auto declaration=Json::parse(composition_policy);
            for(const auto& entry:declaration.at("approved_position_reports"))approved=approved||
                (entry.at("source_trace_sha256")==h.at("source_trace_sha256")&&entry.at("position_report_sha256")==hash(position_bytes));
            need(approved,"position source report is not pinned by the composition declaration");
            const auto bound=composedSourceAcceleration(source_closure,position);
            effective["continuous_reference_bounds"]["planar_component_acceleration_mps2"]=std::min(bound,number(source_closure.at("continuous_reference_bounds"),"planar_component_acceleration_mps2"));
            revised=declaration.at("profile_revision_200Hz").get<uint64_t>();extra_identity=composition_policy+position_bytes;
            position_composition={{"policy_sha256",NATIVE_SOURCE_COMPOSED_POLICY_SHA256},{"position_report_sha256",hash(position_bytes)},
                {"composed_planar_acceleration_mps2",bound},{"rule",declaration.at("rule")},{"original_model_bound",false}};}
        if(motion_report){const auto motion_policy_bytes=read(NATIVE_REFERENCE_MOTION_POLICY_PATH);
            need(hash(motion_policy_bytes)==NATIVE_REFERENCE_MOTION_POLICY_SHA256,"reference motion policy changed after configure");
            const auto declaration=Json::parse(motion_policy_bytes);const auto motion_bytes=read(*motion_report);const auto motion=Json::parse(motion_bytes);
            need(declaration.at("purpose")=="development_not_qualification"&&declaration.at("control_admission")==false&&
                declaration.at("physical_operations")==false,"invalid reference motion declaration scope");
            bool approved=false;for(const auto& entry:declaration.at("approved_motion_reports"))approved=approved||
                (entry.at("source_trace_sha256")==h.at("source_trace_sha256")&&entry.at("motion_report_sha256")==hash(motion_bytes));
            need(approved,"reference motion report is not pinned by declaration");
            need(motion.at("source_closure_report_sha256")==hash(read(*source_report))&&
                motion.at("source_declaration_sha256")==NATIVE_SOURCE_CLOSURE_POLICY_SHA256,"reference motion closure mismatch");
            effective["continuous_reference_bounds"]=referenceMotionBounds(effective,motion);
            revised=declaration.at("profile_revision_200Hz").get<uint64_t>();extra_identity+=motion_policy_bytes+motion_bytes;
            motion_composition={{"policy_sha256",NATIVE_REFERENCE_MOTION_POLICY_SHA256},{"motion_report_sha256",hash(motion_bytes)},
                {"effective_bounds",effective.at("continuous_reference_bounds")},{"original_model_bound",false}};}
        m=sourceClosureModel(original_model,effective,Json(original_model.geometry.evidence.artifact_sha256).dump()+source_policy_bytes+read(*source_report)+extra_identity,revised);}
    if(exact_geometry){const auto policy_bytes=read(NATIVE_GEOMETRY_COUNTERFACTUAL_POLICY_PATH);
        need(hash(policy_bytes)==NATIVE_GEOMETRY_COUNTERFACTUAL_POLICY_SHA256,"geometry counterfactual policy changed after configure");
        const auto optimistic=Json::parse(policy_bytes);
        const auto revised=optimistic.at(fast?"profile_revision_200Hz":"profile_revision_100Hz").get<uint64_t>();
        const auto identity=hashBytes(hash(Json(original_model.geometry.evidence.artifact_sha256).dump()+policy_bytes));
        const auto hypothesis=n::experimental::exactRigidGeometryCounterfactual(original_model,revised,identity);
        need(hypothesis.has_value(),"cannot create separately identified optimistic geometry model");m=hypothesis->model;}
    std::unique_ptr<n::NativeEstimatorPipeline> observer;
    std::unique_ptr<n::experimental::NativeIntegratedPipeline> candidate;
    if(integrated)candidate=std::make_unique<n::experimental::NativeIntegratedPipeline>(m,
        constrained?n::experimental::IntegratedVerticalStrategy::RangeRateIntersection:n::experimental::IntegratedVerticalStrategy::JointSet,constrained,reuse_same_time,contracted,
        n::experimental::IntegratedSpanPolicy{fine?1000U:5000U,multiple,imu_point,recenter,shared_gyro,shared_height,coupled_motion,integrated_impulse});
    else observer=std::make_unique<n::NativeEstimatorPipeline>(m);
    n::experimental::IntegratedEstimatorView integrated_output;
    std::unique_ptr<n::experimental::CoupledBodyMotionIntegral> audit;std::array<n::NativeEnclosure,2> audit_motion{};double audit_width=-1;
    std::ofstream horizon;uint64_t horizon_sequence=0,horizon_frames=0;
    if(horizon_dump){need(!std::filesystem::exists(*horizon_dump),"refusing to overwrite horizon dump");horizon.open(*horizon_dump,std::ios::binary);need(bool(horizon),"cannot open horizon dump");
        Json header{{"schema_version",1},{"kind","E8_chronological_exposures_linear_relaxation_not_qualification"},{"packets_sha256",hash(bytes)},
            {"candidate_contract_sha256",integrated_impulse?NATIVE_COUPLED_IMPULSE_POLICY_SHA256:NATIVE_COUPLED_MOTION_POLICY_SHA256},
            {"source_trace_sha256",h.at("source_trace_sha256")},{"profile_revision",m.descriptor.profile_revision},{"epoch",m.descriptor.source_epoch},
            {"clock_domain",m.descriptor.clock_domain},{"streams",m.descriptor.streams},{"geometry_sha256",m.geometry.evidence.artifact_sha256},
            {"temporal_sha256",m.temporal.evidence.artifact_sha256},{"inertial_sha256",m.inertial.evidence.artifact_sha256},
            {"coordinate_frame","same_local_gravity_frame"},{"truth_passed_to_dump",false},{"qualification_admitted",false},{"physical_operations",false},
            {"shared_calibration_variables_explicit",false},{"per_sample_errors_assumed_constant",false}};
        if(exact_geometry){header["geometry_counterfactual"]="exact-rigid";header["geometry_counterfactual_policy_sha256"]=NATIVE_GEOMETRY_COUNTERFACTUAL_POLICY_SHA256;
            header["original_input_profile_revision"]=original_model.descriptor.profile_revision;header["original_model_bound"]=false;}
        horizon<<header.dump()<<'\n';}
    std::ofstream rotation;Json rotation_pending;uint64_t rotation_frames=0;
    native_rotation_graph::Sources recorded_inputs;
    if(rotation_dump){need(m.descriptor.profile_revision==1205&&!std::filesystem::exists(*rotation_dump),"rotation graph requires new path and exact reference profile 1205");
        need(hash(read(NATIVE_ROTATION_GRAPH_POLICY_PATH))==NATIVE_ROTATION_GRAPH_POLICY_SHA256,"rotation graph policy changed after configure");
        rotation.open(*rotation_dump,std::ios::binary);need(bool(rotation),"cannot open rotation graph");
        Json header{{"kind","E16_shared_rotation_motion_graph_not_qualification"},{"schema_version",1},
            {"graph_policy_sha256",NATIVE_ROTATION_GRAPH_POLICY_SHA256},{"packets_sha256",hash(bytes)},
            {"candidate_contract_sha256",NATIVE_COUPLED_IMPULSE_POLICY_SHA256},{"source_trace_sha256",h.at("source_trace_sha256")},
            {"profile_revision",m.descriptor.profile_revision},{"epoch",m.descriptor.source_epoch},{"clock_domain",m.descriptor.clock_domain},
            {"streams",m.descriptor.streams},{"geometry_sha256",m.geometry.evidence.artifact_sha256},{"temporal_sha256",m.temporal.evidence.artifact_sha256},
            {"inertial_sha256",m.inertial.evidence.artifact_sha256},{"coordinate_frame","same_local_gravity_frame"},
            {"source_closure_sha256",hash(read(*source_report))},{"position_proof_sha256",hash(read(*position_report))},{"motion_proof_sha256",hash(read(*motion_report))},
            {"analysis_period_us",analysis_period},{"acquisition_uncertainty_us",0},{"truth_passed_to_dump",false},
            {"qualification_admitted",false},{"physical_operations",false},{"per_sample_errors_assumed_constant",false},
            {"all_continuous_time_nonlinear_constraints_represented",false},{"original_model_bound",false}};
        rotation<<header.dump()<<'\n';}
    if(dump||horizon_dump||rotation_dump)candidate->setCoupledMotionAudit([&](const auto& p,const auto& offset,const auto& solved){double width=0;
        for(const auto h:solved.algebra_budget.motion)width=std::max(width,h.upper-h.lower);
        if(dump&&width>audit_width){audit=std::make_unique<n::experimental::CoupledBodyMotionIntegral>(p);audit_motion=solved.algebra_budget.motion;audit_width=width;}
        if(horizon_dump&&p.equation.original_flow.sequence!=horizon_sequence){need(p.equation.original_flow.sequence>horizon_sequence,"horizon sequence reversed");
            horizon<<horizonFrame(p,solved,m).dump()<<'\n';need(bool(horizon),"horizon write failed");horizon_sequence=p.equation.original_flow.sequence;++horizon_frames;}
        if(rotation_dump){rotation_pending=horizonFrame(p,solved,m);
            rotation_pending["integrated_camera_matrix"]=native_rotation_graph::boxes(solved.algebra_budget.matrix);
            native_rotation_graph::enrich(rotation_pending,p,offset,m,recorded_inputs);}});
    std::vector<double> operation_costs,group_costs;double group_compute=0;uint64_t cache_reuses=0;
    const auto evaluate=[&](const n::async::Input& input,uint64_t host,uint64_t now){
        const auto begin=std::chrono::steady_clock::now();n::NativeEstimatorView value;
        if(integrated){integrated_output=candidate->process(input,host,now);value=integrated_output.observations;cache_reuses+=integrated_output.reused_same_time_evaluation;}
        else value=observer->process(input,host,now);
        const double cost=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();operation_costs.push_back(cost);group_compute+=cost;return value;};
    std::array<uint64_t,4> sequences{},source_times{};uint64_t last=0,group=0,queries=0,vertical_ready=0,original_joint_ready=0,flow_queries=0,flow_ready=0,vertical_misses=0,flow_misses=0,common_queries=0,common_ready=0,packets_processed=0;
    double common_h_width=0;
    size_t max_original_supports=0,max_premises=0;
    uint64_t point_ready=0,independent_body_ready=0;double max_point_width=0,max_independent_body_width=0;
    uint64_t shared_ready=0;double max_shared_offset_width=0,max_direct_offset_width=0;
    uint64_t coupled_ready=0;size_t max_contracted_body_nodes=0;double max_old_motion_width=0,max_coupled_motion_width=0;
    uint64_t inertial_edges=0,redundant_inertial_edges=0;double max_inertial_body_width_ratio=0;
    std::array<double,5> counterfactual_max_width{};uint64_t budget_queries=0;
    double max_h_width=0,max_v_width=0;n::experimental::IntegratedEstimatorView::SpanWidths widths{};
    std::vector<double> costs;std::map<unsigned,uint64_t> vertical_status,flow_status,span_status;
    n::NativeEstimatorView output;bool group_flow=false;
    Json source_queries=Json::array();
    const auto score=[&](){if(!group)return;const auto found=truth_by_time.find(group);need(found!=truth_by_time.end(),"missing score reference");const auto& row=found->second;
        // Keep ALL source admissions and their cost; only numerical analysis
        // is deferred. No latest-cache resampling or synthetic measurements.
        if((group-truth_by_time.begin()->first)%analysis_period!=0){need(!group_flow,"flow off analysis grid");return;}
        if(!row.at("analysis_reference_available").get<bool>()){group_compute=0;return;}
        const auto now=group+2000;const auto begin=std::chrono::steady_clock::now();
        output=evaluate({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        costs.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count());++queries;
        group_costs.push_back(group_compute);group_compute=0;
        ++vertical_status[unsigned(output.vertical.status)];++flow_status[integrated?unsigned(integrated_output.current_planar.error):unsigned(output.flow.error)];
        if(integrated){++span_status[unsigned(integrated_output.span_error)];const auto& w=integrated_output.span_widths;
            if(shared_gyro){shared_ready+=integrated_output.shared_offset_available;
                if(coupled_motion){coupled_ready+=integrated_output.coupled_motion_available;max_contracted_body_nodes=std::max(max_contracted_body_nodes,integrated_output.contracted_body_nodes);
                    if(group_flow){inertial_edges+=integrated_output.inertial_edge_axes;redundant_inertial_edges+=integrated_output.redundant_inertial_edge_axes;
                        max_inertial_body_width_ratio=std::max(max_inertial_body_width_ratio,integrated_output.max_inertial_over_body_delta_width);}
                    if(group_flow)for(size_t k=0;k<2;++k){const auto a=integrated_output.original_motion_integral_rad[k],b=integrated_output.coupled_motion_integral_rad[k];
                        max_old_motion_width=std::max(max_old_motion_width,a.upper-a.lower);max_coupled_motion_width=std::max(max_coupled_motion_width,b.upper-b.lower);}}
                if(group_flow&&integrated_output.current_planar.available&&integrated_output.current_planar.algebra_budget.available){++budget_queries;
                    for(unsigned k=0;k<5;++k)counterfactual_max_width[k]=std::max(counterfactual_max_width[k],counterfactualWidth(integrated_output.current_planar.algebra_budget,k));}
                if(group_flow)for(size_t k=0;k<2;++k){const auto a=integrated_output.shared_offset_integral_rad[k],b=integrated_output.direct_offset_integral_rad[k];
                    max_shared_offset_width=std::max(max_shared_offset_width,a.upper-a.lower);max_direct_offset_width=std::max(max_direct_offset_width,b.upper-b.lower);}}
            if(imu_point){point_ready+=integrated_output.imu_point_velocity.available;independent_body_ready+=integrated_output.independent_body_constraint.available;
                if(group_flow)for(size_t k=0;k<2;++k){if(integrated_output.imu_point_velocity.available){const auto x=integrated_output.imu_point_velocity.local_velocity_mps[k];max_point_width=std::max(max_point_width,x.upper-x.lower);}
                    if(integrated_output.independent_body_constraint.available){const auto x=integrated_output.independent_body_constraint.local_velocity_mps[k];max_independent_body_width=std::max(max_independent_body_width,x.upper-x.lower);}}}
            max_original_supports=std::max(max_original_supports,integrated_output.original_acceleration_support_count);
            max_premises=std::max(max_premises,integrated_output.acceleration_premise_count);
            widths.planar_acceleration_mps2=std::max(widths.planar_acceleration_mps2,w.planar_acceleration_mps2);
            widths.camera_matrix_per_m=std::max(widths.camera_matrix_per_m,w.camera_matrix_per_m);
            widths.camera_offset_radps=std::max(widths.camera_offset_radps,w.camera_offset_radps);
            widths.height_m=std::max(widths.height_m,w.height_m);widths.vertical_velocity_mps=std::max(widths.vertical_velocity_mps,w.vertical_velocity_mps);}
        original_joint_ready+=output.vertical.available;
        if(constrained?integrated_output.selected_vertical_available:output.vertical.available){++vertical_ready;const auto interval=constrained?integrated_output.selected_vertical_state[0]:output.vertical.state[0];max_h_width=std::max(max_h_width,interval.upper-interval.lower);
            const double height=row.at("analysis_position_world_m")[2].get<double>();vertical_misses+=height<interval.lower||height>interval.upper;}
        if((group-truth_by_time.begin()->first)%10000==0){++common_queries;
            if(constrained?integrated_output.selected_vertical_available:output.vertical.available){++common_ready;
                const auto interval=constrained?integrated_output.selected_vertical_state[0]:output.vertical.state[0];common_h_width=std::max(common_h_width,interval.upper-interval.lower);}}
        if(group_flow){++flow_queries;if(integrated?integrated_output.current_planar.available:output.flow.available){++flow_ready;for(size_t k=0;k<2;++k){const auto interval=integrated?integrated_output.current_planar.local_velocity_mps[k]:output.flow.enclosure[k+1];
                    max_v_width=std::max(max_v_width,interval.upper-interval.lower);const double velocity=row.at(integrated?"analysis_velocity_world_mps":"mean_velocity_world_mps")[k].get<double>();flow_misses+=velocity<interval.lower||velocity>interval.upper;}}}
        if(source_report){Json query{{"analysis_time_us",now},{"flow_exposure",group_flow},
                {"height_available",integrated_output.selected_vertical_available},{"velocity_available",group_flow&&integrated_output.current_planar.available}};
            if(integrated_output.selected_vertical_available){const auto h=integrated_output.selected_vertical_state[0];query["height_m"]={h.lower,h.upper};}
            if(group_flow&&integrated_output.current_planar.available){Json v=Json::array();for(const auto x:integrated_output.current_planar.local_velocity_mps)v.push_back({x.lower,x.upper});query["local_velocity_mps"]=v;}
            source_queries.push_back(query);}
        if(rotation_dump&&group_flow){need(!rotation_pending.is_null()&&rotation_pending.at("evaluated_us")==now&&
                integrated_output.current_planar.available&&rotation_pending.at("sequence")==integrated_output.current_planar.original_flow.sequence,
                "missing/unavailable rotation graph at original scored query");
            rotation_pending["current_velocity"]=native_rotation_graph::boxes(integrated_output.current_planar.local_velocity_mps);
            rotation<<rotation_pending.dump()<<'\n';need(bool(rotation),"rotation graph write failed");++rotation_frames;}
    };
    while(std::getline(input,line)){const auto row=Json::parse(line);
        ++packets_processed;
        need(row.at("acquired_us").is_number_unsigned()&&row.at("integration_us").is_number_unsigned()&&row.at("integration_us").get<uint64_t>()<=40000&&
            row.at("quality").is_number_unsigned()&&row.at("quality").get<uint64_t>()<=255,"invalid packet integer types/ranges");
        const auto time=row.at("acquired_us").get<uint64_t>();
        if(group&&time!=group){score();group_flow=false;}group=time;
        need(time>=last&&row.at("arrival_us")==time+2000&&row.at("earliest_end_us")==time&&row.at("latest_end_us")==time,"unsupported packet timing");last=time;
        const std::array<std::string,4> names{"sonar","imu_raw","imu_quaternion","flow"};const auto match=std::find(names.begin(),names.end(),row.at("role").get<std::string>());
        need(match!=names.end(),"invalid packet role");const size_t role=size_t(match-names.begin());n::HistorySample sample;
        need(row.at("sequence").is_number_unsigned()&&row.at("sequence").get<uint64_t>()>sequences[role],"duplicate/reordered source sequence");
        sequences[role]=sample.timing.sequence=row.at("sequence").get<uint64_t>();sample.timing.earliest_end_us=sample.timing.latest_end_us=time;
        if(source_times[role])need(time-source_times[role]==std::array<uint64_t,4>{100000,imu_period_us,imu_period_us,20000}[role],"unexpected source cadence");
        source_times[role]=time;
        sample.timing.clock_domain=m.descriptor.clock_domain;sample.timing.stream=m.descriptor.streams[role];sample.timing.integration_us=row.at("integration_us").get<uint64_t>();
        sample.timing.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
        sample.timing.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;sample.quality=row.at("quality").get<uint8_t>();
        const auto& values=row.at("values");need(values.is_array()&&values.size()==6,"invalid packet payload shape");
        for(size_t k=0;k<6;++k){need(values[k].is_number(),"nonnumeric measurement");sample.values[k]=values[k].get<double>();need(std::isfinite(sample.values[k]),"nonfinite measurement");}
        need(n::validSample(sample),"generator emitted an invalid native sample");
        if(rotation_dump)need(recorded_inputs.emplace(std::pair{unsigned(sample.timing.role),sample.timing.sequence},sample).second,"duplicate rotation graph source");
        output=evaluate({sample,m.descriptor.source_epoch},time+2000,time+2000);group_flow=group_flow||role==3;
    }score();need(queries>0,"no scored queries");std::sort(costs.begin(),costs.end());std::sort(operation_costs.begin(),operation_costs.end());std::sort(group_costs.begin(),group_costs.end());
    Json report{{"kind",integrated?"D4_sensor_proof_integrated_candidate_development_not_qualification":"D3_global_motion_bounds_negative_control_not_qualification"},{"packets",packets.string()},
        {"candidate",integrated_impulse?"integrated-coupled-impulse":(coupled_motion?"integrated-coupled-motion":(shared_height?"integrated-shared-height":(shared_gyro?"integrated-shared-gyro":(recenter?"integrated-imu-recentered":(imu_point?"integrated-imu-point":(multiple?"integrated-local":(fine?"integrated-fine":(contracted?"integrated-contracted":(constrained?"integrated-constrained":(integrated?"integrated":"baseline"))))))))))},{"velocity_semantics",integrated?"current_at_analysis_time":"exposure_mean"},
        {"numerical_partition_us",fine?1000:5000},{"max_original_acceleration_supports",max_original_supports},{"max_acceleration_premises",max_premises},
        {"vertical_semantics",constrained?"range_rate_intersection_outer_bounds":"joint_vertical_set"},{"original_joint_vertical_ready",original_joint_ready},
        {"packets_sha256",hash(bytes)},{"truth_sha256",hash(reference_bytes)},{"contract_sha256",fast?NATIVE_GAIT_FAST_DEVELOPMENT_POLICY_SHA256:NATIVE_GAIT_DEVELOPMENT_POLICY_SHA256},
        {"raw_and_attitude_period_us",imu_period_us},{"common_100Hz_queries",common_queries},{"common_100Hz_vertical_ready",common_ready},{"common_100Hz_max_height_full_width_m",common_h_width},
        {"analysis_period_us",analysis_period},{"analysis_schedule_sha256",NATIVE_REPLAY_SCHEDULE_POLICY_SHA256},{"source_packets_processed",packets_processed},
        {"source_trace_sha256",h.at("source_trace_sha256")},{"queries",queries},{"vertical_ready",vertical_ready},{"flow_queries",flow_queries},{"flow_ready",flow_ready},
        {"vertical_containment_misses",vertical_misses},{"flow_component_containment_misses",flow_misses},
        {"max_height_full_width_m",max_h_width},
        {"tick_compute_p99_us",costs[size_t(.99*double(costs.size()-1))]},{"vertical_status_counts",vertical_status},{"flow_error_counts",flow_status},
        {"all_queries_available",vertical_ready==queries&&flow_ready==flow_queries},{"truth_passed_to_observer",false},
        {"same_time_cache_enabled",integrated&&reuse_same_time},{"same_time_cache_reuses",cache_reuses},
        {"compute_scope","all_estimator_calls_excluding_JSON_decode_queue_and_physical_latency"},
        {"estimator_operation_p99_us",operation_costs[size_t(.99*double(operation_costs.size()-1))]},
        {"estimator_group_p99_us",group_costs[size_t(.99*double(group_costs.size()-1))]},
        {"estimator_group_mean_us",std::accumulate(group_costs.begin(),group_costs.end(),0.)/double(group_costs.size())},
        {"estimator_all_operations_us",std::accumulate(operation_costs.begin(),operation_costs.end(),0.)},
        {"source_duration_s",double(last-truth_by_time.begin()->first)*1e-6},
        {"qualification_admitted",false},{"physical_operations",false},{"production_default_changed",false}};
    report[integrated?"max_current_velocity_full_width_mps":"max_mean_velocity_full_width_mps"]=max_v_width;
    if(imu_point){report["IMU_point_ready_queries"]=point_ready;report["independent_body_ready_queries"]=independent_body_ready;
        report["max_IMU_point_full_width_at_flow_queries_mps"]=max_point_width;report["max_independent_body_full_width_at_flow_queries_mps"]=max_independent_body_width;
        report["IMU_point_reference_containment_scored"]=false;report["scored_velocity_point"]="chassis_after_explicit_point_transform_and_mandatory_intersection";}
    if(shared_gyro){report["shared_offset_ready_queries"]=shared_ready;report["max_shared_offset_integral_full_width_rad"]=max_shared_offset_width;report["max_direct_offset_integral_full_width_rad"]=max_direct_offset_width;report["scored_velocity_point"]="body_origin_with_mandatory_original_constraint";
        report["diagnostic_counterfactuals"]={{"policy_sha256",NATIVE_FLOW_BUDGET_POLICY_SHA256},{"physical_or_qualified_bounds",false},{"fed_back_to_observer",false},{"uses_reference_truth",false},{"before_mandatory_final_body_intersection",true},
            {"queries",budget_queries},{"max_velocity_full_width_mps_order",{"original_algebra","matrix_midpoint","offset_midpoint","motion_midpoint","post_exposure_midpoint"}},{"max_velocity_full_width_mps",counterfactual_max_width}};}
    if(coupled_motion){report["coupled_motion_ready_queries"]=coupled_ready;report["max_contracted_body_nodes"]=max_contracted_body_nodes;report["max_original_motion_integral_full_width_rad"]=max_old_motion_width;report["max_coupled_motion_integral_full_width_rad"]=max_coupled_motion_width;report["coupled_consistency_passes"]=16;
        report["inertial_edge_axes_at_flow_queries"]=inertial_edges;report["inertial_edges_enclosing_body_lever_increment_box"]=redundant_inertial_edges;report["max_inertial_over_body_increment_width_ratio"]=max_inertial_body_width_ratio;report["edge_redundancy_is_interval_relaxation_not_global_observability_proof"]=true;}
    if(integrated){report["geometry_span_error_counts"]=span_status;report["candidate_contract_sha256"]=integrated_impulse?NATIVE_COUPLED_IMPULSE_POLICY_SHA256:(coupled_motion?NATIVE_COUPLED_MOTION_POLICY_SHA256:(shared_height?NATIVE_SHARED_HEIGHT_POLICY_SHA256:(shared_gyro?NATIVE_SHARED_GYRO_POLICY_SHA256:(recenter?NATIVE_IMU_RECENTERED_POLICY_SHA256:(imu_point?NATIVE_IMU_POINT_POLICY_SHA256:(fine?NATIVE_LOCAL_DEVELOPMENT_POLICY_SHA256:(contracted?NATIVE_CONTRACTED_DEVELOPMENT_POLICY_SHA256:(constrained?NATIVE_CONSTRAINED_DEVELOPMENT_POLICY_SHA256:NATIVE_INTEGRATED_DEVELOPMENT_POLICY_SHA256))))))));
        report["span_width_diagnostics"]={{"semantics","maxima_not_additive_independent_variances"},{"planar_acceleration_mps2",widths.planar_acceleration_mps2},
            {"camera_matrix_per_m",widths.camera_matrix_per_m},{"camera_offset_radps",widths.camera_offset_radps},{"height_m",widths.height_m},{"vertical_velocity_mps",widths.vertical_velocity_mps}};}
    if(dump){need(bool(audit),"no valid coupled graph available to dump");const auto& p=*audit;
        const auto box=[](auto values){Json result=Json::array();for(const auto x:values)result.push_back({x.lower,x.upper});return result;};
        Json nodes=Json::array(),edges=Json::array();
        for(size_t k=0;k<=p.count;++k){const auto at=k==p.count?p.equation.original_flow.latest_end_us:p.original_geometry[k].body.equation.start_us;
            nodes.push_back({{"time_us",at},{"body",box(p.body_increment[k])},{"IMU",box(p.imu_increment[k])},{"lever",box(p.lever_velocity[k])}});}
        for(size_t k=0;k<p.count;++k){const auto& g=p.original_geometry[k].body.equation;const auto dt=n::experimental::exposure_detail::seconds(g.end_us-g.start_us);
            std::array<n::NativeEnclosure,2> body_a{},body_delta{},imu_delta{};
            for(size_t axis=0;axis<2;++axis){body_a[axis]=n::experimental::exposure_detail::intersect(p.original_acceleration[k].body_premise.acceleration_local_mps2[axis],{-p.original_body_acceleration_cap_mps2,p.original_body_acceleration_cap_mps2});
                body_delta[axis]=body_a[axis]*dt;imu_delta[axis]=p.original_acceleration[k].imu_acceleration_mps2[axis]*dt;
                if(p.original_impulses)imu_delta[axis]=n::experimental::exposure_detail::intersect(imu_delta[axis],(*p.original_impulses)[k].delta_velocity_mps[axis]);}
            edges.push_back({{"dt_s",{dt.lower,dt.upper}},{"body_a",box(body_a)},{"body_delta",box(body_delta)},{"IMU_delta",box(imu_delta)},{"A",box(g.matrix_rad_per_m)}});}
        Json data{{"schema_version",1},{"kind","E7_coupled_increment_linear_relaxation_not_qualification"},{"packets_sha256",hash(bytes)},
            {"candidate_contract_sha256",integrated_impulse?NATIVE_COUPLED_IMPULSE_POLICY_SHA256:NATIVE_COUPLED_MOTION_POLICY_SHA256},
            {"source_trace_sha256",h.at("source_trace_sha256")},{"original_flow_sequence",p.equation.original_flow.sequence},
            {"original_flow_earliest_end_us",p.equation.original_flow.earliest_end_us},{"original_flow_latest_end_us",p.equation.original_flow.latest_end_us},
            {"acquisition_uncertainty_us",p.equation.original_flow.latest_end_us-p.equation.original_flow.earliest_end_us},
            {"nodes",nodes},{"edges",edges},{"selected_body_motion_integral",box(audit_motion)},
            {"selection_rule","first_maximum_retained_motion_integral_width_no_reference_truth"},{"truth_passed_to_dump",false},
            {"all_continuous_time_nonlinear_constraints_represented",false},{"qualification_admitted",false},{"physical_operations",false}};
        need(!std::filesystem::exists(*dump),"refusing to overwrite graph dump");const auto output=data.dump(2)+"\n";std::ofstream file(*dump,std::ios::binary);need(bool(file),"cannot create graph dump");file<<output;need(bool(file),"graph dump write failed");
        report["coupled_graph_dump"]=dump->string();report["coupled_graph_dump_sha256"]=hash(output);report["compute_includes_enabled_audit_copy"]=true;}
    if(horizon_dump){horizon.flush();need(bool(horizon)&&horizon_frames>0,"incomplete/empty horizon dump");horizon.close();
        report["horizon_dump"]=horizon_dump->string();report["horizon_dump_sha256"]=hash(read(*horizon_dump));report["horizon_frames"]=horizon_frames;
        report["compute_includes_enabled_audit_serialization"]=true;}
    if(rotation_dump){need(rotation_frames==flow_queries&&rotation_frames>0,"rotation graph omitted original flow queries");
        rotation<<Json{{"kind","E16_complete"},{"frames",rotation_frames},{"original_flow_queries",flow_queries},{"all_original_queries_available",flow_ready==flow_queries}}.dump()<<'\n';
        rotation.flush();need(bool(rotation),"rotation graph flush failed");rotation.close();
        report["rotation_graph_dump"]=rotation_dump->string();report["rotation_graph_dump_sha256"]=hash(read(*rotation_dump));
        report["compute_includes_enabled_rotation_graph_export"]=true;}
    if(exact_geometry)report["geometry_counterfactual"]={{"mode","exact-rigid"},{"policy_sha256",NATIVE_GEOMETRY_COUNTERFACTUAL_POLICY_SHA256},
        {"model_profile_revision",m.descriptor.profile_revision},{"original_input_profile_revision",original_model.descriptor.profile_revision},
        {"original_model_bound",false},{"physical_or_qualified_bounds",false},{"uses_reference_truth",false},
        {"guaranteed_upper_bound_on_shared_parameter_solver_gain",false}};
    if(source_report)report["continuous_source_declaration"]={{"policy_sha256",NATIVE_SOURCE_CLOSURE_POLICY_SHA256},
        {"source_report_sha256",hash(read(*source_report))},{"model_profile_revision",m.descriptor.profile_revision},
        {"original_input_profile_revision",original_model.descriptor.profile_revision},{"original_model_bound",false},
        {"original_measurement_errors_and_geometry_preserved",true},{"control_admission",false},{"physical_motion_qualified",false},
        {"exact_reference_interval_scored",false},{"queries",source_queries}};
    if(position_report)report["continuous_source_declaration"]["position_composition"]=position_composition;
    if(motion_report)report["continuous_source_declaration"]["reference_motion"]=motion_composition;
    return report;
}
void selfTest(const Json& policy){const auto original=native_qualification::candidate(false,true);const auto& g=original.geometry;const auto& i=original.inertial;
    Json h{{"development_motion_envelope",{{"force_rate_mps3",2.5},{"gyro_rate_radps2",.2},{"attitude_rate_radps",.15},{"range_rate_mps",.05},{"planar_component_acceleration_mps2",.05}}},
        {"geometry",{{"imu_origin_body_m",i.imu_origin_body},{"sonar_origin_body_m",g.sonar_origin_body},{"camera_origin_body_m",g.camera_origin_body},
            {"body_from_imu_wxyz",g.body_from_imu},{"body_from_sonar_wxyz",g.body_from_sonar},{"body_from_camera_wxyz",g.body_from_camera},{"range_bias_m",g.range_bias_m},{"raw_to_angular_integral",.001}}}};
    const auto period=policy.at("raw_and_attitude_period_us").get<uint64_t>();
    if(period==5000){h["schema_version"]=2;h["kind"]="E1_synthetic_native_packets_not_qualification";h["raw_and_attitude_period_us"]=period;}
    const auto m=model(h,policy,1000000);n::NativeEstimatorPipeline observer(m);unsigned ready=0;
    Json closure{{"reference_raw_position_and_quaternion_C2_verified",true},{"normalized_reference_C2_verified",true},
        {"all_instantaneous_sensor_numeric_budgets_pass",true},{"flow_quadrature_error_certified",true},{"full_packet_motion_contract_certified",true},
        {"zero_injected_noise_point_source_only",true},{"control_admission",false},{"physical_operations",false},{"runtime_selection_changed",false},
        {"original_limits_changed",false},{"reference_is_unrecorded_physical_truth",false},
        {"reference","exact_rational_Hermite_integer_us_knots_shared_binary64_endpoint_datums_normalized_quaternion"},
        {"continuous_reference_bounds",h.at("development_motion_envelope")},
        {"numeric_witness_scoring",{{"all_numeric_witnesses_pass",true},{"misses",Json::array()},{"witnesses_used_to_form_enclosures",false}}}};
    const auto declared=sourceClosureModel(m,closure,"source-closure-self-test",1203);
    Json position{{"kind","E12_independent_position_enclosure_not_qualification"},{"schema_version",1},
        {"position_arithmetic_enclosure_verified",true},{"coefficient_formation_verified",true},{"control_admission",false},{"physical_operations",false},
        {"source_trace_sha256","same-source"},{"forward_source_sha256","same-forward"},{"generator_source_sha256","same-generator"},
        {"planar_evaluated_acceleration_mps2",.1}};
    auto composed=closure;for(const auto* key:{"source_trace_sha256","forward_source_sha256","generator_source_sha256"})composed[key]=position.at(key);
    composed["numerical_residual_norm_bounds"]={{"acceleration",.01}};
    need(composedSourceAcceleration(composed,position)>.11,"source proof addition not outward");
    position["source_trace_sha256"]="wrong-source";
    bool wrong_source=false;try{(void)composedSourceAcceleration(composed,position);}catch(const std::exception&){wrong_source=true;}
    need(wrong_source,"unrelated position source proof accepted");
    auto reference_closure=composed;reference_closure["export_payload_sha256"]="same-export";reference_closure["segment_count"]=4;
    Json motion{{"kind","E14_exact_reference_motion_enclosure_not_qualification"},{"schema_version",1},
        {"reference",reference_closure.at("reference")},{"minimum_raw_quaternion_norm",.99},{"segment_count",4},
        {"continuous_reference_bounds",reference_closure.at("continuous_reference_bounds")}};
    for(const auto* key:{"source_trace_sha256","forward_source_sha256","generator_source_sha256","export_payload_sha256"})motion[key]=reference_closure.at(key);
    for(const auto* key:{"exact_reference_coefficients_enclosed_directly","normalized_reference_C2_verified",
            "all_noncommuting_lever_derivative_terms_retained","numeric_packet_budgets_reused_without_widening"})motion[key]=true;
    for(const auto* key:{"control_admission","physical_operations","runtime_selection_changed","physical_motion_qualified",
            "original_model_bound","per_window_truth_fitted_bounds","witnesses_used_to_form_enclosures","observer_invoked"})motion[key]=false;
    motion["continuous_reference_bounds"]["gyro_rate_radps2"]=.1;
    motion["continuous_reference_bounds"]["force_rate_mps3"]=100;
    const auto refined=referenceMotionBounds(reference_closure,motion);
    need(refined.at("gyro_rate_radps2")==.1&&refined.at("force_rate_mps3")==2.5,"reference proof intersection widened/ignored bounds");
    for(unsigned k=0;k<6;++k){auto bad=motion;
        if(k==0)bad["source_trace_sha256"]="wrong-source";
        if(k==1)bad["normalized_reference_C2_verified"]=false;
        if(k==2)bad["control_admission"]=true;
        if(k==3)bad["continuous_reference_bounds"]["gyro_rate_radps2"]=-1;
        if(k==4)bad["segment_count"]=3;
        if(k==5)bad["minimum_raw_quaternion_norm"]=.49;
        bool rejected=false;try{(void)referenceMotionBounds(reference_closure,bad);}catch(const std::exception&){rejected=true;}
        need(rejected,"invalid exact reference motion proof accepted");}
    need(declared.descriptor.profile_revision==1203&&declared.vertical.descriptor.profile_revision==1203&&
        declared.inertial.profile_revision==1203&&declared.vertical.initial.profile_revision==1203&&
        declared.geometry.evidence.artifact_sha256!=m.geometry.evidence.artifact_sha256&&
        declared.vertical.temporal_sha256==declared.temporal.evidence.artifact_sha256,"source declaration context not retagged");
    need(declared.temporal.force_base_error_mps2==m.temporal.force_base_error_mps2&&declared.temporal.gyro_base_error_radps==m.temporal.gyro_base_error_radps&&
        declared.temporal.range_base_error_m==m.temporal.range_base_error_m&&declared.temporal.attitude_base_error_rad==m.temporal.attitude_base_error_rad&&
        declared.geometry.camera_origin_error_m==m.geometry.camera_origin_error_m&&declared.geometry.imu_mount_angle_error_rad==m.geometry.imu_mount_angle_error_rad&&
        declared.inertial.imu_origin_body==m.inertial.imu_origin_body&&declared.inertial.bias_norm_error_mps2==m.inertial.bias_norm_error_mps2&&
        declared.geometry.flow_integral_error_rad==m.geometry.flow_integral_error_rad,"source declaration changed a preserved measurement/geometry premise");
    for(unsigned k=0;k<6;++k){auto bad=closure;
        if(k==0)bad["full_packet_motion_contract_certified"]=false;
        if(k==1)bad["numeric_witness_scoring"]["all_numeric_witnesses_pass"]=false;
        if(k==2)bad["control_admission"]=true;
        if(k==3)bad["continuous_reference_bounds"]["force_rate_mps3"]=-1;
        if(k==4)bad["reference"]="different curve";
        if(k==5)bad["numeric_witness_scoring"]["witnesses_used_to_form_enclosures"]=true;
        bool failed=false;try{(void)sourceClosureModel(m,bad,"bad-declaration",1203);}catch(const std::exception&){failed=true;}
        need(failed,"invalid source declaration accepted");}
    for(uint64_t cycle=0;cycle<40;++cycle){const auto time=1000000+cycle*period,now=time+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%(100000/period))||(role==3&&(cycle<20000/period||cycle%(20000/period))))continue;
            n::HistorySample sample;sample.timing.clock_domain=m.descriptor.clock_domain;sample.timing.stream=m.descriptor.streams[role];sample.timing.sequence=cycle+1;
            sample.timing.earliest_end_us=sample.timing.latest_end_us=time;sample.timing.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
            sample.timing.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
            if(role==0)sample.values[0]=.16;
            if(role==1)sample.values[2]=9.80665;
            if(role==2)sample.values[0]=1;
            if(role==3){sample.quality=100;sample.timing.integration_us=20000;}
            need(n::validSample(sample),"self-test native packet rejected");
            const auto out=observer.process({sample,m.descriptor.source_epoch},now,now);need(out.vertical.status!=n::VerticalStatus::SourceFault,"development model identity mismatch");}
        const auto out=observer.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);ready+=out.flow.available;
    }need(ready>0,"declared stationary contract never produced an observation");
    for(unsigned k=0;k<6;++k){auto p=policy;auto header=h;
        if(k==0)p["flow_integral_error_rad"][0]=.1;
        if(k==1)p["fast_observation_max_age_us"]=100000;
        if(k==2)header["geometry"]["camera_origin_body_m"][0]=.1;
        if(k==3)header["development_motion_envelope"]["force_rate_mps3"]=-1;
        if(k==4)p["raw_and_attitude_period_us"]=7000;
        if(k==5)p["profile_revision"]=9999;
        bool failed=false;try{(void)model(header,p,1000000);}catch(const std::exception&){failed=true;}need(failed,"mismatched development contract was accepted");}
    std::cout<<"native_gait_observer_development_contract self-test passed; control_admission=false\n";
}
}
int main(int argc,char** argv){try{
    const auto policy_bytes=read(NATIVE_GAIT_DEVELOPMENT_POLICY_PATH);need(hash(policy_bytes)==NATIVE_GAIT_DEVELOPMENT_POLICY_SHA256,"policy changed after configure");const auto policy=Json::parse(policy_bytes);
    if(argc==2&&std::string(argv[1])=="--self-test"){selfTest(policy);return 0;}
    const auto fast_bytes=read(NATIVE_GAIT_FAST_DEVELOPMENT_POLICY_PATH);need(hash(fast_bytes)==NATIVE_GAIT_FAST_DEVELOPMENT_POLICY_SHA256,"fast cadence policy changed after configure");const auto fast_policy=Json::parse(fast_bytes);
    if(argc==2&&std::string(argv[1])=="--self-test-rate-contract"){selfTest(policy);selfTest(fast_policy);return 0;}
    need(argc>=4&&(argc-4)%2==0&&(std::string(argv[1])=="--batch"||std::string(argv[1])=="--single")&&std::string(argv[3])=="--development-only",
        "usage: replay_native_gait_packets --batch DIRECTORY|--single PACKETS --development-only "
        "[--candidate baseline|integrated|integrated-constrained|integrated-contracted|integrated-fine|integrated-local|integrated-imu-point|integrated-imu-recentered|integrated-shared-gyro|integrated-shared-height|integrated-coupled-motion|integrated-coupled-impulse] "
        "[--same-time-cache on|off] [--imu-rate 100|200] [--analysis-rate 100|200] "
        "[--coupled-dump NEW_JSON | --horizon-dump NEW_JSONL (single coupled candidate only)] "
        "[--geometry-counterfactual exact-rigid (optimistic diagnostic only)] "
        "[--source-envelope-report APPROVED_JSON [--source-position-report APPROVED_JSON [--source-reference-motion-report APPROVED_JSON]]] "
        "[--rotation-graph-dump NEW_JSONL (single coupled-impulse profile 1205 only)] "
        "| --self-test | --self-test-rate-contract");
    bool integrated=false,constrained=false,contracted=false,reuse_same_time=true,fast=false,fine=false,multiple=false,imu_point=false,recenter=false,shared_gyro=false,shared_height=false,coupled_motion=false,integrated_impulse=false,exact_geometry=false;std::array<bool,11> seen{};uint64_t analysis_period=0;
    std::optional<std::filesystem::path> dump,horizon_dump,source_report,position_report,motion_report,rotation_dump;
    for(int k=4;k<argc;k+=2){const std::string option=argv[k],choice=argv[k+1];
        if(option=="--candidate"){need(!seen[0]&&(choice=="baseline"||choice=="integrated"||choice=="integrated-constrained"||choice=="integrated-contracted"||choice=="integrated-fine"||choice=="integrated-local"||choice=="integrated-imu-point"||choice=="integrated-imu-recentered"||choice=="integrated-shared-gyro"||choice=="integrated-shared-height"||choice=="integrated-coupled-motion"||choice=="integrated-coupled-impulse"),"invalid/duplicate experimental candidate");seen[0]=true;integrated=choice!="baseline";integrated_impulse=choice=="integrated-coupled-impulse";coupled_motion=choice=="integrated-coupled-motion"||integrated_impulse;shared_height=choice=="integrated-shared-height";shared_gyro=choice=="integrated-shared-gyro"||shared_height||coupled_motion;recenter=choice=="integrated-imu-recentered";imu_point=choice=="integrated-imu-point"||recenter;fine=choice=="integrated-fine"||choice=="integrated-local"||imu_point||shared_gyro;multiple=choice=="integrated-local";contracted=choice=="integrated-contracted"||fine;constrained=choice=="integrated-constrained"||contracted;}
        else if(option=="--same-time-cache"){need(!seen[1]&&(choice=="on"||choice=="off"),"invalid/duplicate cache experiment");seen[1]=true;reuse_same_time=choice=="on";}
        else if(option=="--imu-rate"){need(!seen[2]&&(choice=="100"||choice=="200"),"invalid/duplicate IMU cadence");seen[2]=true;fast=choice=="200";}
        else if(option=="--analysis-rate"){need(!seen[3]&&(choice=="100"||choice=="200"),"invalid/duplicate analysis cadence");seen[3]=true;analysis_period=choice=="200"?5000:10000;}
        else if(option=="--coupled-dump"){need(!seen[4],"duplicate graph dump option");seen[4]=true;dump=choice;}
        else if(option=="--horizon-dump"){need(!seen[5],"duplicate horizon dump option");seen[5]=true;horizon_dump=choice;}
        else if(option=="--geometry-counterfactual"){need(!seen[6]&&choice=="exact-rigid","invalid/duplicate geometry counterfactual");seen[6]=true;exact_geometry=true;}
        else if(option=="--source-envelope-report"){need(!seen[7],"duplicate source-envelope declaration");seen[7]=true;source_report=choice;}
        else if(option=="--source-position-report"){need(!seen[8],"duplicate source position proof");seen[8]=true;position_report=choice;}
        else if(option=="--source-reference-motion-report"){need(!seen[9],"duplicate exact reference motion proof");seen[9]=true;motion_report=choice;}
        else if(option=="--rotation-graph-dump"){need(!seen[10],"duplicate rotation graph dump");seen[10]=true;rotation_dump=choice;}
        else need(false,"unknown development option");}
    need(!seen[1]||integrated,"cache option requires integrated candidate");
    need(!position_report||source_report.has_value(),"position proof requires the complete continuous source declaration");
    need(!motion_report||(source_report&&position_report),"reference motion proof requires complete source and position declarations");
    need(!rotation_dump||(motion_report&&integrated_impulse&&!dump&&!horizon_dump&&!exact_geometry&&!std::filesystem::exists(*rotation_dump)),
        "rotation graph requires new path, complete source proofs, coupled-impulse and no other graph/counterfactual");
    need(!source_report||(fast&&(integrated_impulse||recenter)&&std::string(argv[1])=="--single"&&!dump&&!horizon_dump&&!exact_geometry),
        "source declaration requires single 200 Hz coupled-impulse or recentered-IMU replay, no geometry counterfactual or old-scope dump");
    need(!exact_geometry||(coupled_motion&&std::string(argv[1])=="--single"&&!dump),"optimistic geometry requires single coupled experiment and cannot emit an E7 original-model dump");
    need(!dump||(coupled_motion&&std::string(argv[1])=="--single"&&!std::filesystem::exists(*dump)),"graph dump requires single coupled input and a new output path");
    need(!horizon_dump||(coupled_motion&&std::string(argv[1])=="--single"&&!std::filesystem::exists(*horizon_dump)&&!dump),"horizon dump requires single coupled input, new output and no simultaneous E7 dump");
    if(!analysis_period)analysis_period=fast?5000:10000;
    need(analysis_period>=(fast?5000U:10000U),"analysis faster than source grid unsupported");
    need(hash(read(NATIVE_REPLAY_SCHEDULE_POLICY_PATH))==NATIVE_REPLAY_SCHEDULE_POLICY_SHA256,"analysis schedule policy changed after configure");
    if(integrated)need(hash(read(NATIVE_INTEGRATED_DEVELOPMENT_POLICY_PATH))==NATIVE_INTEGRATED_DEVELOPMENT_POLICY_SHA256,"integrated policy changed after configure");
    if(constrained)need(hash(read(NATIVE_CONSTRAINED_DEVELOPMENT_POLICY_PATH))==NATIVE_CONSTRAINED_DEVELOPMENT_POLICY_SHA256,"constraint policy changed after configure");
    if(contracted)need(hash(read(NATIVE_CONTRACTED_DEVELOPMENT_POLICY_PATH))==NATIVE_CONTRACTED_DEVELOPMENT_POLICY_SHA256,"contractor policy changed after configure");
    if(fine)need(hash(read(NATIVE_LOCAL_DEVELOPMENT_POLICY_PATH))==NATIVE_LOCAL_DEVELOPMENT_POLICY_SHA256,"local proof policy changed after configure");
    if(imu_point)need(hash(read(NATIVE_IMU_POINT_POLICY_PATH))==NATIVE_IMU_POINT_POLICY_SHA256,"IMU point policy changed after configure");
    if(recenter)need(hash(read(NATIVE_IMU_RECENTERED_POLICY_PATH))==NATIVE_IMU_RECENTERED_POLICY_SHA256,"recentered IMU point policy changed after configure");
    if(shared_gyro)need(hash(read(NATIVE_SHARED_GYRO_POLICY_PATH))==NATIVE_SHARED_GYRO_POLICY_SHA256,"shared gyro policy changed after configure");
    if(shared_gyro)need(hash(read(NATIVE_FLOW_BUDGET_POLICY_PATH))==NATIVE_FLOW_BUDGET_POLICY_SHA256,"flow budget policy changed after configure");
    if(shared_height)need(hash(read(NATIVE_SHARED_HEIGHT_POLICY_PATH))==NATIVE_SHARED_HEIGHT_POLICY_SHA256,"shared height policy changed after configure");
    if(coupled_motion)need(hash(read(NATIVE_COUPLED_MOTION_POLICY_PATH))==NATIVE_COUPLED_MOTION_POLICY_SHA256,"coupled motion policy changed after configure");
    if(integrated_impulse)need(hash(read(NATIVE_COUPLED_IMPULSE_POLICY_PATH))==NATIVE_COUPLED_IMPULSE_POLICY_SHA256,"coupled impulse policy changed after configure");
    std::vector<std::filesystem::path> paths;
    if(std::string(argv[1])=="--single"){const std::filesystem::path p=argv[2];need(p.filename().string().ends_with("-packets.jsonl"),"packet filename suffix required");paths.push_back(p);}
    else for(const auto& entry:std::filesystem::directory_iterator(argv[2]))if(entry.is_regular_file()&&entry.path().filename().string().ends_with("-packets.jsonl"))paths.push_back(entry.path());
    std::sort(paths.begin(),paths.end());need(!paths.empty(),"no packets found");for(const auto& path:paths){auto name=path.filename().string();name.replace(name.size()-14,14,"-truth.jsonl");std::cout<<replay(path,path.parent_path()/name,fast?fast_policy:policy,integrated,constrained,contracted,reuse_same_time,fine,multiple,imu_point,recenter,shared_gyro,shared_height,coupled_motion,integrated_impulse,analysis_period,dump,horizon_dump,exact_geometry,source_report,position_report,motion_report,rotation_dump).dump()<<std::endl;}return 0;
}catch(const std::exception& x){std::cerr<<x.what()<<'\n';return 2;}}

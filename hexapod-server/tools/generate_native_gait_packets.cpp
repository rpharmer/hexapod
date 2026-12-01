// D2 independent synthetic packet generator. Never starts hardware/observer.
#include "support/native_gait_forward.hpp"
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <filesystem>
#include <chrono>
#include <cfenv>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

namespace g=native_gait_forward;
namespace {
using Json=nlohmann::json;
std::string sha(const std::string& bytes){std::array<unsigned char,32> d{};unsigned size{};
    g::require(EVP_Digest(bytes.data(),bytes.size(),d.data(),&size,EVP_sha256(),nullptr)==1&&size==32,"SHA256 failed");
    std::ostringstream s;s<<std::hex<<std::setfill('0');for(auto x:d)s<<std::setw(2)<<unsigned(x);return s.str();}
g::V vector(const Json& row,const char* key){const auto& a=row.at(key);g::require(a.is_array()&&a.size()==3,"bad trace vector shape");g::V v{};
    for(size_t k=0;k<3;++k){g::require(a[k].is_number(),"nonnumeric vector element");v[k]=a[k].get<double>();g::require(std::isfinite(v[k]),"nonfinite vector element");}return v;}
g::Trajectory load(std::istream& file){std::string line;g::require(bool(std::getline(file,line)),"empty trace");const auto h=Json::parse(line);
    g::require(h.at("schema_version").is_number_unsigned()&&h.at("schema_version")==1&&h.at("kind")=="C5_plant_truth_not_native_packets"&&h.at("point_velocity_frame")=="body","unsupported plant trace");
    g::require(h.at("dt_us").is_number_unsigned(),"invalid trace timestep type");const auto dt=h.at("dt_us").get<uint64_t>();g::require(dt>0,"zero timestep");
    std::vector<g::Knot> knots;while(std::getline(file,line)){const auto row=Json::parse(line);g::Knot k;
        g::require(row.at("time_us").is_number_unsigned()&&row.at("sequence").is_number_unsigned(),"invalid trace identity type");
        k.time_us=row.at("time_us").get<uint64_t>();k.sequence=row.at("sequence").get<uint64_t>();
        g::require(row.at("imu_valid").is_boolean()&&row.at("imu_valid").get<bool>(),"invalid trace IMU flag");
        k.position=vector(row,"position_world_m");k.velocity=vector(row,"velocity_world_mps");k.omega=vector(row,"gyro_body_radps");
        k.quaternion=g::fromRpy(vector(row,"rpy_rad"));(void)vector(row,"specific_force_body_mps2"); // validate, never reuse as instantaneous force
        if(!knots.empty())g::require(k.time_us>knots.back().time_us&&k.time_us-knots.back().time_us==dt,"nonuniform/reordered trace");
        knots.push_back(k);
    }return g::Trajectory(std::move(knots));
}
std::string read(const std::filesystem::path& p){std::ifstream in(p,std::ios::binary);g::require(bool(in),"cannot open trace");return {(std::istreambuf_iterator<char>(in)),{}};}
Json header(const std::string& kind,const std::string& checksum,const g::Geometry& m){return {
    {"schema_version",1},{"kind",kind},{"source_trace_sha256",checksum},{"physical_calibration",false},{"control_admission",false},
    {"trajectory","C2_piecewise_quintic_position_and_normalized_quaternion_Hermite_from_pose_velocity_body_gyro"},
    {"knot_acceleration_semantics","shared_centered_derivative_endpoint_conditions_not_additional_observations"},{"raw_trace_step_averaged_force_reused",false},
    {"imu_sample_semantics","instantaneous_reconstructed_trajectory_not_physical_IMU"},
    {"flow_semantics","negative_normalized_point_image_integral_20000us_not_physical_MTF_calibration"},
    {"timing","exact_synthetic_acquisition_100Hz_IMU_100Hz_attitude_50Hz_flow_10Hz_sonar_2000us_delivery"},
    {"geometry",{{"imu_origin_body_m",m.imu_origin},{"sonar_origin_body_m",m.sonar_origin},{"camera_origin_body_m",m.camera_origin},
        {"body_from_imu_wxyz",m.body_from_imu},{"body_from_sonar_wxyz",m.body_from_sonar},{"body_from_camera_wxyz",m.body_from_camera},
        {"gravity_mps2",m.gravity},{"range_bias_m",m.range_bias},{"raw_to_angular_integral",m.raw_to_integral}}},
    {"noise","none_in_D2_forward_audit_not_an_accuracy_or_coverage_evaluation"}};}
Json generate(const std::filesystem::path& input,const std::filesystem::path& packets,const std::filesystem::path& truth,uint64_t imu_period_us=10000){
    g::require(imu_period_us==10000||imu_period_us==5000,"only explicit 100/200 Hz development cadences supported");
    g::require(input!=packets&&input!=truth&&packets!=truth,"input/output paths must differ");
    g::require(!std::filesystem::exists(packets)&&!std::filesystem::exists(truth),"refusing to overwrite packet/truth output");
    const auto bytes=read(input);std::istringstream source(bytes);const auto trajectory=load(source);const g::Geometry model;
    const auto digest=sha(bytes);const auto bounds=trajectory.envelope(model);
    auto metadata=header("D2_synthetic_native_packets_not_qualification",digest,model);
    if(imu_period_us==5000){metadata["schema_version"]=2;metadata["kind"]="E1_synthetic_native_packets_not_qualification";
        metadata["raw_and_attitude_period_us"]=imu_period_us;
        metadata["timing"]="exact_synthetic_acquisition_200Hz_IMU_200Hz_attitude_50Hz_flow_10Hz_sonar_2000us_delivery";}
    metadata["development_motion_envelope"]={{"planar_component_acceleration_mps2",bounds.planar_component_acceleration},
        {"force_rate_mps3",bounds.force_rate},{"gyro_rate_radps2",bounds.gyro_rate},{"attitude_rate_radps",bounds.attitude_rate},
        {"range_rate_mps",bounds.range_rate},{"min_interpolant_height_m",bounds.min_height},{"max_interpolant_height_m",bounds.max_height},
        {"method","Bernstein_control_hulls_and_normalization_triangle_bounds_not_sample_extrema"},
        {"arithmetic_independently_certified",false},{"physical_motion_qualified",false}};
    std::ofstream p(packets),t(truth);g::require(bool(p)&&bool(t),"cannot create explicit output files");
    p<<metadata.dump()<<'\n';auto truth_metadata=metadata;truth_metadata["kind"]=imu_period_us==5000?"E1_reference_truth_never_an_observer_input":"D2_reference_truth_never_an_observer_input";t<<truth_metadata.dump()<<'\n';
    const uint64_t first=trajectory.knots().front().time_us,last=trajectory.knots().back().time_us;
    std::array<uint64_t,4> counts{};double difference=0,peak_force=0,peak_alpha=0;
    for(uint64_t time=first;time<=last;time+=imu_period_us){const auto s=trajectory.at(double(time)*1e-6);const auto f=g::force(s,model),gyro=g::rotate(g::matrix(model.body_from_imu),s.omega,true);
        for(double x:f)peak_force=std::max(peak_force,std::abs(x));
        for(double x:s.alpha)peak_alpha=std::max(peak_alpha,std::abs(x));
        const auto emit=[&](size_t role,std::array<double,6> values,uint64_t exposure){
            Json row{{"type","packet"},{"role",std::array<const char*,4>{"sonar","imu_raw","imu_quaternion","flow"}[role]},
                {"sequence",++counts[role]},{"acquired_us",time},{"earliest_end_us",time},{"latest_end_us",time},
                {"arrival_us",time+2000},{"integration_us",exposure},{"values",values},{"quality",role==3?100:0}};
            p<<row.dump()<<'\n';};
        if((time-first)%100000==0)emit(0,{g::range(s,model),0,0,0,0,0},0);
        emit(1,{f[0],f[1],f[2],gyro[0],gyro[1],gyro[2]},0);
        const auto q=g::product(s.quaternion,model.body_from_imu);emit(2,{q[0],q[1],q[2],q[3],0,0},0);
        Json reference{{"time_us",time},{"position_world_m",s.position},{"velocity_world_mps",s.velocity},
            {"acceleration_world_mps2",s.acceleration},{"quaternion_world_from_body_wxyz",s.quaternion},{"omega_body_radps",s.omega},
            {"alpha_body_radps2",s.alpha},{"has_flow_exposure",false}};
        reference["analysis_reference_available"]=time+2000<=last;
        if(time+2000<=last){const auto later=trajectory.at(double(time+2000)*1e-6);reference["analysis_time_us"]=time+2000;
            reference["analysis_position_world_m"]=later.position;reference["analysis_velocity_world_mps"]=later.velocity;}
        if(time-first>=20000&&(time-first)%20000==0){const double end=double(time)*1e-6,start=double(time-20000)*1e-6;
            const auto low=g::flow(trajectory,model,start,end,8),high=g::flow(trajectory,model,start,end,16);
            for(size_t j=0;j<2;++j)difference=std::max(difference,std::abs(low[j]-high[j]));
            emit(3,{high[0]/model.raw_to_integral,high[1]/model.raw_to_integral,0,0,0,0},20000);
            reference["has_flow_exposure"]=true;reference["exposure_start_us"]=time-20000;reference["mean_velocity_world_mps"]=trajectory.meanVelocity(start,end);
            reference["flow_integral_rad"]=high;
        }t<<reference.dump()<<'\n';
    }
    p.flush();t.flush();g::require(bool(p)&&bool(t),"packet/truth output failed");
    return {{"kind","D2_forward_generation_diagnostic"},{"input",input.string()},{"source_trace_sha256",digest},
        {"packets",packets.string()},{"truth",truth.string()},{"counts_sonar_raw_attitude_flow",counts},{"raw_and_attitude_period_us",imu_period_us},
        {"quadrature_8_vs_16_panel_max_difference_rad",difference},{"quadrature_difference_is_not_certified_error_bound",true},
        {"defined_interpolant_planar_component_acceleration_bound_mps2",trajectory.componentAccelerationBound(trajectory.start(),trajectory.end())},
        {"development_motion_envelope",metadata["development_motion_envelope"]},
        {"sampled_peak_force_component_mps2",peak_force},{"sampled_peak_alpha_component_radps2",peak_alpha},
        {"observer_invoked",false},{"control_admission",false},{"physical_operations",false}};
}
Json auditEnvelope(const g::Trajectory& trajectory,const g::Geometry& model,unsigned panels){
    g::require(panels>=8&&panels<=256,"audit panels must be between 8 and 256");
    const auto b=trajectory.envelope(model);double acc_peak=0,alpha_peak=0,w_peak=0,force_rate=0,range_rate=0;
    double knot_acc=0,knot_alpha=0,pose_twist_residual=0,worst_force_time=0;uint64_t evaluations=0;
    const auto norm=[](const auto& v){return std::sqrt(g::dot(v,v));};
    for(const auto& knot:trajectory.knots()){for(size_t axis=0;axis<2;++axis)knot_acc=std::max(knot_acc,std::abs(knot.acceleration[axis]));knot_alpha=std::max(knot_alpha,norm(knot.alpha));}
    for(size_t j=1;j<trajectory.knots().size();++j){const auto& l=trajectory.knots()[j-1];const auto& r=trajectory.knots()[j];
        const double duration=double(r.time_us-l.time_us)*1e-6,start=double(l.time_us)*1e-6;
        const auto mean=g::scale(g::add(r.position,g::scale(l.position,-1)),1/duration),trapezoid=g::scale(g::add(l.velocity,r.velocity),.5);
        pose_twist_residual=std::max(pose_twist_residual,norm(g::add(mean,g::scale(trapezoid,-1))));
        g::V previous_force{};double previous_range=0,previous_time=0;
        for(unsigned k=0;k<=panels;++k){const double time=start+duration*double(k)/panels;const auto state=trajectory.at(time);++evaluations;
            for(size_t axis=0;axis<2;++axis)acc_peak=std::max(acc_peak,std::abs(state.acceleration[axis]));
            alpha_peak=std::max(alpha_peak,norm(state.alpha));w_peak=std::max(w_peak,norm(state.omega));
            const auto force=g::force(state,model);const double range=g::range(state,model);
            if(k){const double dt=time-previous_time;
                const double rate=norm(g::add(force,g::scale(previous_force,-1)))/dt;
                if(rate>force_rate){force_rate=rate;worst_force_time=time;}
                range_rate=std::max(range_rate,std::abs(range-previous_range)/dt);}
            previous_force=force;previous_range=range;previous_time=time;}}
    const auto ratio=[](double bound,double sampled)->Json{return sampled>0?Json(bound/sampled):Json(nullptr);};
    return {{"kind","E11_interpolant_envelope_audit_not_qualification"},{"panels_per_segment",panels},{"evaluations",evaluations},
        {"acceleration_hull_refinement_diagnostic",{{"depth_0",trajectory.refinedAccelerationHullDiagnostic(0)},
            {"depth_2",trajectory.refinedAccelerationHullDiagnostic(2)},{"depth_4",trajectory.refinedAccelerationHullDiagnostic(4)},
            {"depth_6",trajectory.refinedAccelerationHullDiagnostic(6)},{"floating_arithmetic_certified",false},
            {"original_envelope_replaced",false}}},
        {"declared",{{"planar_acceleration_mps2",b.planar_component_acceleration},{"gyro_rate_radps2",b.gyro_rate},
            {"attitude_rate_radps",b.attitude_rate},{"force_rate_mps3",b.force_rate},{"range_rate_mps",b.range_rate}}},
        {"sampled_interpolant",{{"planar_acceleration_mps2",acc_peak},{"gyro_rate_radps2",alpha_peak},{"attitude_rate_radps",w_peak},
            {"force_rate_difference_quotient_mps3",force_rate},{"range_rate_difference_quotient_mps",range_rate},{"worst_force_difference_time_s",worst_force_time}}},
        {"knot_endpoint_conditions",{{"planar_acceleration_mps2",knot_acc},{"gyro_rate_radps2",knot_alpha},
            {"max_mean_pose_velocity_minus_trapezoid_twist_mps",pose_twist_residual},
            {"trapezoid_residual_proves_timestamp_or_plant_defect",false}}},
        {"declared_over_sampled_ratios",{{"planar_acceleration",ratio(b.planar_component_acceleration,acc_peak)},
            {"gyro_rate",ratio(b.gyro_rate,alpha_peak)},{"force_rate",ratio(b.force_rate,force_rate)},
            {"range_rate",ratio(b.range_rate,range_rate)}}},
        {"sampled_extrema_are_certified_bounds",false},{"difference_quotients_are_instantaneous_derivatives",false},
        {"defined_interpolant_is_unrecorded_plant_truth",false},{"original_bounds_or_packets_changed",false},
        {"observer_invoked",false},{"qualification_admitted",false},{"physical_operations",false}};
}
Json auditEnvelopeFile(const std::filesystem::path& input,unsigned panels){
    const auto bytes=read(input);std::istringstream source(bytes);const auto trajectory=load(source);
    auto result=auditEnvelope(trajectory,g::Geometry{},panels);result["source_trace_sha256"]=sha(bytes);result["input"]=input.string();return result;
}
// Canonical JSONL is written only to stdout; callers choose a NEW artifact.
// No rounded Bernstein polygon is used as an independently trusted input.
void exportPositionPolynomials(const std::filesystem::path& input,bool orientation=false){
    g::require(std::numeric_limits<double>::is_iec559&&std::numeric_limits<double>::digits==53&&
        std::fegetround()==FE_TONEAREST,"audit requires IEEE binary64 nearest-even");
    // A process can enable flush-to-zero independently of compiler flags.
    // Reject that environment instead of claiming a gradual-underflow proof.
    volatile double smallest_normal=std::numeric_limits<double>::min(),half=.5;
    volatile double smallest_subnormal=std::numeric_limits<double>::denorm_min();
    g::require(smallest_normal*half>0&&smallest_subnormal+smallest_subnormal>0,
        "audit requires gradual underflow (no flush-to-zero/denormals-are-zero)");
#ifdef __FAST_MATH__
    throw std::invalid_argument("audit forbids fast math");
#endif
#if !defined(NATIVE_POSITION_GENERATOR_SOURCE_SHA256) || !defined(NATIVE_POSITION_FORWARD_SOURCE_SHA256)
    (void)input;
    (void)orientation;
    throw std::invalid_argument("position export requires the source-pinned CMake build");
#else
    const auto bytes=read(input);std::istringstream source(bytes);const auto trajectory=load(source);
    const auto source_path=std::filesystem::path(__FILE__);
    g::require(sha(read(source_path))==NATIVE_POSITION_GENERATOR_SOURCE_SHA256&&
        sha(read(source_path.parent_path()/"support/native_gait_forward.hpp"))==NATIVE_POSITION_FORWARD_SOURCE_SHA256,
        "compiled/source identity mismatch; rebuild before export");
    Json metadata{{"kind","E12_position_polynomial_export_not_qualification"},{"schema_version",1},
        {"source_trace_sha256",sha(bytes)},{"generator_source_sha256",NATIVE_POSITION_GENERATOR_SOURCE_SHA256},
        {"forward_source_sha256",NATIVE_POSITION_FORWARD_SOURCE_SHA256},
        {"arithmetic","IEEE754_binary64_nearest_even_no_contraction"},
        {"segment_count",trajectory.knots().size()-1},{"knot_count",trajectory.knots().size()},
        {"scope","position_only_binary64_endpoint_inputs_not_physical_motion"},
        {"full_motion_envelope_certified",false},{"observer_invoked",false},{"control_admission",false},
        {"physical_operations",false}};
    if(orientation){metadata["kind"]="E12_motion_polynomial_export_not_qualification";
        metadata["scope"]="position_and_orientation_binary64_endpoint_inputs_not_physical_motion";
        metadata["geometry"]=header("unused",sha(bytes),g::Geometry{}).at("geometry");}
    std::string payload;
    const auto emit=[&](const Json& row){const auto line=row.dump()+"\n";payload+=line;std::cout<<line;};
    emit(metadata);
    for(const auto& k:trajectory.knots()){Json row{{"type","knot"},{"time_us",k.time_us},{"sequence",k.sequence},
        {"start_seconds_binary64",double(k.time_us)*1e-6},{"position",k.position},{"velocity",k.velocity},{"acceleration",k.acceleration}};
        if(orientation){row["quaternion"]=k.quaternion;row["omega"]=k.omega;row["alpha"]=k.alpha;}emit(row);}
    for(size_t j=1;j<trajectory.knots().size();++j){Json samples=Json::array();
        for(double u:{0.,.125,.5,.875,1.})samples.push_back({{"u",u},{"acceleration",trajectory.positionEvaluationForAudit(j,u)[2]}});
        Json row{{"type","segment"},{"index",j},{"dt_binary64",double(trajectory.knots()[j].time_us-trajectory.knots()[j-1].time_us)*1e-6},
            {"power",trajectory.positionPowerForAudit(j)},{"samples",samples}};
        if(orientation)row["orientation_power"]=trajectory.orientationPowerForAudit(j);
        emit(row);}
    std::cout<<Json{{"type","integrity"},{"payload_sha256",sha(payload)}}.dump()<<'\n';
    g::require(bool(std::cout),"position export failed");
#endif
}
g::Trajectory example(double vx=0,double acceleration=0,double yaw_rate=0){std::vector<g::Knot> knots;
    for(uint64_t i=0;i<=8;++i){const double t=double(i)*.005;g::Knot k;k.time_us=1000000+i*5000;k.sequence=i+1;
        k.position={vx*t+.5*acceleration*t*t,0,.2};k.velocity={vx+acceleration*t,0,0};k.omega={0,0,yaw_rate};k.quaternion=g::axis({0,0,1},yaw_rate*t);knots.push_back(k);}return g::Trajectory(knots);}
void near(double x,double y,double epsilon,const char* why){g::require(std::isfinite(x)&&std::abs(x-y)<epsilon,why);}
void selfTest(){const g::Geometry model;const auto still=example();auto s=still.at(1.0123);
    near(g::force(s,model)[2],9.80665,1e-10,"gravity sign");near(g::range(s,model),.22,1e-12,"sonar lever/bias");
    const auto translation=example(.1);const auto f=g::flow(translation,model,1.01,1.03);
    near(f[0],.1/.24*.02,1e-12,"flow X sign/scale");near(f[1],0,1e-12,"flow Y leakage");
    const auto accelerated=example(.1,3);near(accelerated.at(1.0123).velocity[0],.1369,1e-12,"Hermite velocity");
    near(accelerated.at(1.0123).acceleration[0],3,1e-9,"Hermite acceleration");
    near(accelerated.meanVelocity(1.01,1.03)[0],.16,1e-12,"exact exposure mean");
    near(accelerated.componentAccelerationBound(1,1.04),3,1e-8,"component acceleration envelope");
    for(const unsigned depth:{0U,2U,6U})near(accelerated.refinedAccelerationHullDiagnostic(depth),3,1e-8,"refined analytic acceleration hull");
    {auto knots=accelerated.knots();knots[3].position[0]+=.0001;const g::Trajectory curved(knots);
        const auto original=curved.envelope(model).planar_component_acceleration;double previous=original;
        for(const unsigned depth:{0U,2U,4U,6U}){const double hull=curved.refinedAccelerationHullDiagnostic(depth);
            g::require(hull<=previous+1e-8,"subdivision widened hull");previous=hull;
            for(unsigned k=0;k<=4000;++k){const auto state=curved.at(curved.start()+(curved.end()-curved.start())*double(k)/4000);
                g::require(std::abs(state.acceleration[0])<=hull+1e-8,"refined hull missed independent evaluation");}}
        g::require(previous<original*.8,"curvature fixture failed to exercise hull looseness");}
    for(const unsigned panels:{8U,64U}){const auto audit=auditEnvelope(accelerated,model,panels);
        near(audit.at("sampled_interpolant").at("planar_acceleration_mps2").get<double>(),3,1e-8,"read-only audit acceleration");
        near(audit.at("knot_endpoint_conditions").at("max_mean_pose_velocity_minus_trapezoid_twist_mps").get<double>(),0,1e-12,"analytic trapezoid residual");
        g::require(audit.at("observer_invoked")==false&&audit.at("original_bounds_or_packets_changed")==false&&audit.at("sampled_extrema_are_certified_bounds")==false,"audit claims authority or certified sampling");}
    for(const unsigned panels:{0U,257U}){bool rejected=false;try{(void)auditEnvelope(accelerated,model,panels);}catch(const std::exception&){rejected=true;}
        g::require(rejected,"unbounded/empty envelope audit accepted");}
    const auto turning=example(.1,0,.7);s=turning.at(1.0123);near(g::dot(s.quaternion,s.quaternion),1,1e-12,"quaternion normalization");
    near(s.omega[2],.7,1e-9,"quaternion derivative angular rate");near(s.alpha[2],0,1e-7,"quaternion second derivative");
    const auto specific=g::force(s,model);const auto centrifugal=g::cross(s.omega,g::cross(s.omega,model.imu_origin));
    near(specific[0],centrifugal[0],1e-8,"IMU centrifugal lever arm");
    for(double time:{1.005,1.01,1.025}){const auto before=accelerated.at(time-1e-9),after=accelerated.at(time+1e-9);
        near(before.acceleration[0],after.acceleration[0],1e-7,"acceleration not continuous at knot");
        const auto left=turning.at(time-1e-9),right=turning.at(time+1e-9);near(left.alpha[2],right.alpha[2],1e-6,"angular acceleration not continuous at knot");}
    auto tilt_knots=turning.knots();const g::V spin_axis{.6,.8,0};const auto q0=g::fromRpy({.12,-.15,.7});
    for(auto& k:tilt_knots){const double time=double(k.time_us-1000000)*1e-6;k.quaternion=g::product(q0,g::axis(spin_axis,.5*time));
        k.omega=g::scale(spin_axis,.5);k.position[1]=-.05*time;k.velocity[1]=-.05;}
    const g::Trajectory tilting(tilt_knots);
    // Independent pinhole check: hold a world ground point fixed and
    // differentiate its projected image, rather than reuse imageRate algebra.
    for(const auto* path:{&turning,&tilting})for(double time:{1.003,1.0123,1.023}){s=path->at(time);const auto r=g::matrix(s.quaternion),c=g::matrix(model.body_from_camera);
        const auto origin=g::add(s.position,g::rotate(r,model.camera_origin)),beam=g::rotate(r,g::rotate(c,{0,0,1}));
        const auto point=g::add(origin,g::scale(beam,-origin[2]/beam[2]));
        const auto pixel=[&](double t){const auto v=path->at(t);const auto delta=g::add(point,g::scale(g::add(v.position,g::rotate(g::matrix(v.quaternion),model.camera_origin)),-1));
            const auto camera=g::rotate(c,g::rotate(g::matrix(v.quaternion),delta,true),true);return std::array<double,2>{camera[0]/camera[2],camera[1]/camera[2]};};
        const auto before=pixel(time-1e-6),after=pixel(time+1e-6),rate=g::imageRate(s,model);
        for(size_t j=0;j<2;++j)near((before[j]-after[j])/2e-6,rate[j],1e-8,"independent pinhole sign/lever/rotation");}
    {auto rotated=model;rotated.body_from_imu=g::axis({0,0,1},std::acos(-1.)/2);const auto a=g::force(accelerated.at(1.0123),rotated);
        near(a[0],0,1e-10,"IMU mount X");near(a[1],-3,1e-9,"IMU mount Y/sign");}
    {auto wrong=model;wrong.body_from_camera={1,0,0,0};bool failed=false;try{(void)g::imageRate(still.at(1.01),wrong);}catch(const std::exception&){failed=true;}
        g::require(failed,"upward camera passed ground-domain check");}
    bool rejected=false;try{(void)still.at(.99);}catch(const std::exception&){rejected=true;}g::require(rejected,"extrapolation allowed");
    for(unsigned variant=0;variant<4;++variant){auto knots=still.knots();if(variant==0)knots[1].time_us=knots[0].time_us;
        if(variant==1)knots[1].sequence=knots[0].sequence;
        if(variant==2)knots[1].quaternion={0,0,0,0};
        if(variant==3)knots[1].position[0]=std::numeric_limits<double>::infinity();
        bool failed=false;try{g::Trajectory invalid(knots);}catch(const std::exception&){failed=true;}g::require(failed,"invalid trajectory accepted");}
    // Exercise the real JSON writer/reader, including role-specific reserved
    // fields, so a packet-format bug cannot masquerade as observer failure.
    const auto directory=std::filesystem::temp_directory_path()/("hexapod-native-gait-selftest-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    g::require(std::filesystem::create_directory(directory),"cannot create new self-test directory");
    const auto trace=directory/"trace.jsonl",packets=directory/"packets.jsonl",truth=directory/"truth.jsonl";
    {std::ofstream out(trace);out<<Json{{"schema_version",1},{"kind","C5_plant_truth_not_native_packets"},{"point_velocity_frame","body"},{"dt_us",5000}}.dump()<<'\n';
        for(const auto& k:accelerated.knots()){const auto state=accelerated.at(double(k.time_us)*1e-6);out<<Json{{"time_us",k.time_us},{"sequence",k.sequence},
            {"position_world_m",k.position},{"velocity_world_mps",k.velocity},{"rpy_rad",g::V{}},{"gyro_body_radps",k.omega},
            {"specific_force_body_mps2",g::force(state,model)},{"imu_valid",true}}.dump()<<'\n';}}
    const auto report=generate(trace,packets,truth);g::require(report["counts_sonar_raw_attitude_flow"]==Json::array({1,5,5,2}),"wrong packet schedule/counts");
    {std::istringstream input(read(packets));std::string line;std::getline(input,line);unsigned count=0;
        while(std::getline(input,line)){const auto row=Json::parse(line);const bool flow=row.at("role")=="flow";
            g::require(row.at("quality")==unsigned(flow?100:0)&&row.at("integration_us")==unsigned(flow?20000:0),"invalid role-specific packet fields");++count;}
        g::require(count==13,"packet serialization lost rows");}
    {const auto original=read(trace);for(unsigned variant=0;variant<7;++variant){std::istringstream input(original);std::string first,row;std::getline(input,first);std::getline(input,row);
            auto h=Json::parse(first),r=Json::parse(row);
            if(variant==0)h["dt_us"]=0;
            if(variant==1)h["dt_us"]=5000.5;
            if(variant==2)h["schema_version"]=2;
            if(variant==3)r["velocity_world_mps"]=Json::array({0,0});
            if(variant==4)r["imu_valid"]=false;
            if(variant==5)r["time_us"]=0;
            if(variant==6)r["specific_force_body_mps2"][0]="0";
            std::ostringstream modified;modified<<h.dump()<<'\n'<<r.dump()<<'\n'<<input.rdbuf();bool failed=false;
            try{std::istringstream in(modified.str());(void)load(in);}catch(const std::exception&){failed=true;}g::require(failed,"malformed trace schema/data accepted");}}
    bool overwrite_rejected=false;try{(void)generate(trace,packets,truth);}catch(const std::exception&){overwrite_rejected=true;}
    g::require(overwrite_rejected,"existing evidence overwritten");
    const auto fast_packets=directory/"fast-packets.jsonl",fast_truth=directory/"fast-truth.jsonl";
    const auto fast=generate(trace,fast_packets,fast_truth,5000);
    g::require(fast["counts_sonar_raw_attitude_flow"]==Json::array({1,9,9,2}),"200 Hz packet cadence/counts incorrect");
    {std::istringstream input(read(fast_packets));std::string line;std::getline(input,line);const auto h=Json::parse(line);
        g::require(h.at("schema_version")==2&&h.at("raw_and_attitude_period_us")==5000,"200 Hz schema not explicit");
        unsigned midpoints=0;while(std::getline(input,line)){const auto row=Json::parse(line);
            if(row.at("role")=="imu_raw"&&row.at("acquired_us").get<uint64_t>()%10000==5000){++midpoints;
                near(row.at("values")[0].get<double>(),3,1e-8,"new 200 Hz sample was not generated from independent dynamics");}}
        g::require(midpoints==4,"missing independent midpoint samples");}
    bool bad_rate=false;try{(void)generate(trace,directory/"invalid-packets.jsonl",directory/"invalid-truth.jsonl",2500);}catch(const std::exception&){bad_rate=true;}
    g::require(bad_rate&&!std::filesystem::exists(directory/"invalid-packets.jsonl"),"unsupported rate created evidence");
    // Only individually named files created in this newly owned test directory.
    for(const auto& path:{trace,packets,truth,fast_packets,fast_truth})std::filesystem::remove(path);
    std::filesystem::remove(directory);
    std::cout<<"native_gait_forward self-test passed; no observer/control admission\n";
}
}
int main(int argc,char** argv){try{
    if(argc==2&&std::string(argv[1])=="--self-test"){selfTest();return 0;}
    if(argc>=2&&std::string(argv[1])=="--export-position-polynomials"){
        g::require(argc==4&&std::string(argv[3])=="--development-only",
            "usage: generate_native_gait_packets --export-position-polynomials TRACE --development-only");
        exportPositionPolynomials(argv[2]);return 0;}
    if(argc>=2&&std::string(argv[1])=="--export-motion-polynomials"){
        g::require(argc==4&&std::string(argv[3])=="--development-only",
            "usage: generate_native_gait_packets --export-motion-polynomials TRACE --development-only");
        exportPositionPolynomials(argv[2],true);return 0;}
    if(argc>=2&&std::string(argv[1])=="--audit-envelope"){
        g::require((argc==4||argc==6)&&std::string(argv[3])=="--development-only","usage: generate_native_gait_packets --audit-envelope TRACE --development-only [--panels 8|16|32|64|128|256]");
        unsigned panels=64;
        if(argc==6){const std::string value=argv[5];g::require(std::string(argv[4])=="--panels"&&(value=="8"||value=="16"||value=="32"||value=="64"||value=="128"||value=="256"),"invalid audit panel choice");panels=unsigned(std::stoul(value));}
        std::cout<<auditEnvelopeFile(argv[2],panels).dump()<<'\n';return 0;}
    uint64_t imu_period_us=10000;
    if(argc==7){g::require(std::string(argv[5])=="--imu-rate"&&(std::string(argv[6])=="100"||std::string(argv[6])=="200"),"invalid explicit IMU rate");imu_period_us=std::string(argv[6])=="200"?5000:10000;}
    if((argc==5||argc==7)&&std::string(argv[1])=="--batch"){const std::filesystem::path prefix=argv[2],out=argv[3];
        g::require(std::string(argv[4])=="--development-only","explicit development flag required");
        std::vector<std::filesystem::path> inputs;const auto parent=prefix.has_parent_path()?prefix.parent_path():std::filesystem::path{"."};
        for(const auto& e:std::filesystem::directory_iterator(parent))if(e.is_regular_file()&&e.path().extension()==".jsonl"&&e.path().filename().string().starts_with(prefix.filename().string()))inputs.push_back(e.path());
        std::sort(inputs.begin(),inputs.end());g::require(!inputs.empty(),"no traces match prefix");g::require(!std::filesystem::exists(out)&&std::filesystem::create_directory(out),"new output directory required");
        for(const auto& input:inputs){const auto stem=input.stem().string();std::cout<<generate(input,out/(stem+"-packets.jsonl"),out/(stem+"-truth.jsonl"),imu_period_us).dump()<<'\n';}return 0;
    }
    g::require((argc==5||argc==7)&&std::string(argv[4])=="--development-only","usage: generate_native_gait_packets TRACE PACKETS TRUTH --development-only [--imu-rate 100|200] | --batch TRACE_PREFIX NEW_DIRECTORY --development-only [--imu-rate 100|200] | --self-test");
    std::cout<<generate(argv[1],argv[2],argv[3],imu_period_us).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}

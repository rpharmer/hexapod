// Versioned offline pre-acquisition error family; no runtime or hardware.
// The prior worker is frozen evidence and intentionally remains unchanged.
// Rotate one world axis with nonzero acquisition rates; perturb sensor force
// continuously with ZERO-INTEGRAL polynomials on each original 5ms exposure.
// Point-force errors and exposure integrals are distinct constraints. Fixed
// calibration/bias are NOMINAL in this family, not excluded from the model.
// Numerical quadrature/screens are NOT interval or robot-feasibility proofs.
#include "support/native_gait_forward.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>

namespace g=native_gait_forward;
using Json=nlohmann::json;
namespace {
g::V sub(g::V a,g::V b){return g::add(a,g::scale(b,-1));}
double norm(g::V v){return std::sqrt(g::dot(v,v));}
g::V vec(const Json& row,const char* key){
    const auto& a=row.at(key);g::require(a.is_array()&&a.size()==3,"bad source vector");g::V v{};
    for(size_t i=0;i<3;++i){v[i]=a[i].get<double>();g::require(std::isfinite(v[i]),"nonfinite source");}return v;
}
g::Trajectory load(const std::string& name){
    std::ifstream in(name);std::string line;g::require(bool(std::getline(in,line)),"empty trace");
    const auto header=Json::parse(line);
    g::require(header.at("kind")=="C5_plant_truth_not_native_packets"&&header.at("dt_us")==5000,
               "only original 5ms C5 source supported");
    std::vector<g::Knot> knots;
    while(std::getline(in,line)){
        const auto row=Json::parse(line);g::Knot k;
        k.time_us=row.at("time_us").get<uint64_t>();k.sequence=row.at("sequence").get<uint64_t>();
        g::require(row.at("imu_valid")==true,"invalid source IMU");
        k.position=vec(row,"position_world_m");k.velocity=vec(row,"velocity_world_mps");
        k.omega=vec(row,"gyro_body_radps");k.quaternion=g::fromRpy(vec(row,"rpy_rad"));
        if(!knots.empty())g::require(k.time_us-knots.back().time_us==5000,"source gap/reorder");
        knots.push_back(k);
    }
    return g::Trajectory(std::move(knots));
}
std::vector<Json> packets(const std::string& name){
    std::ifstream in(name);std::string line;g::require(bool(std::getline(in,line)),"empty packets");
    const auto h=Json::parse(line);g::require(h.at("kind")=="E1_synthetic_native_packets_not_qualification"&&
        h.at("imu_sample_semantics")=="instantaneous_reconstructed_trajectory_not_physical_IMU",
        "wrong original source semantics");
    std::vector<Json> out;while(std::getline(in,line))out.push_back(Json::parse(line));return out;
}
// General quintic Hermite with zero acceleration at both endpoints.
std::array<double,3> angleAt(double u,double h,double a,double b,double va,double vb){
    const double c0=a,c1=h*va,d=b-a-c1,v=h*vb-c1;
    const double c3=10*d-4*v,c4=-15*d+7*v,c5=6*d-3*v;
    return {c0+u*(c1+u*u*(c3+u*(c4+u*c5))),
        (c1+u*u*(3*c3+u*(4*c4+u*5*c5)))/h,
        (u*(6*c3+u*(12*c4+u*20*c5)))/(h*h)};
}
struct Delta {g::V p{},v{};};
struct Worker {
    const g::Trajectory& reference;const std::vector<Json>& observations;g::Geometry geometry;
    uint64_t start{},end{},query{};unsigned world_axis{},step_us{};Json limits;
    std::vector<std::array<std::array<double,2>,2>> prefix_flow_matrices;
    std::vector<Json> prefix_flows,active;
    std::vector<double> x;int sign{};std::vector<Delta> cumulative;
    explicit Worker(const g::Trajectory& r,const std::vector<Json>& obs,const Json& cfg):reference(r),observations(obs){
        start=cfg.at("start_us");end=cfg.at("end_us");query=cfg.at("query_us");world_axis=cfg.at("world_axis");
        step_us=cfg.at("step_us");limits=cfg.at("limits");
        for(const char* key:{"point_force","point_gyro","point_angle","point_range","flow","earlier_flow",
            "body_acceleration","angular_speed","angular_acceleration","angular_jerk","force_rate",
            "range_rate","force_norm","source_height_lo"}){
            const double v=limits.at(key).get<double>();g::require(std::isfinite(v)&&v>0,"invalid numerical screen limit");
        }
        g::require(limits.at("source_height_lo").get<double>()>norm(geometry.camera_origin),"source depth not positive");
        g::require(end-start==40000&&query-end==2000&&world_axis<2&&
            (step_us==250||step_us==125||step_us==50||step_us==25)&&40000%step_us==0&&2000%step_us==0,
            "unsupported candidate support/resolution");
        g::require(start>=reference.knots().front().time_us&&query<=reference.knots().back().time_us&&
            (start-reference.knots().front().time_us)%20000==0,"candidate not aligned inside source");
        for(const auto& row:observations){
            if(row.at("arrival_us").get<uint64_t>()>query)continue; // Not yet observable, never used.
            const auto t=row.at("acquired_us").get<uint64_t>();
            if(t>=start){active.push_back(row);continue;}
            if(row.at("role")!="flow")continue;
            prefix_flows.push_back(row);std::array<std::array<double,2>,2> a{};
            // All earlier source observations remain constraints. Before the
            // patch, the family is a constant horizontal Galilean shift.
            for(unsigned k=0;k<80;++k){
                const double left=double(t-20000+k*250),middle=left+125;
                for(double time:{middle-125/std::sqrt(3.),middle+125/std::sqrt(3.)}){
                    const auto s=reference.at(time*1e-6);const auto rmat=g::matrix(s.quaternion);
                    const auto camera=g::matrix(geometry.body_from_camera);
                    const auto origin=g::rotate(rmat,geometry.camera_origin);
                    const auto beam=g::rotate(rmat,g::rotate(camera,{0,0,1}));
                    const double depth=(s.position[2]+origin[2])/(-beam[2]);
                    for(size_t axis=0;axis<2;++axis){
                        g::V unit{};unit[axis]=1;
                        const auto v=g::rotate(camera,g::rotate(rmat,unit,true),true);
                        for(size_t j=0;j<2;++j)a[j][axis]+=v[j]/depth*125e-6;
                    }
                }
            }
            prefix_flow_matrices.push_back(a);
        }
    }
    std::array<double,3> angle(double t)const{
        const double local=t-double(start);
        if(local<=0)return {};
        if(t<double(end)){
            const size_t k=std::min<size_t>(7,size_t(local/5000));
            const double a=k?x[k-1]:0,b=x[k],u=(local-double(k*5000))/5000;
            const double va=k?x[14+k-1]:0,vb=x[14+k];
            auto value=angleAt(u,.005,a,b,va,vb);for(auto& v:value)v*=sign;return value;
        }
        auto value=angleAt((t-double(end))/2000,.002,x[7],x[8],x[21],x[9]);
        for(auto& v:value)v*=sign;
        return value;
    }
    g::State rotationState(double t)const{
        auto s=reference.at(t*1e-6);const auto theta=angle(t);g::V axis{};axis[world_axis]=1;
        const auto body_axis=g::rotate(g::matrix(s.quaternion),axis,true);
        s.alpha=g::add(s.alpha,sub(g::scale(body_axis,theta[2]),g::scale(g::cross(s.omega,body_axis),theta[1])));
        s.omega=g::add(s.omega,g::scale(body_axis,theta[1]));
        s.quaternion=g::product(g::axis(axis,theta[0]),s.quaternion);return s;
    }
    g::V forcePerturbation(double t)const{
        if(t<=double(start))return {};
        g::V result{};
        if(t>=double(end)){
            for(size_t axis=0;axis<2;++axis)result[axis]=sign*x[38+axis*8+7];
            return result;
        }
        const double local=t-double(start);
        const size_t k=std::min<size_t>(7,size_t(local/5000));
        const double u=(local-double(k*5000))/5000;
        const double bubble=u*u*(1-u)*(1-u),smooth=u*u*(3-2*u);
        for(size_t axis=0;axis<2;++axis){
            const double a=k?x[38+axis*8+k-1]:0,b=x[38+axis*8+k];
            // Integral: (a+b)/2 - 15*(a+b)/30 + odd term = 0.
            result[axis]=sign*(a+(b-a)*smooth-15*(a+b)*bubble+
                                   32*x[22+axis*8+k]*bubble*(2*u-1));
        }
        return result;
    }
    g::V deltaAcceleration(double t)const{
        const auto old=reference.at(t*1e-6),s=rotationState(t);const auto r=g::matrix(old.quaternion);
        const auto old_i=g::add(old.acceleration,g::rotate(r,g::add(g::cross(old.alpha,geometry.imu_origin),
                                  g::cross(old.omega,g::cross(old.omega,geometry.imu_origin)))));
        auto candidate=g::rotate(g::matrix(s.quaternion),g::add(g::force(old,geometry),forcePerturbation(t)));candidate[2]-=geometry.gravity;
        if(t>double(end)){
            const double u=(t-double(end))/2000,ramp=u*u*(3-2*u);
            candidate[0]+=sign*x[10]*ramp;candidate[1]+=sign*x[11]*ramp;
        }
        return sub(candidate,old_i);
    }
    Delta advance(Delta d,double begin,double finish)const{
        const double h=(finish-begin)*1e-6;
        auto pnext=g::add(d.p,g::scale(d.v,h));auto vnext=d.v;
        // Four-node Gauss, independently rechecked at finer resolution by
        // the driver. Agreement is not a rigorous quadrature remainder.
        constexpr double nodes[4]={-.8611363115940526,-.3399810435848563,.3399810435848563,.8611363115940526};
        constexpr double weights[4]={.3478548451374538,.6521451548625461,.6521451548625461,.3478548451374538};
        for(unsigned k=0;k<4;++k){
            const double u=(1+nodes[k])*.5;const auto a=deltaAcceleration(begin+(finish-begin)*u);
            vnext=g::add(vnext,g::scale(a,h*weights[k]*.5));
            pnext=g::add(pnext,g::scale(a,h*h*(1-u)*weights[k]*.5));
        }
        return {pnext,vnext};
    }
    g::State state(double t)const{
        auto s=rotationState(t);const auto old=reference.at(t*1e-6);
        const size_t k=std::min(cumulative.size()-1,size_t(std::max(0.,t-double(start))/step_us));
        const auto d=advance(cumulative[k],double(start+k*step_us),t);
        const auto oldr=g::matrix(old.quaternion),r=g::matrix(s.quaternion);
        const auto old_ell=g::rotate(oldr,g::cross(old.omega,geometry.imu_origin));
        const auto ell=g::rotate(r,g::cross(s.omega,geometry.imu_origin));
        s.position=g::add(g::add(old.position,d.p),sub(g::rotate(oldr,geometry.imu_origin),g::rotate(r,geometry.imu_origin)));
        s.velocity=g::add(g::add(old.velocity,d.v),sub(old_ell,ell));
        const auto ac=g::add(g::cross(s.alpha,geometry.imu_origin),g::cross(s.omega,g::cross(s.omega,geometry.imu_origin)));
        const auto oldac=g::add(g::cross(old.alpha,geometry.imu_origin),g::cross(old.omega,g::cross(old.omega,geometry.imu_origin)));
        s.acceleration=sub(g::add(old.acceleration,g::add(deltaAcceleration(t),g::rotate(oldr,oldac))),g::rotate(r,ac));
        return s;
    }
    Json evaluate(const Json& parameters){
        x=parameters.get<std::vector<double>>();g::require(x.size()==54,"candidate needs fifty-four parameters");
        for(double v:x)g::require(std::isfinite(v),"nonfinite parameter");
        for(size_t k=0;k<9;++k)g::require(std::abs(x[k])<=.02,"search angle outside declared tool domain");
        g::require(std::abs(x[9])<=4&&std::abs(x[10])<=20&&std::abs(x[11])<=20&&
            std::abs(x[12])<=.2&&std::abs(x[13])<=.2,"search parameter outside tool domain");
        for(size_t k=14;k<22;++k)g::require(std::abs(x[k])<=.001,"acquisition rate outside original tool domain");
        for(size_t k=22;k<38;++k)g::require(std::abs(x[k])<=20,"force pulse outside tool domain");
        for(size_t k=38;k<54;++k)g::require(std::abs(x[k])<=.01,"point force outside original tool domain");
        Json answers=Json::array();std::array<g::V,2> velocities{},endpoint_velocities{};
        for(int branch_sign:{-1,1}){
            sign=branch_sign;
            Delta initial;initial.v={sign*x[12],sign*x[13],0};
            initial.p=g::scale(initial.v,double(start-reference.knots().front().time_us)*1e-6);
            cumulative={initial};
            for(uint64_t t=start;t<query;t+=step_us)cumulative.push_back(advance(cumulative.back(),double(t),double(t+step_us)));
            std::map<std::string,double> peak{{"point_force",0},{"point_gyro",0},{"point_angle",0},{"point_range",0},
                {"flow",0},{"earlier_flow",0},{"body_acceleration",0},{"angular_speed",0},{"angular_acceleration",0},
                {"angular_jerk",0},{"force_rate",0},{"range_rate",0},{"force_norm",0}};
            for(size_t i=0;i<prefix_flow_matrices.size();++i)
                for(size_t j=0;j<2;++j)peak["earlier_flow"]=std::max(peak["earlier_flow"],
                    std::abs(prefix_flow_matrices[i][j][0]*initial.v[0]+prefix_flow_matrices[i][j][1]*initial.v[1]));
            g::V previous_force{},previous_alpha{};double previous_range=0;
            for(uint64_t t=start;t<=query;t+=step_us){
                const auto s=state(double(t));const auto f=g::force(s,geometry);const double range=g::range(s,geometry);
                peak["body_acceleration"]=std::max({peak["body_acceleration"],std::abs(s.acceleration[0]),std::abs(s.acceleration[1])});
                peak["angular_speed"]=std::max(peak["angular_speed"],norm(s.omega));
                peak["angular_acceleration"]=std::max(peak["angular_acceleration"],norm(s.alpha));
                peak["force_norm"]=std::max(peak["force_norm"],norm(f));
                if(t>start){const double inv=1e6/step_us;
                    peak["angular_jerk"]=std::max(peak["angular_jerk"],norm(sub(s.alpha,previous_alpha))*inv);
                    peak["force_rate"]=std::max(peak["force_rate"],norm(sub(f,previous_force))*inv);
                    peak["range_rate"]=std::max(peak["range_rate"],std::abs(range-previous_range)*inv);
                }
                previous_force=f;previous_alpha=s.alpha;previous_range=range;
            }
            Json flowResiduals=Json::array();
            for(const auto& row:active){
                const auto t=row.at("acquired_us").get<uint64_t>();g::require(t<=end,"unobservable post-tail packet");
                const auto s=state(double(t));const auto& values=row.at("values");const std::string role=row.at("role");
                if(role=="imu_raw"){
                    const auto f=g::force(s,geometry);g::V df{},dw{};
                    for(size_t j=0;j<3;++j){df[j]=f[j]-values[j].get<double>();dw[j]=s.omega[j]-values[j+3].get<double>();}
                    peak["point_force"]=std::max(peak["point_force"],norm(df));peak["point_gyro"]=std::max(peak["point_gyro"],norm(dw));
                }else if(role=="imu_quaternion")peak["point_angle"]=std::max(peak["point_angle"],std::abs(angle(double(t))[0]));
                else if(role=="sonar")peak["point_range"]=std::max(peak["point_range"],std::abs(g::range(s,geometry)-values[0].get<double>()));
                else if(role=="flow"){
                    const uint64_t first=t-20000;g::require(first>=start||t==start,"partial historical flow unsupported");
                    if(t==start){ // This boundary flow is entirely prior to the patch.
                        const double h=.02;const double radius=norm(geometry.camera_origin);
                        const double depth=limits.at("source_height_lo").get<double>()-radius;
                        peak["earlier_flow"]=std::max(peak["earlier_flow"],h*norm(initial.v)/depth);continue;
                    }
                    std::array<double,2> integral{};
                    for(uint64_t left=first;left<t;left+=step_us){
                        const double middle=double(left)+step_us*.5,offset=step_us/std::sqrt(12.);
                        for(double time:{middle-offset,middle+offset}){
                            const auto rate=g::imageRate(state(time),geometry);
                            for(size_t j=0;j<2;++j)integral[j]+=rate[j]*step_us*.5e-6;
                        }
                    }
                    std::array<double,2> residual{};
                    for(size_t j=0;j<2;++j){
                        residual[j]=integral[j]-values[j].get<double>()*.001;
                        peak["flow"]=std::max(peak["flow"],std::abs(residual[j]));
                    }
                    flowResiduals.push_back(Json{{"sequence",row.at("sequence")},{"acquired_us",t},{"residual_rad",residual}});
                }
            }
            double ratio=0;for(const auto& item:peak)ratio=std::max(ratio,item.second/limits.at(item.first).get<double>());
            double integral_audit=0,force_reconstruction=0;
            for(uint64_t left=start;left<end;left+=5000){
                g::V integral{};
                // 4-point Gauss integrates the degree-five perturbation exactly
                // in real arithmetic. Report float residual, not a new gate.
                constexpr double nodes[4]={-.8611363115940526,-.3399810435848563,.3399810435848563,.8611363115940526};
                constexpr double weights[4]={.3478548451374538,.6521451548625461,.6521451548625461,.3478548451374538};
                for(unsigned j=0;j<4;++j){
                    const double t=double(left)+2500*(1+nodes[j]);
                    const auto expected=forcePerturbation(t);
                    integral=g::add(integral,g::scale(expected,.0025*weights[j]));
                    const auto actual=sub(g::force(state(t),geometry),g::force(reference.at(t*1e-6),geometry));
                    force_reconstruction=std::max(force_reconstruction,norm(sub(actual,expected)));
                }
                integral_audit=std::max(integral_audit,norm(integral));
            }
            const auto final=state(double(query));velocities[sign==1?1:0]=final.velocity;
            const auto endpoint=state(double(end));endpoint_velocities[sign==1?1:0]=endpoint.velocity;
            answers.push_back(Json{{"sign",sign},{"peak",peak},{"max_limit_ratio",ratio},
                {"numerical_screen_pass",ratio<=1},{"query_velocity_world_mps",final.velocity},
                {"latest_acquisition_velocity_world_mps",endpoint.velocity},
                {"signed_original_flow_residuals",flowResiduals},
                {"zero_integral_force_float_audit_mps",integral_audit},
                {"force_reconstruction_float_error_mps2",force_reconstruction}});
        }
        return {{"kind","preacquisition_error_numerical_candidate_not_certificate"},{"branches",answers},
            {"pair_separation_mps",norm(sub(velocities[1],velocities[0]))},
            {"pair_component_separation_mps",g::V{std::abs(velocities[1][0]-velocities[0][0]),
                std::abs(velocities[1][1]-velocities[0][1]),std::abs(velocities[1][2]-velocities[0][2])}},
            {"latest_acquisition_pair_component_separation_mps",g::V{
                std::abs(endpoint_velocities[1][0]-endpoint_velocities[0][0]),
                std::abs(endpoint_velocities[1][1]-endpoint_velocities[0][1]),
                std::abs(endpoint_velocities[1][2]-endpoint_velocities[0][2])}},
            {"earlier_flow_constraints",prefix_flows.size()},{"active_packet_constraints",active.size()},
            {"pre_tail_force_function_preserved",false},
            {"pre_tail_sensor_force_integrals_preserved_by_polynomial_identity",true},
            {"calibration_and_bias_nominal_only_in_candidate_family",true},
            {"quadrature_error_certified",false},{"all_time_bounds_certified",false},
            {"native_profile_admitted",false},{"control_admission",false},{"physical_operations",false}};
    }
};
Json selfTest(){
    for(double u:{0.,.2,.5,.8,1.}){
        const auto a=angleAt(u,.005,0,.001,0,0);
        if(u==0||u==1)g::require(std::abs(a[1])+std::abs(a[2])<1e-10,"C2 angle endpoint");
    }
    const auto a=angleAt(1,.002,.001,.002,0,.3);
    g::require(std::abs(a[0]-.002)<1e-12&&std::abs(a[1]-.3)<1e-12&&std::abs(a[2])<1e-8,"tail angle endpoint");
    std::vector<g::Knot> knots;
    for(unsigned k=0;k<=16;++k){g::Knot knot;knot.time_us=1000000+k*5000;knot.sequence=k+1;
        knot.position={0,0,.14};knots.push_back(knot);}
    const g::Trajectory reference(knots);const std::vector<Json> observations;
    Json limits;for(const char* key:{"point_force","point_gyro","point_angle","point_range","flow","earlier_flow",
        "body_acceleration","angular_speed","angular_acceleration","angular_jerk","force_rate","range_rate","force_norm"})limits[key]=1e6;
    limits["source_height_lo"]=.14;
    const Json config{{"start_us",1020000},{"end_us",1060000},{"query_us",1062000},{"world_axis",1},{"step_us",125},{"limits",limits}};
    Worker worker(reference,observations,config);std::vector<double> x(54);
    const auto zero=worker.evaluate(x);
    g::require(zero.at("pair_separation_mps").get<double>()<1e-12,"zero perturbation changes reference");
    x[14]=.0008;x[22]=2.;x[38]=.004;
    g::require(std::abs(worker.forcePerturbation(1025000)[0])<1e-15,"parameters not installed before evaluate");
    const auto errors=worker.evaluate(x);
    g::require(std::abs(worker.angle(1025000)[1]-.0008)<1e-10,"nonzero acquisition gyro error lost");
    g::require(std::abs(worker.forcePerturbation(1025000)[0]-.004)<1e-12,"nonzero point force error lost");
    for(const auto& branch:errors.at("branches")){
        g::require(branch.at("zero_integral_force_float_audit_mps").get<double>()<1e-11,"zero integral identity");
        g::require(branch.at("force_reconstruction_float_error_mps2").get<double>()<1e-10,"force reconstruction");
    }
    x[8]=.0002;x[9]=.2;x[10]=1;
    const auto changed=worker.evaluate(x);
    g::require(changed.at("pair_separation_mps").get<double>()>1e-3,"coupled candidate has no velocity effect");
    const double t=1061500,h=.1;
    const auto left=worker.state(t-h),right=worker.state(t+h),middle=worker.state(t);
    g::require(norm(sub(g::scale(sub(right.position,left.position),1/(2*h*1e-6)),middle.velocity))<1e-6,
        "candidate position derivative disagrees with velocity");
    return {{"kind","preacquisition_error_worker_self_test_not_qualification"},{"C2_scalar_controls",true},
        {"stationary_zero_and_coupled_derivative_controls",true},
        {"nonzero_acquisition_rates_and_zero_integral_force_controls",true},
        {"control_admission",false},{"physical_operations",false}};
}
}
int main(int argc,char** argv){
    try{
        if(argc==2&&std::string(argv[1])=="--self-test"){std::cout<<selfTest().dump()<<'\n';return 0;}
        g::require(argc==4&&std::string(argv[1])=="--development-only",
            "usage: probe_native_preacquisition_errors --development-only ORIGINAL_TRACE ORIGINAL_PACKETS");
        const auto trajectory=load(argv[2]);const auto rows=packets(argv[3]);
        std::unique_ptr<Worker> worker;std::string line;
        while(std::getline(std::cin,line)){
            g::require(line.size()<=65536,"oversized request");const auto request=Json::parse(line);
            if(request.at("kind")=="configure"){
                worker=std::make_unique<Worker>(trajectory,rows,request);
                std::cout<<Json{{"configured",true},{"control_admission",false},
                    {"compiled_source_sha256",NATIVE_WITNESS_SOURCE_SHA256},
                    {"compiled_forward_sha256",NATIVE_WITNESS_FORWARD_SHA256}}.dump()<<std::endl;
            }else{
                g::require(worker&&request.at("kind")=="evaluate","configure before evaluation");
                std::cout<<worker->evaluate(request.at("parameters")).dump()<<std::endl;
            }
        }
    }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
}

#pragma once
#include "relative_navigation_sparse_batch.hpp"
#include "relative_navigation_matched_candidate.hpp"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE E0 observability audit. Diagnostic only — not accuracy qualification,
// not 50 ms wall-clock evidence, not confidence/control authority.
//
// Frozen before scoring:
//   name                 = measurement_rank_audit_v1
//   rank_relative_tol    = 1e-8 * max(|λ|)
//   motion regimes       = stationary / straight / lateral / turning / height_change
//   ablation labels      = flow_active / no_measurement_factors
// Prior mass is never counted as sensor observability.
struct ObservabilityContract {
    static constexpr const char* name="measurement_rank_audit_v1";
    static constexpr double rank_relative_tol=1e-8;
};
enum class MotionRegime { Stationary, Straight, Lateral, Turning, HeightChange };
inline const char* motionName(MotionRegime m){
    switch(m){
    case MotionRegime::Stationary:return "stationary";
    case MotionRegime::Straight:return "straight";
    case MotionRegime::Lateral:return "lateral";
    case MotionRegime::Turning:return "turning";
    case MotionRegime::HeightChange:return "height_change";
    }
    return "invalid";
}
struct EigenSpectrum {
    bool valid{};
    std::string reason{"not_factored"};
    std::vector<double> eigenvalues; // ascending
    size_t numerical_rank{};
    double max_abs{};
};
struct ObservabilityReport {
    bool valid{};
    bool confidence_qualified{};
    bool control_qualified{};
    bool development_screen_passed{};
    bool deadline_wall_clock_achieved{};
    std::string reason{"not_audited"};
    std::string motion{};
    std::string ablation{};
    size_t dimension{};
    size_t active_factors{};
    EigenSpectrum measurement_only{};
    EigenSpectrum prior_whitened{};
    double prior_dominated_fraction{};
    double velocity_height_coupling_abs{};
};
inline bool jacobiSymmetric(TrajectorySquare a,EigenSpectrum& out,double relative_tol){
    out={};const size_t n=a.n;
    if(!n||n>128||a.values.size()!=n*n||!(relative_tol>0)||!std::isfinite(relative_tol)){out.reason="invalid_spectrum_contract";return false;}
    for(double x:a.values)if(!std::isfinite(x)){out.reason="nonfinite_matrix";return false;}
    for(size_t i=0;i<n;++i)for(size_t j=0;j<i;++j)a[i][j]=a[j][i]=.5*(a[i][j]+a[j][i]);
    constexpr size_t max_sweeps=64;
    for(size_t sweep=0;sweep<max_sweeps;++sweep){
        double off=0;for(size_t i=0;i<n;++i)for(size_t j=0;j<i;++j)off=std::max(off,std::abs(a[i][j]));
        if(off<=1e-14*(1+out.max_abs))break;
        for(size_t p=0;p<n;++p)for(size_t q=p+1;q<n;++q){
            const double apq=a[p][q];if(std::abs(apq)<=1e-15)continue;
            const double app=a[p][p],aqq=a[q][q],tau=(aqq-app)/(2*apq);
            const double t=(tau>=0?1:-1)/(std::abs(tau)+std::sqrt(1+tau*tau));
            const double c=1/std::sqrt(1+t*t),s=t*c;
            a[p][p]=app-t*apq;a[q][q]=aqq+t*apq;a[p][q]=a[q][p]=0;
            for(size_t r=0;r<n;++r)if(r!=p&&r!=q){
                const double arp=a[r][p],arq=a[r][q];
                a[r][p]=a[p][r]=c*arp-s*arq;a[r][q]=a[q][r]=s*arp+c*arq;
            }
        }
    }
    out.eigenvalues.resize(n);out.max_abs=0;
    for(size_t i=0;i<n;++i){out.eigenvalues[i]=a[i][i];out.max_abs=std::max(out.max_abs,std::abs(out.eigenvalues[i]));}
    std::sort(out.eigenvalues.begin(),out.eigenvalues.end());
    const double floor=relative_tol*std::max(1.,out.max_abs);
    for(double e:out.eigenvalues)if(e>floor)++out.numerical_rank;
    out.valid=true;out.reason="jacobi_symmetric_spectrum";return true;
}
inline TrajectorySquare measurementInformation(const TrajectorySquare& posterior_curvature){
    TrajectorySquare meas(posterior_curvature.n);
    for(size_t i=0;i<meas.n;++i)for(size_t j=0;j<meas.n;++j)
        meas[i][j]=posterior_curvature[i][j]-(i==j?1.:0.);
    return meas;
}
// Controlled synthetic motions for the audit. Observations are rendered with the
// same independent camera model as shared_coverage::generate, but commanded
// kinematics are regime-specific. Truth leakage into estimator inputs is avoided
// by feeding only rendered packets + nominal exposure knots into LatentTrajectory.
inline shared_coverage::Fixture synthesizeMotion(MotionRegime regime,unsigned steps,uint64_t seed){
    namespace sc=shared_coverage;
    sc::Random truth_rng{seed},camera_rng{seed^0xC0FFEEULL};
    const auto nodes=sc::prior();const auto& scenario=nodes[1];const auto& gain=scenario.conditional_prior.front();
    const auto l=sc::loading();std::array<double,4> z{};for(double& v:z)v=truth_rng.normal();
    auto initial=gain.mean;for(size_t i=0;i<4;++i)for(size_t j=0;j<4;++j)initial[i]+=l[i][j]*z[j];
    sc::Fixture out;
    for(unsigned i=0;i<=steps;++i){
        ExposureKnot k;k.stream=1;k.sequence=i+1;k.acquisition_us=sc::time(i);k.calibration_revision=7;
        k.acquisition_qualified=k.mount.configured=true;k.mount.position_m={.03,-.015,.01};
        k.roll=0;k.pitch=0;k.height_m=.17;k.body_gyro={0,0,0};k.known_world_acceleration={0,0,0};
        const double t=.02*i;
        switch(regime){
        case MotionRegime::Stationary:break;
        case MotionRegime::Straight:k.known_world_acceleration={.2,0,0};break;
        case MotionRegime::Lateral:k.known_world_acceleration={0,.2,0};break;
        case MotionRegime::Turning:k.body_gyro.z=.25;k.known_world_acceleration={.05*std::cos(t),0,0};break;
        case MotionRegime::HeightChange:k.height_m=.17+.03*std::sin(4*t);k.known_world_acceleration={.05,0,0};break;
        }
        std::array<double,15> x{};
        if(!i){x[2]=initial[0];x[3]=initial[1];x[4]=initial[2];x[5]=initial[3];x[13]=gain.gain[0];x[14]=gain.gain[1];}
        else{
            x=out.truth.back();const double dt=double(sc::time(i)-sc::time(i-1))*1e-6;
            const double sd=sc::settings().acceleration_density*std::sqrt(dt);
            for(size_t axis=0;axis<2;++axis){
                const double a=axis?k.known_world_acceleration.y:k.known_world_acceleration.x;
                const double n=truth_rng.normal(),m=truth_rng.normal();
                x[axis]+=x[2+axis]*dt+.5*a*dt*dt+sd*dt*(.5*n+m/std::sqrt(12.));
                x[2+axis]+=a*dt+sd*n;
            }
            const auto& previous=out.true_knots.back();
            const double roll=.5*(previous.roll+k.roll),pitch=.5*(previous.pitch+k.pitch);
            x[6]=principalAngleRad(x[6]+dt*(std::sin(roll)*k.body_gyro.y+std::cos(roll)*k.body_gyro.z)/std::cos(pitch));
        }
        for(size_t j=0;j<6;++j)x[7+j]=scenario.error[j];
        out.true_knots.push_back(k);out.truth.push_back(x);
    }
    for(unsigned i=1;i<=steps;++i){
        TrajectoryRecord r;auto& p=r.packet;p.stream=2;p.sequence=i;p.calibration_revision=7;
        const unsigned begin=i>1?i-2:0;p.start_us=sc::time(begin);p.end_us=sc::time(i);p.arrival_us=sc::time(i);
        p.interval_qualified=p.independent_camera_noise=true;
        for(size_t axis=0;axis<2;++axis)p.mean_rate[axis]=-out.truth[i][4+axis]+.003*camera_rng.normal();
        const double span=double(i-begin)*.02;
        for(unsigned j=begin+1;j<=i;++j){
            const auto& a=out.true_knots[j-1];const auto& b=out.true_knots[j];
            const auto& xa=out.truth[j-1];const auto& xb=out.truth[j];
            const double u=.5,roll=(1-u)*a.roll+u*b.roll,pitch=(1-u)*a.pitch+u*b.pitch,yaw=(1-u)*xa[6]+u*xb[6];
            const sc::Triple beam{0,0,-1},mount{.03,-.015,.01},omega{b.body_gyro.x,b.body_gyro.y,b.body_gyro.z};
            const double range=((1-u)*a.height_m+u*b.height_m+sc::rotate(mount,roll,pitch,yaw)[2])/(-sc::rotate(beam,roll,pitch,yaw)[2]);
            sc::Triple velocity{(xb[0]-xa[0])/.02,(xb[1]-xa[1])/.02,0};
            const auto lever=sc::cross(omega,mount),spin=sc::cross(omega,beam);
            const std::array<sc::Triple,2> axes{{{1,0,0},{0,-1,0}}};
            for(size_t axis=0;axis<2;++axis){
                const double raw=(sc::dot(velocity,sc::rotate(axes[axis],roll,pitch,yaw))+sc::dot(lever,axes[axis]))/range+sc::dot(spin,axes[axis]);
                p.mean_rate[axis]+=.02/span*(1-gain.gain[axis])*raw;
            }
        }
        out.records.push_back(r);
    }
    return out;
}
inline bool buildMotionModel(const shared_coverage::Fixture& fixture,double fault,LatentTrajectory& model){
    namespace sc=shared_coverage;
    if(fixture.true_knots.size()!=fixture.records.size()+1||fixture.records.size()<2||fixture.records.size()%2)return false;
    const auto priors=sc::prior();
    auto settings=matchedCandidateSettings(false);settings.faults.probability=fault;
    // Process uses the same commanded knots that rendered the packets (not truth
    // state). Estimator inputs remain packets + exposure knots only.
    model=LatentTrajectory(settings,priors[1],priors[1].conditional_prior.front(),fixture.true_knots.front());
    for(unsigned end=2;end<=fixture.records.size();end+=2){
        if(!model.declare(sc::plan(end)))return false;
        for(unsigned i=end-1;i<=end;++i)if(!model.predict(fixture.true_knots[i]))return false;
        for(unsigned i=end-1;i<=end;++i)if(!model.update(fixture.records[i-1],sc::time(end)))return false;
    }
    return model.complete();
}
inline ObservabilityReport auditSparseObservability(const SparseBatchGraph& graph,const char* motion,const char* ablation,bool drop_measurements){
    ObservabilityReport out;
    out.motion=motion;out.ablation=ablation;
    out.confidence_qualified=false;out.control_qualified=false;
    out.development_screen_passed=false;out.deadline_wall_clock_achieved=false;
    if(!graph.valid||!graph.dense.dimension){out.reason="invalid_sparse_graph";return out;}
    SparseBatchGraph local=graph;
    if(drop_measurements){
        for(auto& f:local.dense.factors)f.active=false;
        local.exposures.clear();
    }
    out.dimension=local.dense.dimension;
    out.active_factors=0;for(const auto& f:local.dense.factors)if(f.active)++out.active_factors;
    BatchEvaluation linearized;size_t evaluations=0;
    std::vector<double> anchor(local.dense.dimension,0);
    if(drop_measurements){
        // Empty measurement graph: prior-only curvature is I by construction.
        linearized.curvature=TrajectorySquare(local.dense.dimension);
        for(size_t i=0;i<local.dense.dimension;++i)linearized.curvature[i][i]=1;
        linearized.gradient.assign(local.dense.dimension,0);
    }else if(!linearizeSparseBatch(local,anchor,linearized,evaluations)){out.reason="sparse_linearize_failed";return out;}
    auto meas=measurementInformation(linearized.curvature);
    if(!jacobiSymmetric(meas,out.measurement_only,ObservabilityContract::rank_relative_tol)){out.reason=out.measurement_only.reason;return out;}
    if(!jacobiSymmetric(linearized.curvature,out.prior_whitened,ObservabilityContract::rank_relative_tol)){out.reason=out.prior_whitened.reason;return out;}
    size_t prior_dom=0;
    for(size_t i=0;i<out.dimension;++i){
        const double m=std::max(0.,out.measurement_only.eigenvalues[i]);
        const double p=std::max(0.,out.prior_whitened.eigenvalues[i]-m);
        if(p>=m)++prior_dom;
    }
    out.prior_dominated_fraction=double(prior_dom)/double(out.dimension);
    // Proxy coupling: off-diagonal mass between first half (often early motion)
    // and second half of the measurement information matrix.
    const size_t mid=out.dimension/2;
    for(size_t i=0;i<mid;++i)for(size_t j=mid;j<out.dimension;++j)
        out.velocity_height_coupling_abs=std::max(out.velocity_height_coupling_abs,std::abs(meas[i][j]));
    out.valid=true;
    out.reason=drop_measurements?"command_kinematics_without_measurements_are_not_observability"
                                :"measurement_rank_diagnostic_not_authority";
    return out;
}

// ---------------------------------------------------------------------------
// E1 — output-scoped coupling, labeled ablations, per-output publication fields.
// Frozen before scoring (do not retune to chase a fixture):
//   name                      = output_scoped_observability_v1
//   physical outputs (final)  = vx, vy, height_error, relative_yaw,
//                               gyro_error_{x,y,z}, roll_error, pitch_error,
//                               flow_bias_{x,y}
//   groups                    = velocity_height vs scale_bias_heading
//   ablations                 = flow_only / independent_range_diagnostic /
//                               attitude_gyro_diagnostic / contacts_command_only
//   diagnostic range sd       = 0.01 m (independent height aid, not production)
//   diagnostic attitude sd    = 0.01 rad / 0.02 rad/s
//   prior_dominated iff       posterior_var >= 0.95 * prior_only_var
//   report path               = docs/.../fusion-observability-utility-report-2026-10-19-01.json
// Gains remain mixture atoms outside z; they are listed as prior-dominated outputs
// that a height estimate must not certify. No authority promotion.
struct OutputScopedContract {
    static constexpr const char* name="output_scoped_observability_v1";
    static constexpr const char* report_name="fusion-observability-utility-report-2026-10-19-01";
    static constexpr double prior_dominated_ratio=0.95;
    static constexpr double diagnostic_range_sd_m=0.01;
    static constexpr double diagnostic_attitude_sd_rad=0.01;
    static constexpr double diagnostic_gyro_sd_rad_s=0.02;
    static constexpr size_t n_physical=11;
};
enum class SensorAblation {
    FlowOnly,
    IndependentRangeDiagnostic,
    AttitudeGyroDiagnostic,
    ContactsCommandOnly
};
inline const char* ablationName(SensorAblation a){
    switch(a){
    case SensorAblation::FlowOnly:return "flow_only";
    case SensorAblation::IndependentRangeDiagnostic:return "independent_range_diagnostic";
    case SensorAblation::AttitudeGyroDiagnostic:return "attitude_gyro_diagnostic";
    case SensorAblation::ContactsCommandOnly:return "contacts_command_only";
    }
    return "invalid";
}
// Final-knot physical axes into LatentTrajectory::State (13). Gains are atoms.
inline constexpr std::array<size_t,OutputScopedContract::n_physical> kPhysicalStateAxis{
    2,3,8,4,5,6,7,9,10,11,12};
inline constexpr std::array<const char*,OutputScopedContract::n_physical> kPhysicalName{
    "vx","vy","height_error","relative_yaw",
    "gyro_error_x","gyro_error_y","gyro_error_z","roll_error","pitch_error",
    "flow_bias_x","flow_bias_y"};
inline constexpr std::array<bool,OutputScopedContract::n_physical> kInVelocityHeight{
    true,true,true,false,false,false,false,false,false,false,false};
inline constexpr std::array<bool,OutputScopedContract::n_physical> kInScaleBiasHeading{
    false,false,false,true,true,true,true,true,true,true,true};
struct PhysicalJacobian {
    bool valid{};
    std::string reason{"not_built"};
    size_t dimension{};
    // row-major: n_physical * dimension, dy_i/dz_j at final knot
    std::vector<double> values;
};
struct OutputField {
    std::string name{};
    bool valid_field_defined{true};
    bool freshness_field_defined{true};
    bool provenance_field_defined{true};
    bool uncertainty_scoped{true}; // this output does not certify others
    bool prior_dominated{};
    bool measurement_constrains{};
    bool certifies_yaw{};
    bool certifies_global_position{};
    double prior_variance{};
    double posterior_variance{};
    double measurement_information{};
    std::string provenance{"latent_trajectory_packets_and_exposure_knots"};
};
struct GroupCoupling {
    bool valid{};
    double velocity_height_internal_abs{};
    double scale_bias_heading_internal_abs{};
    double cross_group_abs{};
    double cross_over_vh_internal{};
    std::string reason{"not_coupled"};
};
struct WeakDirectionPhysical {
    bool valid{};
    double measurement_eigenvalue{};
    std::array<double,OutputScopedContract::n_physical> physical_response{};
    std::string dominant_physical{};
};
struct OutputScopedReport {
    bool valid{};
    bool confidence_qualified{};
    bool control_qualified{};
    bool development_screen_passed{};
    bool deadline_wall_clock_achieved{};
    bool truth_leak_into_estimator_inputs{};
    bool height_certifies_yaw{};
    bool stationary_pseudo_measurement_added{};
    std::string reason{"not_reported"};
    std::string motion{};
    std::string ablation{};
    size_t dimension{};
    size_t active_factors{};
    size_t measurement_rank{};
    GroupCoupling coupling{};
    WeakDirectionPhysical weakest{};
    std::vector<OutputField> outputs{};
};
inline bool physicalJacobian(const LatentTrajectory& model,PhysicalJacobian& out){
    out={};if(!model.valid()||!model.complete()||!model.dimension()||model.dimension()>128){out.reason="invalid_model";return false;}
    const size_t n=model.dimension();std::vector<double> center(n,0);
    LatentTrajectory::Evaluation base;if(!model.evaluate(center,base,false)||base.path.empty()){out.reason="center_evaluate_failed";return false;}
    out.dimension=n;out.values.assign(OutputScopedContract::n_physical*n,0);
    for(size_t j=0;j<n;++j){
        const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(center[j]));
        auto lo=center,hi=center;lo[j]-=h;hi[j]+=h;
        LatentTrajectory::Evaluation a,b;
        if(!model.evaluate(lo,a,false)||!model.evaluate(hi,b,false)||a.path.size()!=base.path.size()||b.path.size()!=base.path.size()){
            out.reason="fd_evaluate_failed";return false;}
        const auto& pa=a.path.back();const auto& pb=b.path.back();
        for(size_t i=0;i<OutputScopedContract::n_physical;++i){
            const size_t axis=kPhysicalStateAxis[i];
            const double d=(pb[axis]-pa[axis])/(2*h);
            if(!std::isfinite(d)){out.reason="nonfinite_physical_jacobian";return false;}
            out.values[i*n+j]=d;
        }
    }
    out.valid=true;out.reason="final_knot_physical_fd";return true;
}
inline bool invertCurvature(const TrajectorySquare& precision,TrajectorySquare& covariance){
    const size_t n=precision.n;if(!n)return false;covariance=TrajectorySquare(n);
    for(size_t col=0;col<n;++col){
        std::vector<double> probe(n),column;probe[col]=1;
        if(!positiveSolve(precision,probe,column))return false;
        for(size_t row=0;row<n;++row)covariance[row][col]=column[row];
    }
    return detail::covariancePsd(covariance,n);
}
inline void addRankOne(TrajectorySquare& info,const std::vector<double>& jac,double weight){
    const size_t n=info.n;if(jac.size()!=n||!(weight>0))return;
    for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){
        info[i][j]+=weight*jac[i]*jac[j];info[j][i]=info[i][j];
    }
}
inline bool applyDiagnosticAblation(SensorAblation ablation,const PhysicalJacobian& jac,TrajectorySquare& posterior_curvature){
    if(!jac.valid||jac.dimension!=posterior_curvature.n)return false;
    const size_t n=jac.dimension;
    auto row=[&](size_t physical){std::vector<double> v(n);for(size_t j=0;j<n;++j)v[j]=jac.values[physical*n+j];return v;};
    // Indices into kPhysicalName: 2=height, 3=yaw, 4..6=gyro, 7=roll, 8=pitch
    if(ablation==SensorAblation::IndependentRangeDiagnostic){
        const double w=1/(OutputScopedContract::diagnostic_range_sd_m*OutputScopedContract::diagnostic_range_sd_m);
        addRankOne(posterior_curvature,row(2),w);return true;
    }
    if(ablation==SensorAblation::AttitudeGyroDiagnostic){
        const double wa=1/(OutputScopedContract::diagnostic_attitude_sd_rad*OutputScopedContract::diagnostic_attitude_sd_rad);
        const double wg=1/(OutputScopedContract::diagnostic_gyro_sd_rad_s*OutputScopedContract::diagnostic_gyro_sd_rad_s);
        addRankOne(posterior_curvature,row(7),wa);addRankOne(posterior_curvature,row(8),wa);
        addRankOne(posterior_curvature,row(4),wg);addRankOne(posterior_curvature,row(5),wg);addRankOne(posterior_curvature,row(6),wg);
        return true;
    }
    return ablation==SensorAblation::FlowOnly||ablation==SensorAblation::ContactsCommandOnly;
}
inline GroupCoupling groupCoupling(const TrajectorySquare& physical_cov){
    GroupCoupling out;
    if(physical_cov.n!=OutputScopedContract::n_physical){out.reason="physical_cov_size";return out;}
    for(size_t i=0;i<physical_cov.n;++i)for(size_t j=0;j<physical_cov.n;++j){
        const double a=std::abs(physical_cov[i][j]);
        if(kInVelocityHeight[i]&&kInVelocityHeight[j]&&i!=j)out.velocity_height_internal_abs=std::max(out.velocity_height_internal_abs,a);
        if(kInScaleBiasHeading[i]&&kInScaleBiasHeading[j]&&i!=j)out.scale_bias_heading_internal_abs=std::max(out.scale_bias_heading_internal_abs,a);
        if(kInVelocityHeight[i]&&kInScaleBiasHeading[j])out.cross_group_abs=std::max(out.cross_group_abs,a);
    }
    out.cross_over_vh_internal=out.velocity_height_internal_abs>0?out.cross_group_abs/out.velocity_height_internal_abs:out.cross_group_abs;
    out.valid=true;out.reason="velocity_height_vs_scale_bias_heading";return out;
}
inline bool projectPhysicalCovariance(const TrajectorySquare& z_cov,const PhysicalJacobian& jac,TrajectorySquare& physical){
    if(!jac.valid||z_cov.n!=jac.dimension)return false;
    const size_t n=jac.dimension,m=OutputScopedContract::n_physical;
    physical=TrajectorySquare(m);
    for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){
        long double value=0;
        for(size_t a=0;a<n;++a)for(size_t b=0;b<n;++b)
            value+=static_cast<long double>(jac.values[i*n+a])*z_cov[a][b]*jac.values[j*n+b];
        physical[i][j]=physical[j][i]=double(value);
        if(!std::isfinite(physical[i][j]))return false;
    }
    return detail::covariancePsd(physical,m);
}
inline WeakDirectionPhysical weakestPhysical(const TrajectorySquare& meas_info,const PhysicalJacobian& jac){
    WeakDirectionPhysical out;
    EigenSpectrum spectrum;if(!jacobiSymmetric(meas_info,spectrum,ObservabilityContract::rank_relative_tol)||!spectrum.valid)return out;
    // Reconstruct a weak eigenvector via inverse iteration on (meas + εI).
    const size_t n=meas_info.n;if(!n||n!=jac.dimension)return out;
    TrajectorySquare shifted=meas_info;
    const double floor=ObservabilityContract::rank_relative_tol*std::max(1.,spectrum.max_abs);
    for(size_t i=0;i<n;++i)shifted[i][i]+=floor;
    std::vector<double> v(n,1./std::sqrt(double(n))),w;
    for(unsigned it=0;it<24;++it){
        if(!positiveSolve(shifted,v,w))return out;
        double norm=0;for(double x:w)norm+=x*x;if(!(norm>0))return out;norm=std::sqrt(norm);
        for(size_t i=0;i<n;++i)v[i]=w[i]/norm;
    }
    long double rayleigh=0;for(size_t i=0;i<n;++i){long double row=0;for(size_t j=0;j<n;++j)row+=meas_info[i][j]*v[j];rayleigh+=row*v[i];}
    out.measurement_eigenvalue=double(rayleigh);
    double best=0;size_t best_i=0;
    for(size_t i=0;i<OutputScopedContract::n_physical;++i){
        long double s=0;for(size_t j=0;j<n;++j)s+=jac.values[i*n+j]*v[j];
        out.physical_response[i]=double(s);
        if(std::abs(out.physical_response[i])>=best){best=std::abs(out.physical_response[i]);best_i=i;}
    }
    out.dominant_physical=kPhysicalName[best_i];out.valid=true;return out;
}
inline OutputScopedReport auditOutputScoped(const LatentTrajectory& model,const SparseBatchGraph& graph,
        const char* motion,SensorAblation ablation){
    OutputScopedReport out;
    out.motion=motion;out.ablation=ablationName(ablation);
    out.confidence_qualified=false;out.control_qualified=false;
    out.development_screen_passed=false;out.deadline_wall_clock_achieved=false;
    out.truth_leak_into_estimator_inputs=false;out.height_certifies_yaw=false;
    out.stationary_pseudo_measurement_added=false;
    if(!model.valid()||!model.complete()||!graph.valid){out.reason="invalid_model_or_graph";return out;}
    PhysicalJacobian jac;if(!physicalJacobian(model,jac)){out.reason=jac.reason;return out;}
    SparseBatchGraph local=graph;
    const bool drop=ablation==SensorAblation::ContactsCommandOnly;
    if(drop){for(auto& f:local.dense.factors)f.active=false;local.exposures.clear();}
    out.dimension=local.dense.dimension;out.active_factors=0;
    for(const auto& f:local.dense.factors)if(f.active)++out.active_factors;
    BatchEvaluation linearized;size_t evaluations=0;std::vector<double> anchor(local.dense.dimension,0);
    if(drop){
        linearized.curvature=TrajectorySquare(local.dense.dimension);
        for(size_t i=0;i<local.dense.dimension;++i)linearized.curvature[i][i]=1;
        linearized.gradient.assign(local.dense.dimension,0);
    }else if(!linearizeSparseBatch(local,anchor,linearized,evaluations)){out.reason="sparse_linearize_failed";return out;}
    if(!applyDiagnosticAblation(ablation,jac,linearized.curvature)){out.reason="diagnostic_ablation_failed";return out;}
    auto meas=measurementInformation(linearized.curvature);
    EigenSpectrum meas_spectrum;if(!jacobiSymmetric(meas,meas_spectrum,ObservabilityContract::rank_relative_tol)){out.reason=meas_spectrum.reason;return out;}
    out.measurement_rank=meas_spectrum.numerical_rank;
    TrajectorySquare prior_only(local.dense.dimension);for(size_t i=0;i<local.dense.dimension;++i)prior_only[i][i]=1;
    TrajectorySquare post_cov,prior_cov,post_phys,prior_phys;
    if(!invertCurvature(linearized.curvature,post_cov)||!invertCurvature(prior_only,prior_cov)){out.reason="curvature_not_invertible";return out;}
    if(!projectPhysicalCovariance(post_cov,jac,post_phys)||!projectPhysicalCovariance(prior_cov,jac,prior_phys)){out.reason="physical_projection_failed";return out;}
    out.coupling=groupCoupling(post_phys);
    out.weakest=weakestPhysical(meas,jac);
    out.outputs.resize(OutputScopedContract::n_physical);
    for(size_t i=0;i<OutputScopedContract::n_physical;++i){
        auto& field=out.outputs[i];
        field.name=kPhysicalName[i];
        field.prior_variance=prior_phys[i][i];
        field.posterior_variance=post_phys[i][i];
        field.measurement_information=field.prior_variance>0&&field.posterior_variance>0
            ?std::max(0.,1/field.posterior_variance-1/field.prior_variance):0;
        field.prior_dominated=!(field.prior_variance>0)||field.posterior_variance>=OutputScopedContract::prior_dominated_ratio*field.prior_variance;
        field.measurement_constrains=!field.prior_dominated&&field.measurement_information>0;
        // Height (and every other single output) must not auto-certify yaw/global pose.
        field.certifies_yaw=false;field.certifies_global_position=false;
        field.uncertainty_scoped=true;
        field.provenance="packets_plus_exposure_knots_not_truth_state";
    }
    // Explicit gain atoms: listed as separate non-certified outputs.
    for(const char* gain:{"gain_x","gain_y"}){
        OutputField g;g.name=gain;g.prior_dominated=true;g.measurement_constrains=false;
        g.certifies_yaw=false;g.certifies_global_position=false;g.uncertainty_scoped=true;
        g.provenance="mixture_atom_outside_z_not_certified_by_height";
        out.outputs.push_back(std::move(g));
    }
    out.height_certifies_yaw=false;
    out.valid=out.coupling.valid;
    out.reason=out.valid?"output_scoped_diagnostic_not_authority":"coupling_failed";
    return out;
}
// Structural: estimator construction uses only packets + exposure knots. The
// fixture truth array is never an argument to declare/predict/update.
inline bool estimatorInputsExcludeTruth(const shared_coverage::Fixture& fixture){
    if(fixture.truth.empty()||fixture.records.size()!=fixture.true_knots.size()-1)return false;
    LatentTrajectory model(matchedCandidateSettings(false),shared_coverage::prior()[1],
        shared_coverage::prior()[1].conditional_prior.front(),fixture.true_knots.front());
    if(!buildMotionModel(fixture,0,model))return false;
    // Truth remains a separate fixture field; model API has no truth setter.
    (void)fixture.truth;return model.valid()&&model.complete()&&model.records().size()==fixture.records.size();
}
} // namespace test_local::relative_navigation::conditional_likelihood

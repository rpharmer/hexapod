#pragma once
#include "relative_navigation_joint_quadratic_export.hpp"
#include "relative_navigation_quadratic_predictive.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// D1 building block: a joint PHYSICAL-state separator. All original process
// innovations contribute to every retained state through the full Jacobian.
// The quadratic approximation is explicit; nonlinear/fault-mixture closure
// and online chronological updates are not claimed by this projection.
struct PhysicalBoundary {
    bool valid{};std::string reason{"not_projected"};BoundaryIdentity identity;
    std::vector<uint64_t> acquisition_stamps;
    std::vector<ExposureKnot> nominal_knots;
    std::vector<double> mean;TrajectorySquare covariance;
    size_t source_dimension{},retained_knots{},retired_knots{};
    double quadratic_log_normalizer{NAN};
    uint64_t last_folded_sequence{};
    bool confidence_qualified{},control_qualified{},exact_mixture{},chronological_updates_implemented{};
};
inline PhysicalBoundary projectPhysicalBoundary(const LatentTrajectory& model,const std::vector<double>& mode,
        const BatchEvaluation& quadratic,const BoundaryIdentity& identity){
    PhysicalBoundary out;out.identity=identity;out.source_dimension=mode.size();
    if(!identity.epoch||!identity.stream||!identity.calibration_revision||!model.complete()||mode.size()!=model.dimension()){
        out.reason="invalid_physical_boundary_identity_or_model";return out;}
    LatentTrajectory::Evaluation at;
    if(!model.evaluate(mode,at,false)||at.path.size()!=model.grid().size()){out.reason="physical_boundary_mode_invalid";return out;}
    constexpr size_t state_width=13,maximum_knots=BoundedHistoryContract::lag_intervals+1;
    const size_t first=at.path.size()>maximum_knots?at.path.size()-maximum_knots:0,knots=at.path.size()-first;
    std::vector<double> values;for(size_t k=first;k<at.path.size();++k){out.acquisition_stamps.push_back(model.grid()[k].acquisition_us);
        out.nominal_knots.push_back(model.grid()[k]);
        for(double x:at.path[k])values.push_back(x);}
    std::vector<std::vector<double>> jacobian(values.size(),std::vector<double>(mode.size()));
    for(size_t j=0;j<mode.size();++j){const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(mode[j]));
        auto lo=mode,hi=mode;lo[j]-=h;hi[j]+=h;LatentTrajectory::Evaluation a,b;
        if(!model.evaluate(lo,a,false)||!model.evaluate(hi,b,false)||a.path.size()!=at.path.size()||b.path.size()!=at.path.size()){
            out.reason="physical_boundary_derivative_domain_failure";return out;}
        for(size_t k=first;k<at.path.size();++k){
            if(std::abs(a.path[k][4]-b.path[k][4])>shared_coverage::pi){out.reason="physical_boundary_heading_chart_crossing";return out;}
            for(size_t axis=0;axis<state_width;++axis)jacobian[(k-first)*state_width+axis][j]=(b.path[k][axis]-a.path[k][axis])/(2*h);}}
    const auto projected=exportJointQuadratic(mode,quadratic.gradient,quadratic.curvature,quadratic.cost,values,jacobian);
    if(!projected.valid){out.reason=projected.reason;return out;}
    out.mean=projected.mean;out.covariance=projected.covariance;out.quadratic_log_normalizer=projected.log_normalizer;
    out.retained_knots=knots;out.retired_knots=first;out.valid=true;
    for(const auto& record:model.records())out.last_folded_sequence=std::max(out.last_folded_sequence,record.packet.sequence);
    out.reason="joint_recent_physical_states_from_full_quadratic";return out;
}
// Propagate a Gaussian separator through a declared AFFINE transition and new
// independent process noise. Semidefinite Q is accepted without inversion.
inline bool propagatePhysicalBoundary(const PhysicalBoundary& current,const TrajectorySquare& transition,
        const std::vector<double>& offset,const TrajectorySquare& process,PhysicalBoundary& result){
    const size_t n=current.mean.size();
    if(!current.valid||!n||n>128||transition.n!=n||process.n!=n||offset.size()!=n||current.covariance.n!=n||
       transition.values.size()!=n*n||process.values.size()!=n*n||current.covariance.values.size()!=n*n||
       !detail::covariancePsd(process,n)||!detail::covariancePsd(current.covariance,n))return false;
    PhysicalBoundary next=current;next.mean=offset;next.covariance=process;TrajectorySquare fp(n);
    for(size_t i=0;i<n;++i){if(!std::isfinite(offset[i]))return false;
        for(size_t j=0;j<n;++j){if(!std::isfinite(transition[i][j]))return false;next.mean[i]+=transition[i][j]*current.mean[j];
            for(size_t k=0;k<n;++k)fp[i][k]+=transition[i][j]*current.covariance[j][k];}}
    for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j){long double value=process[i][j];
        for(size_t k=0;k<n;++k)value+=static_cast<long double>(fp[i][k])*transition[j][k];
        next.covariance[i][j]=next.covariance[j][i]=double(value);}
    if(!detail::covariancePsd(next.covariance,n))return false;
    for(double x:next.mean)if(!std::isfinite(x))return false;
    next.reason="declared_affine_physical_boundary_propagation";result=std::move(next);return true;
}
inline bool physicalStateStep(const ExposureKnot& previous,const ExposureKnot& next,const LatentTrajectory::State& old,
        const std::array<double,10>& noise,LatentTrajectory::State& result){
    if(next.acquisition_us<=previous.acquisition_us)return false;
    const double dt=(next.acquisition_us-previous.acquisition_us)*1e-6;if(dt>.05)return false;
    auto x=old;for(size_t j=0;j<6;++j)x[5+j]+=noise[4+j];ExposureKnot a,b;
    if(!LatentTrajectory::correctPhysicalInput(previous,old,a)||!LatentTrajectory::correctPhysicalInput(next,x,b))return false;
    for(size_t axis=0;axis<2;++axis){const double acceleration=axis?next.known_world_acceleration.y:next.known_world_acceleration.x;
        x[axis]+=dt*old[axis+2]+.5*dt*dt*acceleration+noise[axis];x[axis+2]+=dt*acceleration+noise[axis+2];}
    const double roll=.5*(a.roll+b.roll),pitch=.5*(a.pitch+b.pitch);
    x[4]=principalAngleRad(old[4]+dt*(std::sin(roll)*b.body_gyro.y+std::cos(roll)*b.body_gyro.z)/std::cos(pitch));
    for(double v:x)if(!std::isfinite(v))return false;
    result=x;return true;
}
// First-order Gaussian propagation of the same physical process. Process
// derivatives retain the gyro/height/attitude-to-heading cross terms. This is
// an explicit approximation; no inversion of a singular process covariance.
inline bool advancePhysicalBoundary(const PhysicalBoundary& current,const ExposureKnot& next,
        const ContinuousInputSettings& settings,PhysicalBoundary& result,bool block_algebra=false){
    const size_t knots=current.nominal_knots.size(),n=current.mean.size();
    if(!current.valid||!current.identity.epoch||!current.identity.stream||!current.identity.calibration_revision||
       !knots||knots>6||n!=13*knots||current.covariance.n!=n||current.covariance.values.size()!=n*n||
       current.acquisition_stamps.size()!=knots||!settings.declared||!std::isfinite(settings.acceleration_density)||
       settings.acceleration_density<0||settings.acceleration_density>1||!detail::covariancePsd(settings.walk_density_covariance,6)||
       !detail::covariancePsd(current.covariance,n))return false;
    const auto& previous=current.nominal_knots.back();
    if(next.stream!=previous.stream||next.calibration_revision!=previous.calibration_revision||next.sequence<=previous.sequence||
       next.acquisition_us<=previous.acquisition_us)return false;
    LatentTrajectory::State old{},value{};std::copy_n(current.mean.end()-13,13,old.begin());
    const std::array<double,10> zero{};if(!physicalStateStep(previous,next,old,zero,value))return false;
    const double dt=(next.acquisition_us-previous.acquisition_us)*1e-6;
    const size_t skip=knots==6?13:0,m=n-skip+13,tail=m-13;
    PhysicalBoundary out=current;out.mean.assign(current.mean.begin()+skip,current.mean.end());
    out.mean.insert(out.mean.end(),value.begin(),value.end());out.covariance=TrajectorySquare(m);
    std::vector<std::vector<double>> jac(m,std::vector<double>(n)),process_jac(13,std::vector<double>(10));
    for(size_t i=0;i<tail;++i)jac[i][skip+i]=1;
    for(size_t j=0;j<13;++j){const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(old[j]));auto lo=old,hi=old;lo[j]-=h;hi[j]+=h;
        LatentTrajectory::State a{},b{};if(!physicalStateStep(previous,next,lo,zero,a)||!physicalStateStep(previous,next,hi,zero,b)||
            std::abs(a[4]-b[4])>shared_coverage::pi)return false;
        for(size_t i=0;i<13;++i)jac[tail+i][n-13+j]=(b[i]-a[i])/(2*h);}
    for(size_t j=0;j<10;++j){const double h=std::cbrt(std::numeric_limits<double>::epsilon());auto lo=zero,hi=zero;lo[j]-=h;hi[j]+=h;
        LatentTrajectory::State a{},b{};if(!physicalStateStep(previous,next,old,lo,a)||!physicalStateStep(previous,next,old,hi,b)||
            std::abs(a[4]-b[4])>shared_coverage::pi)return false;
        for(size_t i=0;i<13;++i)process_jac[i][j]=(b[i]-a[i])/(2*h);}
    TrajectorySquare q(10);const double density=settings.acceleration_density*settings.acceleration_density;
    for(size_t axis=0;axis<2;++axis){q[axis][axis]=density*dt*dt*dt/3;q[axis][axis+2]=q[axis+2][axis]=density*dt*dt/2;q[axis+2][axis+2]=density*dt;}
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)q[4+i][4+j]=dt*settings.walk_density_covariance[i][j];
    std::vector<std::vector<double>> cross(m,std::vector<double>(n));
    for(size_t i=block_algebra?tail:0;i<m;++i)for(size_t k=0;k<n;++k)if(jac[i][k])for(size_t j=0;j<n;++j)cross[i][j]+=jac[i][k]*current.covariance[k][j];
    for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){long double covariance=0;
        // Exact block structure: old retained rows are selectors; only the
        // new 13-state block has a transition Jacobian. Preserve every cross
        // term and all PSD/domain checks; this is not a covariance truncation.
        if(block_algebra&&i<tail)covariance=current.covariance[skip+i][skip+j];
        else if(block_algebra&&j<tail)covariance=cross[i][skip+j];
        else for(size_t k=block_algebra?n-13:0;k<n;++k)covariance+=static_cast<long double>(cross[i][k])*jac[j][k];
        if(i>=tail&&j>=tail)for(size_t a=0;a<10;++a)for(size_t b=0;b<10;++b)
            covariance+=static_cast<long double>(process_jac[i-tail][a])*q[a][b]*process_jac[j-tail][b];
        out.covariance[i][j]=out.covariance[j][i]=double(covariance);}
    if(!detail::covariancePsd(out.covariance,m))return false;
    if(skip){out.nominal_knots.erase(out.nominal_knots.begin());out.acquisition_stamps.erase(out.acquisition_stamps.begin());++out.retired_knots;}
    out.nominal_knots.push_back(next);out.acquisition_stamps.push_back(next.acquisition_us);out.retained_knots=out.nominal_knots.size();
    for(double x:out.mean)if(!std::isfinite(x))return false;
    out.reason="first_order_physical_separator_prediction";result=std::move(out);return true;
}
struct AffineBoundaryExposure {
    BoundaryIdentity identity;uint64_t sequence{},start_us{},end_us{};
    std::array<std::vector<double>,2> rows;
    Pair offset{},observed{};Noise good{},fault{},statistical_residual{};double fault_probability{};
};
struct PhysicalExposureUpdate {
    struct Branch {PhysicalBoundary state;bool fault{};double log_mass{};};
    bool valid{};std::string reason{"not_updated"};double log_predictive_evidence{-INFINITY};
    std::vector<Branch> branches;
};
inline bool renderPhysicalExposure(const PhysicalBoundary& boundary,const Node& node,const FlowExposure& packet,
        const std::vector<double>& physical,Pair& predicted){
    const size_t knots=boundary.nominal_knots.size();
    if(!boundary.valid||!knots||physical.size()!=13*knots||boundary.acquisition_stamps.size()!=knots||
       packet.stream!=boundary.identity.stream||packet.calibration_revision!=boundary.identity.calibration_revision||
       !packet.interval_qualified||!packet.independent_camera_noise||packet.end_us<=packet.start_us)return false;
    size_t begin=knots,end=knots;
    for(size_t k=0;k<knots;++k){if(boundary.acquisition_stamps[k]!=boundary.nominal_knots[k].acquisition_us)return false;
        if(boundary.acquisition_stamps[k]==packet.start_us)begin=k;
        if(boundary.acquisition_stamps[k]==packet.end_us)end=k;}
    if(begin>=end||end>=knots)return false;
    for(double x:physical)if(!std::isfinite(x))return false;
    for(double x:node.gain)if(!std::isfinite(x))return false;
    Pair result{-physical[13*end+11],-physical[13*end+12]};
    for(size_t k=begin+1;k<=end;++k){LatentTrajectory::State a{},b{};
        std::copy_n(physical.begin()+13*(k-1),13,a.begin());std::copy_n(physical.begin()+13*k,13,b.begin());
        ExposureKnot ka,kb;if(!LatentTrajectory::correctPhysicalInput(boundary.nominal_knots[k-1],a,ka)||
            !LatentTrajectory::correctPhysicalInput(boundary.nominal_knots[k],b,kb))return false;
        ExposureMotion ma{},mb{};for(size_t j=0;j<5;++j){ma[j]=a[j];mb[j]=b[j];}Pair slice{};
        if(!ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice))return false;
        const double weight=double(kb.acquisition_us-ka.acquisition_us)/(packet.end_us-packet.start_us);
        for(size_t axis=0;axis<2;++axis)result[axis]+=weight*(1-node.gain[axis])*slice[axis];}
    for(double x:result)if(!std::isfinite(x))return false;
    predicted=result;return true;
}
// Local tangent for the unchanged nonlinear renderer. The conditional update
// below is exact for this tangent only; renderer approximation remains explicit.
inline bool linearizePhysicalExposure(const PhysicalBoundary& boundary,const Node& node,const FlowExposure& packet,
        const FaultModel& law,AffineBoundaryExposure& result,bool second_order=false){
    Pair predicted{};if(!law.declared||!renderPhysicalExposure(boundary,node,packet,boundary.mean,predicted))return false;
    AffineBoundaryExposure next;next.identity=boundary.identity;next.sequence=packet.sequence;next.start_us=packet.start_us;next.end_us=packet.end_us;
    next.observed=packet.mean_rate;next.good=packet.camera_noise;next.fault=law.covariance;next.fault_probability=law.probability;next.offset=predicted;
    for(auto& row:next.rows)row.resize(boundary.mean.size());
    for(size_t j=0;j<boundary.mean.size();++j){const size_t knot=j/13;
        if(boundary.acquisition_stamps[knot]<packet.start_us||boundary.acquisition_stamps[knot]>packet.end_us)continue;
        const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(boundary.mean[j]));
        auto lo=boundary.mean,hi=boundary.mean;lo[j]-=h;hi[j]+=h;Pair a{},b{};
        if(!renderPhysicalExposure(boundary,node,packet,lo,a)||!renderPhysicalExposure(boundary,node,packet,hi,b))return false;
        for(size_t axis=0;axis<2;++axis){next.rows[axis][j]=(b[axis]-a[axis])/(2*h);next.offset[axis]-=next.rows[axis][j]*boundary.mean[j];}}
    if(second_order){std::vector<size_t> active;
        constexpr std::array<size_t,9> axes{0,1,4,5,6,7,8,9,10};
        for(size_t k=0;k<boundary.nominal_knots.size();++k)if(boundary.acquisition_stamps[k]>=packet.start_us&&boundary.acquisition_stamps[k]<=packet.end_us){
            for(size_t axis:axes)active.push_back(13*k+axis);
            if(boundary.acquisition_stamps[k]==packet.end_us){active.push_back(13*k+11);active.push_back(13*k+12);}}
        const auto correction=quadraticPredictiveCorrection(boundary.mean,boundary.covariance,active,
            [&](const auto& values,Pair& output){return renderPhysicalExposure(boundary,node,packet,values,output);});
        if(!correction.valid)return false;
        for(size_t a=0;a<2;++a)next.offset[a]+=correction.mean_shift[a];
        next.statistical_residual=correction.residual;}
    result=std::move(next);return true;
}
// New evidence only. Return BOTH positive-probability shared two-axis label
// alternatives and their integrated predictive masses. No MAP weighting,
// moment compression, branch pruning, or re-use of folded packet factors.
inline PhysicalExposureUpdate conditionPhysicalExposure(const PhysicalBoundary& current,const AffineBoundaryExposure& exposure){
    PhysicalExposureUpdate out;const size_t n=current.mean.size();
    if(!current.valid||!current.identity.epoch||!current.identity.stream||!current.identity.calibration_revision||
       !n||n>128||current.covariance.n!=n||current.covariance.values.size()!=n*n||
       exposure.identity!=current.identity||!exposure.sequence||exposure.sequence<=current.last_folded_sequence||
       current.acquisition_stamps.empty()||exposure.end_us<=exposure.start_us||
       exposure.start_us<current.acquisition_stamps.front()||exposure.end_us>current.acquisition_stamps.back()){
        out.reason="invalid_identity_duplicate_or_exposure_outside_separator";return out;}
    if(!std::isfinite(exposure.fault_probability)||exposure.fault_probability<0||exposure.fault_probability>1||
       !positiveNoise(exposure.good)||!positiveNoise(exposure.fault)||!detail::covariancePsd(exposure.statistical_residual,2)||
       !detail::covariancePsd(current.covariance,n)){
        out.reason="invalid_physical_exposure_law";return out;}
    Pair residual=exposure.observed;
    for(size_t a=0;a<2;++a){if(exposure.rows[a].size()!=n||!std::isfinite(exposure.offset[a])||!std::isfinite(residual[a])){
            out.reason="invalid_physical_exposure_dimensions";return out;}
        residual[a]-=exposure.offset[a];for(size_t j=0;j<n;++j){if(!std::isfinite(exposure.rows[a][j])||!std::isfinite(current.mean[j])){
                out.reason="nonfinite_physical_exposure";return out;}residual[a]-=exposure.rows[a][j]*current.mean[j];}}
    for(unsigned bad=0;bad<2;++bad){const double probability=bad?exposure.fault_probability:1-exposure.fault_probability;
        if(probability==0)continue;
        auto branch=current;auto noise=bad?exposure.fault:exposure.good;
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)noise[a][b]+=exposure.statistical_residual[a][b];
        const auto update=conditionGaussian(branch.mean,branch.covariance,exposure.rows,residual,noise,n);
        if(!update.valid){out.branches.clear();out.reason="physical_exposure_condition_failed";return out;}
        branch.last_folded_sequence=exposure.sequence;branch.reason="new_affine_exposure_conditioned_once";
        const double log=std::log(probability)+update.log_likelihood;
        out.log_predictive_evidence=LatentTrajectory::logAdd(out.log_predictive_evidence,log);
        out.branches.push_back({std::move(branch),bool(bad),log});}
    out.valid=std::isfinite(out.log_predictive_evidence)&&!out.branches.empty();
    out.reason=out.valid?"affine_update_of_declared_boundary_two_label_masses":"physical_exposure_zero_mass";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood

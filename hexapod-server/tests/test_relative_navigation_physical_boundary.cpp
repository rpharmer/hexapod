#include "support/relative_navigation_physical_boundary.hpp"
#include "support/relative_navigation_physical_gaussian_sum.hpp"
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool pass,const char* reason){++checks;if(!pass)throw std::runtime_error(reason);}
void affine(){
    cl::TrajectorySquare polynomial_prior(2);polynomial_prior[0][0]=1;polynomial_prior[1][1]=2;
    polynomial_prior[0][1]=polynomial_prior[1][0]=.3;
    const auto curvature=cl::quadraticPredictiveCorrection(std::vector<double>{0,0},polynomial_prior,std::vector<size_t>{0,1},
        [](const auto& x,cl::Pair& y){y={x[0]*x[0]+2*x[1]*x[1],x[0]*x[1]};return true;});
    check(curvature.valid,"second-order predictive correction computes");
    check(std::abs(curvature.mean_shift[0]-5)<1e-12&&std::abs(curvature.mean_shift[1]-.3)<1e-12,"quadratic Gaussian predictive mean is exact");
    check(std::abs(curvature.residual[0][0]-34.72)<1e-10&&std::abs(curvature.residual[1][1]-2.09)<1e-10&&
        std::abs(curvature.residual[0][1]-3)<1e-10,"quadratic Gaussian residual covariance includes mixed curvature");
    cl::PhysicalGaussianPart a,b;a.state.valid=b.state.valid=true;a.state.mean={-1};b.state.mean={2};
    a.state.covariance=cl::TrajectorySquare(1);b.state.covariance=cl::TrajectorySquare(1);
    a.state.covariance[0][0]=.2;b.state.covariance[0][0]=.3;a.log_weight=std::log(.25);b.log_weight=std::log(.75);
    cl::PhysicalGaussianPart merged;check(cl::mergePhysicalParts({a,b},merged),"physical moment closure computes");
    check(std::abs(merged.state.mean[0]-1.25)<1e-12&&std::abs(merged.state.covariance[0][0]-1.9625)<1e-12&&
        std::abs(merged.log_weight)<1e-12,"closure preserves mass, mean and between-history uncertainty");
    // x_old=e0+e1, v_old=e1+e2; e1 is retired but remains in
    // current position/velocity AND their cross covariance.
    cl::TrajectorySquare h(3);for(size_t i=0;i<3;++i)h[i][i]=1;
    const auto projected=cl::exportJointQuadratic({0,0,0},{0,0,0},h,1.5*std::log(2*sc::pi),{0,0},{{1,1,0},{0,1,1}});
    check(projected.valid&&projected.covariance[0][0]==2&&projected.covariance[0][1]==1,"retired contribution retained at physical separator");
    cl::PhysicalBoundary boundary;boundary.valid=true;boundary.mean=projected.mean;boundary.covariance=projected.covariance;
    cl::TrajectorySquare f(2),q(2);f[0][0]=f[0][1]=f[1][1]=1;q[1][1]=.5;cl::PhysicalBoundary propagated;
    check(cl::propagatePhysicalBoundary(boundary,f,{.2,.3},q,propagated),"singular process covariance propagates without inversion");
    check(std::abs(propagated.mean[0]-.2)<1e-14&&std::abs(propagated.mean[1]-.3)<1e-14,"affine offset retained");
    check(std::abs(propagated.covariance[0][0]-6)<1e-14&&std::abs(propagated.covariance[0][1]-3)<1e-14&&
          std::abs(propagated.covariance[1][1]-2.5)<1e-14,"retire then propagate agrees with full innovation expansion");
    const auto sentinel=propagated.mean;q[1][1]=-1;
    check(!cl::propagatePhysicalBoundary(boundary,f,{.2,.3},q,propagated)&&propagated.mean==sentinel,"invalid Q withholds without corrupting prior boundary");
    boundary.identity={1,2,3};boundary.acquisition_stamps={100,200};
    cl::AffineBoundaryExposure exposure;exposure.identity=boundary.identity;exposure.sequence=1;exposure.start_us=100;exposure.end_us=200;
    exposure.rows={std::vector<double>{1,0},std::vector<double>{0,1}};exposure.observed={.4,-.1};
    exposure.good={{{.2,.01},{.01,.3}}};exposure.fault={{{.8,.02},{.02,1.2}}};exposure.fault_probability=.25;
    const auto update=cl::conditionPhysicalExposure(boundary,exposure);check(update.valid&&update.branches.size()==2,"both affine packet fault alternatives retained");
    double exact=-INFINITY;
    for(const auto& branch:update.branches){auto innovation=branch.fault?exposure.fault:exposure.good;
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)innovation[a][b]+=boundary.covariance[a][b];
        const double log=std::log(branch.fault?.25:.75)+cl::LatentTrajectory::gaussianLog(exposure.observed,innovation);
        check(std::abs(log-branch.log_mass)<1e-12,"predictive label mass matches independently integrated 2-D Gaussian");exact=cl::LatentTrajectory::logAdd(exact,log);
        check(!cl::conditionPhysicalExposure(branch.state,exposure).valid,"folded packet cannot be used as evidence a second time");}
    check(std::abs(update.log_predictive_evidence-exact)<1e-12,"local mixture predictive evidence retains normalization");
    auto invalid_exposure=exposure;invalid_exposure.identity.epoch=2;
    check(!cl::conditionPhysicalExposure(boundary,invalid_exposure).valid,"new epoch cannot silently reuse the old boundary");
    invalid_exposure=exposure;invalid_exposure.start_us=99;
    check(!cl::conditionPhysicalExposure(boundary,invalid_exposure).valid,"retired exposure support cannot be invented");
    for(double probability:{0.,1.}){exposure.fault_probability=probability;const auto pure=cl::conditionPhysicalExposure(boundary,exposure);
        check(pure.valid&&pure.branches.size()==1&&pure.branches[0].fault==bool(probability),"zero-probability alternative is integrated exactly, not retained as a numerical branch");}
}
void fixture(unsigned frames){
    const auto fixture=sc::generate(frames,991019,sc::Profile::StochasticDrift);size_t nodes=0;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        cl::LatentTrajectory model(cl::matchedCandidateSettings(false),scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=frames;end+=2){check(model.declare(sc::plan(end)),"plan");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"process");
            for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"record");}
        auto gaussian=cl::trajectoryBatchProblem(model);for(auto& factor:gaussian.factors)factor.fault_probability=0;
        std::vector<double> zero(model.dimension());cl::BatchEvaluation quadratic;size_t evaluations=0;
        check(cl::linearizeBatch(gaussian,zero,quadratic,evaluations),"fixed-history Gaussian information control");
        const auto boundary=cl::projectPhysicalBoundary(model,zero,quadratic,{1,2,3});
        check(boundary.valid&&boundary.retained_knots<=6&&boundary.mean.size()==13*boundary.retained_knots,"physical separator width fixed by existing lag");
        check(boundary.retired_knots==size_t(frames+1)-boundary.retained_knots,"old physical knots retire");
        check(boundary.source_dimension==model.dimension()&&!boundary.exact_mixture&&!boundary.chronological_updates_implemented&&!boundary.confidence_qualified,"projection scope remains explicit");
        // Direct full joint output projection at the newest knot, including
        // every original innovation, must equal the corresponding separator block.
        std::array<double,15> output{};std::vector<std::vector<double>> jac(15,std::vector<double>(zero.size()));
        cl::LatentTrajectory::Evaluation base;check(model.evaluate(zero,base,false),"physical base");cl::latentStateToAxes(base.path.back(),node,output);
        for(size_t j=0;j<zero.size();++j){auto hi=zero,lo=zero;const double step=std::cbrt(std::numeric_limits<double>::epsilon());hi[j]=step;lo[j]=-step;
            cl::LatentTrajectory::Evaluation a,b;check(model.evaluate(lo,a,false)&&model.evaluate(hi,b,false),"direct derivative");
            std::array<double,15> ya{},yb{};cl::latentStateToAxes(a.path.back(),node,ya);cl::latentStateToAxes(b.path.back(),node,yb);
            for(size_t axis=0;axis<15;++axis)jac[axis][j]=(yb[axis]-ya[axis])/(2*step);}
        const auto direct=cl::exportJointQuadratic(zero,quadratic.gradient,quadratic.curvature,quadratic.cost,{output.begin(),output.end()},jac);
        check(direct.valid,"direct full-output control");const size_t last=boundary.mean.size()-13;
        constexpr std::array<size_t,6> axes{0,1,2,3,11,12};
        for(size_t a=0;a<6;++a){check(std::abs(direct.mean[a]-boundary.mean[last+axes[a]])<1e-10,"current output mean preserved after physical retirement");
            for(size_t b=0;b<6;++b)check(std::abs(direct.covariance[a][b]-boundary.covariance[last+axes[a]][last+axes[b]])<1e-10,"current output full cross covariance preserved after physical retirement");}
        check(!cl::projectPhysicalBoundary(model,zero,quadratic,{0,2,3}).valid,"missing epoch identity rejected");
        const auto& packet=model.records().back().packet;auto centre=boundary;
        centre.identity.stream=packet.stream;centre.identity.calibration_revision=packet.calibration_revision;
        centre.mean.clear();for(size_t k=boundary.retired_knots;k<base.path.size();++k)for(double x:base.path[k])centre.mean.push_back(x);
        cl::Pair rendered{};check(cl::renderPhysicalExposure(centre,node,packet,centre.mean,rendered),"nonlinear exposure renders from physical separator");
        for(size_t axis=0;axis<2;++axis)check(std::abs(rendered[axis]-base.predicted.back()[axis])<1e-12,"physical renderer matches original whole-history renderer");
        cl::AffineBoundaryExposure tangent;check(cl::linearizePhysicalExposure(centre,node,packet,model.faultModel(),tangent),"new exposure tangent prepared");
        for(size_t axis=0;axis<2;++axis){double value=tangent.offset[axis];for(size_t j=0;j<centre.mean.size();++j)value+=tangent.rows[axis][j]*centre.mean[j];
            check(std::abs(value-rendered[axis])<1e-12,"affine tangent is exact at its anchor");}
        for(size_t j:std::array<size_t,3>{0,zero.size()/2,zero.size()-1}){auto lo=zero,hi=zero;const double h=1e-5;lo[j]-=h;hi[j]+=h;
            cl::LatentTrajectory::Evaluation a,b;check(model.evaluate(lo,a,false)&&model.evaluate(hi,b,false),"chain-rule oracle inputs");
            for(size_t axis=0;axis<2;++axis){double derivative=0;
                for(size_t k=boundary.retired_knots;k<base.path.size();++k)for(size_t d=0;d<13;++d)
                    derivative+=tangent.rows[axis][13*(k-boundary.retired_knots)+d]*(b.path[k][d]-a.path[k][d])/(2*h);
                const double expected=(b.predicted.back()[axis]-a.predicted.back()[axis])/(2*h);
                check(std::abs(derivative-expected)<1e-7+1e-6*std::abs(expected),"physical tangent chain rule agrees with original innovation derivative");}}
        auto invalid_packet=packet;invalid_packet.start_us=centre.acquisition_stamps.front()-1;
        check(!cl::renderPhysicalExposure(centre,node,invalid_packet,centre.mean,rendered),"nonlinear renderer refuses unsupported retired exposure");
        invalid_packet=packet;++invalid_packet.calibration_revision;
        check(!cl::renderPhysicalExposure(centre,node,invalid_packet,centre.mean,rendered),"nonlinear renderer cannot reuse another calibration");
        cl::PhysicalBoundary advanced;
        check(cl::advancePhysicalBoundary(centre,sc::nominal(frames+1),cl::matchedCandidateSettings(false),advanced),"physical boundary advances the acquisition clock with independent process noise");
        check(advanced.retained_knots<=6&&advanced.mean.size()<=78&&advanced.acquisition_stamps.back()==sc::time(frames+1),"prediction keeps bounded physical window and new time");
        auto future=model;check(future.predict(sc::nominal(frames+1)),"independent whole-history process extension");
        const std::vector<double> future_zero(future.dimension());cl::LatentTrajectory::Evaluation future_at;
        check(future.evaluate(future_zero,future_at,false),"independent future path");
        for(size_t axis=0;axis<13;++axis)check(std::abs(advanced.mean[advanced.mean.size()-13+axis]-future_at.path.back()[axis])<1e-12,"physical one-step mean agrees with original process renderer");
        cl::BatchEvaluation future_info;future_info.gradient.resize(future.dimension());future_info.curvature=cl::TrajectorySquare(future.dimension());
        for(size_t i=0;i<future.dimension();++i)for(size_t j=0;j<future.dimension();++j)
            future_info.curvature[i][j]=i<zero.size()&&j<zero.size()?quadratic.curvature[i][j]:double(i==j);
        future_info.cost=.5*future.dimension()*std::log(2*sc::pi);
        const auto full_prediction=cl::projectPhysicalBoundary(future,future_zero,future_info,centre.identity);
        check(full_prediction.valid&&full_prediction.covariance.n==advanced.covariance.n,"full innovation prediction control builds");
        for(size_t i=0;i<advanced.mean.size();++i)for(size_t j=0;j<advanced.mean.size();++j)
            check(std::abs(advanced.covariance[i][j]-full_prediction.covariance[i][j])<1e-9,"retire then physical predict preserves all old/new process cross terms");
        check(!cl::advancePhysicalBoundary(centre,centre.nominal_knots.back(),cl::matchedCandidateSettings(false),advanced),"duplicate acquisition cannot create a new process factor");
        auto fresh=packet;fresh.sequence=centre.last_folded_sequence+1;fresh.start_us=sc::time(frames-1);fresh.end_us=sc::time(frames+1);
        cl::AffineBoundaryExposure next_factor;check(cl::linearizePhysicalExposure(advanced,node,fresh,model.faultModel(),next_factor),"new nonlinear exposure uses the advanced clock and retained overlapping states");
        const auto conditioned=cl::conditionPhysicalExposure(advanced,next_factor);
        check(conditioned.valid&&conditioned.branches.size()==2,"predict then new-exposure update completes with both fault alternatives");
        ++nodes;}
    check(nodes==6,"six alternatives retain physical state separators");
}
void exactAffineMixture(){
    const auto fixture=sc::generate(4,992017,sc::Profile::StochasticDrift);auto settings=cl::matchedCandidateSettings(false);
    settings.initial_covariance={};settings.walk_density_covariance={};
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        const auto recursive=cl::estimatePhysicalGaussianNode(fixture,scenario,node,false,&settings);
        check(recursive.valid&&recursive.parts.size()==16&&recursive.merges==0,"affine recursion retains every short fault history");
        cl::LatentTrajectory model(settings,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=4;end+=2){check(model.declare(sc::plan(end)),"affine mixture plan");
            for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"affine mixture process");
            for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"affine mixture record");}
        const cl::CollapsedMotionModel collapsed(model);check(collapsed.inputDimension()==0,"affine control has deterministic geometry");
        const auto oracle=cl::enumerateMotionFaults(collapsed.point({},false,true),settings.faults,4);check(oracle.valid,"independent affine fault-mixture oracle");
        check(std::abs(recursive.log_evidence-oracle.log_evidence)<1e-8,"recursive predictive normalizers equal exact mixture evidence");
        constexpr std::array<size_t,6> axes{0,1,2,3,11,12};
        for(const auto& part:recursive.parts){uint64_t mask=0;for(unsigned bit=0;bit<4;++bit)if((part.recent_mask>>bit)&1)mask|=uint64_t(1)<<(3-bit);
            const auto known=std::find_if(oracle.components.begin(),oracle.components.end(),[&](const auto& c){return c.fault_mask==mask;});
            check(known!=oracle.components.end(),"raw fault bit provenance agrees");
            check(std::abs(part.log_weight-(known->log_weight-oracle.log_evidence))<1e-8,"every history normalized mass agrees");
            const size_t last=part.state.mean.size()-13;
            for(size_t a=0;a<6;++a){check(std::abs(part.state.mean[last+axes[a]]-known->mean[a])<1e-9,"recursive affine history mean agrees with complete batch");
                for(size_t b=0;b<6;++b)check(std::abs(part.state.covariance[last+axes[a]][last+axes[b]]-known->covariance[a][b])<1e-10,"recursive affine history covariance agrees with complete batch");}}}
}
}
int main(){try{affine();for(unsigned frames:{4U,8U,16U})fixture(frames);exactAffineMixture();
    std::cout<<json{{"case","physical_boundary_projection_contracts"},{"checks",checks},{"passed",true},
        {"maximum_retained_knots",6},{"state_width",13},{"chronological_filter_qualified",false},{"confidence_qualified",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"physical boundary: "<<e.what()<<'\n';return 1;}}

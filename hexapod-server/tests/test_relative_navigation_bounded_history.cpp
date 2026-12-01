#include "support/relative_navigation_bounded_history.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <algorithm>
#include <iostream>
#include <iterator>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};
void check(bool pass,const char* what){++checks;if(!pass)throw std::runtime_error(what);}
cl::TrajectorySquare dense(std::initializer_list<double> values,size_t n){
    cl::TrajectorySquare m(n);check(values.size()==n*n,"fixture matrix size");
    std::copy(values.begin(),values.end(),m.values.begin());return m;
}
double subAbs(const cl::TrajectorySquare& joint,const std::vector<size_t>& kept,const cl::TrajectorySquare& marginal){
    double worst=0;
    for(size_t i=0;i<kept.size();++i)for(size_t j=0;j<kept.size();++j)
        worst=std::max(worst,std::abs(joint[kept[i]][kept[j]]-marginal[i][j]));
    return worst;
}
cl::TrajectorySquare invert(const cl::TrajectorySquare& precision){
    cl::TrajectorySquare cov(precision.n);
    for(size_t col=0;col<precision.n;++col){std::vector<double> probe(precision.n),column;probe[col]=1;
        check(cl::positiveSolve(precision,probe,column),"independent inverse column");
        for(size_t row=0;row<precision.n;++row)cov[row][col]=column[row];}
    return cov;
}
void expectMarginal(const cl::TrajectorySquare& precision,const std::vector<double>& anchor,const std::vector<double>& gradient,
        const std::vector<size_t>& kept,bool affine){
    const auto joint=invert(precision);
    std::vector<double> rhs(precision.n),delta;for(size_t i=0;i<rhs.size();++i)rhs[i]=-gradient[i];
    check(cl::positiveSolve(precision,rhs,delta),"independent joint mean");
    const auto marginal=cl::marginalizeQuadratic(anchor,gradient,precision,kept,affine);
    check(marginal.valid,"marginal valid");
    check(marginal.exact_mixture==false,"mixture flag stays false");
    check(marginal.approximate_uncertified&&!marginal.confidence_qualified&&!marginal.control_qualified,"no authority on the boundary");
    check(marginal.exact_linear_gaussian==affine,"affine declaration is explicit");
    const double scale=1+marginal.inverse_residual;
    for(size_t i=0;i<kept.size();++i)check(std::abs(marginal.mean[i]-(anchor[kept[i]]+delta[kept[i]]))<=1e-9*scale,"Schur mean matches joint solve");
    check(subAbs(joint,kept,marginal.covariance)<=1e-9*scale,"Schur covariance matches joint sub-block");
    check(marginal.schur_versus_joint_abs<=1e-9*scale,"reported Schur audit agrees");
}
void linearOracle(){
    const auto precision=dense({2,.3,0, .3,2,.4, 0,.4,1.5},3);
    const std::vector<double> anchor{.1,-.2,.3},gradient{.2,-.1,.4};
    expectMarginal(precision,anchor,gradient,{0,1,2},true);
    expectMarginal(precision,anchor,gradient,{0,2},true);
    expectMarginal(precision,anchor,gradient,{1},true);
    const auto full=invert(precision);
    for(size_t remain=3;remain>=1;--remain){
        std::vector<size_t> kept(remain);for(size_t i=0;i<remain;++i)kept[i]=i;
        const auto marginal=cl::marginalizeQuadratic(anchor,gradient,precision,kept,true);
        check(marginal.valid,"elimination boundary valid");
        check(subAbs(full,kept,marginal.covariance)<=1e-9,"every prefix retirement matches the joint marginal");
    }
    auto no_info=dense({2,.5,0, .5,2,0, 0,0,1},3);
    const auto untouched=cl::marginalizeQuadratic({0,0,0},{0,0,0},no_info,{2},true);
    check(untouched.valid&&std::abs(untouched.covariance[0][0]-1)<=1e-12,"unmeasured coordinate keeps prior variance");
    check(std::abs(untouched.mean[0])<=1e-12,"unmeasured coordinate keeps prior mean");
    auto damped=no_info;damped[2][2]+=0.25;
    const auto damped_marginal=cl::marginalizeQuadratic({0,0,0},{0,0,0},damped,{2},true);
    check(damped_marginal.valid&&std::abs(damped_marginal.covariance[0][0]-untouched.covariance[0][0])>1e-3,
        "damping the information matrix is a different model");
    auto singular=dense({1,0,0, 0,0,0, 0,0,1},3);
    check(!cl::marginalizeQuadratic({0,0,0},{0,0,0},singular,{0,2},true).valid,"singular precision is not ridged into a covariance");
    const auto coupled=cl::marginalizeQuadratic(anchor,gradient,precision,{0,2},true);
    check(coupled.conditional_versus_marginal_abs>1e-4,"conditioning on a retired neighbor is not the marginal");
    check(std::abs(coupled.covariance[0][1])>1e-4,"retired coupling leaves cross-covariance in the boundary");
}
void weightsAndMixture(){
    const auto gap=cl::oneDimensionalMixtureGap();
    check(gap.valid&&gap.abs_gap>0.5&&!gap.exact_mixture,"mode and mixture mean stay visibly different");
    std::vector<double> priors,costs;
    size_t nodes=0;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        ++nodes;priors.push_back(scenario.weight*node.weight);costs.push_back(nodes%2?1:2);
    }
    check(nodes==6,"six explicit node priors");
    const auto accounting=cl::normalizePriorWeights(priors,costs);
    check(accounting.valid&&!accounting.exact_mixture&&std::abs(accounting.normalized_sum-1)<=1e-12,"priors normalize");
    long double soft_mass=0;for(double c:costs)soft_mass+=std::exp(-c);
    bool cost_disagrees=false;
    for(size_t i=0;i<accounting.nodes.size();++i){
        check(!accounting.nodes[i].map_cost_used_as_weight,"MAP cost is stored and not a weight");
        const double softmax=std::exp(-costs[i])/double(soft_mass);
        if(std::abs(softmax-accounting.nodes[i].normalized_prior)>1e-6)cost_disagrees=true;
    }
    check(cost_disagrees,"softmax of MAP costs is not the normalized prior");
    check(!cl::normalizePriorWeights({1,0},{0,0}).valid,"a zero node prior is rejected");
}
void publication(){
    cl::MarginalGaussian previous,candidate;
    previous.valid=true;previous.mean={.2,.3};previous.covariance=cl::TrajectorySquare(2);previous.covariance[0][0]=.4;previous.covariance[1][1]=.5;previous.covariance[1][0]=previous.covariance[0][1]=.1;
    candidate.valid=true;candidate.mean={9,9};candidate.covariance=cl::TrajectorySquare(2);candidate.covariance[0][0]=candidate.covariance[1][1]=.2;
    const cl::BoundaryIdentity id{7,2,11},other{8,2,11};
    cl::MarginalGaussian none;cl::BoundaryIdentity no_id{};
    const auto fresh=cl::publishBoundedHistory(none,no_id,candidate,id,49999);
    check(fresh.valid&&fresh.fresh&&!fresh.withheld_deadline&&!fresh.history_reset&&!fresh.locomotion_blocked,"first boundary inside the deadline publishes");
    check(!fresh.confidence_qualified&&!fresh.control_qualified&&fresh.approximate_uncertified&&!fresh.exact_mixture,"publication carries no authority");
    const auto late=cl::publishBoundedHistory(previous,id,candidate,id,cl::BoundedHistoryContract::deadline_us);
    check(late.valid&&!late.fresh&&late.withheld_deadline&&!late.history_reset&&!late.locomotion_blocked,"50 ms miss withholds the fresh result");
    check(late.state.mean==previous.mean&&late.state.covariance.values==previous.covariance.values,"withheld result keeps the previous boundary");
    check(late.state.mean!=candidate.mean,"stale boundary is not replaced by the late candidate");
    const auto epoch=cl::publishBoundedHistory(previous,id,candidate,other,10);
    check(epoch.valid&&!epoch.fresh&&epoch.withheld_identity&&!epoch.history_reset&&epoch.state.mean==previous.mean,"epoch change does not reset history");
    candidate.valid=false;
    const auto bad=cl::publishBoundedHistory(previous,id,candidate,id,10);
    check(bad.valid&&!bad.fresh&&bad.state.mean==previous.mean,"invalid candidate keeps the previous boundary");
    std::vector<uint64_t> folded;
    check(cl::acceptExposureFold(folded,11)&&!cl::acceptExposureFold(folded,11)&&cl::acceptExposureFold(folded,12),"duplicate exposure fold is rejected");
    check(!cl::acceptExposureFold(folded,0),"zero exposure id is rejected");
}
cl::LatentTrajectory build(const sc::Fixture& fixture,const cl::Node& node,const cl::SharedInputScenario& scenario,double fault){
    auto settings=cl::matchedCandidateSettings(false);settings.faults.probability=fault;
    cl::LatentTrajectory model(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){check(model.declare(sc::plan(end)),"plan");
        for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"process");
        for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"packet");}
    check(model.complete(),"complete");return model;
}
void fixtureBoundary(){
    const auto priors=sc::prior();
    const auto fixture=sc::generate(8,991130,sc::Profile::StochasticDrift);
    const auto missing=sc::generate(8,991131,sc::Profile::StochasticDriftGaps);
    size_t node_count=0;double worst_schur=0,worst_cross=0,worst_cond_gap=0;
    size_t kept=0,retired=0,dim=0,kept_blocks=0;
    for(const auto& scenario:priors)for(const auto& node:scenario.conditional_prior){
        ++node_count;
        for(const auto* fx:{&fixture,&missing}){
            const auto model=build(*fx,node,scenario,fx==&fixture?0.:sc::settings().faults.probability);
            const auto graph=cl::sparseTrajectoryBatch(model);
            check(graph.valid,"development-history sparse graph");
            std::vector<size_t> all(graph.exposures.size());for(size_t i=0;i<all.size();++i)all[i]=i;
            const auto blocked=cl::retainBoundedHistory(graph,all);
            check(!blocked.valid&&blocked.reason=="active_exposure_outside_frozen_lag","unfolded exposure blocks retirement outside the frozen lag");
            const auto retained=cl::retainBoundedHistory(graph,{});
            check(retained.valid,"folded history may retire outside the frozen lag");
            check(retained.kept_blocks==1+cl::BoundedHistoryContract::lag_intervals,"static block plus frozen lag");
            check(retained.retired_blocks>0&&retained.kept.size()<graph.dense.dimension,"retained dimension is below the full horizon");
            check(retained.kept.front()<graph.blocks.front().end,"knot 0 remains in the boundary");
            cl::BatchEvaluation linearized;size_t evaluations=0;
            std::vector<double> anchor(graph.dense.dimension,0);
            check(cl::linearizeSparseBatch(graph,anchor,linearized,evaluations),"sparse full-batch linearization at retirement");
            const auto boundary=cl::marginalizeQuadratic(anchor,linearized.gradient,linearized.curvature,retained.kept,fx==&fixture);
            check(boundary.valid&&!boundary.exact_mixture,"retirement boundary is quadratic, not mixture posterior");
            check(boundary.exact_linear_gaussian==(fx==&fixture),"affine single-component declaration only for fault-free linearization");
            check(boundary.schur_versus_joint_abs<=1e-8*(1+boundary.inverse_residual),"Schur matches sparse-batch joint marginal at retirement");
            check(boundary.conditional_versus_marginal_abs>1e-8,"dropping cross information is not the history summary");
            double cross=0;const size_t static_n=graph.blocks.front().end;
            for(size_t i=0;i<boundary.kept.size();++i)if(boundary.kept[i]<static_n)
                for(size_t j=0;j<boundary.kept.size();++j)if(boundary.kept[j]>=static_n)
                    cross=std::max(cross,std::abs(boundary.covariance[i][j]));
            check(cross>1e-8,"static initial block stays correlated with the recent window");
            worst_schur=std::max(worst_schur,boundary.schur_versus_joint_abs);
            worst_cross=std::max(worst_cross,cross);
            worst_cond_gap=std::max(worst_cond_gap,boundary.conditional_versus_marginal_abs);
            kept=boundary.kept.size();retired=boundary.retired.size();dim=graph.dense.dimension;kept_blocks=retained.kept_blocks;
        }
    }
    check(node_count==6,"all six nodes retired against sparse full batch");
    const auto model=build(fixture,priors.front().conditional_prior.front(),priors.front(),0);
    const auto graph=cl::sparseTrajectoryBatch(model);
    bool overlap=false;
    for(size_t i=0;i<graph.exposures.size()&&!overlap;++i)for(size_t j=i+1;j<graph.exposures.size();++j){
        std::vector<size_t> both;
        std::set_intersection(graph.exposures[i].variables.begin(),graph.exposures[i].variables.end(),
            graph.exposures[j].variables.begin(),graph.exposures[j].variables.end(),std::back_inserter(both));
        if(!both.empty())overlap=true;
    }
    check(overlap,"overlapping exposures share separator variables");
    auto reordered=graph;std::swap(reordered.blocks[1],reordered.blocks[2]);
    check(!cl::retainBoundedHistory(reordered,{}).valid,"reordered process blocks are rejected");
    std::cout<<json{{"case","bounded_history_d1_contracts"},{"checks",checks},{"passed",true},
        {"estimator",cl::BoundedHistoryContract::name},{"lag_intervals",cl::BoundedHistoryContract::lag_intervals},
        {"deadline_us",cl::BoundedHistoryContract::deadline_us},{"f8_dimension",dim},
        {"kept",kept},{"retired",retired},{"kept_blocks",kept_blocks},{"nodes",node_count},
        {"worst_schur_versus_joint_abs",worst_schur},{"worst_conditional_versus_marginal_abs",worst_cond_gap},
        {"worst_static_recent_cross_abs",worst_cross},
        {"mixture_mean_mode_gap",cl::oneDimensionalMixtureGap().abs_gap},
        {"development_screen_passed",false},{"deadline_policy_tested",true},{"deadline_wall_clock_achieved",false},
        {"confidence_qualified",false},{"control_qualified",false},{"exact_mixture",false}}.dump()<<'\n';
}
}
int main(){try{linearOracle();weightsAndMixture();publication();fixtureBoundary();return 0;}
catch(const std::exception& e){std::cerr<<"bounded history: "<<e.what()<<" after "<<checks<<" checks\n";return 1;}}

#include "support/relative_navigation_sparse_batch.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <iostream>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using json=nlohmann::json;
namespace {
size_t checks{};
void check(bool pass,const char* what){++checks;if(!pass)throw std::runtime_error(what);}
void close(double a,double b,double tol,const char* what){check(std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=tol,what);}
cl::LatentTrajectory buildModel(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,const cl::Node& node){
    cl::LatentTrajectory model(cl::matchedCandidateSettings(false),scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=fixture.records.size();end+=2){check(model.declare(sc::plan(end)),"plan");
        for(unsigned i=end-1;i<=end;++i)check(model.predict(sc::nominal(i)),"process");
        for(unsigned i=end-1;i<=end;++i)check(model.update(fixture.records[i-1],sc::time(end)),"packet");}
    check(model.complete(),"complete model");return model;
}
void compareLinearization(const cl::SparseBatchGraph& graph,const std::vector<double>& z,double tol){
    cl::BatchEvaluation dense,sparse;size_t dense_evals=0,sparse_evals=0;
    check(cl::linearizeBatch(graph.dense,z,dense,dense_evals),"dense linearize");
    check(cl::linearizeSparseBatch(graph,z,sparse,sparse_evals),"sparse linearize");
    close(dense.cost,sparse.cost,1e-12,"sparse cost matches dense");
    close(dense.log_likelihood,sparse.log_likelihood,1e-12,"sparse likelihood matches dense");
    for(size_t i=0;i<z.size();++i){
        close(dense.gradient[i],sparse.gradient[i],tol,"sparse gradient matches dense");
        for(size_t j=0;j<=i;++j)close(dense.curvature[i][j],sparse.curvature[i][j],tol,"sparse curvature matches dense");
    }
    // Union support may still be full on short horizons; the win is per-exposure
    // columns (checked at graph build), not necessarily fewer global FD columns.
    check(sparse_evals<=dense_evals,"sparse linearize never exceeds dense prediction work");
}
void contracts(){
    const auto fixture=sc::generate(4,991120,sc::Profile::StochasticDrift);
    size_t nodes=0;double worst_fill=1;
    for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
        ++nodes;const auto model=buildModel(fixture,scenario,node);
        const auto graph=cl::sparseTrajectoryBatch(model);
        check(graph.valid&&graph.blocks.size()==model.grid().size(),"one process block per acquisition knot");
        check(!graph.exposures.empty(),"raw exposures retained as factors");
        check(graph.sparse_prediction_columns<graph.dense_prediction_columns*graph.exposures.size(),"supports thinner than dense outer product");
        check(graph.sparse_hessian_stored<=graph.dense_hessian_stored,"sparse Hessian stores at most dense triangle");
        bool early_thin=false;for(const auto& e:graph.exposures)if(e.end_knot+1<graph.blocks.size()&&e.variables.size()<graph.dense.dimension)early_thin=true;
        check(early_thin||graph.blocks.size()<=2,"early exposures omit future process coordinates when enough knots exist");
        worst_fill=std::min(worst_fill,double(graph.sparse_hessian_stored)/double(graph.dense_hessian_stored));
        cl::BatchEvaluation value;cl::BatchTargetStatus status;
        std::vector<double> z(graph.dense.dimension);
        for(size_t j=0;j<z.size();++j)z[j]=.05*std::sin(double(j+1));
        check(cl::evaluateSparseBatch(graph,z,value,&status)&&status==cl::BatchTargetStatus::Valid,"sparse evaluate");
        cl::BatchEvaluation dense;check(cl::evaluateBatch(graph.dense,z,dense),"dense evaluate");
        close(value.cost,dense.cost,1e-12,"evaluateSparseBatch is evaluateBatch");
        compareLinearization(graph,z,1e-7);
        compareLinearization(graph,std::vector<double>(graph.dense.dimension,0),1e-8);
        // Causal bound: no exposure may depend on a future process block.
        for(const auto& e:graph.exposures)for(size_t j:e.variables){
            bool owned=false;for(const auto& b:graph.blocks)if(j>=b.begin&&j<b.end){check(b.knot<=e.end_knot,"support respects causal knot bound");owned=true;}
            check(owned,"support variable owned by a process block");}
        // Negative: dropping support breaks dense agreement.
        auto bad=cl::crippleSparseSupports(graph);cl::BatchEvaluation broken;size_t evals=0;
        check(cl::linearizeSparseBatch(bad,z,broken,evals),"crippled linearize runs");
        cl::BatchEvaluation full;size_t full_evals=0;check(cl::linearizeBatch(graph.dense,z,full,full_evals),"dense for negative");
        double grad_err=0;for(size_t i=0;i<z.size();++i)grad_err=std::max(grad_err,std::abs(broken.gradient[i]-full.gradient[i]));
        check(grad_err>1e-4,"crippled support is detected against dense oracle");
        // Pure-Gaussian affine direction: sparse Newton step matches dense.
        auto gaussian_settings=cl::matchedCandidateSettings(false);gaussian_settings.faults.probability=0;
        cl::LatentTrajectory gaussian(gaussian_settings,scenario,node,sc::nominal(0));
        for(unsigned end=2;end<=fixture.records.size();end+=2){check(gaussian.declare(sc::plan(end)),"g plan");
            for(unsigned i=end-1;i<=end;++i)check(gaussian.predict(sc::nominal(i)),"g process");
            for(unsigned i=end-1;i<=end;++i)check(gaussian.update(fixture.records[i-1],sc::time(end)),"g packet");}
        const auto ggraph=cl::sparseTrajectoryBatch(gaussian);
        check(ggraph.valid,"gaussian sparse graph");
        std::vector<double> g0(ggraph.dense.dimension,0);cl::BatchEvaluation gd,gs;size_t ge=0,se=0;
        check(cl::linearizeBatch(ggraph.dense,g0,gd,ge)&&cl::linearizeSparseBatch(ggraph,g0,gs,se),"gaussian linearize");
        std::vector<double> dd,ds;check(cl::positiveSolve(gd.curvature,gd.gradient,dd)&&cl::positiveSolve(gs.curvature,gs.gradient,ds),"newton directions");
        for(size_t i=0;i<dd.size();++i)close(dd[i],ds[i],1e-8,"sparse/dense Gaussian Newton direction");
    }
    check(nodes==6,"all six nodes exercised");
    // Missing-profile exogenous packets contribute no active factor.
    const auto missing=sc::generate(4,991121,sc::Profile::StochasticDriftGaps);
    const auto priors=sc::prior();const auto& scenario=priors.front();const auto& node=scenario.conditional_prior.front();
    const auto miss_model=buildModel(missing,scenario,node);
    const auto miss_graph=cl::sparseTrajectoryBatch(miss_model);
    check(miss_graph.valid,"missing-profile sparse graph");
    size_t active=0;for(const auto& f:miss_graph.dense.factors)active+=f.active;
    check(miss_graph.exposures.size()==active,"exposures equal active raw factors only");
    // Longer horizon: causal supports thin the stored Hessian further.
    const auto longer=sc::generate(8,991122,sc::Profile::StochasticDrift);
    const auto long_model=buildModel(longer,priors.front(),priors.front().conditional_prior.front());
    const auto long_graph=cl::sparseTrajectoryBatch(long_model);
    check(long_graph.valid,"f8 sparse graph");
    const double long_fill=double(long_graph.sparse_hessian_stored)/double(long_graph.dense_hessian_stored);
    check(long_fill<worst_fill,"f8 Hessian fill stricter than f4");
    std::vector<double> z8(long_graph.dense.dimension);for(size_t j=0;j<z8.size();++j)z8[j]=.03*std::cos(double(j+1));
    compareLinearization(long_graph,z8,2e-7);
    std::cout<<json{{"case","sparse_batch_d0_contracts"},{"checks",checks},{"passed",true},
        {"nodes",nodes},{"worst_f4_hessian_fill_fraction",worst_fill},{"f8_hessian_fill_fraction",long_fill},
        {"f8_dimension",long_graph.dense.dimension},{"f8_sparse_prediction_columns",long_graph.sparse_prediction_columns},
        {"f8_dense_prediction_columns_times_exposures",long_graph.dense_prediction_columns*long_graph.exposures.size()},
        {"confidence_qualified",false},{"control_qualified",false},{"posterior_shape_certified",false}}.dump()<<'\n';
}
}
int main(){try{contracts();return 0;}catch(const std::exception& e){std::cerr<<"sparse batch: "<<e.what()<<'\n';return 1;}}

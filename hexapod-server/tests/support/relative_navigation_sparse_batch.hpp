#pragma once
#include "relative_navigation_local_mixture_batch.hpp"
#include "relative_navigation_posterior_update.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE D0 structure only. Same original law as trajectoryBatchProblem /
// evaluateBatch / linearizeBatch: independent N(0,I) prior on z, exact local
// good/fault mixtures, unchanged physical renderer. Variables are blocked by
// acquisition-knot process roots; each raw exposure keeps an explicit support.
// No max-mixture, latest-fault substitution, or physical R/Q damping.
// Optimizer damping is never introduced here.
struct SparseExposureFactor {
    size_t factor{};               // index into BatchProblem::factors
    size_t end_knot{};             // last grid knot touched by the exposure
    std::vector<size_t> variables; // sorted unique z indices (FD-refined support)
};
struct SparseBatchGraph {
    bool valid{};
    std::string reason{"not_built"};
    BatchProblem dense;
    std::vector<LatentTrajectory::ProcessBlock> blocks;
    std::vector<SparseExposureFactor> exposures;
    size_t dense_prediction_columns{},sparse_prediction_columns{};
    size_t dense_hessian_stored{},sparse_hessian_stored{};
};
inline size_t sparsePacketEndKnot(const LatentTrajectory& model,const TrajectoryRecord& record){
    const auto& grid=model.grid();
    size_t end=0;
    for(size_t i=0;i<grid.size();++i)if(grid[i].acquisition_us<=record.packet.end_us)end=i;
    return end;
}
// refine_supports=true: FD-trim causal candidates (D0 default).
// refine_supports=false: keep the full causal upper bound (cheaper; denser).
inline SparseBatchGraph sparseTrajectoryBatch(const LatentTrajectory& model,double support_tol=1e-10,bool refine_supports=true){
    SparseBatchGraph out;
    if(!model.valid()||!model.complete()||!std::isfinite(support_tol)||support_tol<=0){out.reason="invalid_sparse_batch_contract";return out;}
    out.dense=trajectoryBatchProblem(model);
    out.blocks=model.processBlocks();
    if(!out.dense.valid()||out.blocks.empty()){out.reason="dense_or_blocks_invalid";return out;}
    const size_t n=out.dense.dimension;
    size_t covered=0;for(const auto& b:out.blocks){
        if(b.begin!=covered||b.end<=b.begin||b.end>n||b.knot>=model.grid().size()){out.reason="process_block_partition_invalid";return out;}
        covered=b.end;}
    if(covered!=n){out.reason="process_block_partition_incomplete";return out;}
    const auto& records=model.records();
    if(records.size()!=out.dense.factors.size()){out.reason="factor_record_mismatch";return out;}
    std::vector<double> center(n,0);
    std::vector<Pair> base;
    if(!out.dense.predict(center,base)||base.size()!=out.dense.factors.size()){out.reason="center_predict_failed";return out;}
    out.dense_prediction_columns=n;
    for(size_t k=0;k<out.dense.factors.size();++k){
        if(!out.dense.factors[k].active)continue;
        SparseExposureFactor exposure;exposure.factor=k;exposure.end_knot=sparsePacketEndKnot(model,records[k]);
        // Causal upper bound: only process blocks with knot <= exposure end.
        std::vector<char> candidate(n,0);
        for(const auto& b:out.blocks)if(b.knot<=exposure.end_knot)for(size_t j=b.begin;j<b.end;++j)candidate[j]=1;
        for(size_t j=0;j<n;++j){
            if(!candidate[j])continue;
            if(!refine_supports){exposure.variables.push_back(j);continue;}
            const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(center[j]));
            auto lo=center,hi=center;lo[j]-=h;hi[j]+=h;
            std::vector<Pair> a,b;
            if(!out.dense.predict(lo,a)||!out.dense.predict(hi,b)||a.size()!=base.size()||b.size()!=base.size()){out.reason="support_predict_failed";return out;}
            double sens=0;
            for(size_t axis=0;axis<2;++axis)sens=std::max(sens,std::abs((b[k][axis]-a[k][axis])/(2*h)));
            if(!std::isfinite(sens)){out.reason="nonfinite_support_sensitivity";return out;}
            if(sens>support_tol)exposure.variables.push_back(j);
        }
        if(exposure.variables.empty()){out.reason="empty_exposure_support";return out;}
        out.sparse_prediction_columns+=exposure.variables.size();
        out.exposures.push_back(std::move(exposure));
    }
    out.dense_hessian_stored=n*(n+1)/2;
    std::vector<char> marked(n*n,0);
    for(const auto& e:out.exposures)for(size_t a:e.variables)for(size_t b:e.variables){
        const size_t i=std::max(a,b),j=std::min(a,b);if(!marked[i*n+j]){marked[i*n+j]=1;++out.sparse_hessian_stored;}}
    // Prior diagonal always present.
    for(size_t i=0;i<n;++i)if(!marked[i*n+i]){marked[i*n+i]=1;++out.sparse_hessian_stored;}
    out.valid=true;out.reason=refine_supports?"sparse_batch_same_law_knot_blocks":"sparse_batch_causal_supports_untrimmed";return out;
}
// Dense evaluateBatch identity through the stored problem (same law).
inline bool evaluateSparseBatch(const SparseBatchGraph& graph,const std::vector<double>& z,BatchEvaluation& result,BatchTargetStatus* status=nullptr){
    if(!graph.valid){if(status)*status=BatchTargetStatus::InvalidContract;return false;}
    return evaluateBatch(graph.dense,z,result,status);
}
// Sparse linearization: FD prediction columns only on the union of exposure
// supports; analytic local-mixture gradient/curvature unchanged.
// fault_probability_override < 0 keeps each factor's declared mixture; otherwise
// every active factor uses that forced label probability (0=good, 1=fault).
inline bool linearizeSparseBatch(const SparseBatchGraph& graph,const std::vector<double>& z,BatchEvaluation& result,size_t& evaluations,
        double fault_probability_override=-1){
    if(!graph.valid)return false;
    BatchProblem problem=graph.dense;
    if(fault_probability_override>=0){
        if(fault_probability_override>1)return false;
        for(auto& f:problem.factors)f.fault_probability=fault_probability_override;
    }
    BatchEvaluation next;++evaluations;
    if(!evaluateBatch(problem,z,next))return false;
    const size_t n=z.size();
    if(n!=graph.dense.dimension)return false;
    std::vector<char> needed(n,0);
    for(const auto& e:graph.exposures)for(size_t j:e.variables)needed[j]=1;
    std::vector<std::vector<Pair>> jacobian(n,std::vector<Pair>(problem.factors.size()));
    for(size_t j=0;j<n;++j){
        if(!needed[j])continue;
        const double h=std::cbrt(std::numeric_limits<double>::epsilon())*(1+std::abs(z[j]));
        auto lo=z,hi=z;lo[j]-=h;hi[j]+=h;
        std::vector<Pair> a,b;evaluations+=2;
        if(!problem.predict(lo,a)||!problem.predict(hi,b)||a.size()!=problem.factors.size()||b.size()!=a.size())return false;
        for(size_t k=0;k<a.size();++k)for(size_t axis=0;axis<2;++axis){
            const double d=(b[k][axis]-a[k][axis])/(2*h);if(!std::isfinite(d))return false;jacobian[j][k][axis]=d;}
    }
    next.gradient=z;next.curvature=TrajectorySquare(n);
    for(size_t i=0;i<n;++i)next.curvature[i][i]=1;
    for(const auto& e:graph.exposures){
        const auto& packet=next.packets[e.factor];
        for(size_t a:e.variables){
            const auto& ja=jacobian[a][e.factor];
            next.gradient[a]+=ja[0]*packet.gradient[0]+ja[1]*packet.gradient[1];
            const Pair weighted{ja[0]*packet.curvature[0][0]+ja[1]*packet.curvature[1][0],
                                ja[0]*packet.curvature[0][1]+ja[1]*packet.curvature[1][1]};
            for(size_t b:e.variables)if(b<=a)next.curvature[a][b]+=weighted[0]*jacobian[b][e.factor][0]+weighted[1]*jacobian[b][e.factor][1];
        }
    }
    for(size_t i=0;i<n;++i){
        if(!std::isfinite(next.gradient[i]))return false;
        for(size_t j=0;j<=i;++j){if(!std::isfinite(next.curvature[i][j]))return false;next.curvature[j][i]=next.curvature[i][j];}
    }
    result=std::move(next);return true;
}
// Negative control: drop the highest-index support variable from every exposure.
inline SparseBatchGraph crippleSparseSupports(SparseBatchGraph graph){
    for(auto& e:graph.exposures)if(e.variables.size()>1)e.variables.pop_back();
    graph.reason="intentionally_crippled_supports";return graph;
}
} // namespace test_local::relative_navigation::conditional_likelihood

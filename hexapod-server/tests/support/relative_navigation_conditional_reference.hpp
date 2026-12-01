#pragma once
#include "relative_navigation_conditional_normalizer.hpp"
#include <cstdint>
#include <set>

namespace test_local::relative_navigation {
// TEST ONLY. Each row is a retained path, with the SAME path evaluated under
// all six original targets. Values are conditional expectations (not draws
// from the unused terminal model). Exact-zero targets have no value vector.
struct ConditionalReferenceRow {
    ConditionalNormalizerRow density;
    size_t chain{},sequence{};
    std::array<std::vector<double>,6> value;
};
struct ConditionalReferenceChain {size_t origin{};uint64_t role{},seed{};};
struct ConditionalReferenceSettings {
    ConditionalNormalizerSettings normalizer;
    size_t chains_per_origin{4},batch_length{16},minimum_batches{8};
};
struct ConditionalReferenceResult {
    ConditionalNormalizerResult normalizer;
    std::array<double,6> model_mass{};
    std::vector<double> estimate;
    // Order: five gauge-fixed log ratios, then the requested functionals.
    std::vector<std::vector<double>> covariance;
    std::vector<std::vector<double>> influence;
    std::vector<std::vector<double>> functional_eta_derivative;
    std::vector<size_t> chain_lengths;
    size_t batch_length{},minimum_batches_observed{};
    // These are asymptotic batch-means estimates, NOT a mixing certificate.
};
namespace conditional_reference_detail {
using Vector=conditional_normalizer_detail::Vector;
using Matrix=conditional_normalizer_detail::Matrix;
struct Point {Vector probability{};double weight{};std::vector<double> value;};
inline bool point(const ConditionalReferenceRow& row,const std::array<size_t,6>& counts,
        const Vector& eta,const Vector& prior,Point& out){
    Vector logits{},numerator{};double peak=-INFINITY,top=-INFINITY;
    for(size_t n=0;n<6;++n){logits[n]=std::log(double(counts[n]))+row.density.log_kernel[n]-eta[n];
        numerator[n]=std::log(prior[n])+row.density.log_kernel[n];peak=std::max(peak,logits[n]);top=std::max(top,numerator[n]);}
    if(!std::isfinite(peak)||!std::isfinite(top))return false;
    double total=0,upper=0;for(size_t n=0;n<6;++n){out.probability[n]=std::exp(logits[n]-peak);total+=out.probability[n];upper+=std::exp(numerator[n]-top);}
    out.weight=top-peak+std::log(upper)-std::log(total); // log r_s, scale below
    for(double& x:out.probability)x/=total;
    const size_t dimension=row.value[row.density.origin].size();out.value.assign(dimension,0);
    for(size_t n=0;n<6;++n)if(std::isfinite(row.density.log_kernel[n])){
        if(row.value[n].size()!=dimension)return false;
        const double w=std::exp(numerator[n]-top)/upper;
        for(size_t k=0;k<dimension;++k){if(!std::isfinite(row.value[n][k]))return false;out.value[k]+=w*row.value[n][k];}
    }else if(!row.value[n].empty())return false;
    return std::isfinite(out.weight);
}
} // namespace conditional_reference_detail

inline ConditionalNormalizerStatus estimateConditionalReference(
        const std::vector<ConditionalReferenceRow>& rows,const std::vector<ConditionalReferenceChain>& chains,
        const std::array<double,6>& prior,const ConditionalReferenceSettings& settings,ConditionalReferenceResult& result){
    using namespace conditional_reference_detail;
    if(rows.empty()||settings.chains_per_origin!=4||chains.size()!=24||settings.batch_length<2||settings.minimum_batches<8)
        return ConditionalNormalizerStatus::Invalid;
    std::array<size_t,6> owners{};std::set<uint64_t> roles,seeds;
    for(const auto& c:chains){if(c.origin>=6||!c.seed||!roles.insert(c.role).second||!seeds.insert(c.seed).second)return ConditionalNormalizerStatus::Invalid;++owners[c.origin];}
    for(size_t n:owners)if(n!=settings.chains_per_origin)return ConditionalNormalizerStatus::Invalid;
    std::vector<ConditionalNormalizerRow> density;density.reserve(rows.size());
    std::vector<std::vector<size_t>> positions(chains.size());size_t dimension=0;
    for(size_t s=0;s<rows.size();++s){const auto& row=rows[s];
        if(row.chain>=chains.size()||row.density.origin!=chains[row.chain].origin||row.sequence!=positions[row.chain].size())return ConditionalNormalizerStatus::Invalid;
        const size_t d=row.value[row.density.origin].size();if(!d||d>256||(dimension&&d!=dimension))return ConditionalNormalizerStatus::Invalid;
        dimension=d;positions[row.chain].push_back(s);density.push_back(row.density);
    }
    ConditionalReferenceResult next;next.minimum_batches_observed=std::numeric_limits<size_t>::max();next.batch_length=settings.batch_length;
    for(const auto& c:positions){if(c.size()%settings.batch_length||c.size()/settings.batch_length<settings.minimum_batches)return ConditionalNormalizerStatus::Unresolved;
        next.chain_lengths.push_back(c.size());next.minimum_batches_observed=std::min(next.minimum_batches_observed,c.size()/settings.batch_length);}
    const auto status=solveConditionalNormalizers(density,settings.normalizer,next.normalizer);
    if(status!=ConditionalNormalizerStatus::Valid)return status;
    if(!conditionalNormalizerModelMass(next.normalizer,prior,next.model_mass))return ConditionalNormalizerStatus::Invalid;
    std::vector<Point> points(rows.size());double peak=-INFINITY;
    for(size_t s=0;s<rows.size();++s){if(!point(rows[s],next.normalizer.counts,next.normalizer.log_ratios,prior,points[s]))return ConditionalNormalizerStatus::Invalid;peak=std::max(peak,points[s].weight);}
    double sum=0;next.estimate.assign(dimension,0);
    for(auto& p:points){p.weight=std::exp(p.weight-peak);sum+=p.weight;for(size_t k=0;k<dimension;++k)next.estimate[k]+=p.weight*p.value[k];}
    if(!std::isfinite(sum)||sum<=0)return ConditionalNormalizerStatus::Invalid;
    for(double& x:next.estimate){x/=sum;if(!std::isfinite(x))return ConditionalNormalizerStatus::Invalid;}
    // Ratio estimate T=sum z/sum r. dT/deta_j = sum r(f-T)P_j/sum r.
    // The scale C=sum prior*Z cancels from this ratio, NOT from the model law.
    next.functional_eta_derivative.assign(dimension,std::vector<double>(5));
    for(const auto& p:points)for(size_t k=0;k<dimension;++k)for(size_t j=1;j<6;++j)
        next.functional_eta_derivative[k][j-1]+=p.weight*(p.value[k]-next.estimate[k])*p.probability[j]/sum;
    conditional_normalizer_detail::Evaluation evaluation;
    // Re-form the Hessian from stable probabilities rather than subtracting
    // huge absolute log densities. It is the derivative of mean score.
    for(const auto& p:points)for(size_t i=1;i<6;++i){double other=0;for(size_t j=0;j<6;++j)if(i!=j)other+=p.probability[j];
        for(size_t j=1;j<6;++j)evaluation.hessian[i][j]+=(i==j?p.probability[i]*other:-p.probability[i]*p.probability[j])/double(rows.size());}
    const size_t output_dimension=5+dimension;next.influence.assign(rows.size(),std::vector<double>(output_dimension));
    for(size_t s=0;s<rows.size();++s){const auto& p=points[s];auto score=evaluation;
        for(size_t j=1;j<6;++j){double other=0;for(size_t n=0;n<6;++n)if(n!=j)other+=p.probability[n];
            score.gradient[j]=rows[s].density.origin==j?other:-p.probability[j];}
        Vector eta_influence{};double ratio=0;
        // direction returns -H^-1 score: implicit differentiation of g=0.
        if(!conditional_normalizer_detail::direction(score,settings.normalizer.minimum_relative_pivot,
                settings.normalizer.minimum_information_pivot,eta_influence,ratio))return ConditionalNormalizerStatus::Unresolved;
        auto& h=next.influence[s];for(size_t j=1;j<6;++j)h[j-1]=eta_influence[j];
        for(size_t k=0;k<dimension;++k){h[k+5]=double(rows.size())*p.weight*(p.value[k]-next.estimate[k])/sum;
            for(size_t j=1;j<6;++j)h[k+5]+=next.functional_eta_derivative[k][j-1]*eta_influence[j];}
        for(double x:h)if(!std::isfinite(x))return ConditionalNormalizerStatus::Invalid;
    }
    next.covariance.assign(output_dimension,std::vector<double>(output_dimension));
    // Independent chains, fixed allocation: center WITHIN each chain. The
    // whole-vector batch covariance includes score/functional cross terms.
    // Gamma_c = a/(b-1) sum(batchmean-chainmean)(...)^T;
    // Cov(T,eta) = sum_c N_c Gamma_c / N^2. No ESS pseudo-counts.
    for(const auto& c:positions){const size_t batches=c.size()/settings.batch_length;
        std::vector<double> mean(output_dimension);std::vector<std::vector<double>> batch(batches,std::vector<double>(output_dimension));
        for(size_t s=0;s<c.size();++s)for(size_t k=0;k<output_dimension;++k){const double x=next.influence[c[s]][k];mean[k]+=x/double(c.size());batch[s/settings.batch_length][k]+=x/double(settings.batch_length);}
        const double scale=double(c.size())*double(settings.batch_length)/(double(rows.size())*double(rows.size())*double(batches-1));
        for(const auto& b:batch)for(size_t i=0;i<output_dimension;++i)for(size_t j=0;j<=i;++j)
            next.covariance[i][j]+=scale*(b[i]-mean[i])*(b[j]-mean[j]);
    }
    for(size_t i=0;i<output_dimension;++i)for(size_t j=0;j<=i;++j){if(!std::isfinite(next.covariance[i][j]))return ConditionalNormalizerStatus::Invalid;next.covariance[j][i]=next.covariance[i][j];}
    result=std::move(next);return ConditionalNormalizerStatus::Valid;
}
} // namespace test_local::relative_navigation

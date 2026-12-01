#pragma once
#include "relative_navigation_conditional_blocks.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct BlockMetric {double split_rhat{NAN},batch_mc_se{NAN},batch_ess{NAN},lag_one{NAN};bool constant{};};
// Descriptive classical split R-hat and nonoverlapping batch-mean diagnostics.
// Neither is a convergence certificate; atoms/never-visited modes need their
// own occupancy/start checks. Importance-weight ESS is never used for chains.
inline BlockMetric blockMetric(const std::vector<std::vector<double>>& chains) {
    BlockMetric out;if(chains.size()<2||chains[0].size()<64)return out;
    const size_t c=chains.size(),n=chains[0].size(),half=n/2;
    for(const auto& chain:chains){if(chain.size()!=n)return out;for(double x:chain)if(!std::isfinite(x))return out;}
    bool constant=true;for(const auto& chain:chains)for(double x:chain)constant=constant&&x==chains[0][0];
    if(constant){out.split_rhat=1;out.batch_mc_se=0;out.batch_ess=double(c*n);out.lag_one=0;out.constant=true;return out;}
    std::vector<double> means;double within=0,center=0;
    for(const auto& chain:chains)for(size_t split=0;split<2;++split) {
        double m=0,v=0;for(size_t j=0;j<half;++j)m+=chain[split*half+j]/half;
        for(size_t j=0;j<half;++j)v+=std::pow(chain[split*half+j]-m,2)/(half-1);
        means.push_back(m);within+=v/(2*c);center+=m/(2*c);
    }
    double between=0;for(double m:means)between+=half*std::pow(m-center,2)/(2*c-1);
    out.split_rhat=within>0?std::sqrt(((half-1)*within+between)/(half*within)):(between==0?1:INFINITY);
    size_t size=1;while((size*2)*(size*2)<=n)size*=2;
    const size_t batches=n/size;double batch_variance=0,pooled_variance=0,lag=0;
    for(const auto& chain:chains) {
        double m=0,v=0,cross=0;for(double x:chain)m+=x/n;
        for(size_t i=0;i<n;++i){v+=std::pow(chain[i]-m,2)/(n-1);if(i)cross+=(chain[i]-m)*(chain[i-1]-m)/(n-1);}
        pooled_variance+=v/c;lag+=v?cross/(v*c):0;
        std::vector<double> b(batches);double bm=0,bv=0;
        for(size_t i=0;i<batches;++i){for(size_t j=0;j<size;++j)b[i]+=chain[i*size+j]/size;bm+=b[i]/batches;}
        for(double x:b)bv+=std::pow(x-bm,2)/(batches-1);
        batch_variance+=bv/c;
    }
    out.batch_mc_se=std::sqrt(batch_variance/(c*batches));
    out.batch_ess=batch_variance>0?std::min(double(c*n),double(c*batches)*pooled_variance/batch_variance):double(c*n);
    out.lag_one=lag;out.constant=within==0&&between==0;return out;
}
struct BlockPosterior {
    bool computed{};const char* reason{"not_summarized"};
    std::array<double,15> mean{};std::array<std::array<double,15>,15> covariance{};
    std::vector<std::vector<BlockRecord>> chains;
    std::array<BlockMetric,15> mean_diagnostics{};
    std::array<std::array<BlockMetric,15>,15> covariance_diagnostics{};
    std::vector<BlockMetric> node_diagnostics,label_diagnostics;
    std::vector<double> node_probability,label_probability;
    static double recordCdf(const BlockRecord& r,size_t axis,double value,bool inclusive=true) {
        const double variance=axis<6?r.covariance[axis][axis]:0;
        return variance>0?.5*std::erfc((r.mean[axis]-value)/std::sqrt(2*variance)):double(inclusive?r.mean[axis]<=value:r.mean[axis]<value);
    }
    BlockMetric cdfDiagnostic(size_t axis,double value,bool inclusive=true)const {
        if(!computed||axis>=15||std::isnan(value))return {};
        std::vector<std::vector<double>> values(chains.size());
        for(size_t c=0;c<chains.size();++c)for(const auto& r:chains[c])values[c].push_back(recordCdf(r,axis,value,inclusive));
        return blockMetric(values);
    }
    double cdf(size_t axis,double value,bool inclusive=true)const {
        if(!computed||axis>=15||std::isnan(value))return NAN;
        double sum=0;size_t count=0;
        for(const auto& chain:chains)for(const auto& r:chain) {
            sum+=recordCdf(r,axis,value,inclusive);++count;
        }
        return sum/count;
    }
    double quantile(size_t axis,double probability)const {
        if(!computed||axis>=15||!std::isfinite(probability)||probability<=0||probability>=1)return NAN;
        bool atoms=true;std::vector<double> values;
        for(const auto& chain:chains)for(const auto& r:chain){values.push_back(r.mean[axis]);atoms=atoms&&(axis>=6||r.covariance[axis][axis]==0);}
        // Preserve discrete node/input atoms EXACTLY, rather than returning a
        // bisection root one ULP above a gain atom and falsifying PIT coverage.
        if(atoms){std::sort(values.begin(),values.end());return values[std::min(values.size()-1,size_t(std::ceil(probability*values.size())-1))];}
        double lo=INFINITY,hi=-INFINITY;
        for(const auto& chain:chains)for(const auto& r:chain) {
            const double sd=axis<6?std::sqrt(r.covariance[axis][axis]):0;
            lo=std::min(lo,r.mean[axis]-8*sd);hi=std::max(hi,r.mean[axis]+8*sd);
        }
        if(lo==hi)return lo;
        for(unsigned i=0;i<32&&cdf(axis,lo)>probability;++i)lo-=hi-lo;
        for(unsigned i=0;i<32&&cdf(axis,hi)<probability;++i)hi+=hi-lo;
        for(unsigned i=0;i<72;++i){const double mid=.5*(lo+hi);if(cdf(axis,mid)<probability)lo=mid;else hi=mid;}
        return hi;
    }
};
inline BlockPosterior summarizeBlocks(std::vector<std::vector<BlockRecord>> chains,size_t nodes,size_t labels) {
    BlockPosterior out;
    if(chains.size()<2||chains[0].size()<64||!nodes||labels>64){out.reason="invalid_chain_shape";return out;}
    const size_t draws=chains[0].size(),total=chains.size()*draws;
    out.node_probability.resize(nodes);out.label_probability.resize(labels);out.node_diagnostics.resize(nodes);out.label_diagnostics.resize(labels);
    for(const auto& chain:chains) {
        if(chain.size()!=draws){out.reason="unbalanced_chain_lengths";return out;}
        for(const auto& r:chain) {
            if(r.node>=nodes||(labels<64&&(r.labels>>labels))||!detail::covariancePsd(r.covariance,6)){out.reason="invalid_chain_record";return out;}
            for(size_t i=0;i<15;++i){if(!std::isfinite(r.mean[i])){out.reason="nonfinite_chain_record";return out;}out.mean[i]+=r.mean[i]/total;}
            out.node_probability[r.node]+=1./total;for(size_t i=0;i<labels;++i)out.label_probability[i]+=double((r.labels>>i)&1)/total;
        }
    }
    for(const auto& chain:chains)for(const auto& r:chain)for(size_t i=0;i<15;++i)for(size_t j=0;j<=i;++j)
        out.covariance[i][j]+=((r.mean[i]-out.mean[i])*(r.mean[j]-out.mean[j])+(i<6&&j<6?r.covariance[i][j]:0))/total;
    for(size_t i=0;i<15;++i)for(size_t j=0;j<=i;++j)out.covariance[j][i]=out.covariance[i][j];
    const auto metric=[&](const auto& function) {
        std::vector<std::vector<double>> values(chains.size());
        for(size_t c=0;c<chains.size();++c)for(const auto& r:chains[c])values[c].push_back(function(r));
        return blockMetric(values);
    };
    for(size_t i=0;i<15;++i) {
        out.mean_diagnostics[i]=metric([&](const auto& r){return r.mean[i];});
        for(size_t j=0;j<=i;++j)out.covariance_diagnostics[j][i]=out.covariance_diagnostics[i][j]=metric([&](const auto& r){return (r.mean[i]-out.mean[i])*(r.mean[j]-out.mean[j])+(i<6&&j<6?r.covariance[i][j]:0);});
    }
    for(size_t i=0;i<nodes;++i)out.node_diagnostics[i]=metric([&](const auto& r){return double(r.node==i);});
    for(size_t i=0;i<labels;++i)out.label_diagnostics[i]=metric([&](const auto& r){return double((r.labels>>i)&1);});
    if(!detail::covariancePsd(out.covariance,15)){out.reason="invalid_summarized_covariance";return out;}
    out.chains=std::move(chains);out.computed=true;out.reason="conditional_chain_summary_not_mixing_or_confidence_qualified";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood

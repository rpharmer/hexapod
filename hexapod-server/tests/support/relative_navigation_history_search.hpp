#pragma once
#include "relative_navigation_conditional_likelihood.hpp"
#include <bit>
#include <queue>

namespace test_local::relative_navigation::conditional_likelihood::history_search {
// TEST ONLY: finite, reconstructable batch histories. No runtime attachment,
// epoch reset, particle certificate or indefinitely bounded-history claim.
using Dense=std::vector<std::vector<double>>;
using Six=std::array<double,6>;
using SixSquare=std::array<Six,6>;
inline double add(double a,double b){if(a==-INFINITY)return b;if(b==-INFINITY)return a;const double m=std::max(a,b);return m+std::log1p(std::exp(std::min(a,b)-m));}
inline double fraction(double numerator,double denominator){return numerator==-INFINITY?0:1/(1+std::exp(denominator-numerator));}
struct Model {
    bool synthetic_joint_model_declared{};
    size_t node{};double weight{};Six mean{};SixSquare covariance{};
    // Original Gaussian observation residual and latent covariance, BEFORE
    // independent camera/fault noise. Cross retains motion AND image bias.
    std::vector<double> residual;Dense latent,cross;
    std::vector<Noise> camera;Noise fault{};double probability{.15};
    bool operator==(const Model&)const=default;
};
struct Factorization {bool valid{};Dense lower;std::vector<double> alpha;double nis{},log_density{};};
inline std::vector<double> solve(const Dense& lower,std::vector<double> x){const size_t n=x.size();
    for(size_t i=0;i<n;++i){for(size_t j=0;j<i;++j)x[i]-=lower[i][j]*x[j];x[i]/=lower[i][i];}
    for(size_t i=n;i-->0;){for(size_t j=i+1;j<n;++j)x[i]-=lower[j][i]*x[j];x[i]/=lower[i][i];}return x;
}
inline bool valid(const Model& p){const size_t m=p.residual.size(),count=p.camera.size();
    if(!p.synthetic_joint_model_declared||!count||count>48||m!=2*count||p.latent.size()!=m||p.cross.size()!=6||!std::isfinite(p.weight)||p.weight<=0||
       !std::isfinite(p.probability)||p.probability<=0||p.probability>=1||!positiveNoise(p.fault)||p.fault[0][1]!=p.fault[1][0])return false;
    for(const auto& row:p.cross){if(row.size()!=m)return false;for(double x:row)if(!std::isfinite(x))return false;}
    for(const auto& row:p.latent)if(row.size()!=m)return false;
    for(size_t i=0;i<m;++i){if(!std::isfinite(p.residual[i]))return false;
        for(size_t j=0;j<m;++j)if(!std::isfinite(p.latent[i][j])||p.latent[i][j]!=p.latent[j][i])return false;}
    for(const auto& r:p.camera){if(!positiveNoise(r)||r[0][1]!=r[1][0])return false;
        const double a=p.fault[0][0]-r[0][0],b=p.fault[0][1]-r[0][1],d=p.fault[1][1]-r[1][1];if(a<0||d<0||!std::isfinite(a*d-b*b)||a*d-b*b<0)return false;}
    for(double x:p.mean)if(!std::isfinite(x))return false;
    if(!detail::covariancePsd(p.covariance,6))return false;
    Dense joint(m+6,std::vector<double>(m+6));for(size_t i=0;i<m;++i)for(size_t j=0;j<m;++j)joint[i][j]=p.latent[i][j];
    for(size_t i=0;i<6;++i){for(size_t j=0;j<6;++j)joint[m+i][m+j]=p.covariance[i][j];for(size_t j=0;j<m;++j)joint[m+i][j]=joint[j][m+i]=p.cross[i][j];}
    return detail::covariancePsd(joint,m+6);
}
inline Factorization evaluate(const Model& p,uint64_t mask){Factorization out;const size_t m=p.residual.size();out.lower=Dense(m,std::vector<double>(m));
    for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){double x=p.latent[i][j];if(i/2==j/2)x+=((mask>>(i/2))&1?p.fault:p.camera[i/2])[i%2][j%2];
        for(size_t k=0;k<j;++k)x-=out.lower[i][k]*out.lower[j][k];
        if(i==j){if(!std::isfinite(x)||x<=0)return out;out.lower[i][j]=std::sqrt(x);out.log_density-=std::log(out.lower[i][j]);}else out.lower[i][j]=x/out.lower[j][j];}
    out.alpha=solve(out.lower,p.residual);for(size_t i=0;i<m;++i)out.nis+=p.residual[i]*out.alpha[i];
    out.log_density-=.5*out.nis+.5*m*std::log(2*std::acos(-1.));out.valid=std::isfinite(out.log_density)&&std::isfinite(out.nis)&&out.nis>=0;return out;
}
inline double logPrior(const Model& p,uint64_t mask){const unsigned faults=std::popcount(mask);return std::log(p.weight)+faults*std::log(p.probability)+(p.camera.size()-faults)*std::log1p(-p.probability);}
struct Leaf {size_t model{};uint64_t mask{};double log_evidence{};};
struct Gaussian {size_t node{};double weight{};Six mean{};SixSquare covariance{};};
inline Gaussian condition(const Model& p,uint64_t mask){const auto f=evaluate(p,mask);Gaussian g;g.node=p.node;g.mean=p.mean;g.covariance=p.covariance;
    if(!f.valid){g.mean.fill(NAN);return g;}
    std::array<std::vector<double>,6> solved;for(size_t i=0;i<6;++i)solved[i]=solve(f.lower,p.cross[i]);
    for(size_t i=0;i<6;++i){for(size_t k=0;k<f.alpha.size();++k)g.mean[i]+=p.cross[i][k]*f.alpha[k];
        for(size_t j=0;j<6;++j)for(size_t k=0;k<f.alpha.size();++k)g.covariance[i][j]-=p.cross[i][k]*solved[j][k];}
    return g;
}
struct Settings {size_t maximum_frontier{4096},maximum_leaves{1024},maximum_evaluations{16384};double error_allowance{.005};bool incumbent_partition{},exhaustive_audit{};};
struct Result {bool computed{},confidence_qualified{},control_qualified{};std::string reason{"uncomputed"};std::vector<Leaf> leaves;
    size_t evaluations{},expansions{},peak_frontier{};double log_retained{-INFINITY},log_unresolved{-INFINITY},error_upper{1};};
inline Result search(const std::vector<Model>& models,const Settings& settings={}){Result out;
    if(models.empty()||models.size()>128||settings.maximum_frontier<models.size()||settings.maximum_frontier>16384||!settings.maximum_leaves||settings.maximum_leaves>4096||(settings.incumbent_partition&&settings.maximum_leaves<models.size())||
       !settings.maximum_evaluations||settings.maximum_evaluations>131072||!std::isfinite(settings.error_allowance)||settings.error_allowance<=0||settings.error_allowance>.05){out.reason="settings_bound";return out;}
    double mass=0;for(size_t k=0;k<models.size();++k){const auto& p=models[k];if(!valid(p)||p.camera.size()!=models[0].camera.size()){out.reason="invalid_model";return out;}
        for(size_t j=0;j<k;++j)if(models[j].node==p.node){out.reason="duplicate_node_identity";return out;}
        mass+=p.weight;}
    if(settings.exhaustive_audit&&models[0].camera.size()>8){out.reason="exhaustive_audit_bound";return out;}
    if(std::abs(mass-1)>1e-12){out.reason="unnormalized_prior";return out;}
    struct Branch {size_t model{},depth{};uint64_t fixed{},faults{};double log_prior{},upper{};uint64_t serial{};};
    const auto compare=[](const Branch& a,const Branch& b){return a.upper!=b.upper?a.upper<b.upper:a.serial>b.serial;};
    using Queue=std::priority_queue<Branch,std::vector<Branch>,decltype(compare)>;
    struct Frontier:Queue {using Queue::Queue;double logMass()const{double mass=-INFINITY;for(const auto& b:this->c)mass=add(mass,b.upper);return mass;}};
    Frontier queue(compare);uint64_t serial=0;
    std::vector<std::vector<size_t>> orders(models.size());const size_t n=models[0].camera.size();const uint64_t all=(uint64_t(1)<<n)-1;
    const auto bound=[&](Branch& b)->bool{if(out.evaluations+2>settings.maximum_evaluations)return false;
        const auto& p=models[b.model];const auto low=evaluate(p,b.faults),high=evaluate(p,b.faults|(all&~b.fixed));out.evaluations+=2;
        if(!low.valid||!high.valid){out.reason="invalid_factorization";return false;}
        // Full observation mean does not depend on fault labels. Covariance
        // order bounds determinant AND quadratic without multiplying separate
        // conditional peaks. This is an analytic bound in ordinary floating
        // point with an outward guard, not a formal interval certificate.
        const double guard=1e-9*(1+p.residual.size()+std::abs(low.log_density)+low.nis+high.nis);
        b.upper=b.log_prior+low.log_density+.5*(low.nis-high.nis)+guard;
        if(!std::isfinite(b.upper)){out.reason="nonfinite_evidence_bound";return false;}return true;
    };
    for(size_t k=0;k<models.size();++k){if(out.evaluations+3>settings.maximum_evaluations){out.reason="evaluation_budget";return out;}const auto& p=models[k];const auto f=evaluate(p,0);++out.evaluations;if(!f.valid){out.reason="invalid_factorization";return out;}
        auto& order=orders[k];for(size_t i=0;i<n;++i)order.push_back(i);
        const auto score=[&](size_t i){const auto& r=p.camera[i];const double x=f.alpha[2*i],y=f.alpha[2*i+1];return x*x*(p.fault[0][0]-r[0][0])+2*x*y*(p.fault[0][1]-r[0][1])+y*y*(p.fault[1][1]-r[1][1]);};
        std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){return score(a)>score(b);});
        Branch root;root.model=k;root.log_prior=std::log(p.weight);root.serial=serial++;
        if(!settings.incumbent_partition){if(!bound(root)){if(out.reason=="uncomputed")out.reason="evaluation_budget";return out;}queue.push(root);out.peak_frontier=std::max(out.peak_frontier,queue.size());continue;}
        // One deterministic coordinate-ascent sweep supplies an incumbent,
        // not an assumed correct fault label. Partition its complement into
        // n disjoint first-difference subtrees; no seed leaf is double counted
        // and no unknown history is omitted from the evidence upper bound.
        uint64_t incumbent=0;double best=logPrior(p,0)+f.log_density;
        for(size_t i:order){if(out.evaluations==settings.maximum_evaluations){out.reason="evaluation_budget";return out;}const uint64_t proposal=incumbent^(uint64_t(1)<<i);const auto probe=evaluate(p,proposal);++out.evaluations;
            if(!probe.valid){out.reason="invalid_incumbent";return out;}const double value=logPrior(p,proposal)+probe.log_density;if(value>best){best=value;incumbent=proposal;}}
        out.leaves.push_back({k,incumbent,best});out.log_retained=add(out.log_retained,best);
        for(size_t i:order){if(queue.size()==settings.maximum_frontier){out.reason="frontier_budget";return out;}const uint64_t bit=uint64_t(1)<<i;const bool fault=(incumbent&bit)!=0;
            auto alternate=root;++alternate.depth;alternate.fixed|=bit;if(!fault)alternate.faults|=bit;alternate.log_prior+=fault?std::log1p(-p.probability):std::log(p.probability);alternate.serial=serial++;
            if(!bound(alternate)){if(out.reason=="uncomputed")out.reason="evaluation_budget";return out;}queue.push(alternate);out.peak_frontier=std::max(out.peak_frontier,queue.size());
            ++root.depth;root.fixed|=bit;if(fault)root.faults|=bit;root.log_prior+=fault?std::log(p.probability):std::log1p(-p.probability);}
    }
    while(true){out.peak_frontier=std::max(out.peak_frontier,queue.size());out.log_unresolved=queue.logMass();
        out.error_upper=out.log_unresolved==-INFINITY?0:std::nextafter(fraction(out.log_unresolved,out.log_retained),1.);
        if(!out.leaves.empty()&&(settings.exhaustive_audit?queue.empty():out.error_upper<=settings.error_allowance)){out.computed=true;out.reason="bounded_batch_posterior_only";return out;}
        if(queue.empty()){out.reason="no_leaf_evidence";return out;}
        if(out.evaluations+4>settings.maximum_evaluations){out.reason="evaluation_budget";return out;}
        const auto b=queue.top();
        if(b.depth==n){if(out.leaves.size()==settings.maximum_leaves){out.reason="leaf_budget";return out;}queue.pop();const auto f=evaluate(models[b.model],b.faults);++out.evaluations;
            if(!f.valid){out.reason="invalid_leaf";return out;}const double value=b.log_prior+f.log_density;
            out.leaves.push_back({b.model,b.faults,value});out.log_retained=add(out.log_retained,value);continue;}
        if(queue.size()+1>settings.maximum_frontier){out.reason="frontier_budget";return out;}
        queue.pop();++out.expansions;const uint64_t bit=uint64_t(1)<<orders[b.model][b.depth];
        for(unsigned fault=0;fault<2;++fault){auto child=b;++child.depth;child.fixed|=bit;if(fault)child.faults|=bit;
            child.log_prior+=fault?std::log(models[b.model].probability):std::log1p(-models[b.model].probability);child.serial=serial++;
            if(!bound(child)){if(out.reason=="uncomputed")out.reason="evaluation_budget";return out;}queue.push(child);out.peak_frontier=std::max(out.peak_frontier,queue.size());}
    }
}
inline std::vector<Gaussian> mixture(const std::vector<Model>& models,const Result& result){std::vector<Gaussian> out;if(!result.computed)return out;
    for(const auto& leaf:result.leaves){auto g=condition(models[leaf.model],leaf.mask);g.weight=std::exp(leaf.log_evidence-result.log_retained);out.push_back(g);}return out;
}
inline double cdf(const std::vector<Gaussian>& mixture,size_t coordinate,double value){if(mixture.empty()||coordinate>=6||!std::isfinite(value))return NAN;double sum=0;for(const auto& g:mixture){const double v=g.covariance[coordinate][coordinate];if(!std::isfinite(v)||v<0)return NAN;sum+=g.weight*(v==0?(value>=g.mean[coordinate]?1:0):.5*std::erfc((g.mean[coordinate]-value)/std::sqrt(2*v)));}return sum;}
// Internal offline certificates, constructed by the two audited adapters. The
// complete Gaussian program is compared, not a collision-prone hash or seed.
// This validates compatibility, not the truth of a caller-invented certificate.
struct Certificate {
    std::vector<Model> target;std::vector<Gaussian> posterior;
    bool computed{},confidence_qualified{},control_qualified{};double error_upper{1};
};
struct Selection {
    bool computed{},confidence_qualified{},control_qualified{};size_t selected{2};
    double error_upper{1};std::string reason{"no_complete_certificate"};std::vector<Gaussian> posterior;
    Pair cdfBounds(size_t coordinate,double value)const{
        if(!computed)return {NAN,NAN};
        const double p=cdf(posterior,coordinate,value);if(!std::isfinite(p))return {NAN,NAN};
        return {std::max(0.,p-error_upper),std::min(1.,p+error_upper)};
    }
};
inline Selection selectCertificates(const std::vector<Model>& target,const std::array<Certificate,2>& candidates,double allowance=.005){
    Selection out;
    if(target.empty()||target.size()>128||!std::isfinite(allowance)||allowance<=0||allowance>.005){out.reason="selection_settings";return out;}
    double prior_mass=0;for(size_t i=0;i<target.size();++i){const auto& p=target[i];
        if(!valid(p)||p.camera.size()!=target[0].camera.size()){out.reason="invalid_selection_target";return out;}
        for(size_t j=0;j<i;++j)if(target[j].node==p.node){out.reason="duplicate_selection_node";return out;}
        prior_mass+=p.weight;}
    if(std::abs(prior_mass-1)>1e-12){out.reason="unnormalized_selection_prior";return out;}
    size_t chosen=candidates.size();double chosen_error=1;
    for(size_t i=0;i<candidates.size();++i){const auto& c=candidates[i];
        if(c.target!=target){out.reason="different_posterior_target";return out;}
        if(c.confidence_qualified||c.control_qualified){out.reason="unexpected_authority";return out;}
        if(!c.computed){if(!c.posterior.empty()){out.reason="partial_posterior_leak";return out;}continue;}
        if(c.posterior.empty()||c.posterior.size()>1024||!std::isfinite(c.error_upper)||c.error_upper<0||c.error_upper>1){out.reason="invalid_certificate";return out;}
        double mass=0;for(const auto& g:c.posterior){
            if(!std::isfinite(g.weight)||g.weight<=0||!detail::covariancePsd(g.covariance,6)||
               std::none_of(target.begin(),target.end(),[&](const auto& p){return p.node==g.node;})){out.reason="invalid_certificate_mixture";return out;}
            for(double x:g.mean)if(!std::isfinite(x)){out.reason="invalid_certificate_mixture";return out;}
            mass+=g.weight;}
        if(std::abs(mass-1)>1e-8){out.reason="unnormalized_certificate";return out;}
        // Pointwise, TV(P,Q_i)<=e_i for this SAME complete query. Choosing
        // one Q_i preserves its own bound even if the choice depends on data.
        // There is no mixture, product of likelihoods, or stochastic union
        // guarantee here. Ties deterministically prefer the old reference.
        if(c.error_upper<=allowance&&(chosen==candidates.size()||c.error_upper<chosen_error)){
            chosen=i;chosen_error=c.error_upper;}
    }
    if(chosen!=candidates.size()){out.computed=true;out.selected=chosen;out.error_upper=chosen_error;
        out.posterior=candidates[chosen].posterior;out.reason="single_offline_certificate_only";}
    return out;
}
inline double logDet(const SixSquare& p){SixSquare l{};double result=0;for(size_t i=0;i<6;++i)for(size_t j=0;j<=i;++j){double x=p[i][j];for(size_t k=0;k<j;++k)x-=l[i][k]*l[j][k];
        if(i==j){if(!std::isfinite(x)||x<=0)return NAN;l[i][j]=std::sqrt(x);result+=2*std::log(l[i][i]);}else l[i][j]=x/l[j][j];}return result;}
inline double gaussianKl(const Gaussian& a,const Gaussian& b){Dense lower(6,std::vector<double>(6));double determinant=0;
    for(size_t i=0;i<6;++i)for(size_t j=0;j<=i;++j){double x=b.covariance[i][j];for(size_t k=0;k<j;++k)x-=lower[i][k]*lower[j][k];if(i==j){if(x<=0)return NAN;lower[i][j]=std::sqrt(x);determinant+=2*std::log(lower[i][i]);}else lower[i][j]=x/lower[j][j];}
    double trace=0;for(size_t j=0;j<6;++j){std::vector<double> column(6);for(size_t i=0;i<6;++i)column[i]=a.covariance[i][j];trace+=solve(lower,column)[j];}
    std::vector<double> displacement(6);for(size_t i=0;i<6;++i)displacement[i]=a.mean[i]-b.mean[i];const auto solved=solve(lower,displacement);double quadratic=0;for(size_t i=0;i<6;++i)quadratic+=displacement[i]*solved[i];
    return .5*(trace+quadratic-6+determinant-logDet(a.covariance));
}
inline Gaussian merge(const Gaussian& a,const Gaussian& b){Gaussian out;out.node=a.node;out.weight=a.weight+b.weight;
    for(size_t i=0;i<6;++i)out.mean[i]=(a.weight*a.mean[i]+b.weight*b.mean[i])/out.weight;
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)out.covariance[i][j]=(a.weight*(a.covariance[i][j]+(a.mean[i]-out.mean[i])*(a.mean[j]-out.mean[j]))+b.weight*(b.covariance[i][j]+(b.mean[i]-out.mean[i])*(b.mean[j]-out.mean[j])))/out.weight;
    return out;
}
struct Reduction {bool valid{};std::string reason{"uncomputed"};std::vector<Gaussian> mixture;double kl_upper{},pair_cost_sum{},event_error_upper{1};size_t pair_evaluations{},merges{};};
inline Reduction reduce(std::vector<Gaussian> input,size_t cap,double omitted_error,bool all_pairs=false,size_t pair_budget=4000000){Reduction out;out.mixture=std::move(input);
    if(out.mixture.empty()||out.mixture.size()>4096||!cap||cap>1024||!pair_budget||pair_budget>4000000||!std::isfinite(omitted_error)||omitted_error<0||omitted_error>1){out.reason="reduction_bound";return out;}
    double mass=0;for(const auto& g:out.mixture){if(!std::isfinite(g.weight)||g.weight<=0||!detail::covariancePsd(g.covariance,6)||!std::isfinite(logDet(g.covariance))){out.reason="nonpositive_reduction_covariance";return out;}for(double x:g.mean)if(!std::isfinite(x)){out.reason="nonfinite_reduction_mean";return out;}mass+=g.weight;}
    if(std::abs(mass-1)>1e-10){out.reason="unnormalized_mixture";return out;}
    // Deterministic adjacent-candidate Runnalls COST, not the exhaustive
    // all-pairs algorithm. Any within-node moment-preserving merge has this
    // bound; adjacency limits work, not mathematical validity. Gain nodes are
    // never merged. This certificate is for ONE current/bias posterior only.
    std::stable_sort(out.mixture.begin(),out.mixture.end(),[](const auto& a,const auto& b){return a.node!=b.node?a.node<b.node:a.mean[2]<b.mean[2];});
    const auto original=out.mixture;std::vector<std::vector<size_t>> groups;for(size_t i=0;i<original.size();++i)groups.push_back({i});
    while(out.mixture.size()>cap){double best=INFINITY;size_t at=out.mixture.size(),other=at;Gaussian combined;
        for(size_t i=0;i+1<out.mixture.size();++i)for(size_t j=i+1;j<(all_pairs?out.mixture.size():i+2);++j){const auto& a=out.mixture[i];const auto& b=out.mixture[j];if(a.node!=b.node)continue;
            if(out.pair_evaluations==pair_budget){out.reason="pair_evaluation_budget";return out;}const auto g=merge(a,b);++out.pair_evaluations;
            const double cost=.5*(g.weight*logDet(g.covariance)-a.weight*logDet(a.covariance)-b.weight*logDet(b.covariance));if(!std::isfinite(cost)||cost< -1e-10){out.reason="invalid_merge_cost";return out;}
            if(cost<best){best=cost;at=i;other=j;combined=g;}}
        if(at==out.mixture.size()){out.reason="gain_node_floor";return out;}out.pair_cost_sum+=std::max(0.,best);out.mixture[at]=combined;out.mixture.erase(out.mixture.begin()+other);
        groups[at].insert(groups[at].end(),groups[other].begin(),groups[other].end());groups.erase(groups.begin()+other);++out.merges;}
    // Do NOT add pairwise KL errors using a nonexistent triangle inequality.
    // A direct witness keeps each original label i: P(i,x)=w_i*N_i(x),
    // Q(i,x)=w_i*N_cluster(i)(x). Marginalization gives the reduced mixture,
    // so data processing bounds its KL by sum_i w_i KL(N_i||N_cluster(i)).
    // This is a separate current-query derivation, not a future-update bound.
    for(size_t k=0;k<groups.size();++k)for(size_t i:groups[k]){const double kl=gaussianKl(original[i],out.mixture[k]);if(!std::isfinite(kl)||kl< -1e-8){out.reason="invalid_cluster_kl";return out;}out.kl_upper+=original[i].weight*std::max(0.,kl);}
    out.kl_upper+=1e-10;
    out.event_error_upper=std::min(1.,omitted_error+std::sqrt(out.kl_upper/2));out.valid=true;out.reason="single_query_reduction_only";return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood::history_search

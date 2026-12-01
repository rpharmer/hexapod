#pragma once
#include "relative_navigation_collapsed_motion.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// Exact k-ordered elimination, batching independent columns for contiguous
// access/SIMD. Every entry sees the SAME arithmetic sequence as dense LL'.
// No reassociation, jitter, rank truncation or new Gaussian law.
inline bool orderedMotionCholesky(const TrajectorySquare& matrix,TrajectorySquare& lower,double& logdet) {
    if(matrix.values.size()!=matrix.n*matrix.n)return false;
    lower=TrajectorySquare(matrix.n);TrajectorySquare transpose(matrix.n);std::vector<double> work(matrix.n);logdet=0;
    for(size_t i=0;i<matrix.n;++i) {
        for(size_t j=0;j<=i;++j){const double value=matrix[i][j];if(!std::isfinite(value)||std::abs(value-matrix[j][i])>1e-12*(1+std::abs(value)))return false;work[j]=value;}
        for(size_t j=0;j<=i;++j) {
            const double value=work[j];
            if(i==j){if(value<=0)return false;lower[i][j]=std::sqrt(value);logdet+=std::log(value);}
            else lower[i][j]=value/lower[j][j];
            transpose[j][i]=lower[i][j];const double coefficient=lower[i][j];const auto* column=transpose[j];
            #if defined(__GNUC__)
            #pragma GCC ivdep
            #endif
            for(size_t k=j+1;k<=i;++k)work[k]-=coefficient*column[k];
        }
    }
    return std::isfinite(logdet);
}
// OFFLINE collapsed fault-label kernel. A label's conditional uses EVERY raw
// observation, not just its chronological prefix. The Gaussian motion is
// integrated out. Inverse updates are rebuilt at each annealing temperature;
// no residual covariance repair, parameter inflation or branch deletion.
struct MotionPrecision {
    bool valid{};uint64_t mask{};TrajectorySquare inverse;std::vector<double> dual;double log_likelihood{};
    bool rebuild(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t labels,bool ordered=false){
        valid=false;if(!validMotionPoint(point))return false;mask=labels;const size_t n=2*point.packets.size();TrajectorySquare lower(ordered?0:n),inverse_lower(n);std::vector<double> residual(n);double logdet=0;
        if(ordered) {
            TrajectorySquare covariance(n);
            for(size_t i=0;i<n;++i){residual[i]=point.packets[i/2].observed[i%2]-point.joint_mean[6+i];for(size_t j=0;j<n;++j){double value=point.joint_covariance[6+i][6+j];if(i/2==j/2)value+=((mask>>(i/2))&1?faults.covariance:point.packets[i/2].camera)[i%2][j%2];covariance[i][j]=value;}}
            if(!orderedMotionCholesky(covariance,lower,logdet))return false;
        }
        else for(size_t i=0;i<n;++i){residual[i]=point.packets[i/2].observed[i%2]-point.joint_mean[6+i];for(size_t j=0;j<=i;++j){double value=point.joint_covariance[6+i][6+j];if(i/2==j/2)value+=((mask>>(i/2))&1?faults.covariance:point.packets[i/2].camera)[i%2][j%2];
                for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
                if(i==j){if(!std::isfinite(value)||value<=0)return false;lower[i][j]=std::sqrt(value);logdet+=std::log(value);}else lower[i][j]=value/lower[j][j];}}
        auto whitened=residual;double quadratic=0;for(size_t i=0;i<n;++i){for(size_t j=0;j<i;++j)whitened[i]-=lower[i][j]*whitened[j];whitened[i]/=lower[i][i];quadratic+=whitened[i]*whitened[i];
            if(ordered) {
                auto* row=inverse_lower[i];row[i]=1;
                for(size_t k=0;k<i;++k){const double coefficient=lower[i][k];const auto* previous=inverse_lower[k];
                    #if defined(__GNUC__)
                    #pragma GCC ivdep
                    #endif
                    for(size_t j=0;j<=k;++j)row[j]-=coefficient*previous[j];}
                const double diagonal=lower[i][i];for(size_t j=0;j<=i;++j)row[j]/=diagonal;
            }
            else for(size_t j=0;j<=i;++j){double value=double(i==j);for(size_t k=j;k<i;++k)value-=lower[i][k]*inverse_lower[k][j];inverse_lower[i][j]=value/lower[i][i];}}
        inverse=TrajectorySquare(n);dual.assign(n,0);
        if(ordered) {
            for(size_t k=0;k<n;++k){const auto* source=inverse_lower[k];for(size_t i=0;i<=k;++i){auto* target=inverse[i];const double coefficient=source[i];
                #if defined(__GNUC__)
                #pragma GCC ivdep
                #endif
                for(size_t j=i;j<=k;++j)target[j]+=coefficient*source[j];}}
            for(size_t i=0;i<n;++i)for(size_t j=i+1;j<n;++j)inverse[j][i]=inverse[i][j];
        }
        else for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double value=0;for(size_t k=j;k<n;++k)value+=inverse_lower[k][i]*inverse_lower[k][j];inverse[i][j]=inverse[j][i]=value;}
        for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)dual[i]+=inverse[i][j]*residual[j];
        log_likelihood=-.5*(n*std::log(2*shared_coverage::pi)+logdet+quadratic);valid=std::isfinite(log_likelihood);return valid;
    }
    struct Flip {bool valid{};Noise conditional{},alternative{},update{};double log_likelihood_ratio{};};
    Flip inspect(const CollapsedMotionPoint& point,const FaultModel& faults,size_t at)const{
        Flip out;if(!valid||at>=point.packets.size())return out;const size_t a=2*at,b=a+1;const Noise precision{{{inverse[a][a],inverse[a][b]},{inverse[b][a],inverse[b][b]}}};
        const auto invert=[](const Noise& matrix){const double d=matrix[0][0]*matrix[1][1]-matrix[0][1]*matrix[1][0];return Noise{{{matrix[1][1]/d,-matrix[0][1]/d},{-matrix[1][0]/d,matrix[0][0]/d}}};};
        if(!positiveNoise(precision))return out;
        out.conditional=invert(precision);out.alternative=out.conditional;const bool current=(mask>>at)&1;const auto& old=current?faults.covariance:point.packets[at].camera;const auto& next=current?point.packets[at].camera:faults.covariance;
        if(old==next){out.valid=true;return out;} // Exact identical factors; label may still change.
        for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)out.alternative[i][j]+=next[i][j]-old[i][j];
        if(!positiveNoise(out.alternative))return out;
        const Pair error{out.conditional[0][0]*dual[a]+out.conditional[0][1]*dual[b],out.conditional[1][0]*dual[a]+out.conditional[1][1]*dual[b]};
        out.log_likelihood_ratio=LatentTrajectory::gaussianLog(error,out.alternative)-LatentTrajectory::gaussianLog(error,out.conditional);
        const auto inverse_next=invert(out.alternative);for(size_t i=0;i<2;++i)for(size_t j=i;j<2;++j){double update=out.conditional[i][j];for(size_t k=0;k<2;++k)for(size_t l=0;l<2;++l)update-=out.conditional[i][k]*inverse_next[k][l]*out.conditional[l][j];out.update[i][j]=out.update[j][i]=update;}
        out.valid=std::isfinite(out.log_likelihood_ratio);return out;
    }
    bool flip(const Flip& flip,size_t at){
        if(!valid||!flip.valid||2*at+1>=inverse.n)return false;
        const size_t a=2*at,b=a+1,n=inverse.n;std::vector<Pair> cross(n);for(size_t i=0;i<n;++i)cross[i]={inverse[i][a],inverse[i][b]};auto next_dual=dual;TrajectorySquare next(n);
        const Pair d{flip.update[0][0]*dual[a]+flip.update[0][1]*dual[b],flip.update[1][0]*dual[a]+flip.update[1][1]*dual[b]};
        for(size_t i=0;i<n;++i){next_dual[i]-=cross[i][0]*d[0]+cross[i][1]*d[1];for(size_t j=i;j<n;++j){double value=inverse[i][j];for(size_t k=0;k<2;++k)for(size_t l=0;l<2;++l)value-=cross[i][k]*flip.update[k][l]*cross[j][l];if(!std::isfinite(value))return false;next[i][j]=next[j][i]=value;}if(next[i][i]<=0||!std::isfinite(next_dual[i]))return false;}
        inverse=std::move(next);dual=std::move(next_dual);mask^=uint64_t(1)<<at;log_likelihood+=flip.log_likelihood_ratio;return std::isfinite(log_likelihood);
    }
};
// A small SPD factorization, deliberately without diagonal jitter. Used only
// for exact finite block conditionals; failure invalidates the whole path.
struct FaultBlockFactor {
    bool valid{};TrajectorySquare lower;double logdet{};
    explicit FaultBlockFactor(const TrajectorySquare& matrix,bool ordered=false):lower(ordered?0:matrix.n){
        if(ordered){valid=orderedMotionCholesky(matrix,lower,logdet);return;}
        if(matrix.values.size()!=matrix.n*matrix.n)return;
        for(size_t i=0;i<matrix.n;++i)for(size_t j=0;j<=i;++j){double value=matrix[i][j];
            if(!std::isfinite(value)||std::abs(value-matrix[j][i])>1e-12*(1+std::abs(value)))return;
            for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
            if(i==j){if(value<=0)return;lower[i][j]=std::sqrt(value);logdet+=std::log(value);}else lower[i][j]=value/lower[j][j];}
        valid=std::isfinite(logdet);
    }
    std::vector<double> solve(const std::vector<double>& right)const{
        if(!valid||right.size()!=lower.n)return {};
        auto x=right;for(size_t i=0;i<x.size();++i){for(size_t j=0;j<i;++j)x[i]-=lower[i][j]*x[j];x[i]/=lower[i][i];}
        for(size_t i=x.size();i-->0;){for(size_t j=i+1;j<x.size();++j)x[i]-=lower[j][i]*x[j];x[i]/=lower[i][i];}return x;
    }
    double logDensity(const std::vector<double>& error)const{
        if(!valid)return NAN;
        const auto solved=solve(error);if(solved.size()!=error.size())return NAN;double quadratic=0;for(size_t i=0;i<error.size();++i)quadratic+=error[i]*solved[i];
        return -.5*(error.size()*std::log(2*shared_coverage::pi)+logdet+quadratic);
    }
};
struct FaultBlockConditional {
    bool valid{};std::vector<size_t> indices;std::vector<uint64_t> masks;std::vector<double> likelihood_ratio;
};
inline FaultBlockConditional inspectFaultBlock(const MotionPrecision& state,const CollapsedMotionPoint& point,const FaultModel& faults,const std::vector<size_t>& indices){
    FaultBlockConditional out;const size_t k=indices.size(),n=2*k;
    if(!state.valid||!validMotionPoint(point)||k==0||k>4||state.inverse.n!=2*point.packets.size()||state.dual.size()!=state.inverse.n)return out;
    uint64_t bits=0;for(size_t at:indices){if(at>=point.packets.size()||(bits&(uint64_t(1)<<at)))return out;bits|=uint64_t(1)<<at;}
    TrajectorySquare precision(n),conditional(n);std::vector<double> dual(n);
    for(size_t i=0;i<n;++i){dual[i]=state.dual[2*indices[i/2]+i%2];for(size_t j=0;j<n;++j)precision[i][j]=state.inverse[2*indices[i/2]+i%2][2*indices[j/2]+j%2];}
    const FaultBlockFactor factor(precision);if(!factor.valid)return out;
    for(size_t j=0;j<n;++j){std::vector<double> unit(n);unit[j]=1;const auto column=factor.solve(unit);for(size_t i=0;i<n;++i)conditional[i][j]=column[i];}
    // Symmetrize only the algebraically symmetric inverse's roundoff. This
    // neither changes a covariance eigenvalue deliberately nor adds jitter.
    for(size_t i=0;i<n;++i)for(size_t j=i+1;j<n;++j)conditional[i][j]=conditional[j][i]=.5*(conditional[i][j]+conditional[j][i]);
    std::vector<double> error(n);for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)error[i]+=conditional[i][j]*dual[j];
    const double current_log=FaultBlockFactor(conditional).logDensity(error);if(!std::isfinite(current_log))return out;
    for(unsigned labels=0;labels<(1U<<k);++labels){auto alternative=conditional;uint64_t mask=state.mask&~bits;
        for(size_t a=0;a<k;++a){const size_t at=indices[a];const bool next=(labels>>a)&1,old=(state.mask>>at)&1;if(next)mask|=uint64_t(1)<<at;
            const auto& before=old?faults.covariance:point.packets[at].camera;const auto& after=next?faults.covariance:point.packets[at].camera;
            for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)alternative[2*a+i][2*a+j]+=after[i][j]-before[i][j];}
        const double log=FaultBlockFactor(alternative).logDensity(error);if(!std::isfinite(log))return out;
        out.masks.push_back(mask);out.likelihood_ratio.push_back(mask==state.mask?0:log-current_log);}
    out.indices=indices;out.valid=true;return out;
}
// Block membership depends only on canonical packet IDs and the declared
// stage. It NEVER depends on the current labels or a winning sampled history.
// Rotating the partition crosses its previous boundaries without adaptivity.
inline std::vector<std::vector<size_t>> canonicalFaultBlocks(const CollapsedMotionPoint& point,unsigned width,unsigned stage){
    if(width<1||width>4||!validMotionPoint(point))return {};
    std::vector<size_t> order(point.packets.size());std::iota(order.begin(),order.end(),0);
    std::sort(order.begin(),order.end(),[&](size_t a,size_t b){return point.packets[a].sequence<point.packets[b].sequence;});
    for(size_t i=1;i<order.size();++i)if(point.packets[order[i-1]].sequence==point.packets[order[i]].sequence)return {};
    if(!order.empty())std::rotate(order.begin(),order.begin()+stage%order.size(),order.end());
    std::vector<std::vector<size_t>> blocks;for(size_t at=0;at<order.size();at+=width)blocks.emplace_back(order.begin()+at,order.begin()+std::min(at+width,order.size()));return blocks;
}
struct RetrospectiveFaultAudit {uint64_t precision_rebuilds{},label_updates{},label_flips{},block_updates{},block_candidates{};unsigned temperatures{};};
struct FaultLabelProposal {
    bool valid{};std::vector<Pair> log_probability;double probability{};uint64_t mode{},preparation_rebuilds{};
    double priorLog(uint64_t mask)const{double log=0;for(size_t i=0;i<log_probability.size();++i){const bool label=(mask>>i)&1;const double p=label?probability:1-probability;if(p==0)return -INFINITY;log+=std::log(p);}return log;}
    double logDensity(uint64_t mask)const{double fitted=0;for(size_t i=0;i<log_probability.size();++i)fitted+=log_probability[i][(mask>>i)&1];return LatentTrajectory::logAdd(priorLog(mask),fitted)-std::log(2.);}
    template<class Random>uint64_t sample(Random& random)const{const bool prior=random.uniform()<.5;uint64_t mask=0;for(size_t i=0;i<log_probability.size();++i){const double log_p=prior?std::log(probability):log_probability[i][1];if(std::log(std::ldexp(double(random.bits()>>12)+.5,-52))<log_p)mask|=uint64_t(1)<<i;}return mask;}
};
inline FaultLabelProposal fitFaultLabelProposal(const CollapsedMotionPoint& point,const FaultModel& faults,bool start_all_fault=false,const uint64_t* initial_mask=nullptr){
    FaultLabelProposal out;if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance))return out;
    out.probability=faults.probability;const size_t count=point.packets.size();out.mode=(faults.probability>.5||(start_all_fault&&faults.probability>0))?(count==64?UINT64_MAX:(uint64_t(1)<<count)-1):0;MotionPrecision state;
    if(initial_mask&&faults.probability>0&&faults.probability<1){if(count<64&&(*initial_mask>>count))return out;out.mode=*initial_mask;}
    std::vector<size_t> order;for(const auto& block:canonicalFaultBlocks(point,1,0))order.push_back(block[0]);if(order.size()!=count)return out;
    // Optimization selects a PROPOSAL only. Failure to reach a coordinate
    // optimum in 16 sweeps does not discard a target history or certify a mode.
    for(unsigned sweep=0;sweep<16;++sweep){if(!state.rebuild(point,faults,out.mode))return out;++out.preparation_rebuilds;bool changed=false;
        if(faults.probability>0&&faults.probability<1)for(size_t at:order){const auto flip=state.inspect(point,faults,at);if(!flip.valid)return out;const bool old=(state.mask>>at)&1;const double odds=(old?-1:1)*(std::log(faults.probability)-std::log1p(-faults.probability))+flip.log_likelihood_ratio;
            if(odds>0){if(!state.flip(flip,at))return out;changed=true;}}
        out.mode=state.mask;if(!changed)break;}
    if(!state.rebuild(point,faults,out.mode))return out;
    ++out.preparation_rebuilds;
    for(size_t at=0;at<count;++at){if(faults.probability==0||faults.probability==1){out.log_probability.push_back({std::log1p(-faults.probability),std::log(faults.probability)});continue;}
        const auto flip=state.inspect(point,faults,at);if(!flip.valid)return out;const bool old=(state.mask>>at)&1;const double odds=std::log(faults.probability)-std::log1p(-faults.probability)+(old?-1:1)*flip.log_likelihood_ratio;
        out.log_probability.push_back({-LatentTrajectory::logAdd(0,odds),-LatentTrajectory::logAdd(0,-odds)});}
    out.valid=true;return out;
}
template<class Random>SampledMotionPath annealMotionFaultPath(const CollapsedMotionPoint& point,const FaultModel& faults,Random& random,unsigned temperatures,RetrospectiveFaultAudit& audit,unsigned block_width=1){
    SampledMotionPath out;out.log_proposal_probability=NAN; // AIS has a weighted computational path, not a single-label proposal density.
    if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)||!temperatures||block_width<1||block_width>4){out.reason="invalid_retrospective_fault_contract";return out;}
    // Freeze a logarithmic bridge BEFORE drawing labels. The all-inlier /
    // all-fault likelihood contrast sets numerical temperature spacing, not a
    // probability cutoff or a new model parameter. A quadratic grid starts
    // much too abruptly on long histories with log likelihoods near -10,000.
    MotionPrecision all_inlier,all_fault;const uint64_t all=point.packets.size()==64?UINT64_MAX:(uint64_t(1)<<point.packets.size())-1;
    if(!all_inlier.rebuild(point,faults,0)||!all_fault.rebuild(point,faults,all)){out.reason="retrospective_bridge_plan_failed";return out;}
    const double contrast=std::abs(all_inlier.log_likelihood-all_fault.log_likelihood),log_scale=std::log1p(contrast);if(!std::isfinite(contrast)){out.reason="nonfinite_retrospective_bridge_contrast";return out;}
    const auto proposal=fitFaultLabelProposal(point,faults);if(!proposal.valid){out.reason="retrospective_fault_proposal_fit_failed";return out;}
    audit.precision_rebuilds+=2+proposal.preparation_rebuilds;uint64_t labels=proposal.sample(random);
    double log_weight=0,previous=0;audit.temperatures=temperatures;MotionPrecision state;
    for(unsigned stage=1;stage<=temperatures;++stage){if(!state.rebuild(point,faults,labels)){out.reason="retrospective_precision_rebuild_failed";return out;}++audit.precision_rebuilds;
        const double beta=stage==temperatures?1:contrast>0?std::expm1(log_scale*double(stage)/temperatures)/contrast:double(stage)/temperatures;
        log_weight+=(beta-previous)*(proposal.priorLog(state.mask)+state.log_likelihood-proposal.logDensity(state.mask));
        if(block_width>1&&faults.probability>0&&faults.probability<1){const auto blocks=canonicalFaultBlocks(point,block_width,stage-1);if(!point.packets.empty()&&blocks.empty()){out.reason="invalid_retrospective_block_plan";return out;}
            for(const auto& indices:blocks){const auto block=inspectFaultBlock(state,point,faults,indices);if(!block.valid){out.reason="retrospective_block_conditional_failed";return out;}
                std::vector<double> log_mass;double normalizer=-INFINITY;for(size_t i=0;i<block.masks.size();++i){const uint64_t mask=block.masks[i];const double log=(1-beta)*proposal.logDensity(mask)+beta*(proposal.priorLog(mask)+block.likelihood_ratio[i]);log_mass.push_back(log);normalizer=LatentTrajectory::logAdd(normalizer,log);}
                double cumulative=0;const double uniform=random.uniform();size_t selected=log_mass.size()-1;for(size_t i=0;i<log_mass.size();++i){cumulative+=std::exp(log_mass[i]-normalizer);if(uniform<cumulative){selected=i;break;}}
                ++audit.block_updates;audit.block_candidates+=block.masks.size();audit.label_updates+=indices.size();const uint64_t next=block.masks[selected];
                // Applying the chosen joint move as successive exact rank-two
                // identities is cheaper than a dense rank-eight update. There
                // is NO intermediate accept/reject decision or Gibbs draw.
                for(size_t at:indices)if(((state.mask^next)>>at)&1){const auto flip=state.inspect(point,faults,at);if(!state.flip(flip,at)){out.reason="retrospective_block_inverse_update_failed";return out;}++audit.label_flips;}}
        }else if(faults.probability>0&&faults.probability<1)for(size_t at=0;at<point.packets.size();++at){const auto flip=state.inspect(point,faults,at);if(!flip.valid){out.reason="retrospective_conditional_failed";return out;}++audit.label_updates;const bool old=(state.mask>>at)&1;
            const double prior_ratio=(old?-1:1)*(std::log(faults.probability)-std::log1p(-faults.probability));
            const double base_ratio=proposal.logDensity(state.mask^(uint64_t(1)<<at))-proposal.logDensity(state.mask);
            const double log_odds=(1-beta)*base_ratio+beta*(prior_ratio+flip.log_likelihood_ratio);
            if(std::log(std::ldexp(double(random.bits()>>12)+.5,-52))<-LatentTrajectory::logAdd(0,-log_odds)){if(!state.flip(flip,at)){out.reason="retrospective_inverse_update_failed";return out;}++audit.label_flips;}}
        labels=state.mask;previous=beta;}
    MotionBranch posterior{point.joint_mean,point.joint_covariance,0,0};for(size_t at=0;at<point.packets.size();++at){MotionBranch next;if(!conditionMotionPacket(point,posterior,at,(labels>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="retrospective_final_motion_failed";return out;}posterior=std::move(next);}
    posterior.fault_mask=labels;posterior.log_weight=log_weight;if(!std::isfinite(log_weight)||!extractMotionGaussian(point,posterior,out.component)){out.reason="retrospective_final_covariance_failed";return out;}
    out.valid=true;out.reason="collapsed_label_annealing_with_all_observation_gibbs_and_exact_path_weights";return out;
}

// A DIFFERENT numerical annealing bridge with the SAME original endpoint.
// pi_beta(f,z) = p(f) N(z;0,I) prod_i N(y_i;offset_i+H_i z,R_fi)^beta.
// Its label marginal is available analytically using S=H H'+R/beta,
// INCLUDING the powered Gaussian's determinant/2pi/beta constants. It is NOT
// [integral p(z)L dz]^beta. That distinction makes the global Gibbs kernel
// below exact: draw the entire Gaussian motion, then all labels jointly.
struct TemperedMotionLikelihood {
    bool valid{};double beta{},log_marginal{};FaultBlockFactor factor;std::vector<double> residual;
    TemperedMotionLikelihood(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t mask,double power):beta(power),factor(TrajectorySquare(0)){
        if(!validMotionPoint(point)||!faults.declared||!positiveNoise(faults.covariance)||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!std::isfinite(power)||power<0||power>1)return;
        if(power==0){valid=true;return;}
        const size_t n=2*point.packets.size();TrajectorySquare covariance(n);residual.resize(n);double noise_logdet=0;
        for(size_t i=0;i<n;++i){const auto& noise=(mask>>(i/2))&1?faults.covariance:point.packets[i/2].camera;residual[i]=point.packets[i/2].observed[i%2]-point.packets[i/2].offset[i%2];
            if(i%2==0)noise_logdet+=std::log(noise[0][0]*noise[1][1]-noise[0][1]*noise[1][0]);
            for(size_t j=0;j<n;++j)covariance[i][j]=point.joint_covariance[6+i][6+j]+(i/2==j/2?noise[i%2][j%2]/power:0);}
        factor=FaultBlockFactor(covariance);if(!factor.valid)return;
        log_marginal=factor.logDensity(residual)+.5*((1-power)*(n*std::log(2*shared_coverage::pi)+noise_logdet)-n*std::log(power));valid=std::isfinite(log_marginal);
    }
    template<class Random>std::vector<double> sampleMotion(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t mask,Random& random)const{
        if(!valid)return {};
        const size_t rank=point.output_rows[0].size();std::vector<double> z(rank);for(auto& x:z)x=random.normal();if(beta==0)return z;
        auto innovation=residual;
        for(size_t i=0;i<point.packets.size();++i){const auto& packet=point.packets[i];const auto& noise=(mask>>i)&1?faults.covariance:packet.camera;
            const double a=std::sqrt(noise[0][0]/beta),b=noise[1][0]/(beta*a),c=std::sqrt(noise[1][1]/beta-b*b),u=random.normal(),v=random.normal();
            innovation[2*i]-=a*u;innovation[2*i+1]-=b*u+c*v;
            for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<rank;++j)innovation[2*i+axis]-=packet.h[axis][j]*z[j];}
        const auto dual=factor.solve(innovation);if(dual.size()!=innovation.size())return {};
        for(size_t i=0;i<point.packets.size();++i)for(size_t axis=0;axis<2;++axis)for(size_t j=0;j<rank;++j)z[j]+=point.packets[i].h[axis][j]*dual[2*i+axis];
        for(double x:z)if(!std::isfinite(x))return {};
        return z;
    }
};
inline std::vector<Pair> augmentedLabelLogProbabilities(const CollapsedMotionPoint& point,const FaultModel& faults,const std::vector<double>& z,double beta){
    if(!validMotionPoint(point)||z.size()!=point.output_rows[0].size()||!std::isfinite(beta)||beta<0||beta>1||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1)return {};
    std::vector<Pair> out;for(const auto& packet:point.packets){Pair error;for(size_t axis=0;axis<2;++axis){error[axis]=packet.observed[axis]-packet.offset[axis];for(size_t j=0;j<z.size();++j)error[axis]-=packet.h[axis][j]*z[j];}
        const Pair log{std::log1p(-faults.probability)+beta*LatentTrajectory::gaussianLog(error,packet.camera),std::log(faults.probability)+beta*LatentTrajectory::gaussianLog(error,faults.covariance)};
        const double normalizer=LatentTrajectory::logAdd(log[0],log[1]);if(!std::isfinite(normalizer))return {};out.push_back({log[0]-normalizer,log[1]-normalizer});}return out;
}
template<class Random>SampledMotionPath annealAugmentedFaultPath(const CollapsedMotionPoint& point,const FaultModel& faults,Random& random,unsigned temperatures,RetrospectiveFaultAudit& audit){
    SampledMotionPath out;out.log_proposal_probability=NAN;
    if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)||!temperatures){out.reason="invalid_augmented_fault_contract";return out;}
    const uint64_t all=point.packets.size()==64?UINT64_MAX:(uint64_t(1)<<point.packets.size())-1;
    const TemperedMotionLikelihood inlier(point,faults,0,1),fault(point,faults,all,1);if(!inlier.valid||!fault.valid){out.reason="augmented_bridge_plan_failed";return out;}
    const double contrast=std::abs(inlier.log_marginal-fault.log_marginal),log_scale=std::log1p(contrast);if(!std::isfinite(contrast)){out.reason="augmented_nonfinite_contrast";return out;}
    uint64_t mask=0;for(size_t i=0;i<point.packets.size();++i)if(random.uniform()<faults.probability)mask|=uint64_t(1)<<i;
    double weight=0,previous=0;audit.temperatures=temperatures;audit.precision_rebuilds+=2;
    for(unsigned stage=1;stage<=temperatures;++stage){const double beta=stage==temperatures?1:contrast>0?std::expm1(log_scale*double(stage)/temperatures)/contrast:double(stage)/temperatures;
        const TemperedMotionLikelihood before(point,faults,mask,previous),after(point,faults,mask,beta);audit.precision_rebuilds+=2;
        if(!before.valid||!after.valid){out.reason="augmented_tempered_factorization_failed";return out;}weight+=after.log_marginal-before.log_marginal;
        const auto motion=after.sampleMotion(point,faults,mask,random);const auto probabilities=augmentedLabelLogProbabilities(point,faults,motion,beta);
        if(probabilities.size()!=point.packets.size()){out.reason="augmented_motion_or_label_conditional_failed";return out;}
        uint64_t next=0;for(size_t i=0;i<probabilities.size();++i)if(std::log(std::ldexp(double(random.bits()>>12)+.5,-52))<probabilities[i][1])next|=uint64_t(1)<<i;
        audit.label_updates+=probabilities.size();audit.label_flips+=std::popcount(next^mask);++audit.block_updates;mask=next;previous=beta;}
    MotionBranch posterior{point.joint_mean,point.joint_covariance,0,mask};for(size_t at=0;at<point.packets.size();++at){MotionBranch next;if(!conditionMotionPacket(point,posterior,at,(mask>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="augmented_final_motion_failed";return out;}posterior=std::move(next);}
    posterior.log_weight=weight;if(!std::isfinite(weight)||!extractMotionGaussian(point,posterior,out.component)){out.reason="augmented_invalid_final_covariance";return out;}
    out.valid=true;out.reason="powered_observation_bridge_with_exact_global_auxiliary_Gaussian_and_label_updates";return out;
}

// Full-support, normalized AUTOREGRESSIVE proposal, not a replacement prior.
// Each proposed label sees its already sampled prefix and the remaining
// labels of a deterministic fitted completion, using ALL observations. The
// product of these sequential conditionals is computable for ANY mask. Two
// original-law MAP starts and both canonical orders are mixed with the prior.
// Every draw is corrected by the density of the ENTIRE five-component mixture.
struct StructuredFaultProposal {
    bool valid{};FaultLabelProposal prior;std::vector<uint64_t> modes;std::vector<MotionPrecision> initial_states;std::vector<size_t> order;unsigned pilot_paths{};
    StructuredFaultProposal(const CollapsedMotionPoint& point,const FaultModel& faults,bool learn=false,uint64_t pilot_seed=744139){
        prior=fitFaultLabelProposal(point,faults);const auto second=fitFaultLabelProposal(point,faults,true);if(!prior.valid||!second.valid)return;
        modes={prior.mode,second.mode};for(const auto& block:canonicalFaultBlocks(point,1,0))order.push_back(block[0]);if(order.size()!=point.packets.size())return;
        // Proposal preparation ONLY. These independent, deterministic pilot
        // paths are never counted as posterior draws or reused in the estimate.
        // Selection changes a proposal, not target support; the prior component
        // remains. The four seeds are chosen by pilot importance, not truth or
        // a hard-coded mask. Freeze the resulting mixture before sampling.
        if(learn){shared_coverage::Random pilot{pilot_seed};std::vector<std::pair<double,uint64_t>> candidates;auto canonical=point;
            for(size_t i=0;i<order.size();++i)canonical.packets[i]=point.packets[order[i]];
            const auto index=[&](size_t i){return i<6?i:6+2*order[(i-6)/2]+(i-6)%2;};for(size_t i=0;i<point.joint_mean.size();++i){canonical.joint_mean[i]=point.joint_mean[index(i)];for(size_t j=0;j<point.joint_mean.size();++j)canonical.joint_covariance[i][j]=point.joint_covariance[index(i)][index(j)];}
            for(unsigned i=0;i<512;++i){const auto path=sampleMotionFaultPath(canonical,faults,pilot);if(!path.valid)return;candidates.push_back({path.component.log_weight,path.component.fault_mask});++pilot_paths;}
            std::sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.first==b.first?a.second<b.second:a.first>b.first;});
            std::vector<uint64_t> seeds;for(const auto& candidate:candidates){if(std::find(seeds.begin(),seeds.end(),candidate.second)!=seeds.end())continue;seeds.push_back(candidate.second);if(seeds.size()==4)break;}
            for(uint64_t seed:seeds){uint64_t mapped=0;for(size_t j=0;j<order.size();++j)if((seed>>j)&1)mapped|=uint64_t(1)<<order[j];const auto fit=fitFaultLabelProposal(point,faults,false,&mapped);if(!fit.valid)return;if(std::find(modes.begin(),modes.end(),fit.mode)==modes.end())modes.push_back(fit.mode);}}
        for(uint64_t mode:modes){MotionPrecision state;if(!state.rebuild(point,faults,mode))return;initial_states.push_back(std::move(state));}valid=true;
    }
    // Reuse DATA-FROZEN completions, NOT their anchor-point precisions or
    // probabilities. Every factorization and sequential conditional is rebuilt
    // at the current uncertain input. No per-draw fitting/adaptation occurs.
    StructuredFaultProposal(const CollapsedMotionPoint& point,const FaultModel& faults,const std::vector<uint64_t>& completions,const std::vector<uint64_t>* identities=nullptr){
        if(!validMotionPoint(point)||!faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)||completions.empty())return;
        prior.probability=faults.probability;prior.log_probability.assign(point.packets.size(),Pair{std::log1p(-faults.probability),std::log(faults.probability)});prior.valid=true;
        for(const auto& block:canonicalFaultBlocks(point,1,0))order.push_back(block[0]);
        if(order.size()!=point.packets.size())return;
        std::vector<size_t> mapping(point.packets.size());std::iota(mapping.begin(),mapping.end(),0);
        if(identities){if(identities->size()!=point.packets.size())return;for(size_t i=0;i<identities->size();++i){for(size_t j=0;j<i;++j)if((*identities)[j]==(*identities)[i])return;const auto at=std::find_if(point.packets.begin(),point.packets.end(),[&](const auto& p){return p.sequence==(*identities)[i];});if(at==point.packets.end())return;mapping[i]=size_t(at-point.packets.begin());}}
        for(uint64_t mask:completions){if(point.packets.size()<64&&(mask>>point.packets.size()))return;uint64_t mapped=0;for(size_t i=0;i<mapping.size();++i)if((mask>>i)&1)mapped|=uint64_t(1)<<mapping[i];mask=mapped;
            MotionPrecision state;if(!state.rebuild(point,faults,mask))return;modes.push_back(mask);initial_states.push_back(std::move(state));}valid=true;
    }
    struct Sweep {bool valid{};uint64_t mask{};double log_density{};};
    template<class Random>Sweep sweep(const CollapsedMotionPoint& point,const FaultModel& faults,size_t component,Random& random,const uint64_t* forced=nullptr)const{
        Sweep out;if(!valid||component>=2*modes.size())return out;MotionPrecision state=initial_states[component/2];
        for(size_t i=0;i<order.size();++i){const size_t at=order[component%2?order.size()-1-i:i];const bool old=(state.mask>>at)&1;const auto flip=state.inspect(point,faults,at);if(!flip.valid)return out;
            const double odds=std::log(faults.probability)-std::log1p(-faults.probability)+(old?-1:1)*flip.log_likelihood_ratio;
            const Pair log{-LatentTrajectory::logAdd(0,odds),-LatentTrajectory::logAdd(0,-odds)};const bool next=forced?((*forced>>at)&1):std::log(std::ldexp(double(random.bits()>>12)+.5,-52))<log[1];
            out.log_density+=log[next];if(next!=old&&!state.flip(flip,at))return out;}
        out.mask=state.mask;out.valid=!std::isnan(out.log_density);return out;
    }
    double logDensity(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t mask)const{
        if(!valid)return NAN;
        if(faults.probability==0||faults.probability==1)return prior.priorLog(mask);
        shared_coverage::Random unused{1};double log=prior.priorLog(mask);
        for(size_t c=0;c<2*modes.size();++c){const auto result=sweep(point,faults,c,unused,&mask);if(!result.valid)return NAN;log=LatentTrajectory::logAdd(log,result.log_density);}return log-std::log(1+2*modes.size());
    }
    template<class Random>SampledMotionPath sample(const CollapsedMotionPoint& point,const FaultModel& faults,Random& random)const{
        SampledMotionPath out;if(!valid){out.reason="invalid_structured_fault_proposal";return out;}const unsigned prior_component=unsigned(2*modes.size()),component=std::min(prior_component,unsigned(random.uniform()*(1+prior_component)));uint64_t mask=0;
        if(component==prior_component||faults.probability==0||faults.probability==1){for(size_t i=0;i<point.packets.size();++i)if(random.uniform()<faults.probability)mask|=uint64_t(1)<<i;}
        else{const auto path=sweep(point,faults,component,random);if(!path.valid){out.reason="structured_fault_sweep_failed";return out;}mask=path.mask;}
        out.log_proposal_probability=logDensity(point,faults,mask);if(!std::isfinite(out.log_proposal_probability)){out.reason="structured_fault_mixture_density_failed";return out;}
        MotionBranch posterior{point.joint_mean,point.joint_covariance,0,mask};for(size_t at=0;at<point.packets.size();++at){MotionBranch next;if(!conditionMotionPacket(point,posterior,at,(mask>>at)&1?faults.covariance:point.packets[at].camera,next)){out.reason="structured_final_motion_failed";return out;}posterior=std::move(next);}
        posterior.log_weight+=prior.priorLog(mask)-out.log_proposal_probability;if(!extractMotionGaussian(point,posterior,out.component)){out.reason="structured_final_covariance_failed";return out;}out.valid=true;out.reason="all_observation_autoregressive_fault_mixture_with_exact_importance_correction";return out;
    }
};
}

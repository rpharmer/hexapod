#pragma once
#include "relative_navigation_temperature_bridge.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY. This is NOT the mixture-power bridge. Integrating the original
// Gaussian motion first gives Z_b=N(y; offset, H H' + R_b). Each site targets
// pi(n) phi(u) p(b|n) Z_b(n,u)^beta 1_D(n,u). No transported input coordinates,
// heated priors, motion-dependent domain, or augmented hot label refresh.
struct CollapsedTemperatureState {
    size_t node{};std::vector<double> input;CollapsedMotionPoint point;MotionPrecision precision;
    bool precision_exact{};
    CollapsedTemperatureState()=default;
    CollapsedTemperatureState(size_t n,std::vector<double> u,CollapsedMotionPoint p):node(n),input(std::move(u)),point(std::move(p)){}
};
struct CollapsedTemperatureAudit {
    uint64_t scans{},evaluations{},precision_rebuilds{},precision_cache_hits{},evidence_factorizations{},domain_rejections{},input_attempts{},input_accepts{},node_updates{},node_changes{},label_attempts{},label_changes{},label_block_attempts{},label_block_candidates{};
    uint64_t context_attempts{},context_accepts{},context_domain_rejections{},context_assignments{},context_refreshes{},context_label_changes{};
    uint64_t context_slice_trials{};
};
enum class CollapsedContextMove { None, FixedControl, MarginalBlock, FixedSlice, MarginalSlice };
inline bool collapsedContextSlice(CollapsedContextMove mode) {
    return mode==CollapsedContextMove::FixedSlice||mode==CollapsedContextMove::MarginalSlice;
}
inline bool collapsedContextMarginal(CollapsedContextMove mode) {
    return mode==CollapsedContextMove::MarginalBlock||mode==CollapsedContextMove::MarginalSlice;
}
inline const char* collapsedContextName(CollapsedContextMove mode) {
    switch(mode){case CollapsedContextMove::None:return "none";case CollapsedContextMove::FixedControl:return "fixed";case CollapsedContextMove::MarginalBlock:return "marginal";case CollapsedContextMove::FixedSlice:return "fixed-slice";case CollapsedContextMove::MarginalSlice:return "marginal-slice";}
    return "invalid";
}
inline bool validCollapsedContextMove(CollapsedContextMove mode) {
    return mode==CollapsedContextMove::None||mode==CollapsedContextMove::FixedControl||mode==CollapsedContextMove::MarginalBlock||collapsedContextSlice(mode);
}
inline bool collapsedContextLogRatio(CollapsedContextMove mode,double beta,double before,double after,
    double before_relative,double after_relative,double& result) {
    if(!validCollapsedContextMove(mode)||mode==CollapsedContextMove::None||!std::isfinite(beta)||beta<0||beta>1||
       !std::isfinite(before)||!std::isfinite(after)||!std::isfinite(before_relative)||!std::isfinite(after_relative))return false;
    const double ratio=beta*(after-before)+(collapsedContextMarginal(mode)?after_relative-before_relative:0);
    if(!std::isfinite(ratio))return false;
    result=ratio;return true;
}
inline bool collapsedTemperatureEvidence(const CollapsedMotionPoint& point,const FaultModel& faults,uint64_t mask,double& result) {
    // Candidate selection needs only Z, not S^-1. Keep EXACTLY the original
    // lower-factor, forward-whitening and summation order used by MotionPrecision
    // so this optimization changes neither acceptance decisions nor RNG draws.
    if(!validMotionPoint(point)||!faults.declared||!positiveNoise(faults.covariance)||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!std::isfinite(blockLabelPrior(mask,point.packets.size(),faults)))return false;
    const size_t n=2*point.packets.size();TrajectorySquare covariance(n);
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j){double value=point.joint_covariance[6+i][6+j];if(i/2==j/2)value+=((mask>>(i/2))&1?faults.covariance:point.packets[i/2].camera)[i%2][j%2];covariance[i][j]=value;}
    const FaultBlockFactor factor(covariance,true);if(!factor.valid)return false;
    std::vector<double> whitened(n);double quadratic=0;
    for(size_t i=0;i<n;++i){whitened[i]=point.packets[i/2].observed[i%2]-point.joint_mean[6+i];for(size_t j=0;j<i;++j)whitened[i]-=factor.lower[i][j]*whitened[j];whitened[i]/=factor.lower[i][i];quadratic+=whitened[i]*whitened[i];}
    const double log=-.5*(n*std::log(2*shared_coverage::pi)+factor.logdet+quadratic);
    if(!std::isfinite(log))return false;
    result=log;return true;
}
class CollapsedTemperatureCell {
    friend class CollapsedTemperatureLadder;
    // Model closures own large immutable trajectory roots. Transactional scan
    // copies must stage DYNAMIC state, not deep-copy every model at every site.
    std::shared_ptr<const std::vector<BlockNode>> nodes_;std::vector<uint64_t> ids_;double beta_{};bool started_{};
    CollapsedTemperatureState state_;
    BlockPoint point(size_t node,const std::vector<double>& input) {
        ++audit.evaluations;auto p=(*nodes_)[node].build(input);
        if(p.status==BlockPointStatus::Valid&&(!canonicalBlockPoint(p.point,ids_)||p.point.log_input_density_correction!=0))p.status=BlockPointStatus::Invalid;
        return p;
    }
    bool rebuild(CollapsedTemperatureState& s,uint64_t labels) {
        ++audit.precision_rebuilds;
        s.precision_exact=std::isfinite(blockLabelPrior(labels,ids_.size(),(*nodes_)[s.node].faults))&&s.precision.rebuild(s.point,(*nodes_)[s.node].faults,labels,true);
        return s.precision_exact;
    }
    bool evidence(CollapsedTemperatureState& s,uint64_t labels) {
        ++audit.evidence_factorizations;
        if(!std::isfinite(blockLabelPrior(labels,ids_.size(),(*nodes_)[s.node].faults)))return false;
        s.precision.valid=false;s.precision_exact=false;s.precision.mask=labels;
        return collapsedTemperatureEvidence(s.point,(*nodes_)[s.node].faults,labels,s.precision.log_likelihood);
    }
    // Cold-only in a ladder. At fixed node/outside labels, integrate B for
    // input MH, then ALWAYS redraw B at the selected input. The control uses
    // fixed-label MH but the identical extra redraw and candidate work.
    bool contextInput(CollapsedTemperatureState& next,shared_coverage::Random& random,double step,CollapsedContextMove mode) {
        ++audit.input_attempts;++audit.context_attempts;
        const auto& faults=(*nodes_)[next.node].faults;std::vector<size_t> indices;
        if(!ids_.empty()){const size_t shift=audit.scans/((ids_.size()+3)/4);for(size_t k=0;k<std::min(size_t(4),ids_.size());++k)indices.push_back((audit.scans*4+shift+k)%ids_.size());}
        const auto conditional=[&](const CollapsedTemperatureState& state,FaultBlockConditional& block,std::vector<double>& weights,double& relative) {
            if(indices.empty()){block.valid=true;block.masks={state.precision.mask};weights={1};relative=0;return true;}
            block=inspectFaultBlock(state.precision,state.point,faults,indices);
            if(!faultBlockMasses(block,faults,beta_,weights,&relative))return false;
            audit.context_assignments+=block.masks.size();return true;
        };
        FaultBlockConditional selected_block;std::vector<double> selected_weights;double selected_relative=0;
        if(!conditional(next,selected_block,selected_weights,selected_relative)){reason="invalid_context_current_block";return false;}
        if(collapsedContextSlice(mode)) {
            // Murray/Adams/MacKay Figure 2, applied to ORIGINAL whitened input
            // coordinates and the complete selected fixed/marginal likelihood.
            // Domain exclusions shrink the bracket; hard invalidity/exhaustion
            // fails the staged ladder, never returns a selected self-loop.
            const auto original=next.input;auto auxiliary=original;for(double& x:auxiliary)x=random.normal();
            const double threshold=std::log(blockOpenUniform(random));
            double angle=2*shared_coverage::pi*blockOpenUniform(random),lo=angle-2*shared_coverage::pi,hi=angle;bool accepted=false;
            for(unsigned trial=0;trial<256;++trial) {
                ++audit.context_slice_trials;auto u=original;for(size_t j=0;j<u.size();++j)u[j]=original[j]*std::cos(angle)+auxiliary[j]*std::sin(angle);
                auto p=point(next.node,u);
                if(p.status==BlockPointStatus::Invalid){reason="invalid_context_slice_candidate";return false;}
                if(p.status==BlockPointStatus::OutsideDomain){++audit.domain_rejections;++audit.context_domain_rejections;}
                else {
                    CollapsedTemperatureState proposal{next.node,std::move(u),std::move(p.point)};
                    if(!rebuild(proposal,next.precision.mask)){reason="invalid_context_slice_precision";return false;}
                    FaultBlockConditional block;std::vector<double> weights;double relative=0,ratio=0;
                    if(!conditional(proposal,block,weights,relative)||!collapsedContextLogRatio(mode,beta_,next.precision.log_likelihood,proposal.precision.log_likelihood,selected_relative,relative,ratio)){reason="invalid_context_slice_block";return false;}
                    if(ratio>threshold){next=std::move(proposal);selected_block=std::move(block);selected_weights=std::move(weights);++audit.input_accepts;++audit.context_accepts;accepted=true;break;}
                }
                if(angle<0)lo=angle;else hi=angle;
                if(!(lo<hi)){reason="invalid_context_slice_bracket";return false;}
                if(trial+1<256)angle=lo+(hi-lo)*blockOpenUniform(random);
            }
            if(!accepted){reason="context_slice_budget_exhausted";return false;}
        }
        else {
        auto u=next.input;for(double& x:u)x=std::sqrt(1-step*step)*x+step*random.normal();auto p=point(next.node,u);
        if(p.status==BlockPointStatus::Invalid){reason="invalid_context_input_candidate";return false;}
        if(p.status==BlockPointStatus::OutsideDomain){++audit.domain_rejections;++audit.context_domain_rejections;}
        else {
            CollapsedTemperatureState proposal{next.node,std::move(u),std::move(p.point)};
            if(!rebuild(proposal,next.precision.mask)){reason="invalid_context_candidate_precision";return false;}
            FaultBlockConditional block;std::vector<double> weights;double relative=0,ratio=0;
            if(!conditional(proposal,block,weights,relative)||!collapsedContextLogRatio(mode,beta_,next.precision.log_likelihood,proposal.precision.log_likelihood,selected_relative,relative,ratio)){reason="invalid_context_candidate_block";return false;}
            if(std::log(blockOpenUniform(random))<std::min(0.,ratio)){next=std::move(proposal);selected_block=std::move(block);selected_weights=std::move(weights);selected_relative=relative;++audit.input_accepts;++audit.context_accepts;}
        }
        }
        if(!indices.empty()) {
            const double draw=blockOpenUniform(random);double cumulative=0;uint64_t selected=next.precision.mask;
            for(size_t i=0;i<selected_weights.size();++i)if(selected_weights[i]>0){selected=selected_block.masks[i];cumulative+=selected_weights[i];if(draw<cumulative)break;}
            ++audit.context_refreshes;audit.label_attempts+=indices.size();
            if(selected!=next.precision.mask){const auto changed=std::popcount(selected^next.precision.mask);if(!rebuild(next,selected)){reason="invalid_context_selected_block_rebuild";return false;}audit.label_changes+=changed;audit.context_label_changes+=changed;}
        }
        return true;
    }
public:
    CollapsedTemperatureAudit audit;const char* reason{"not_started"};
    CollapsedTemperatureCell(std::vector<BlockNode> nodes,std::vector<uint64_t> ids,double beta):nodes_(std::make_shared<const std::vector<BlockNode>>(std::move(nodes))),ids_(std::move(ids)),beta_(beta){}
    CollapsedTemperatureCell(std::shared_ptr<const std::vector<BlockNode>> nodes,std::vector<uint64_t> ids,double beta):nodes_(std::move(nodes)),ids_(std::move(ids)),beta_(beta){}
    const auto& state()const{return state_;}double logEvidence()const{return state_.precision.log_likelihood;}
    bool start(size_t node,std::vector<double> input,uint64_t labels) {
        if(started_||!nodes_||nodes_->empty()||node>=nodes_->size()||ids_.size()>64||!std::isfinite(beta_)||beta_<0||beta_>1){reason="invalid_collapsed_temperature_contract";return false;}
        double mass=0;
        for(const auto& n:*nodes_) {
            if(!n.build||n.input_dimension!=input.size()||input.size()>256||!std::isfinite(n.probability)||n.probability<=0||!n.faults.declared||!positiveNoise(n.faults.covariance)||!std::isfinite(n.faults.probability)||n.faults.probability<0||n.faults.probability>1){reason="invalid_collapsed_node_contract";return false;}
            mass+=n.probability;
        }
        if(std::abs(mass-1)>64*nodes_->size()*std::numeric_limits<double>::epsilon()){reason="unnormalized_collapsed_node_prior";return false;}
        for(size_t i=0;i<ids_.size();++i)if(!ids_[i]||(i&&ids_[i]<=ids_[i-1])){reason="invalid_collapsed_packet_ids";return false;}
        for(double v:input)if(!std::isfinite(v)){reason="nonfinite_collapsed_input";return false;}
        auto p=point(node,input);CollapsedTemperatureState next{node,std::move(input),std::move(p.point)};
        if(p.status!=BlockPointStatus::Valid||!rebuild(next,labels)){reason="invalid_collapsed_initial_state";return false;}
        state_=std::move(next);started_=true;reason="ready";return true;
    }
    // Called on a staged cell/RNG by the ladder. A deterministic sequence of
    // invariant kernels needs no per-step evidence normalizer or motion draw.
    bool scan(shared_coverage::Random& random,double step,bool update_node,unsigned label_updates,unsigned fault_width=1,CollapsedContextMove context=CollapsedContextMove::None) {
        if(!started_||!std::isfinite(step)||step<=0||step>1||label_updates>64||(fault_width!=1&&fault_width!=4)||!validCollapsedContextMove(context)||(context!=CollapsedContextMove::None&&fault_width!=4)){reason="invalid_collapsed_scan_contract";return false;}
        auto next=state_;
        // Every scan starts with an original-Gram precision, never a carried
        // rank-two approximation. Reuse ONLY an unchanged exact factorization;
        // ANY label flip clears that provenance, even if a later flip undoes it.
        if(next.precision_exact)++audit.precision_cache_hits;
        else if(!rebuild(next,next.precision.mask)){reason="collapsed_precision_rebuild_failed";return false;}
        if(!next.input.empty()&&context!=CollapsedContextMove::None) {
            if(!contextInput(next,random,step,context))return false;
        }
        else if(!next.input.empty()) {
            ++audit.input_attempts;auto u=next.input;
            for(double& x:u)x=std::sqrt(1-step*step)*x+step*random.normal();
            auto p=point(next.node,u);
            if(p.status==BlockPointStatus::Invalid){reason="invalid_collapsed_input_candidate";return false;}
            if(p.status==BlockPointStatus::OutsideDomain)++audit.domain_rejections;
            else {
                CollapsedTemperatureState proposal{next.node,std::move(u),std::move(p.point)};
                if(!evidence(proposal,next.precision.mask)){reason="invalid_collapsed_input_evidence";return false;}
                if(std::log(blockOpenUniform(random))<std::min(0.,beta_*(proposal.precision.log_likelihood-next.precision.log_likelihood))){next=std::move(proposal);++audit.input_accepts;}
            }
        }
        if(update_node) {
            ++audit.node_updates;std::vector<CollapsedTemperatureState> candidates(nodes_->size());std::vector<double> log(nodes_->size(),-INFINITY);double sum=-INFINITY;
            for(size_t n=0;n<nodes_->size();++n) {
                const double prior=blockLabelPrior(next.precision.mask,ids_.size(),(*nodes_)[n].faults);if(!std::isfinite(prior))continue;
                if(n==next.node)candidates[n]=next;
                else {
                    auto p=point(n,next.input);
                    if(p.status==BlockPointStatus::Invalid){reason="invalid_collapsed_node_candidate";return false;}
                    if(p.status==BlockPointStatus::OutsideDomain){++audit.domain_rejections;continue;}
                    candidates[n]={n,next.input,std::move(p.point)};
                    if(!evidence(candidates[n],next.precision.mask)){reason="invalid_collapsed_node_evidence";return false;}
                }
                log[n]=std::log((*nodes_)[n].probability)+prior+beta_*candidates[n].precision.log_likelihood;sum=LatentTrajectory::logAdd(sum,log[n]);
            }
            if(!std::isfinite(sum)){reason="empty_collapsed_node_conditional";return false;}
            double cumulative=0;const double draw=blockOpenUniform(random);size_t selected=next.node;
            for(size_t n=0;n<nodes_->size();++n)if(std::isfinite(log[n])){selected=n;cumulative+=std::exp(log[n]-sum);if(draw<cumulative)break;}
            audit.node_changes+=selected!=next.node;next=std::move(candidates[selected]);
        }
        if(!next.precision.valid&&!rebuild(next,next.precision.mask)){reason="invalid_selected_collapsed_precision";return false;}
        const auto& faults=(*nodes_)[next.node].faults;
        if(fault_width==4)for(unsigned move=0;move<label_updates&&!ids_.empty();) {
            const size_t count=std::min({size_t(fault_width),size_t(label_updates-move),ids_.size()});
            // Rotate partition boundaries after each complete ID sweep; a
            // coupled pair is not permanently split by a fixed block edge.
            // Both the sweep count and offset are deterministic, never fitted.
            const size_t shift=audit.scans/((ids_.size()+label_updates-1)/label_updates);
            std::vector<size_t> indices;for(size_t k=0;k<count;++k)indices.push_back((audit.scans*label_updates+move+k+shift)%ids_.size());
            const auto block=inspectFaultBlock(next.precision,next.point,faults,indices);
            if(!block.valid){reason="invalid_collapsed_joint_label_conditional";return false;}
            std::vector<double> weights;if(!faultBlockMasses(block,faults,beta_,weights)){reason="empty_collapsed_joint_label_conditional";return false;}
            const double draw=blockOpenUniform(random);double cumulative=0;uint64_t selected=next.precision.mask;
            for(size_t i=0;i<weights.size();++i)if(weights[i]>0){selected=block.masks[i];cumulative+=weights[i];if(draw<cumulative)break;}
            audit.label_attempts+=count;++audit.label_block_attempts;audit.label_block_candidates+=weights.size();move+=unsigned(count);
            if(selected!=next.precision.mask){const auto changed=std::popcount(selected^next.precision.mask);if(!rebuild(next,selected)){reason="invalid_collapsed_joint_label_rebuild";return false;}audit.label_changes+=changed;}
        }
        else for(unsigned move=0;move<label_updates&&!ids_.empty();++move) {
            ++audit.label_attempts;const size_t at=(audit.scans*label_updates+move)%ids_.size();
            const bool old=(next.precision.mask>>at)&1;
            if(faults.probability==0||faults.probability==1)continue;
            const auto flip=next.precision.inspect(next.point,faults,at);
            if(!flip.valid){reason="invalid_collapsed_label_conditional";return false;}
            const double odds=std::log(faults.probability)-std::log1p(-faults.probability)+beta_*(old?-1:1)*flip.log_likelihood_ratio;
            const bool bad=std::log(blockOpenUniform(random))<-LatentTrajectory::logAdd(0,-odds);
            if(bad!=old){if(!next.precision.flip(flip,at)){reason="invalid_collapsed_label_update";return false;}next.precision_exact=false;++audit.label_changes;}
        }
        state_=std::move(next);++audit.scans;reason="computed";return true;
    }
    bool coldRecord(BlockRecord& record)const {
        if(!started_||beta_!=1)return false;
        BlockMotionConditional conditional;
        if(!conditional.prepare(state_.point,state_.precision.mask,(*nodes_)[state_.node].faults))return false;
        // Independent original-H rebuild audits the cached Gram/inverse path.
        if(std::abs(conditional.log_likelihood-logEvidence())>1e-8*(1+std::abs(conditional.log_likelihood)))return false;
        BlockRecord next;next.mean=state_.point.baseline;std::copy(conditional.mean.begin(),conditional.mean.end(),next.mean.begin());
        next.covariance=conditional.covariance;next.node=state_.node;next.labels=state_.precision.mask;record=std::move(next);return true;
    }
};
class CollapsedTemperatureLadder {
    std::vector<CollapsedTemperatureCell> replicas_;std::vector<shared_coverage::Random> random_;
    shared_coverage::Random swap_{0};std::vector<size_t> walkers_;std::vector<unsigned> phases_;
    std::vector<double> beta_;bool exchange_{},started_{};unsigned fault_width_{1};CollapsedContextMove context_{CollapsedContextMove::None};
public:
    TemperatureBridgeAudit audit;const char* reason{"not_started"};
    CollapsedTemperatureLadder(const std::vector<BlockNode>& nodes,const std::vector<uint64_t>& ids,std::vector<double> beta,bool exchange=true,unsigned fault_width=1,CollapsedContextMove context=CollapsedContextMove::None):beta_(std::move(beta)),exchange_(exchange),fault_width_(fault_width),context_(context) {
        if(!validTemperatureLadder(beta_)||(fault_width!=1&&fault_width!=4)||!validCollapsedContextMove(context)||(context!=CollapsedContextMove::None&&fault_width!=4))return;
        const auto immutable_nodes=std::make_shared<const std::vector<BlockNode>>(nodes);
        for(double b:beta_)replicas_.emplace_back(immutable_nodes,ids,b);
        audit.swap_attempts.resize(beta_.size()-1);audit.swap_accepts.resize(beta_.size()-1);audit.walker_round_trips.resize(beta_.size());
    }
    const auto& replicas()const{return replicas_;}const auto& walkers()const{return walkers_;}
    bool start(uint64_t root,unsigned ladder) {
        if(started_||replicas_.empty()||ladder>=8){reason="invalid_collapsed_ladder_contract";return false;}
        auto next=replicas_;std::vector<shared_coverage::Random> rng;
        for(size_t r=0;r<next.size();++r) {
            shared_coverage::Random initial{temperatureRoleSeed(root,ladder,32+r)};
            if(next[r].nodes_->empty()){reason="empty_collapsed_ladder_nodes";return false;}
            std::vector<double> input((*next[r].nodes_)[0].input_dimension);
            if(ladder>1||r>1)for(double& v:input)v=.2*initial.normal();
            const size_t n=(ladder+r)%next[r].nodes_->size(),count=next[r].ids_.size();uint64_t labels=0;
            const double p=(*next[r].nodes_)[n].faults.probability;
            for(size_t i=0;i<count;++i)if(p==1||(p>0&&((ladder+r)%4==1||((ladder+r)%4==2&&i%2))))labels|=uint64_t(1)<<i;
            if(!next[r].start(n,std::move(input),labels)){reason=next[r].reason;return false;}
            rng.push_back({temperatureRoleSeed(root,ladder,r)});
        }
        replicas_=std::move(next);random_=std::move(rng);swap_={temperatureRoleSeed(root,ladder,64)};
        walkers_.resize(replicas_.size());std::iota(walkers_.begin(),walkers_.end(),0);phases_.assign(replicas_.size(),0);phases_[0]=1;started_=true;reason="ready";return true;
    }
    bool scan(double step,bool update_node,unsigned label_updates,BlockRecord& result) {
        if(!started_){reason="collapsed_ladder_not_started";return false;}
        auto next=replicas_;auto rng=random_;auto swaps=swap_;auto walkers=walkers_;auto phases=phases_;auto metrics=audit;
        const auto fail=[&](const char* why){++audit.failures;for(size_t r=0;r<next.size();++r)audit.failed_local_evaluations+=next[r].audit.evaluations-replicas_[r].audit.evaluations;reason=why;return false;};
        for(size_t r=0;r<next.size();++r)if(!next[r].scan(rng[r],step,update_node,label_updates,fault_width_,r==0?context_:CollapsedContextMove::None))return fail(next[r].reason);
        if(exchange_)for(size_t a=audit.scans%2;a+1<next.size();a+=2) {
            const size_t b=a+1;double ratio=0;
            if(!temperatureSwapLogRatio(beta_[a],beta_[b],next[a].logEvidence(),next[b].logEvidence(),ratio))return fail("invalid_collapsed_swap");
            ++metrics.swap_attempts[a];
            if(std::log(blockOpenUniform(swaps))<std::min(0.,ratio)){std::swap(next[a].state_,next[b].state_);std::swap(walkers[a],walkers[b]);++metrics.swap_accepts[a];}
        }
        for(size_t site=0;site<walkers.size();++site){const auto w=walkers[site];if(site==0){if(phases[w]==2)++metrics.walker_round_trips[w];phases[w]=1;}else if(site+1==walkers.size()&&phases[w]==1)phases[w]=2;}
        BlockRecord record;if(!next[0].coldRecord(record))return fail("invalid_collapsed_cold_record");
        ++metrics.scans;replicas_=std::move(next);random_=std::move(rng);swap_=swaps;walkers_=std::move(walkers);phases_=std::move(phases);audit=std::move(metrics);result=std::move(record);reason="computed";return true;
    }
};
}

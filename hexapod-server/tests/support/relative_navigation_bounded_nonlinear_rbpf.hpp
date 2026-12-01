#pragma once
#include "relative_navigation_conditional_motion_separator.hpp"
#include "relative_navigation_matched_candidate.hpp"
#include "relative_navigation_shape_rules.hpp"
#include <future>
#include <set>

namespace test_local::relative_navigation::conditional_likelihood {
struct BoundedNonlinearRbpfContract {
    static constexpr const char* name="bounded_nonlinear_rbpf_v1";
    static constexpr size_t particles_per_node=256;
    static constexpr double resample_ess_fraction=.5;
};
// Fully adapted LABEL proposal conditional on the nonlinear particle. Both
// likelihoods enter the importance weight, exactly once. This does not make
// the nuisance-state proposal fully adapted; that proposal remains the prior.
inline bool adaptedConditionalLabel(const ConditionalMotionSeparator& prior,const Node& node,const FlowExposure& packet,
        const FaultModel& faults,double open_uniform,ConditionalMotionSeparator& result,bool& bad,double& log_increment){
    if(!(open_uniform>0&&open_uniform<1))return false;
    ConditionalMotionExposure factor;if(!prepareConditionalMotionExposure(prior,node,packet,faults,factor))return false;
    bad=std::log(open_uniform)<factor.log_mass[1]-factor.log_predictive;
    if(!applyConditionalMotionLabel(prior,factor,bad?faults.covariance:packet.camera_noise,result))return false;
    log_increment=factor.log_predictive;return true;
}
inline bool conditionalProjectionDomain(const ConditionalMotionSeparator& state,const FlowExposure& packet){
    const size_t count=state.knots.size();size_t begin=count,end=count;
    for(size_t i=0;i<count;++i){if(state.knots[i].nominal.acquisition_us==packet.start_us)begin=i;
        if(state.knots[i].nominal.acquisition_us==packet.end_us)end=i;}
    if(begin>=end||end>=count)return false;
    for(size_t i=begin+1;i<=end;++i){const auto& a=state.knots[i-1];const auto& b=state.knots[i];
        LatentTrajectory::State xa{},xb{};for(size_t j=0;j<6;++j){xa[5+j]=a.error[j];xb[5+j]=b.error[j];}
        ExposureKnot ka,kb;if(!LatentTrajectory::correctPhysicalInput(a.nominal,xa,ka)||!LatentTrajectory::correctPhysicalInput(b.nominal,xb,kb))return false;
        ExposureMotion ma{},mb{};ma[4]=a.yaw;mb[4]=b.yaw;Pair ignored{};
        if(!ExposureFilter::imageSlice(ka,kb,ma,mb,{},ignored))return false;}
    return true;
}
struct ConditionalFaultPart {ConditionalMotionSeparator motion;double log_weight{};unsigned mask{};};
// Impute the oldest pending raw label conditional on current evidence; the
// default keeps TWO analytic labels, with ONE an explicit test experiment. The
// selected group's probability is the proposal, so no importance correction
// remains. This is sampling, not pruning a model explanation or moment merge.
inline bool selectOldestConditionalLabel(std::vector<ConditionalFaultPart>& bank,double open_uniform,bool& selected,double& log_probability,unsigned retained_labels=2){
    if((retained_labels!=1&&retained_labels!=2)||!(open_uniform>0&&open_uniform<1)||bank.empty()||bank.size()>(size_t(1)<<(retained_labels+1)))return false;
    const unsigned retained_mask=(1U<<retained_labels)-1;
    std::array<double,2> mass{-INFINITY,-INFINITY};
    for(const auto& part:bank){if(part.mask>(1U<<(retained_labels+1))-1||!std::isfinite(part.log_weight))return false;
        mass[part.mask>>retained_labels]=LatentTrajectory::logAdd(mass[part.mask>>retained_labels],part.log_weight);}
    const double total=LatentTrajectory::logAdd(mass[0],mass[1]);if(!std::isfinite(total)||std::abs(total)>1e-9)return false;
    selected=std::log(open_uniform)<mass[1]-total;log_probability=mass[selected]-total;
    if(!std::isfinite(log_probability))return false;
    size_t count=0;for(const auto& part:bank)count+=(part.mask>>retained_labels)==unsigned(selected);
    if(!count||count>(size_t(1)<<retained_labels))return false; // Validate BEFORE touching the owned bank.
    size_t at=0;
    for(size_t i=0;i<bank.size();++i)if((bank[i].mask>>retained_labels)==unsigned(selected)){
        if(at!=i)bank[at]=std::move(bank[i]);
        bank[at].mask&=retained_mask;bank[at].log_weight-=mass[selected];++at;}
    bank.resize(at);return true;
}
struct ReplayStep {ExposureKnot knot;std::array<double,6> noise{};};
struct NonlinearRbpfParticle {
    double log_weight{-INFINITY};size_t initial_ancestor{};uint64_t path_id{},recent_fault_bits{};
    std::vector<ConditionalFaultPart> replay_start;std::vector<ReplayStep> replay_steps;std::vector<double> replay_log_likelihoods,replay_label_uniforms;
    // Exactly one representation is active. Delayed-label particles use the
    // analytic bank directly, not a duplicated representative Gaussian cache.
    std::vector<ConditionalMotionSeparator> single_motion;
    std::vector<ConditionalFaultPart> fault_bank;
    const ConditionalMotionSeparator& state()const{return fault_bank.empty()?single_motion.front():fault_bank.front().motion;}
    ConditionalMotionSeparator& state(){return fault_bank.empty()?single_motion.front():fault_bank.front().motion;}
};
// Test-only deterministic substream recipe v1. Independent replica keys are
// supplied by the session. Stage/event/particle addressing prevents skipped
// work from shifting another model's subsequent draws. Uses the original
// SplitMix/Box-Muller generator, never time or observed values as a seed.
inline uint64_t indexedRbpfSeed(uint64_t base,uint64_t stage,uint64_t event,size_t particle){
    shared_coverage::Random key{base^stage};key.state=key.bits()^event;
    key.state=key.bits()^uint64_t(particle);return key.bits();
}
inline bool originalGaussianLatinHypercube(size_t count,size_t dimensions,shared_coverage::Random& random,std::vector<std::vector<double>>& result){
    if(!count||count>4096||dimensions>64)return false;
    std::vector<std::vector<double>> points(count,std::vector<double>(dimensions));
    for(size_t axis=0;axis<dimensions;++axis){std::vector<size_t> permutation(count);std::iota(permutation.begin(),permutation.end(),0);
        for(size_t i=count;i>1;--i){const uint64_t bound=i,threshold=(uint64_t(0)-bound)%bound;uint64_t word;
            do{word=random.bits();}while(word<threshold);std::swap(permutation[i-1],permutation[word%bound]);}
        for(size_t i=0;i<count;++i){const double jitter=std::ldexp(double(random.bits()>>12)+.5,-52);
            const double probability=(permutation[i]+jitter)/count;
            if(!(probability>0&&probability<1))return false; // no clipping/truncated tail substitution
            points[i][axis]=shapeNormalQuantile(probability);if(!std::isfinite(points[i][axis]))return false;}}
    result=std::move(points);return true;
}
inline bool conditionalResamplingIndices(const std::vector<double>& log_weights,const std::vector<double>& open_uniforms,std::vector<size_t>& result){
    if(log_weights.empty()||open_uniforms.empty())return false;
    std::vector<double> cumulative(log_weights.size());double sum=0;
    for(size_t i=0;i<log_weights.size();++i){if(std::isnan(log_weights[i])||log_weights[i]==INFINITY)return false;
        sum+=std::exp(log_weights[i]);cumulative[i]=sum;}
    if(!std::isfinite(sum)||std::abs(sum-1)>1e-10)return false;
    cumulative.back()=1;std::vector<size_t> indices;indices.reserve(open_uniforms.size());
    for(double u:open_uniforms){if(!(u>0&&u<1))return false;
        const auto index=std::lower_bound(cumulative.begin(),cumulative.end(),u)-cumulative.begin();
        if(size_t(index)>=log_weights.size()||!std::isfinite(log_weights[index]))return false;
        indices.push_back(size_t(index));}
    result=std::move(indices);return true;
}
// Prior-proposal Metropolis–Hastings. The proposal is the original process
// prior, so the prior density cancels and the acceptance ratio is the
// observation likelihood ratio. This does not redraw a model prior or rewrite
// an already accumulated evidence estimate.
inline bool priorProposalAccept(double log_likelihood_new,double log_likelihood_old,double open_uniform){
    if(!(open_uniform>0&&open_uniform<1)||!std::isfinite(log_likelihood_old))return false;
    if(!std::isfinite(log_likelihood_new))return false;
    return std::log(open_uniform)<std::min(0.,log_likelihood_new-log_likelihood_old);
}
class BoundedNonlinearNode {
    ContinuousInputSettings settings_;Node node_;BoundaryIdentity identity_;
    shared_coverage::Random random_{0};std::vector<NonlinearRbpfParticle> particles_;
    bool valid_{},stratified_{},adapted_ancestor_{},auxiliary_{},defer_resampling_{},fault_lag_{};
    unsigned analytic_labels_{2};
    bool indexed_streams_{},coupled_resampling_{},rejuvenate_{};uint64_t stream_seed_{},resampling_base_{},resampling_events_{},rejuvenation_events_{},rejuvenation_accepts_{},replay_identity_checks_{},replay_identity_failures_{};
    double replay_identity_max_abs_log_{};
    void randomStage(uint64_t stage,uint64_t event,size_t particle){if(indexed_streams_)random_.state=indexedRbpfSeed(stream_seed_,stage,event,particle);}
    // Shared across models of one replica. Not consumed from the process stream,
    // so a model that skips resampling cannot shift another model's innovations.
    double coupledResamplingUniform(uint64_t event,size_t particle)const{
        shared_coverage::Random draw{indexedRbpfSeed(resampling_base_,3,event,particle)};
        return std::ldexp(double(draw.bits()>>12)+.5,-52);}
    uint64_t last_sequence_{},last_host_{};size_t raw_{},missing_{},auxiliary_resamplings_{};
    double log_evidence_{},log_prior_{},minimum_ess_{INFINITY};size_t resamplings_{},domain_zeros_{},sampled_faults_{};
    double openUniform(){return std::ldexp(double(random_.bits()>>12)+.5,-52);}
    bool normalize(){double normalizer=-INFINITY;for(const auto& p:particles_)normalizer=LatentTrajectory::logAdd(normalizer,p.log_weight);
        if(!std::isfinite(normalizer))return false;
        for(auto& p:particles_)p.log_weight-=normalizer;
        log_evidence_+=normalizer;minimum_ess_=std::min(minimum_ess_,ess());return true;}
    bool resampleIfNeeded(){
        const uint64_t event=(indexed_streams_||coupled_resampling_)?++resampling_events_:0;
        const size_t n=particles_.size();if(ess()>=BoundedNonlinearRbpfContract::resample_ess_fraction*n)return true;
        std::vector<double> weights,uniforms;for(const auto& p:particles_)weights.push_back(p.log_weight);
        for(size_t i=0;i<n;++i){double u;if(coupled_resampling_)u=coupledResamplingUniform(event,i);else{randomStage(3,event,i);u=openUniform();}
            uniforms.push_back(stratified_?(i+u)/n:u);}
        std::vector<size_t> indices;
        if(!conditionalResamplingIndices(weights,uniforms,indices))return false;
        std::vector<NonlinearRbpfParticle> next;next.reserve(n);
        for(size_t index:indices){next.push_back(particles_[index]);next.back().log_weight=-std::log(double(n));}
        particles_=std::move(next);++resamplings_;return true;
    }
    bool auxiliaryLookahead(const std::vector<ExposureKnot>& knots,const std::vector<TrajectoryRecord>& records){
        const auto raw=std::find_if(records.begin(),records.end(),[](const auto& r){return r.evidence==Evidence::RawRetained;});
        if(raw==records.end())return true;
        const size_t n=particles_.size();std::vector<double> guides(n),selection(n);double normalizer=-INFINITY;
        for(size_t i=0;i<n;++i){if(!std::isfinite(particles_[i].log_weight)){selection[i]=-INFINITY;continue;}
            auto predicted=particles_[i].state();double guide=-INFINITY;bool supported=true;
            for(const auto& knot:knots){if(knot.acquisition_us>raw->packet.end_us)break;
                LatentTrajectory::State state{};for(size_t j=0;j<6;++j)state[5+j]=predicted.knots.back().error[j];ExposureKnot corrected;
                if(!LatentTrajectory::correctPhysicalInput(knot,state,corrected)){supported=false;break;}
                ConditionalMotionSeparator next;if(!advanceConditionalMotion(predicted,knot,{},settings_,next))return false;
                predicted=std::move(next);}
            if(supported&&conditionalProjectionDomain(predicted,raw->packet)){ConditionalMotionExposure factor;
                if(!prepareConditionalMotionExposure(predicted,node_,raw->packet,settings_.faults,factor))return false;
                guide=factor.log_predictive;}
            // Defensive positive AUXILIARY proposal, not a likelihood floor.
            // The exact C/a correction below removes this guide completely
            // from the target, including when its mean path is unsupported.
            guides[i]=LatentTrajectory::logAdd(std::log(.5),std::log(.5)+guide);
            selection[i]=particles_[i].log_weight+guides[i];normalizer=LatentTrajectory::logAdd(normalizer,selection[i]);}
        if(!std::isfinite(normalizer))return false;
        double square=0;
        for(double& value:selection){value-=normalizer;square+=std::exp(2*value);}
        if(1/square>=BoundedNonlinearRbpfContract::resample_ess_fraction*n)return true;
        std::vector<double> uniforms;for(size_t i=0;i<n;++i)uniforms.push_back((i+openUniform())/n);
        std::vector<size_t> indices;if(!conditionalResamplingIndices(selection,uniforms,indices))return false;
        std::vector<NonlinearRbpfParticle> next;next.reserve(n);
        for(size_t index:indices){next.push_back(particles_[index]);next.back().log_weight=-std::log(double(n))+normalizer-guides[index];}
        particles_=std::move(next);++resamplings_;++auxiliary_resamplings_;defer_resampling_=true;
        return normalize();
    }
    bool expandFaultObservation(const std::vector<ConditionalFaultPart>& bank,const FlowExposure& packet,std::vector<ConditionalFaultPart>& next,double& log_increment,bool& supported)const{
        supported=false;next.clear();log_increment=-INFINITY;if(bank.empty())return false;
        if(!conditionalProjectionDomain(bank.front().motion,packet))return true;
        next.reserve(2*bank.size());ConditionalMotionExposure geometry;const auto& shared_input=bank.front().motion;bool have_geometry=false;
        for(const auto& part:bank){ConditionalMotionExposure factor;
            if(!prepareConditionalMotionExposure(part.motion,node_,packet,settings_.faults,factor,have_geometry?&geometry:nullptr,have_geometry?&shared_input:nullptr))return false;
            if(!have_geometry){geometry=factor;have_geometry=true;}
            for(unsigned bad=0;bad<2;++bad){if(factor.log_mass[bad]==-INFINITY)continue;next.emplace_back();auto& child=next.back();
                if(!applyConditionalMotionLabel(part.motion,factor,bad?settings_.faults.covariance:packet.camera_noise,child.motion))return false;
                child.log_weight=part.log_weight+factor.log_mass[bad];child.mask=(part.mask<<1)|bad;
                log_increment=LatentTrajectory::logAdd(log_increment,child.log_weight);}}
        if(next.empty()||next.size()>(size_t(1)<<(analytic_labels_+1))||!std::isfinite(log_increment))return false;
        for(auto& child:next)child.log_weight-=log_increment;
        supported=true;return true;
    }
    bool applyProcessNoise(std::vector<ConditionalFaultPart>& bank,const ExposureKnot& next,const std::array<double,6>& noise)const{
        if(bank.empty())return false;
        auto sampled=bank.front().motion.knots.back().error;for(size_t j=0;j<6;++j)sampled[j]+=noise[j];
        LatentTrajectory::State state{};for(size_t j=0;j<6;++j)state[5+j]=sampled[j];ExposureKnot corrected;
        if(!LatentTrajectory::correctPhysicalInput(next,state,corrected))return false;
        for(auto& part:bank){ConditionalMotionSeparator predicted;if(!advanceConditionalMotion(part.motion,next,noise,settings_,predicted))return false;part.motion=std::move(predicted);}
        return true;
    }
    bool proposeProcessNoise(const std::vector<ConditionalFaultPart>& bank,const ExposureKnot& next,uint64_t event,size_t index,std::array<double,6>& noise)const{
        if(bank.empty()||bank.front().motion.knots.empty())return false;
        const auto& previous=bank.front().motion.knots.back().nominal;const double dt=(next.acquisition_us-previous.acquisition_us)*1e-6;
        if(!(dt>0&&dt<=.05))return false;
        TrajectorySquare q(6);
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)q[i][j]=dt*settings_.walk_density_covariance[i][j];
        std::vector<std::vector<double>> root;double error{};if(!momentRoot(q,root,error))return false;
        shared_coverage::Random proposal{0};proposal.state=indexedRbpfSeed(stream_seed_,5,event,index);noise.fill(0);
        for(const auto& column:root){const double z=proposal.normal();for(size_t j=0;j<6;++j)noise[j]+=column[j]*z;}
        return true;
    }
    // One prior-proposal move for the whole predict-then-observe window.
    // Predicts stay batched, so the replay applies every stored knot before
    // the observations. Already accumulated evidence and normalized weights
    // stay put; only an accepted path is replaced.
    bool rejuvenateClosedWindow(const std::vector<TrajectoryRecord>& records){
        // An invariant move keeps the current weight only for an equally
        // weighted cloud. Skipping the move otherwise leaves the normalized
        // filter weights on their original paths.
        const double equal_weight=-std::log(double(particles_.size()));bool equally_weighted=true;
        for(const auto& particle:particles_)if(std::isfinite(particle.log_weight)&&std::abs(particle.log_weight-equal_weight)>1e-8)equally_weighted=false;
        if(!equally_weighted){for(auto& particle:particles_){particle.replay_start.clear();particle.replay_steps.clear();particle.replay_log_likelihoods.clear();particle.replay_label_uniforms.clear();}return true;}
        const uint64_t event=++rejuvenation_events_;
        for(size_t index=0;index<particles_.size();++index){auto& particle=particles_[index];
            if(particle.replay_steps.size()!=records.size()||particle.replay_log_likelihoods.size()!=records.size())return false;
            double log_old=0;for(double value:particle.replay_log_likelihoods){if(!std::isfinite(value)){log_old=-INFINITY;break;}log_old+=value;}
            if(particle.replay_start.empty()||!std::isfinite(particle.log_weight)||!std::isfinite(log_old)){particle.replay_start.clear();particle.replay_steps.clear();particle.replay_log_likelihoods.clear();particle.replay_label_uniforms.clear();continue;}
            // The stored noises are the live transition. Replaying them must
            // recover that path's observation likelihood before any new proposal
            // is allowed to change the ratio. A mismatch means the Hastings
            // ratio is not the filter target.
            {auto stored=particle.replay_start;bool stored_ok=true;double log_stored=0;
                for(const auto& step:particle.replay_steps)if(!applyProcessNoise(stored,step.knot,step.noise)){stored_ok=false;break;}
                if(stored_ok)for(size_t i=0;i<records.size()&&std::isfinite(log_stored);++i){if(records[i].evidence!=Evidence::RawRetained)continue;
                    std::vector<ConditionalFaultPart> next;double increment{};bool supported=false;
                    if(!expandFaultObservation(stored,records[i].packet,next,increment,supported)||!supported){log_stored=-INFINITY;break;}
                    log_stored+=increment;stored=std::move(next);
                    if(i<particle.replay_label_uniforms.size()&&particle.replay_label_uniforms[i]>0&&particle.replay_label_uniforms[i]<1){bool selected{};double log_probability{};
                        if(!selectOldestConditionalLabel(stored,particle.replay_label_uniforms[i],selected,log_probability,analytic_labels_)){stored_ok=false;break;}}}
                ++replay_identity_checks_;
                if(!stored_ok||!std::isfinite(log_stored)||std::abs(log_stored-log_old)>1e-6){++replay_identity_failures_;replay_identity_max_abs_log_=std::max(replay_identity_max_abs_log_,std::abs(log_stored-log_old));}}
            auto bank=particle.replay_start;bool proposed=true;
            for(size_t step=0;step<particle.replay_steps.size();++step){std::array<double,6> noise{};
                if(!proposeProcessNoise(bank,particle.replay_steps[step].knot,(event<<4)^step,index,noise)||!applyProcessNoise(bank,particle.replay_steps[step].knot,noise)){proposed=false;break;}}
            double log_new=0;std::vector<ConditionalFaultPart> staged=std::move(bank);
            if(proposed)for(size_t i=0;i<records.size()&&std::isfinite(log_new);++i){if(records[i].evidence!=Evidence::RawRetained)continue;
                std::vector<ConditionalFaultPart> next;double increment{};bool supported=false;
                if(!expandFaultObservation(staged,records[i].packet,next,increment,supported)||!supported){log_new=-INFINITY;break;}
                log_new+=increment;staged=std::move(next);
                // A stored open uniform only records that the live filter drew a
                // label here. The proposal draws a new conditional label; that
                // proposal density cancels and the old uniform is not reused.
                if(i<particle.replay_label_uniforms.size()&&particle.replay_label_uniforms[i]>0&&particle.replay_label_uniforms[i]<1){
                    shared_coverage::Random label_draw{0};label_draw.state=indexedRbpfSeed(stream_seed_,4,(event<<8)^i,index);
                    const double draw=std::ldexp(double(label_draw.bits()>>12)+.5,-52);bool selected{};double log_probability{};
                    if(!selectOldestConditionalLabel(staged,draw,selected,log_probability,analytic_labels_)){proposed=false;break;}}}
            shared_coverage::Random accept{0};accept.state=indexedRbpfSeed(stream_seed_,6,event,index);
            const double uniform=std::ldexp(double(accept.bits()>>12)+.5,-52);
            if(proposed&&std::isfinite(log_new)&&priorProposalAccept(log_new,log_old,uniform)){particle.fault_bank=std::move(staged);particle.path_id=(event<<8)^index;++rejuvenation_accepts_;}
            particle.replay_start.clear();particle.replay_steps.clear();particle.replay_log_likelihoods.clear();particle.replay_label_uniforms.clear();}
        return true;
    }
    bool observeFaultLag(const FlowExposure& packet){
        if(!resampleIfNeeded())return false;
        std::vector<double> log_increment(particles_.size(),-INFINITY);
        for(size_t index=0;index<particles_.size();++index){auto& particle=particles_[index];
            if(!std::isfinite(particle.log_weight)){if(rejuvenate_){particle.replay_log_likelihoods.push_back(-INFINITY);particle.replay_label_uniforms.push_back(-1);}continue;}
            std::vector<ConditionalFaultPart> next;double increment{};bool supported=false;
            if(!expandFaultObservation(particle.fault_bank,packet,next,increment,supported))return false;
            if(!supported){particle.log_weight=-INFINITY;++domain_zeros_;if(rejuvenate_){particle.replay_log_likelihoods.push_back(-INFINITY);particle.replay_label_uniforms.push_back(-1);}continue;}
            log_increment[index]=increment;particle.log_weight+=increment;particle.fault_bank=std::move(next);
            if(rejuvenate_)particle.replay_log_likelihoods.push_back(increment);}
        if(!normalize())return false;
        if(!resampleIfNeeded())return false;
        for(size_t index=0;index<particles_.size();++index){auto& particle=particles_[index];if(!std::isfinite(particle.log_weight))continue;
            if(rejuvenate_&&particle.replay_label_uniforms.size()<particle.replay_log_likelihoods.size())particle.replay_label_uniforms.push_back(-1);
            if(raw_>=analytic_labels_){randomStage(4,raw_,index);const double uniform=openUniform();if(rejuvenate_)particle.replay_label_uniforms.back()=uniform;bool selected{};double log_probability{};
                if(!selectOldestConditionalLabel(particle.fault_bank,uniform,selected,log_probability,analytic_labels_))return false;
                sampled_faults_+=selected;particle.recent_fault_bits=(particle.recent_fault_bits<<1)|uint64_t(selected);}
            }
        ++raw_;return true;
    }
public:
    bool start(const SharedInputScenario& scenario,const Node& node,const ExposureKnot& initial,const BoundaryIdentity& identity,
            uint64_t stream_seed,const ContinuousInputSettings* settings=nullptr,bool stratified=false,bool adapted_ancestor=false,bool initial_lhs=false,bool auxiliary=false,bool fault_lag=false,unsigned analytic_labels=2,bool indexed_streams=false,bool coupled_resampling=false,uint64_t resampling_base=0,bool rejuvenate=false){
        if(valid_||!particles_.empty()||!identity.epoch||!identity.stream||identity.calibration_revision!=initial.calibration_revision||
           !(scenario.weight>0)||!(node.weight>0))return false;
        if(coupled_resampling&&(indexed_streams||!resampling_base))return false; // Separate from the rejected indexed recipe; base is explicit.
        if(rejuvenate&&(indexed_streams||coupled_resampling||!fault_lag))return false;
        settings_=settings?*settings:matchedCandidateSettings(false);node_=node;identity_=identity;random_.state=stream_seed;stream_seed_=stream_seed;indexed_streams_=indexed_streams;
        coupled_resampling_=coupled_resampling;resampling_base_=resampling_base;rejuvenate_=rejuvenate;
        stratified_=stratified||adapted_ancestor||auxiliary||fault_lag;adapted_ancestor_=adapted_ancestor||auxiliary;auxiliary_=auxiliary;fault_lag_=fault_lag;
        if(fault_lag&&(auxiliary||initial_lhs||adapted_ancestor))return false;
        if(indexed_streams&&!fault_lag)return false; // Declared, fixed-stage fault-bank algorithm only.
        if(analytic_labels!=1&&analytic_labels!=2)return false;
        analytic_labels_=analytic_labels;
        const LatentTrajectory law(settings_,scenario,node,initial);const CollapsedMotionModel model(law);
        if(!model.valid())return false;
        const size_t n=BoundedNonlinearRbpfContract::particles_per_node;particles_.reserve(n);log_prior_=std::log(scenario.weight*node.weight);
        std::vector<std::vector<double>> initial_points;
        if(initial_lhs&&!originalGaussianLatinHypercube(n,model.inputDimension(),random_,initial_points))return false;
        for(size_t i=0;i<n;++i){std::vector<double> input(model.inputDimension());
            randomStage(1,0,i);
            if(initial_lhs)input=initial_points[i];else for(double& value:input)value=random_.normal();
            NonlinearRbpfParticle particle;particle.initial_ancestor=i;particle.path_id=i;
            ConditionalMotionSeparator initial_state;
            if(startConditionalMotion(model,input,initial_state)){particle.log_weight=-std::log(double(n));
                if(fault_lag_)particle.fault_bank.push_back({std::move(initial_state),0,0});
                else particle.single_motion.push_back(std::move(initial_state));}else ++domain_zeros_;
            particles_.push_back(std::move(particle));}
        valid_=normalize();return valid_;
    }
    bool predict(const ExposureKnot& next){
        if(!valid_||(!defer_resampling_&&!resampleIfNeeded()))return false;
        // Every active particle has the same acquisition clock, but its input
        // values and analytic motion posterior remain distinct.
        const auto active=std::find_if(particles_.begin(),particles_.end(),[](const auto& p){return std::isfinite(p.log_weight);});
        if(active==particles_.end())return false;
        const auto& previous=active->state().knots.back().nominal;
        if(next.acquisition_us<=previous.acquisition_us||next.stream!=previous.stream||next.sequence<=previous.sequence||
           next.calibration_revision!=previous.calibration_revision||next.acquisition_us-previous.acquisition_us>50000)return false;
        const double dt=(next.acquisition_us-previous.acquisition_us)*1e-6;TrajectorySquare q(6);
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)q[i][j]=dt*settings_.walk_density_covariance[i][j];
        std::vector<std::vector<double>> root;double error{};if(!momentRoot(q,root,error))return false;
        for(size_t index=0;index<particles_.size();++index){auto& p=particles_[index];
            if(rejuvenate_&&p.replay_steps.empty())p.replay_start=p.fault_bank;
            if(!std::isfinite(p.log_weight)){if(rejuvenate_)p.replay_steps.push_back({next,{}});continue;}
            std::array<double,6> noise{};
            randomStage(2,next.sequence,index);
            for(const auto& column:root){const double z=random_.normal();for(size_t j=0;j<6;++j)noise[j]+=column[j]*z;}
            // Check the original physical input domain before propagation.
            auto sampled=p.state().knots.back().error;for(size_t j=0;j<6;++j)sampled[j]+=noise[j];
            LatentTrajectory::State state{};for(size_t j=0;j<6;++j)state[5+j]=sampled[j];ExposureKnot corrected;
            if(rejuvenate_)p.replay_steps.push_back({next,noise});
            if(!LatentTrajectory::correctPhysicalInput(next,state,corrected)){p.log_weight=-INFINITY;++domain_zeros_;continue;}
            if(fault_lag_){for(auto& part:p.fault_bank){ConditionalMotionSeparator predicted;
                    if(!advanceConditionalMotion(part.motion,next,noise,settings_,predicted))return false;
                    part.motion=std::move(predicted);}
                }
            else {ConditionalMotionSeparator predicted;if(!advanceConditionalMotion(p.state(),next,noise,settings_,predicted))return false;p.state()=std::move(predicted);}}
        valid_=normalize();return valid_;
    }
    bool observe(const TrajectoryRecord& record,uint64_t host){
        const auto& packet=record.packet;if(!valid_||host<last_host_||packet.sequence!=last_sequence_+1||packet.stream!=identity_.stream||
           packet.calibration_revision!=identity_.calibration_revision||!packet.interval_qualified||!packet.independent_camera_noise||
           !positiveNoise(packet.camera_noise)||packet.arrival_us>host||packet.end_us>host||host-packet.end_us>50000||record.guard_rejected)return false;
        if(record.evidence==Evidence::ExogenousMissing){if(!record.exogenous_missing_qualified)return false;
            if(rejuvenate_)for(auto& particle:particles_){particle.replay_log_likelihoods.push_back(0);particle.replay_label_uniforms.push_back(-1);}
            for(auto& p:particles_){if(!p.single_motion.empty()){p.state().last_sequence=packet.sequence;p.state().flow_stream=packet.stream;}
                for(auto& part:p.fault_bank){part.motion.last_sequence=packet.sequence;part.motion.flow_stream=packet.stream;}}++missing_;}
        else if(record.evidence==Evidence::RawRetained){
            if(fault_lag_){if(!observeFaultLag(packet))return false;last_sequence_=packet.sequence;last_host_=host;return true;}
            if(!defer_resampling_&&!resampleIfNeeded())return false;
            if(adapted_ancestor_){
                // Marginalize the NEW label before selecting ancestors. If
                // an ancestor is duplicated, each offspring then draws its
                // own conditional label, rather than inheriting one frozen
                // draw. No retired input/history is moved or reinterpreted.
                for(auto& p:particles_){if(!std::isfinite(p.log_weight))continue;
                    if(!conditionalProjectionDomain(p.state(),packet)){p.log_weight=-INFINITY;++domain_zeros_;continue;}
                    ConditionalMotionExposure factor;if(!prepareConditionalMotionExposure(p.state(),node_,packet,settings_.faults,factor))return false;
                    p.log_weight+=factor.log_predictive;}
                if(!normalize())return false;
                defer_resampling_=false;
                if(!resampleIfNeeded())return false;
            }
            for(auto& p:particles_){if(!std::isfinite(p.log_weight))continue;
                if(!conditionalProjectionDomain(p.state(),packet)){p.log_weight=-INFINITY;++domain_zeros_;continue;}
                ConditionalMotionSeparator posterior;bool bad{};double increment{};
                if(!adaptedConditionalLabel(p.state(),node_,packet,settings_.faults,openUniform(),posterior,bad,increment))return false;
                p.state()=std::move(posterior);if(!adapted_ancestor_)p.log_weight+=increment;
                p.recent_fault_bits=(p.recent_fault_bits<<1)|uint64_t(bad);sampled_faults_+=bad;}
            if(!adapted_ancestor_&&!normalize())return false;
            ++raw_;}
        else return false;
        last_sequence_=packet.sequence;last_host_=host;return true;
    }
    bool window(const std::vector<ExposureKnot>& knots,const std::vector<TrajectoryRecord>& records,uint64_t host){
        if(knots.size()!=2||records.size()!=2)return false;
        auto next=*this;if(!next.windowInOwnedScratch(knots,records,host))return false;
        *this=std::move(next);return true;
    }
    // Only for an already-owned transactional snapshot. The six-node caller
    // commits snapshots together; no second deep copy is needed inside each.
    bool windowInOwnedScratch(const std::vector<ExposureKnot>& knots,const std::vector<TrajectoryRecord>& records,uint64_t host){
        if(knots.size()!=2||records.size()!=2||(auxiliary_&&!auxiliaryLookahead(knots,records)))return false;
        for(const auto& knot:knots)if(!predict(knot))return false;
        for(const auto& record:records)if(!observe(record,host))return false;
        if(rejuvenate_&&!rejuvenateClosedWindow(records))return false;
        return true;
    }
    bool retireDeclaredFrontier(uint64_t earliest_unconsumed_start){
        // This mutates only an already-owned node snapshot; the caller is
        // responsible for committing all model populations atomically.
        for(auto& p:particles_){if(!std::isfinite(p.log_weight))continue;
            if(p.fault_bank.empty()){ConditionalMotionSeparator selected;
                if(!retireConditionalMotionBefore(p.state(),earliest_unconsumed_start,selected))return false;
                p.state()=std::move(selected);}
            else {for(auto& branch:p.fault_bank){ConditionalMotionSeparator selected;
                    if(!retireConditionalMotionBefore(branch.motion,earliest_unconsumed_start,selected))return false;
                    branch.motion=std::move(selected);}
                }}
        return true;
    }
    double ess()const{double square=0;for(const auto& p:particles_)square+=std::exp(2*p.log_weight);return square>0?1/square:0;}
    double logEvidence()const{return log_evidence_;}double logPrior()const{return log_prior_;}
    double minimumEss()const{return minimum_ess_;}size_t resamplings()const{return resamplings_;}size_t domainZeros()const{return domain_zeros_;}
    size_t auxiliaryResamplings()const{return auxiliary_resamplings_;}
    size_t sampledFaults()const{return sampled_faults_;}size_t rawUpdates()const{return raw_;}size_t missingUpdates()const{return missing_;}
    size_t resamplingEvents()const{return resampling_events_;}
    size_t ancestors()const{std::set<size_t> unique;for(const auto& p:particles_)if(std::isfinite(p.log_weight))unique.insert(p.initial_ancestor);return unique.size();}
    size_t pathIdentities()const{std::set<uint64_t> unique;for(const auto& p:particles_)if(std::isfinite(p.log_weight))unique.insert(p.path_id);return unique.size();}
    size_t rejuvenationAccepts()const{return rejuvenation_accepts_;}
    size_t replayIdentityChecks()const{return replay_identity_checks_;}size_t replayIdentityFailures()const{return replay_identity_failures_;}
    double replayIdentityMaxAbsLog()const{return replay_identity_max_abs_log_;}
    double largestAncestorMass()const{std::vector<double> mass(particles_.size());for(const auto& p:particles_)mass[p.initial_ancestor]+=std::exp(p.log_weight);
        return *std::max_element(mass.begin(),mass.end());}
    const auto& particles()const{return particles_;}const Node& node()const{return node_;}
};
struct BoundedNonlinearRbpfResult {
    bool computed{};std::string reason;double seconds{};
    SharedTrajectoryPosterior posterior;std::vector<BoundedNonlinearNode> nodes;
    struct Window {unsigned end_frame{};double seconds{};};std::vector<Window> windows;
};
// Numerical export only. The caller must apply acquisition/processing/publication
// age and authority guards; a computed mixture is not a publishable result.
inline bool summarizeBoundedNonlinearNodes(const std::vector<BoundedNonlinearNode>& nodes,SharedTrajectoryPosterior& result,bool parallel_output=false){
    if(nodes.empty())return false;
    SharedTrajectoryPosterior posterior;
    double normalizer=-INFINITY;for(const auto& node:nodes)normalizer=LatentTrajectory::logAdd(normalizer,node.logPrior()+node.logEvidence());
    if(!std::isfinite(normalizer))return false;
    size_t output_capacity=0;for(const auto& node:nodes)for(const auto& particle:node.particles())
        if(std::isfinite(particle.log_weight))output_capacity+=particle.fault_bank.empty()?1:particle.fault_bank.size();
    posterior.parts.reserve(output_capacity);
    if(parallel_output){
        std::vector<size_t> offsets{0};for(const auto& node:nodes){size_t count=0;
            for(const auto& particle:node.particles())if(std::isfinite(particle.log_weight))count+=particle.fault_bank.empty()?1:particle.fault_bank.size();
            offsets.push_back(offsets.back()+count);}
        posterior.parts.resize(output_capacity);
        // Disjoint output ranges, fixed worker bound, unchanged node/particle/
        // branch order. Reductions below remain serial and identically ordered.
        const size_t workers=std::min(size_t(6),nodes.size());std::vector<std::future<bool>> jobs;
        for(size_t worker=0;worker<workers;++worker)jobs.push_back(std::async(std::launch::async,[&,worker]{
            for(size_t index=worker;index<nodes.size();index+=workers){const auto& node=nodes[index];size_t at=offsets[index];
                for(const auto& particle:node.particles()){if(!std::isfinite(particle.log_weight))continue;
                    const auto append=[&](const ConditionalMotionSeparator& state,double weight){
                        if(at>=offsets[index+1])return false;
                        auto& part=posterior.parts[at++];if(!conditionalMotionOutput(state,node.node(),part))return false;
                        part.weight=std::exp(node.logPrior()+node.logEvidence()+particle.log_weight+weight-normalizer);return true;};
                    if(particle.fault_bank.empty()){if(!append(particle.state(),0))return false;}
                    else for(const auto& branch:particle.fault_bank)if(!append(branch.motion,branch.log_weight))return false;}
                if(at!=offsets[index+1])return false;}
            return true;}));
        bool valid=true;for(auto& job:jobs)valid=job.get()&&valid;
        if(!valid)return false;
    }else{
    for(const auto& node:nodes)for(const auto& particle:node.particles()){if(!std::isfinite(particle.log_weight))continue;
        const auto append=[&](const ConditionalMotionSeparator& state,double branch_weight){posterior.parts.emplace_back();auto& part=posterior.parts.back();
            if(!conditionalMotionOutput(state,node.node(),part))return false;
            part.weight=std::exp(node.logPrior()+node.logEvidence()+particle.log_weight+branch_weight-normalizer);return true;};
        if(particle.fault_bank.empty()){if(!append(particle.state(),0))return false;}
        else for(const auto& branch:particle.fault_bank)if(!append(branch.motion,branch.log_weight))return false;}
    }
    for(const auto& part:posterior.parts)for(size_t i=0;i<15;++i)posterior.mean[i]+=part.weight*part.mean[i];
    for(const auto& part:posterior.parts)for(size_t i=0;i<15;++i)for(size_t j=0;j<=i;++j)
        posterior.covariance[i][j]+=part.weight*(part.covariance[i][j]+(part.mean[i]-posterior.mean[i])*(part.mean[j]-posterior.mean[j]));
    for(size_t i=0;i<15;++i)for(size_t j=0;j<i;++j)posterior.covariance[j][i]=posterior.covariance[i][j];
    posterior.computed=detail::covariancePsd(posterior.covariance,15);posterior.approximate_uncertified=true;
    posterior.conditional_components=posterior.parts.size();posterior.reason="sampled_nonlinear_inputs_exact_conditional_motion";
    if(!posterior.computed)return false;
    result=std::move(posterior);return true;
}
inline BoundedNonlinearRbpfResult estimateBoundedNonlinearRbpf(const shared_coverage::Fixture& fixture,uint64_t stream_seed,bool stratified=false,bool adapted_ancestor=false,bool initial_lhs=false,bool auxiliary=false,bool fault_lag=false,unsigned replicas=1,bool declared_frontier=false){
    BoundedNonlinearRbpfResult out;const auto start=std::chrono::steady_clock::now();const auto plan=shared_coverage::plan(2);size_t index=0;
    if(fixture.records.size()<2||fixture.records.size()>64||fixture.records.size()%2){out.reason="invalid_or_incomplete_window_horizon";return out;}
    if((replicas!=1&&replicas!=2)||(replicas==2&&!fault_lag)){out.reason="unsupported_explicit_population_budget";return out;}
    for(const auto& scenario:shared_coverage::prior())for(const auto& node:scenario.conditional_prior){++index;
        for(unsigned replica=0;replica<replicas;++replica){BoundedNonlinearNode bank;auto computational_prior=scenario;
            computational_prior.weight/=replicas; // Integrate replicas before normalizing, not equal posterior averaging.
            const uint64_t seed=stream_seed^(0x9e3779b97f4a7c15ULL*index)^(replica?0xd1b54a32d192ed03ULL:0);
            if(!bank.start(computational_prior,node,shared_coverage::nominal(0),{plan.epoch,plan.stream,plan.calibration_revision},seed,nullptr,stratified,adapted_ancestor,initial_lhs,auxiliary,fault_lag)){
                out.reason="initial_node_failed_no_model_alternative_dropped";return out;}out.nodes.push_back(std::move(bank));}}
    for(unsigned end=2;end<=fixture.records.size();end+=2){const auto began=std::chrono::steady_clock::now();
        const std::vector<ExposureKnot> knots{shared_coverage::nominal(end-1),shared_coverage::nominal(end)};
        const std::vector<TrajectoryRecord> records{fixture.records[end-2],fixture.records[end-1]};
        std::vector<std::future<std::pair<bool,BoundedNonlinearNode>>> jobs;
        for(const auto& node:out.nodes)jobs.push_back(std::async(std::launch::async,[&,next_node=node]() mutable {
            bool ok=next_node.windowInOwnedScratch(knots,records,shared_coverage::time(end));
            // Fixed synthetic acquisition schedule, known independently of
            // observations. Real queues must supply their actual frontier;
            // this replay specialization is not a live-sensor assumption.
            if(ok&&declared_frontier){const auto future_plan=shared_coverage::plan(end+2);
                ok=next_node.retireDeclaredFrontier(future_plan.slots.front().start_us);}
            return std::make_pair(ok,std::move(next_node));}));
        std::vector<BoundedNonlinearNode> next;bool valid=true;for(auto& job:jobs){auto result=job.get();valid=valid&&result.first;next.push_back(std::move(result.second));}
        if(!valid){out.reason="window_failed_no_partial_commit";return out;}out.nodes=std::move(next);
        out.windows.push_back({end,std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count()});}
    out.computed=summarizeBoundedNonlinearNodes(out.nodes,out.posterior);
    out.reason=out.computed?"sampled_nonlinear_inputs_exact_conditional_motion":"invalid_mixture_covariance";
    out.seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();return out;
}
} // namespace test_local::relative_navigation::conditional_likelihood

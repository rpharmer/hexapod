#pragma once
#include "relative_navigation_retrospective_faults.hpp"
#include "relative_navigation_input_metric.hpp"
#include <functional>

namespace test_local::relative_navigation::conditional_likelihood {
inline double blockOpenUniform(shared_coverage::Random& random){return std::ldexp(double(random.bits()>>12)+.5,-52);}
// OFFLINE ONLY. Target pi(n) phi(u) p(b|n) p(y|n,u,b), with Gaussian motion
// integrated out for input/node and optional collapsed-label updates. FRESH
// joint motion precedes augmented labels, which are never selected truth.
enum class BlockPointStatus { Valid, OutsideDomain, Invalid };
struct BlockPoint { BlockPointStatus status{BlockPointStatus::Invalid}; CollapsedMotionPoint point; };
struct BlockNode {
    double probability{};size_t input_dimension{};FaultModel faults;
    std::function<BlockPoint(const std::vector<double>&)> build;
    std::vector<LatentTrajectory::InputInnovationBlock> input_innovations{};
};
struct InputMoveBlock {size_t begin{},end{},first_frame{},last_frame{};};
inline bool inputMoveBlocks(const BlockNode& node,unsigned frames,std::vector<InputMoveBlock>& result) {
    if(!frames||frames>64||node.input_innovations.empty())return false;
    std::vector<InputMoveBlock> blocks;size_t end=0;
    for(size_t i=0;i<node.input_innovations.size();++i) {
        const auto& source=node.input_innovations[i];
        if(source.frame!=i||source.begin!=end||source.end<source.begin||source.end>node.input_dimension)return false;
        end=source.end;if(source.begin==source.end)continue;
        const size_t group=i?1+(i-1)/frames:0;
        if(!blocks.empty()&&blocks.back().first_frame&&1+(blocks.back().first_frame-1)/frames==group){blocks.back().end=end;blocks.back().last_frame=i;}
        else blocks.push_back({source.begin,end,i,i});
    }
    if(end!=node.input_dimension||(node.input_dimension&&blocks.empty()))return false;
    result=std::move(blocks);return true;
}
inline double blockLabelPrior(uint64_t mask,size_t count,const FaultModel& faults) {
    if(count>64||(count<64&&(mask>>count)))return -INFINITY;
    double log=0;
    for(size_t i=0;i<count;++i){const double p=(mask>>i)&1?faults.probability:1-faults.probability;if(p==0)return -INFINITY;log+=std::log(p);}
    return log;
}
// A block conditional cancels ALL unchanged-label prior factors. Normalize
// after subtracting the maximum, then divide positive masses; exponentiating
// log_weight-log_total with a large common offset can round a probability >1.
inline bool faultBlockMasses(const FaultBlockConditional& block,const FaultModel& faults,
    double beta,std::vector<double>& result,double* log_relative_normalizer=nullptr) {
    const size_t k=block.indices.size();if(!block.valid||!k||k>4||block.masks.size()!=(size_t(1)<<k)||
        block.likelihood_ratio.size()!=block.masks.size()||!std::isfinite(beta)||beta<0||beta>1||
        !faults.declared||!std::isfinite(faults.probability)||faults.probability<0||faults.probability>1)return false;
    uint64_t bits=0;for(size_t at:block.indices){if(at>=64||(bits&(uint64_t(1)<<at)))return false;bits|=uint64_t(1)<<at;}
    std::vector<double> weights(block.masks.size());double maximum=-INFINITY;
    for(size_t i=0;i<weights.size();++i){if(!std::isfinite(block.likelihood_ratio[i]))return false;double log=beta*block.likelihood_ratio[i];for(size_t at:block.indices){const double p=(block.masks[i]>>at)&1?faults.probability:1-faults.probability;if(p==0){log=-INFINITY;break;}log+=std::log(p);}weights[i]=log;maximum=std::max(maximum,log);}
    if(!std::isfinite(maximum))return false;
    double total=0;for(double& weight:weights){weight=std::exp(weight-maximum);total+=weight;}if(!std::isfinite(total)||total<=0)return false;
    double log_total=0;if(log_relative_normalizer){log_total=maximum+std::log(total);if(!std::isfinite(log_total))return false;}
    for(double& weight:weights)weight/=total;
    result=std::move(weights);if(log_relative_normalizer)*log_relative_normalizer=log_total;return true;
}
inline bool canonicalBlockPoint(CollapsedMotionPoint& p,const std::vector<uint64_t>& ids) {
    if(!validMotionPoint(p)||p.packets.size()!=ids.size())return false;
    std::vector<size_t> order(ids.size());std::iota(order.begin(),order.end(),0);
    std::sort(order.begin(),order.end(),[&](size_t a,size_t b){return p.packets[a].sequence<p.packets[b].sequence;});
    for(size_t i=0;i<order.size();++i)if(!ids[i]||p.packets[order[i]].sequence!=ids[i]||(i&&ids[i]<=ids[i-1]))return false;
    auto old=p;std::vector<size_t> map(6+2*ids.size());std::iota(map.begin(),map.begin()+6,0);
    for(size_t i=0;i<ids.size();++i){p.packets[i]=old.packets[order[i]];map[6+2*i]=6+2*order[i];map[7+2*i]=7+2*order[i];}
    for(size_t i=0;i<map.size();++i){p.joint_mean[i]=old.joint_mean[map[i]];for(size_t j=0;j<map.size();++j)p.joint_covariance[i][j]=old.joint_covariance[map[i]][map[j]];}
    return true;
}
struct BlockMotionDraw {std::array<double,6> output{};std::vector<Pair> predicted;};
struct BlockMotionConditional {
    bool valid{};double log_likelihood{};uint64_t labels{};
    CollapsedMotionPoint point;TrajectorySquare noise_root{0},observation_covariance{0};
    std::vector<std::vector<double>> h,gain;std::vector<double> residual;
    std::array<double,6> mean{};std::array<std::array<double,6>,6> covariance{};
    FaultBlockFactor factor{TrajectorySquare(0)};
    bool prepare(CollapsedMotionPoint p,uint64_t mask,const FaultModel& faults) {
        valid=false;
        if(!validMotionPoint(p)||!std::isfinite(blockLabelPrior(mask,p.packets.size(),faults)))return false;
        const size_t m=p.packets.size(),n=2*m,rank=p.output_rows[0].size();
        h.assign(n,{});residual.resize(n);noise_root=TrajectorySquare(n);
        for(size_t i=0;i<m;++i) {
            const auto& packet=p.packets[i];const auto& r=(mask>>i)&1?faults.covariance:packet.camera;
            if(!positiveNoise(r))return false;
            noise_root[2*i][2*i]=std::sqrt(r[0][0]);noise_root[2*i+1][2*i]=r[1][0]/noise_root[2*i][2*i];
            const double v=r[1][1]-noise_root[2*i+1][2*i]*noise_root[2*i+1][2*i];if(v<=0||!std::isfinite(v))return false;
            noise_root[2*i+1][2*i+1]=std::sqrt(v);
            for(size_t a=0;a<2;++a){h[2*i+a]=packet.h[a];residual[2*i+a]=packet.observed[a]-packet.offset[a];}
        }
        // Independently form the observation Gram matrix from ORIGINAL motion
        // rows; do not trust a possibly mismapped cached joint covariance.
        TrajectorySquare s(n);
        for(size_t i=0;i<n;++i)for(size_t j=0;j<=i;++j) {
            double value=0;for(size_t k=0;k<rank;++k)value+=h[i][k]*h[j][k];
            if(i/2==j/2){const auto& r=(mask>>(i/2))&1?faults.covariance:p.packets[i/2].camera;value+=r[i%2][j%2];}
            s[i][j]=s[j][i]=value;
        }
        observation_covariance=s;factor=FaultBlockFactor(s);if(!factor.valid)return false;
        log_likelihood=factor.logDensity(residual);if(!std::isfinite(log_likelihood))return false;
        gain.assign(6,std::vector<double>(n));std::array<std::vector<double>,6> remaining;
        for(size_t i=0;i<6;++i) {
            for(size_t j=0;j<n;++j)for(size_t k=0;k<rank;++k)gain[i][j]+=p.output_rows[i][k]*h[j][k];
            gain[i]=factor.solve(gain[i]);if(gain[i].size()!=n)return false;
            mean[i]=p.baseline[i];remaining[i]=p.output_rows[i];
            for(size_t j=0;j<n;++j){mean[i]+=gain[i][j]*residual[j];for(size_t k=0;k<rank;++k)remaining[i][k]-=gain[i][j]*h[j][k];}
        }
        // Joseph/outer-product form: no covariance subtraction repair or jitter.
        covariance={};
        for(size_t i=0;i<6;++i)for(size_t j=0;j<=i;++j) {
            double value=0;for(size_t k=0;k<rank;++k)value+=remaining[i][k]*remaining[j][k];
            for(size_t k=0;k<m;++k) {
                const double a=gain[i][2*k]*noise_root[2*k][2*k]+gain[i][2*k+1]*noise_root[2*k+1][2*k];
                const double b=gain[j][2*k]*noise_root[2*k][2*k]+gain[j][2*k+1]*noise_root[2*k+1][2*k];
                value+=a*b+gain[i][2*k+1]*gain[j][2*k+1]*noise_root[2*k+1][2*k+1]*noise_root[2*k+1][2*k+1];
            }
            covariance[i][j]=covariance[j][i]=value;
        }
        point=std::move(p);labels=mask;valid=detail::covariancePsd(covariance,6);return valid;
    }
    bool labelSetLogRatio(uint64_t mask,const FaultModel& faults,double& ratio)const {
        if(!valid||(point.packets.size()<64&&(mask>>point.packets.size())))return false;
        if(mask==labels){ratio=0;return true;}
        auto s=observation_covariance;
        for(size_t at=0;at<point.packets.size();++at)if(((mask^labels)>>at)&1) {
            const bool old=(labels>>at)&1;
            const auto& before=old?faults.covariance:point.packets[at].camera;
            const auto& after=old?point.packets[at].camera:faults.covariance;
            for(size_t i=0;i<2;++i)for(size_t j=0;j<2;++j)s[2*at+i][2*at+j]+=after[i][j]-before[i][j];
        }
        const FaultBlockFactor alternative(s);if(!alternative.valid)return false;
        ratio=alternative.logDensity(residual)-log_likelihood;return std::isfinite(ratio);
    }
    bool labelLogRatio(size_t at,const FaultModel& faults,double& ratio)const {
        return at<point.packets.size()&&labelSetLogRatio(labels^(uint64_t(1)<<at),faults,ratio);
    }
    bool draw(shared_coverage::Random& random,BlockMotionDraw& result)const {
        if(!valid)return false;
        const size_t rank=point.output_rows[0].size(),n=h.size();std::vector<double> z(rank),innovation=residual,prior(n);
        for(double& v:z)v=random.normal();
        for(size_t j=0;j<n;++j){for(size_t k=0;k<rank;++k)prior[j]+=h[j][k]*z[k];innovation[j]-=prior[j];}
        for(size_t i=0;i<n/2;++i){const double a=random.normal(),b=random.normal();innovation[2*i]-=noise_root[2*i][2*i]*a;innovation[2*i+1]-=noise_root[2*i+1][2*i]*a+noise_root[2*i+1][2*i+1]*b;}
        const auto dual=factor.solve(innovation);if(dual.size()!=n)return false;
        BlockMotionDraw next;next.predicted.resize(n/2);
        for(size_t i=0;i<6;++i){next.output[i]=point.baseline[i];for(size_t k=0;k<rank;++k)next.output[i]+=point.output_rows[i][k]*z[k];for(size_t j=0;j<n;++j)next.output[i]+=gain[i][j]*innovation[j];}
        // H (z + H' S^-1 innovation), sharing the SAME random motion as output.
        auto motion=z;for(size_t k=0;k<rank;++k)for(size_t j=0;j<n;++j)motion[k]+=h[j][k]*dual[j];
        for(size_t i=0;i<n/2;++i)for(size_t a=0;a<2;++a){double value=point.packets[i].offset[a];for(size_t k=0;k<rank;++k)value+=h[2*i+a][k]*motion[k];if(!std::isfinite(value))return false;next.predicted[i][a]=value;}
        for(double v:next.output)if(!std::isfinite(v))return false;
        result=std::move(next);return true;
    }
};
struct BlockRecord {
    std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};
    size_t node{};uint64_t labels{};
};
struct InputMoveAudit {uint64_t attempts{},accepts{},domain_rejections{};double accepted_squared_jump{};};
struct BlockAudit {uint64_t input_attempts{},input_accepts{},domain_rejections{},node_updates{},node_changes{},label_changes{},point_evaluations{},conditional_cache_hits{},collapsed_label_attempts{},collapsed_label_changes{},collapsed_pair_attempts{},collapsed_pair_changes{},aligned_attempts{},aligned_accepts{};std::vector<InputMoveAudit> input_blocks{};};
class ConditionalBlockChain {
    std::vector<BlockNode> nodes_;std::vector<uint64_t> ids_;size_t node_{};
    std::vector<double> input_;uint64_t labels_{};BlockMotionConditional conditional_;bool valid_{};
    bool cache_{};
    uint64_t scans_{};
    std::vector<InputMoveBlock> input_blocks_;
    std::shared_ptr<const FrozenInputMetric> input_metric_;
    BlockPoint point(size_t n,const std::vector<double>& u) {
        ++audit.point_evaluations;auto p=nodes_[n].build(u);
        if(p.status==BlockPointStatus::Valid&&!canonicalBlockPoint(p.point,ids_))p.status=BlockPointStatus::Invalid;
        return p;
    }
public:
    BlockAudit audit;const char* reason{"not_started"};
    ConditionalBlockChain(std::vector<BlockNode> nodes,std::vector<uint64_t> ids,bool cache=true,std::vector<InputMoveBlock> input_blocks={},std::shared_ptr<const FrozenInputMetric> input_metric={}):nodes_(std::move(nodes)),ids_(std::move(ids)),cache_(cache),input_blocks_(std::move(input_blocks)),input_metric_(std::move(input_metric)){audit.input_blocks.resize(std::max(size_t(1),input_blocks_.size()));}
    const auto& inputCoordinates()const{return input_;} // Read-only pilot input, never physical feedback.
    bool start(size_t node,std::vector<double> input,uint64_t labels) {
        valid_=false;double mass=0;
        if(nodes_.empty()||node>=nodes_.size()||ids_.size()>64){reason="invalid_scene";return false;}
        for(size_t i=0;i<ids_.size();++i)if(!ids_[i]||(i&&ids_[i]<=ids_[i-1])){reason="invalid_packet_ids";return false;}
        for(const auto& n:nodes_) {
            if(!n.build||n.input_dimension!=input.size()||n.input_dimension>256||!std::isfinite(n.probability)||n.probability<=0||!n.faults.declared||!positiveNoise(n.faults.covariance)||!std::isfinite(n.faults.probability)||n.faults.probability<0||n.faults.probability>1){reason="invalid_node_contract";return false;}
            mass+=n.probability;
        }
        if(std::abs(mass-1)>64*nodes_.size()*std::numeric_limits<double>::epsilon()){reason="unnormalized_node_prior";return false;}
        if(input_metric_&&(!input_metric_->valid()||input_metric_->metric().n!=input.size()||!input_blocks_.empty())){reason="invalid_or_mixed_frozen_input_metric";return false;}
        if(!input_blocks_.empty()) {
            size_t end=0;
            for(const auto& block:input_blocks_){if(block.begin!=end||block.end<=block.begin||block.end>input.size()||block.first_frame>block.last_frame){reason="invalid_input_partition";return false;}end=block.end;}
            if(end!=input.size()){reason="incomplete_input_partition";return false;}
            for(const auto& n:nodes_)if(n.input_innovations!=nodes_[0].input_innovations){reason="incompatible_node_input_provenance";return false;}
        }
        for(double v:input)if(!std::isfinite(v)){reason="nonfinite_initial_input";return false;}
        auto p=point(node,input);if(p.status!=BlockPointStatus::Valid||!conditional_.prepare(std::move(p.point),labels,nodes_[node].faults)){reason="invalid_initial_conditional";return false;}
        node_=node;input_=std::move(input);labels_=labels;scans_=0;valid_=true;reason="ready";return true;
    }
    // DeliberatelyStale is accessible only in this test-local library, for an
    // explicit wrong-order negative control; no production/CLI switch uses it.
    enum class Order { FreshMotion, DeliberatelyStale };
    bool scan(shared_coverage::Random& random,double step,bool update_node,BlockRecord& result,Order order=Order::FreshMotion,unsigned collapsed_updates=0,unsigned collapsed_width=1,unsigned input_moves=1) {
        if(!valid_||!std::isfinite(step)||step<=0||step>1||collapsed_updates>64||(collapsed_width!=1&&collapsed_width!=2)||(collapsed_updates&&order!=Order::FreshMotion)||!input_moves||input_moves>16||(input_metric_&&input_metric_->step()!=step)){reason="invalid_scan_contract";return false;}
        auto conditional=conditional_;auto u=input_;size_t node=node_;BlockMotionDraw stale;
        const auto stale_mean=conditional.mean;const auto stale_covariance=conditional.covariance;
        if(order==Order::DeliberatelyStale&&!conditional.draw(random,stale)){reason="invalid_stale_control_draw";return false;}
        // Every fixed coordinate block preserves its ORIGINAL standard-normal
        // prior, conditional on the unchanged coordinates. Compose these MH
        // transitions at fixed labels before node/label updates and fresh motion.
        for(unsigned move=0;move<input_moves&&!u.empty();++move) {
            const size_t at=input_blocks_.empty()?0:(scans_*input_moves+move)%input_blocks_.size();
            const size_t begin=input_blocks_.empty()?0:input_blocks_[at].begin,end=input_blocks_.empty()?u.size():input_blocks_[at].end;
            auto& stats=audit.input_blocks[at];++stats.attempts;++audit.input_attempts;auto proposal=u;
            // Fixed mixture of complete invariant MH kernels, not a hidden
            // failure fallback: one original global move in every eight.
            const bool aligned=input_metric_&&(scans_*input_moves+move)%8!=0;
            if(aligned){++audit.aligned_attempts;if(!input_metric_->propose(u,random,proposal)){reason="invalid_aligned_input_proposal";return false;}}
            else for(size_t j=begin;j<end;++j)proposal[j]=std::sqrt(1-step*step)*u[j]+step*random.normal();
            auto p=point(node,proposal);
            if(p.status==BlockPointStatus::Invalid){reason="invalid_input_point";return false;}
            if(p.status==BlockPointStatus::OutsideDomain){++audit.domain_rejections;++stats.domain_rejections;}
            else {
                BlockMotionConditional next;if(!next.prepare(std::move(p.point),labels_,nodes_[node].faults)){reason="invalid_input_conditional";return false;}
                if(std::log(blockOpenUniform(random))<next.log_likelihood-conditional.log_likelihood){for(size_t j=begin;j<end;++j)stats.accepted_squared_jump+=std::pow(proposal[j]-u[j],2);conditional=std::move(next);u=std::move(proposal);++audit.input_accepts;++stats.accepts;if(aligned)++audit.aligned_accepts;}
            }
        }
        if(update_node&&nodes_.size()>1) {
            ++audit.node_updates;std::vector<BlockMotionConditional> candidates(nodes_.size());std::vector<double> logs(nodes_.size(),-INFINITY);double total=-INFINITY;
            for(size_t n=0;n<nodes_.size();++n) {
                if(cache_&&n==node){candidates[n]=conditional;++audit.conditional_cache_hits;logs[n]=std::log(nodes_[n].probability)+blockLabelPrior(labels_,ids_.size(),nodes_[n].faults)+conditional.log_likelihood;total=LatentTrajectory::logAdd(total,logs[n]);continue;}
                auto p=point(n,u);if(p.status==BlockPointStatus::Invalid){reason="invalid_node_point";return false;}
                const double prior=blockLabelPrior(labels_,ids_.size(),nodes_[n].faults);
                if(p.status==BlockPointStatus::OutsideDomain||prior==-INFINITY)continue;
                if(!candidates[n].prepare(std::move(p.point),labels_,nodes_[n].faults)){reason="invalid_node_conditional";return false;}
                logs[n]=std::log(nodes_[n].probability)+prior+candidates[n].log_likelihood;total=LatentTrajectory::logAdd(total,logs[n]);
            }
            if(!std::isfinite(total)){reason="empty_node_conditional";return false;}
            std::vector<double> weights(nodes_.size());double mass=0;
            for(size_t n=0;n<nodes_.size();++n){weights[n]=std::exp(logs[n]-total);mass+=weights[n];}
            const double choice=random.uniform()*mass;double cumulative=0;size_t selected=node;
            for(size_t n=0;n<nodes_.size();++n){if(weights[n]>0)selected=n;cumulative+=weights[n];if(choice<cumulative)break;}
            if(!candidates[selected].valid){reason="node_roundoff_selection_failure";return false;}
            audit.node_changes+=selected!=node;node=selected;conditional=std::move(candidates[node]);
        }
        // Exact heat-bath conditionals on all observations, integrating motion
        // out. Each canonical-ID update preserves the collapsed (n,u,b) law.
        // Regenerate motion AFTER these updates before the augmented label step.
        for(unsigned update=0;update<collapsed_updates&&!ids_.empty();++update) {
            const size_t at=(scans_*collapsed_updates+update)%ids_.size();++audit.collapsed_label_attempts;
            if(collapsed_width==2&&ids_.size()>1) {
                // Overlapping adjacent canonical-ID pairs, including wraparound.
                // Enumerate ALL four assignments with all observations retained;
                // no residual-selected pair, fixed packet, or history pruning.
                ++audit.collapsed_pair_attempts;const size_t other=(at+1)%ids_.size();
                const uint64_t clear=(uint64_t(1)<<at)|(uint64_t(1)<<other),base=conditional.labels&~clear;
                std::array<uint64_t,4> masks{};std::array<double,4> log{},weights{};double total=-INFINITY;
                const double p=nodes_[node].faults.probability;
                for(unsigned assignment=0;assignment<4;++assignment) {
                    masks[assignment]=base|((assignment&1)?uint64_t(1)<<at:0)|((assignment&2)?uint64_t(1)<<other:0);
                    log[assignment]=0;
                    for(unsigned bit=0;bit<2;++bit){const double probability=(assignment>>bit)&1?p:1-p;log[assignment]+=probability>0?std::log(probability):-INFINITY;}
                    if(log[assignment]==-INFINITY)continue;
                    double ratio=0;if(!conditional.labelSetLogRatio(masks[assignment],nodes_[node].faults,ratio)){reason="invalid_collapsed_pair_ratio";return false;}
                    log[assignment]+=ratio;total=LatentTrajectory::logAdd(total,log[assignment]);
                }
                if(!std::isfinite(total)){reason="empty_collapsed_pair_conditional";return false;}
                double mass=0;for(unsigned i=0;i<4;++i){weights[i]=std::exp(log[i]-total);mass+=weights[i];}
                const double choice=blockOpenUniform(random)*mass;double cumulative=0;unsigned selected=0;
                for(unsigned i=0;i<4;++i){if(weights[i]>0)selected=i;cumulative+=weights[i];if(choice<cumulative)break;}
                if(masks[selected]!=conditional.labels) {
                    const auto changes=std::popcount(masks[selected]^conditional.labels);BlockMotionConditional changed;
                    if(!changed.prepare(conditional.point,masks[selected],nodes_[node].faults)){reason="invalid_collapsed_pair_conditional";return false;}
                    conditional=std::move(changed);audit.collapsed_label_changes+=changes;audit.label_changes+=changes;++audit.collapsed_pair_changes;
                }
                continue;
            }
            double ratio=0;if(!conditional.labelLogRatio(at,nodes_[node].faults,ratio)){reason="invalid_collapsed_label_ratio";return false;}
            const bool old=(conditional.labels>>at)&1;const double p=nodes_[node].faults.probability;
            const double good=p<1?std::log1p(-p)+(old?ratio:0):-INFINITY,bad=p>0?std::log(p)+(old?0:ratio):-INFINITY;
            const bool next=std::log(blockOpenUniform(random))<bad-LatentTrajectory::logAdd(good,bad);
            if(next!=old){BlockMotionConditional changed;if(!changed.prepare(conditional.point,conditional.labels^(uint64_t(1)<<at),nodes_[node].faults)){reason="invalid_collapsed_label_conditional";return false;}conditional=std::move(changed);++audit.collapsed_label_changes;++audit.label_changes;}
        }
        // After the collapsed updates, the old motion sample must NOT be used.
        BlockMotionDraw motion;
        if(order==Order::FreshMotion){if(!conditional.draw(random,motion)){reason="invalid_fresh_motion_draw";return false;}}
        else motion=std::move(stale);
        uint64_t labels=0;
        for(size_t i=0;i<ids_.size();++i) {
            const auto& packet=conditional.point.packets[i];const auto& faults=nodes_[node].faults;
            const Pair error{packet.observed[0]-motion.predicted[i][0],packet.observed[1]-motion.predicted[i][1]};
            const double good=faults.probability<1?std::log1p(-faults.probability)+LatentTrajectory::gaussianLog(error,packet.camera):-INFINITY;
            const double bad=faults.probability>0?std::log(faults.probability)+LatentTrajectory::gaussianLog(error,faults.covariance):-INFINITY;
            const double total=LatentTrajectory::logAdd(good,bad);if(!std::isfinite(total)){reason="invalid_label_conditional";return false;}
            if(std::log(blockOpenUniform(random))<bad-total)labels|=uint64_t(1)<<i;
        }
        // Rao-Blackwell moment/CDF estimator at the pre-label stationary phase.
        // This is not a Gaussian replacement prior; within-conditional motion
        // covariance is retained analytically in every stored record.
        BlockRecord record;record.mean=conditional.point.baseline;record.node=node;record.labels=conditional.labels;
        for(size_t i=0;i<6;++i)record.mean[i]=order==Order::FreshMotion?conditional.mean[i]:stale_mean[i];
        record.covariance=order==Order::FreshMotion?conditional.covariance:stale_covariance;
        // Refresh only the likelihood factor at the new auxiliary labels. The
        // next input/node scan then starts at the correct collapsed state.
        BlockMotionConditional next;
        const uint64_t old_labels=conditional.labels;
        if(cache_&&labels==old_labels){next=std::move(conditional);++audit.conditional_cache_hits;}
        else if(!next.prepare(std::move(conditional.point),labels,nodes_[node].faults)){reason="invalid_refreshed_label_state";return false;}
        audit.label_changes+=std::popcount(labels^old_labels);node_=node;input_=std::move(u);labels_=labels;conditional_=std::move(next);++scans_;
        result=std::move(record);reason="scan_complete_not_mixing_qualified";return true;
    }
};
inline BlockNode originalBlockNode(const LatentTrajectory& model,double probability,bool column_gram=false) {
    CollapsedMotionModel collapsed(model);BlockNode node;node.probability=probability;node.input_dimension=collapsed.inputDimension();node.faults=model.faultModel();
    node.input_innovations=model.inputInnovationBlocks();
    node.build=[collapsed,column_gram](const auto& input) {
        BlockPoint out;if(!collapsed.valid())return out;
        out.point=collapsed.point(input,false,column_gram);
        if(out.point.valid){out.status=BlockPointStatus::Valid;return out;}
        if(out.point.reason=="unsupported_conditional_input_path") {
            std::vector<double> full;LatentTrajectory::Evaluation value;LatentTrajectory::Failure failure;
            if(collapsed.expand(input,full)&&!collapsed.model().evaluate(full,value,false,&failure)) {
                const std::string why=failure.reason;
                if(why=="initial_input_out_of_domain"||why=="predicted_input_out_of_domain"||why=="exposure_projection_out_of_domain")out.status=BlockPointStatus::OutsideDomain;
            }
        }
        return out;
    };
    return node;
}
} // namespace test_local::relative_navigation::conditional_likelihood

#pragma once
#include "relative_navigation_local_mixture_batch.hpp"
#include "relative_navigation_conditional_blocks.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY: pi(n) phi(z) product_i[(1-p)N2(r_i;R_i)+p N2(r_i;B)] 1_D.
// z contains BOTH original input and motion innovations. Labels are summed
// during every continuous/node move, not conditioned on a stale motion draw.
struct JointMarginalNode {
    double probability{};
    BatchProblem problem;
    std::function<bool(const std::vector<double>&,std::array<double,15>&)> output;
    size_t auxiliary_dimension{};
    std::function<bool(const std::vector<double>&,BatchEvaluation&,BatchTargetStatus&)> auxiliary_target;
    // Optional analytic uncertainty in eliminated, likelihood-null motion.
    std::function<bool(const std::vector<double>&,std::array<std::array<double,6>,6>&)> output_covariance;
    // Optional cross-node coordinate remapping. Chart-dependent targets (e.g.
    // measurement-subspace z) must bridge through a shared physical state before
    // evaluating another node; leaving this empty means coordinates are shared.
    // Signature: (from_node, to_node, coordinates_io, rng) -> ok.
    std::function<bool(size_t,size_t,std::vector<double>&,shared_coverage::Random&)> rechart;
};
inline bool jointMarginalTarget(const JointMarginalNode& node,const std::vector<double>& z,BatchEvaluation& e,BatchTargetStatus& status) {
    if(node.auxiliary_target)return node.auxiliary_target(z,e,status);
    return evaluateBatch(node.problem,z,e,&status);
}
inline JointMarginalNode originalJointMarginalNode(const LatentTrajectory& model,double probability) {
    JointMarginalNode out;out.probability=probability;out.problem=trajectoryBatchProblem(model);
    out.output=[model](const auto& z,auto& values) {
        LatentTrajectory::Evaluation e;if(!model.evaluate(z,e,false))return false;
        const auto& x=e.path.back();
        for(size_t i=0;i<4;++i)values[i]=x[i];
        values[4]=x[11];values[5]=x[12];values[6]=x[4];
        for(size_t i=0;i<6;++i)values[7+i]=x[5+i];
        values[13]=model.node().gain[0];values[14]=model.node().gain[1];return true;
    };
    return out;
}
// Exact conditional-Gaussian REFERENCE map, not a Gaussian sensor replacement.
// Given original inputs u, let L_c be one fixed Gaussian reference likelihood
// and Z_c its analytically integrated motion evidence. Matheron's rule maps
// independent Gaussian (a,e) to m_c ~ phi(m)L_c/Z_c. The target on (u,a,e) has
// weight Z_c * L_MIX(m_c)/L_c(m_c). Its pushforward is EXACTLY the original
// phi(u)phi(m)L_MIX, including every fault alternative. Auxiliary null directions
// integrate to one; there is no omitted determinant or reference-label prior.
// Changing the reference changes coordinates/efficiency, never target equations.
inline JointMarginalNode referenceJointMarginalNode(BlockNode source,const std::vector<uint64_t>& ids,uint64_t reference_mask) {
    JointMarginalNode node;if(!source.build||source.input_dimension>256||ids.size()>64)return node;
    auto zero=source.build(std::vector<double>(source.input_dimension));
    if(zero.status!=BlockPointStatus::Valid||!canonicalBlockPoint(zero.point,ids)||
       (ids.size()<64&&(reference_mask>>ids.size())))return node;
    const size_t rank=zero.point.output_rows[0].size(),dimension=source.input_dimension+rank+2*ids.size();
    node.probability=source.probability;node.problem.dimension=source.input_dimension+rank;node.auxiliary_dimension=2*ids.size();
    for(const auto& p:zero.point.packets)node.problem.factors.push_back({p.sequence,p.observed,p.camera,source.faults.covariance,source.faults.probability,true});
    // Metadata renderer is not used by the auxiliary target; original models
    // still satisfy the existing <=512 ORIGINAL-innovation contract. Only the
    // explicit auxiliary extension (<=128) permits the 64-frame 518-vector.
    node.problem.predict=[](const auto&,auto& values){values={{NAN,NAN}};return true;}; // misuse is an error, not a domain zero
    struct Cache {bool valid{};std::vector<double> z;std::array<double,15> output{};};
    auto cache=std::make_shared<Cache>();
    node.auxiliary_target=[source,ids,rank,dimension,reference_mask,cache](const auto& z,auto& result,auto& status) {
        status=BatchTargetStatus::InvalidContract;if(z.size()!=dimension)return false;
        for(double x:z)if(!std::isfinite(x)){status=BatchTargetStatus::Nonfinite;return false;}
        const std::vector<double> u(z.begin(),z.begin()+source.input_dimension);auto built=source.build(u);
        if(built.status==BlockPointStatus::OutsideDomain){status=BatchTargetStatus::OutsideDomain;return false;}
        if(built.status!=BlockPointStatus::Valid||!canonicalBlockPoint(built.point,ids)||built.point.log_input_density_correction!=0)return false;
        auto reference_faults=source.faults;reference_faults.probability=.5; // reference exists even at actual p=0/1
        BlockMotionConditional reference;if(!reference.prepare(std::move(built.point),reference_mask,reference_faults))return false;
        const size_t n=2*ids.size();auto innovation=reference.residual;std::vector<double> motion(rank);
        for(size_t k=0;k<rank;++k)motion[k]=z[source.input_dimension+k];
        for(size_t j=0;j<n;++j)for(size_t k=0;k<rank;++k)innovation[j]-=reference.h[j][k]*motion[k];
        for(size_t i=0;i<ids.size();++i){const double a=z[source.input_dimension+rank+2*i],b=z[source.input_dimension+rank+2*i+1];innovation[2*i]-=reference.noise_root[2*i][2*i]*a;innovation[2*i+1]-=reference.noise_root[2*i+1][2*i]*a+reference.noise_root[2*i+1][2*i+1]*b;}
        const auto dual=reference.factor.solve(innovation);if(dual.size()!=n)return false;
        for(size_t k=0;k<rank;++k)for(size_t j=0;j<n;++j)motion[k]+=reference.h[j][k]*dual[j];
        auto output=reference.point.baseline;
        for(size_t i=0;i<6;++i)for(size_t k=0;k<rank;++k)output[i]+=reference.point.output_rows[i][k]*motion[k];
        BatchEvaluation e;e.log_likelihood=reference.log_likelihood;e.predicted.resize(ids.size());e.packets.resize(ids.size());
        for(size_t i=0;i<ids.size();++i) {
            const auto& packet=reference.point.packets[i];auto predicted=packet.offset;
            for(size_t a=0;a<2;++a)for(size_t k=0;k<rank;++k)predicted[a]+=packet.h[a][k]*motion[k];
            const Pair residual{predicted[0]-packet.observed[0],predicted[1]-packet.observed[1]};
            const auto mix=localMixture(residual,packet.camera,source.faults.covariance,source.faults.probability);
            if(!mix.valid){status=BatchTargetStatus::Nonfinite;return false;}
            e.predicted[i]=predicted;e.packets[i]=mix;
            e.log_likelihood+=mix.log_density-LatentTrajectory::gaussianLog(residual,(reference_mask>>i)&1?source.faults.covariance:packet.camera);
        }
        e.cost=.5*z.size()*std::log(2*std::acos(-1.))-e.log_likelihood;for(double x:z)e.cost+=.5*x*x;
        if(!std::isfinite(e.log_likelihood)||!std::isfinite(e.cost)){status=BatchTargetStatus::Nonfinite;return false;}
        for(double x:output)if(!std::isfinite(x)){status=BatchTargetStatus::Nonfinite;return false;}
        cache->z=z;cache->output=output;cache->valid=true;result=std::move(e);status=BatchTargetStatus::Valid;return true;
    };
    node.output=[cache](const auto& z,auto& output){if(!cache->valid||cache->z!=z)return false;output=cache->output;return true;};
    return node;
}
struct JointMarginalRecord {
    BlockRecord sample; // zero for point samples; optional analytic null covariance
    std::vector<double> fault_probability; // exact conditional, not new evidence
};
struct JointMarginalAudit {
    uint64_t scans{},evaluations{},domain_rejections{},ellipse_trials{},node_updates{},node_changes{},failures{};
    double squared_jump{},absolute_angle{};
};
class JointMarginalChain {
    friend class TemperedJointLadder;
    std::vector<JointMarginalNode> nodes_;
    std::vector<uint64_t> ids_;
    std::vector<double> z_;
    size_t node_{};BatchEvaluation evaluation_;bool valid_{},started_{};double beta_{1};
    bool evaluate(size_t n,const std::vector<double>& z,BatchEvaluation& e,BatchTargetStatus& status) {
        ++audit.evaluations;
        if(jointMarginalTarget(nodes_[n],z,e,status)) {
            const auto& factors=nodes_[n].problem.factors;
            if(e.predicted.size()!=factors.size()||e.packets.size()!=factors.size()){status=BatchTargetStatus::InvalidContract;return false;}
            if(!std::isfinite(e.cost)||!std::isfinite(e.log_likelihood)){status=BatchTargetStatus::Nonfinite;return false;}
            for(size_t i=0;i<factors.size();++i) {
                for(double x:e.predicted[i])if(!std::isfinite(x)){status=BatchTargetStatus::Nonfinite;return false;}
                if(factors[i].active&&(!e.packets[i].valid||!std::isfinite(e.packets[i].bad_probability)||e.packets[i].bad_probability<0||e.packets[i].bad_probability>1)){status=BatchTargetStatus::Nonfinite;return false;}
            }
            return true;
        }
        if(status==BatchTargetStatus::OutsideDomain)++audit.domain_rejections;
        return false;
    }
public:
    JointMarginalAudit audit;
    const char* reason{"not_started"};
    explicit JointMarginalChain(std::vector<JointMarginalNode> nodes,double beta=1):nodes_(std::move(nodes)),beta_(beta) {
        if(!std::isfinite(beta_)||beta_<0||beta_>1)return;
        if(nodes_.empty()||nodes_.size()>64)return;
        for(auto& n:nodes_) {
            if(!std::isfinite(n.probability)||n.probability<=0||!n.problem.valid()||!n.output||n.problem.dimension!=nodes_[0].problem.dimension||
               n.auxiliary_dimension>128||n.auxiliary_dimension!=nodes_[0].auxiliary_dimension||bool(n.auxiliary_target)!=bool(nodes_[0].auxiliary_target)||(!n.auxiliary_target&&n.auxiliary_dimension)||
               bool(n.rechart)!=bool(nodes_[0].rechart)||
               (beta_!=1&&n.auxiliary_target))return; // reference tempering requires a separately derived transformed target
            // Canonical uint64 identity also fixes floating-point sum order.
            const auto old=n.problem.factors;auto predict=n.problem.predict;
            std::vector<size_t> order(old.size());std::iota(order.begin(),order.end(),0);
            std::sort(order.begin(),order.end(),[&](size_t a,size_t b){return old[a].id<old[b].id;});
            for(size_t i=0;i<order.size();++i)n.problem.factors[i]=old[order[i]];
            n.problem.predict=[predict,order](const auto& z,auto& values) {
                std::vector<Pair> raw;if(!predict(z,raw))return false;
                if(raw.size()!=order.size()){values.clear();values.push_back({NAN,NAN});return true;}
                values.resize(order.size());for(size_t i=0;i<order.size();++i)values[i]=raw[order[i]];return true;
            };
            const auto& first=nodes_[0].problem.factors;
            if(n.problem.factors.size()!=first.size())return;
            for(size_t i=0;i<first.size();++i) {
                const auto& a=first[i];const auto& b=n.problem.factors[i];
                if(a.id!=b.id||a.observation!=b.observation||a.good!=b.good||a.bad!=b.bad||a.fault_probability!=b.fault_probability||a.active!=b.active)return;
            }
        }
        for(const auto& f:nodes_[0].problem.factors)if(f.active)ids_.push_back(f.id);
        valid_=true;
    }
    const auto& ids()const{return ids_;}
    const auto& innovations()const{return z_;}
    size_t node()const{return node_;}
    double logLikelihood()const{return started_?evaluation_.log_likelihood:NAN;}
    double inverseTemperature()const{return beta_;}
    bool start(size_t n,const std::vector<double>& z) {
        if(!valid_||started_||n>=nodes_.size()){reason="invalid_joint_contract";return false;}
        if(z.size()!=nodes_[0].problem.dimension+nodes_[0].auxiliary_dimension){reason="invalid_joint_initial_dimension";return false;}
        BatchEvaluation e;BatchTargetStatus status;
        if(!evaluate(n,z,e,status)){reason="invalid_joint_initial_state";return false;}
        z_=z;node_=n;evaluation_=std::move(e);started_=true;reason="ready";return true;
    }
    // Full-prior elliptical slice update. Gaussian density cancels along the
    // prior-preserving ellipse; ONLY the original summed likelihood and domain
    // enter the slice. No transport, fitted prior, jitter, or fault pruning.
    // Finite budget exhaustion fails the requested run, NOT a self-transition
    // or a replacement draw. State, RNG and output commit only after the whole
    // scan (including node heat bath/output validation) succeeds.
    bool scan(shared_coverage::Random& random,bool update_node,unsigned max_trials,JointMarginalRecord& result,
            size_t block_begin=0,size_t block_end=SIZE_MAX) {
        if(block_end==SIZE_MAX)block_end=z_.size();
        if(!started_||!max_trials||max_trials>4096||block_begin>=block_end||block_end>z_.size()){reason="invalid_joint_scan_contract";return false;}
        const auto fail=[&](const char* why){++audit.failures;reason=why;return false;};
        auto rng=random;std::vector<double> direction(z_.size()),candidate(z_.size());
        for(size_t j=block_begin;j<block_end;++j)direction[j]=rng.normal();
        const double two_pi=2*std::acos(-1.);
        const double threshold=beta_*evaluation_.log_likelihood+std::log(blockOpenUniform(rng));
        double theta=two_pi*blockOpenUniform(rng),lo=theta-two_pi,hi=theta;
        BatchEvaluation next;bool accepted=false;size_t node=node_;
        for(unsigned trial=0;trial<max_trials;++trial) {
            ++audit.ellipse_trials;
            candidate=z_;
            for(size_t j=block_begin;j<block_end;++j)candidate[j]=z_[j]*std::cos(theta)+direction[j]*std::sin(theta);
            BatchTargetStatus status;
            const bool ok=evaluate(node,candidate,next,status);
            if(!ok&&status!=BatchTargetStatus::OutsideDomain)return fail("invalid_joint_target");
            if(ok&&beta_*next.log_likelihood>=threshold){accepted=true;break;}
            if(theta<0)lo=theta;else hi=theta;
            theta=lo+(hi-lo)*blockOpenUniform(rng);
        }
        if(!accepted)return fail("joint_slice_budget_exhausted");
        if(update_node) {
            std::vector<BatchEvaluation> choices(nodes_.size());std::vector<std::vector<double>> charts(nodes_.size());
            std::vector<double> weights(nodes_.size(),-INFINITY);
            double largest=-INFINITY;
            for(size_t n=0;n<nodes_.size();++n) {
                charts[n]=candidate;BatchTargetStatus status=BatchTargetStatus::Valid;
                if(n==node)choices[n]=next;
                else {
                    if(nodes_[node].rechart&&!nodes_[node].rechart(node,n,charts[n],rng))return fail("invalid_joint_node_rechart");
                    if(!evaluate(n,charts[n],choices[n],status)&&status!=BatchTargetStatus::OutsideDomain)return fail("invalid_joint_node_target");
                }
                if(status==BatchTargetStatus::OutsideDomain)continue;
                weights[n]=std::log(nodes_[n].probability)+beta_*choices[n].log_likelihood;largest=std::max(largest,weights[n]);
            }
            double total=0;for(double& w:weights){w=std::exp(w-largest);total+=w;}
            if(!std::isfinite(total)||total<=0)return fail("invalid_joint_node_weights");
            const double u=blockOpenUniform(rng)*total;double cumulative=0;size_t selected=node;
            for(size_t n=0;n<weights.size();++n){cumulative+=weights[n];if(u<cumulative){selected=n;break;}}
            node=selected;candidate=std::move(charts[node]);next=std::move(choices[node]);
        }
        JointMarginalRecord record;record.sample.node=node;
        if(!nodes_[node].output(candidate,record.sample.mean))return fail("invalid_joint_output");
        for(double v:record.sample.mean)if(!std::isfinite(v))return fail("nonfinite_joint_output");
        if(nodes_[node].output_covariance){
            if(!nodes_[node].output_covariance(candidate,record.sample.covariance))return fail("invalid_joint_output_covariance");
            if(!detail::covariancePsd(record.sample.covariance,6))return fail("invalid_joint_output_covariance");}
        size_t bit=0;
        for(size_t i=0;i<nodes_[node].problem.factors.size();++i)if(nodes_[node].problem.factors[i].active) {
            const double p=next.packets[i].bad_probability;
            if(!std::isfinite(p)||p<0||p>1)return fail("invalid_joint_responsibility");
            record.fault_probability.push_back(p);
            if(blockOpenUniform(rng)<p)record.sample.labels|=uint64_t(1)<<bit;
            ++bit;
        }
        double jump=0;for(size_t j=0;j<z_.size();++j)jump+=std::pow(candidate[j]-z_[j],2);
        ++audit.scans;audit.squared_jump+=jump;audit.absolute_angle+=std::abs(std::remainder(theta,two_pi));
        if(update_node){++audit.node_updates;audit.node_changes+=node!=node_;}
        z_=std::move(candidate);node_=node;evaluation_=std::move(next);random=rng;result=std::move(record);reason="computed";return true;
    }
};
}

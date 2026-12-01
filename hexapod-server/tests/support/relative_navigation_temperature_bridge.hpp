#pragma once
#include "relative_navigation_joint_marginal.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// OFFLINE ONLY. Replica r targets pi(n) phi(z) L_MIX(n,z)^beta[r] 1_D.
// Neither Gaussian prior, node prior nor domain is heated. Faults are summed
// BEFORE exponentiation; no powered-component mixture/noise inflation shortcut.
inline bool validTemperatureLadder(const std::vector<double>& beta) {
    if(beta.size()<2||beta.size()>32||beta.front()!=1||beta.back()!=0)return false;
    for(size_t i=0;i<beta.size();++i)if(!std::isfinite(beta[i])||beta[i]<0||beta[i]>1||(i&&beta[i]>=beta[i-1]))return false;
    return true;
}
inline std::vector<double> defaultTemperatureLadder() {
    std::vector<double> beta;for(unsigned r=0;r<15;++r)beta.push_back(std::exp2(-.5*r));beta.push_back(0);return beta;
}
inline bool temperatureSwapLogRatio(double a,double b,double la,double lb,double& ratio) {
    if(!std::isfinite(a)||!std::isfinite(b)||a<0||b<0||a>1||b>1||!std::isfinite(la)||!std::isfinite(lb))return false;
    const double value=(a-b)*(lb-la);if(!std::isfinite(value))return false;ratio=value;return true;
}
inline uint64_t temperatureRoleSeed(uint64_t root,unsigned ladder,unsigned role) {
    // Roles 0..31: local kernels, 32..63: initialization, 64: swaps, 65: cold
    // diagnostics. Odd multiplication + SplitMix permutation; cycle separation
    // is independently audited, not assumed from unequal seed values.
    shared_coverage::Random random{root+(uint64_t(ladder)*128+role)*0xd1342543de82ef95ULL};return random.bits();
}
inline bool temperatureStreamAudit(uint64_t root,unsigned ladders,unsigned replicas,uint64_t data_seed,uint64_t& minimum_gap) {
    if(!ladders||ladders>8||replicas<2||replicas>32)return false;
    constexpr uint64_t increment=0x9e3779b97f4a7c15ULL;uint64_t inverse=1;
    for(unsigned i=0;i<6;++i)inverse*=2-increment*inverse;
    std::vector<uint64_t> positions;
    for(unsigned c=0;c<ladders;++c){for(unsigned r=0;r<replicas;++r){positions.push_back(temperatureRoleSeed(root,c,r)*inverse);positions.push_back(temperatureRoleSeed(root,c,32+r)*inverse);}positions.push_back(temperatureRoleSeed(root,c,64)*inverse);positions.push_back(temperatureRoleSeed(root,c,65)*inverse);}
    for(uint64_t mask:std::array<uint64_t,4>{0,0x189235783A672C11ULL,0x47A25F1951296721ULL,0x733A02F99C1421ULL})positions.push_back((data_seed^mask)*inverse);
    std::sort(positions.begin(),positions.end());uint64_t gap=~uint64_t(0);
    for(size_t i=0;i<positions.size();++i){const uint64_t d=positions[(i+1)%positions.size()]-positions[i];if(d<(uint64_t(1)<<32))return false;gap=std::min(gap,d);}
    minimum_gap=gap;return true;
}
struct TemperatureBridgeAudit {
    uint64_t scans{},failures{},failed_local_evaluations{};
    std::vector<uint64_t> swap_attempts,swap_accepts,walker_round_trips;
};
class TemperedJointLadder {
    std::vector<JointMarginalChain> replicas_;
    std::vector<shared_coverage::Random> random_;
    shared_coverage::Random swap_{0},output_{0};
    std::vector<size_t> walkers_;std::vector<unsigned> phases_;
    std::vector<double> beta_;bool exchange_{},started_{};
public:
    TemperatureBridgeAudit audit;const char* reason{"not_started"};
    TemperedJointLadder(const std::vector<JointMarginalNode>& nodes,std::vector<double> beta,bool exchange=true):beta_(std::move(beta)),exchange_(exchange) {
        if(!validTemperatureLadder(beta_)||nodes.empty())return;
        // All replicas use exactly the SAME original-coordinate model. Auxiliary
        // reference maps are prohibited, including a beta=1-only hidden variant.
        for(const auto& n:nodes)if(n.auxiliary_target||n.auxiliary_dimension)return;
        for(double b:beta_){replicas_.emplace_back(nodes,b);if(!replicas_.back().valid_){replicas_.clear();return;}}
        audit.swap_attempts.resize(beta_.size()-1);audit.swap_accepts.resize(beta_.size()-1);audit.walker_round_trips.resize(beta_.size());
    }
    const auto& replicas()const{return replicas_;}const auto& walkers()const{return walkers_;}
    bool start(uint64_t root,unsigned ladder) {
        if(started_||replicas_.empty()||ladder>=8){reason="invalid_temperature_contract";return false;}
        auto next=replicas_;std::vector<shared_coverage::Random> rng;
        for(size_t r=0;r<next.size();++r) {
            shared_coverage::Random initial{temperatureRoleSeed(root,ladder,32+r)};
            std::vector<double> z(next[r].nodes_[0].problem.dimension);
            if(ladder>1||r>1)for(double& v:z)v=.2*initial.normal();
            if(!next[r].start((ladder+r)%next[r].nodes_.size(),z)){reason="invalid_temperature_initial_state";return false;}
            rng.push_back({temperatureRoleSeed(root,ladder,r)});
        }
        replicas_=std::move(next);random_=std::move(rng);swap_={temperatureRoleSeed(root,ladder,64)};output_={temperatureRoleSeed(root,ladder,65)};
        walkers_.resize(replicas_.size());std::iota(walkers_.begin(),walkers_.end(),0);phases_.assign(replicas_.size(),0);phases_[0]=1;
        started_=true;reason="ready";return true;
    }
    // Stage the entire ladder. A failed local slice, swap calculation or cold
    // output invalidates this scan; no replica/RNG/exchange/record partly commits.
    bool scan(bool update_node,unsigned max_trials,JointMarginalRecord& result) {
        if(!started_||!max_trials||max_trials>4096){reason="invalid_temperature_scan_contract";return false;}
        auto next=replicas_;auto rng=random_;auto swap_rng=swap_;auto output_rng=output_;
        auto walkers=walkers_;auto phases=phases_;auto metrics=audit;
        const auto fail=[&](const char* why){++audit.failures;for(size_t r=0;r<next.size();++r)audit.failed_local_evaluations+=next[r].audit.evaluations-replicas_[r].audit.evaluations;reason=why;return false;};
        for(size_t r=0;r<next.size();++r){JointMarginalRecord ignored;if(!next[r].scan(rng[r],update_node,max_trials,ignored))return fail(next[r].reason);}
        // Alternate disjoint even/odd nearest-neighbour edges. No residual-
        // driven scheduling, adaptation, sample selection or mid-scan fallback.
        if(exchange_)for(size_t a=audit.scans%2;a+1<next.size();a+=2) {
            const size_t b=a+1;double ratio=0;
            if(!temperatureSwapLogRatio(beta_[a],beta_[b],next[a].logLikelihood(),next[b].logLikelihood(),ratio))return fail("invalid_temperature_swap");
            ++metrics.swap_attempts[a];
            if(std::log(blockOpenUniform(swap_rng))<std::min(0.,ratio)) {
                // Swap FULL state (node, all original innovations, untempered
                // evaluation). Temperature and local RNG stay with each site.
                std::swap(next[a].node_,next[b].node_);std::swap(next[a].z_,next[b].z_);std::swap(next[a].evaluation_,next[b].evaluation_);
                std::swap(walkers[a],walkers[b]);++metrics.swap_accepts[a];
            }
        }
        for(size_t site=0;site<walkers.size();++site) {
            const size_t w=walkers[site];
            if(site==0){if(phases[w]==2)++metrics.walker_round_trips[w];phases[w]=1;}
            else if(site+1==walkers.size()&&phases[w]==1)phases[w]=2;
        }
        // Only the post-exchange COLD sample enters posterior summaries. Hot
        // diagnostics and walker identities are never extra observations.
        const auto& cold=next[0];JointMarginalRecord record;record.sample.node=cold.node_;
        if(!cold.nodes_[cold.node_].output(cold.z_,record.sample.mean))return fail("invalid_cold_output");
        for(double v:record.sample.mean)if(!std::isfinite(v))return fail("nonfinite_cold_output");
        size_t bit=0;
        for(size_t i=0;i<cold.nodes_[cold.node_].problem.factors.size();++i)if(cold.nodes_[cold.node_].problem.factors[i].active) {
            const double p=cold.evaluation_.packets[i].bad_probability;record.fault_probability.push_back(p);
            if(blockOpenUniform(output_rng)<p)record.sample.labels|=uint64_t(1)<<bit;
            ++bit;
        }
        ++metrics.scans;replicas_=std::move(next);random_=std::move(rng);swap_=swap_rng;output_=output_rng;
        walkers_=std::move(walkers);phases_=std::move(phases);audit=std::move(metrics);result=std::move(record);reason="computed";return true;
    }
};
}

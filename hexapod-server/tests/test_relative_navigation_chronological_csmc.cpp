#include "support/relative_navigation_chronological_csmc.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <iostream>
#include <map>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
void probabilityContracts(){
    // Start EACH transition from an independent exact posterior reference.
    // Valid returned masks alone cannot establish kernel stationarity.
    sc::Random random{0x19208C5C20261019ULL};
    for(unsigned packets:{1U,3U})for(bool resample:{false,true}){
        cl::CollapsedMotionPoint point;point.valid=true;
        for(auto& row:point.output_rows)row={0};
        point.output_rows[0][0]=1;
        std::vector<std::vector<double>> rows(point.output_rows.begin(),point.output_rows.end());
        for(unsigned at=0;at<packets;++at){
            cl::CollapsedMotionPoint::Packet p;p.sequence=at+1;p.camera={{{1,0},{0,1}}};
            p.observed={packets==1?0.:.8*at,0};
            p.h={std::vector<double>{packets==1?0.:.3*(at+1)},std::vector<double>{0}};
            point.packets.push_back(p);rows.push_back(p.h[0]);rows.push_back(p.h[1]);
        }
        const size_t dimension=6+2*packets;point.joint_mean.assign(dimension,0);
        point.joint_covariance=cl::TrajectorySquare(dimension);
        for(size_t i=0;i<dimension;++i)for(size_t j=0;j<dimension;++j)
            point.joint_covariance[i][j]=rows[i][0]*rows[j][0];
        cl::FaultModel faults;faults.declared=true;faults.probability=.15;faults.covariance={{{9,0},{0,9}}};
        const auto exact=cl::exhaustiveChronologicalRbpf(point,faults,4);
        check(exact.valid,"stationarity oracle enumerates original target");
        std::vector<double> logs;for(const auto& c:exact.components)logs.push_back(c.log_weight);
        std::vector<size_t> counts(size_t(1)<<packets);
        const size_t draws=packets==1?100000:20000;
        cl::ChronologicalCsmcOptions options;options.particles=packets==1?2:4;options.resample=resample;
        for(size_t i=0;i<draws;++i){
            const size_t at=cl::chronologicalCsmcCategorical(logs,random);
            check(at<exact.components.size(),"exact reference categorical supported");
            const auto result=cl::chronologicalConditionalSmc(point,faults,exact.components[at].fault_mask,random,options);
            check(result.valid&&result.mask<counts.size(),"stationarity transition valid");
            check(result.evidence_is_conditional_diagnostic,"conditional-run normalizer not an unbiased evidence claim");
            ++counts[result.mask];
        }
        double largest=0;
        for(const auto& c:exact.components){
            const double p=std::exp(c.log_weight-exact.log_evidence);
            const double observed=double(counts[c.fault_mask])/draws;
            const double difference=std::abs(observed-p);largest=std::max(largest,difference);
            check(difference<8*std::sqrt(p*(1-p)/draws)+1./draws,
                "one-step probability conservation vs exhaustive posterior (not path membership)");
        }
        std::cout<<nlohmann::json{{"case","csmc_probability_conservation"},{"packets",packets},
            {"particles",options.particles},{"resample",resample},{"draws",draws},
            {"maximum_probability_difference",largest},{"exact_fault_probability_one_packet",packets==1?1./52:0.},
            {"empirical_fault_probability_one_packet",packets==1?double(counts[1])/draws:0.},
            {"confidence_qualified",false}}.dump()<<'\n';
    }
}
cl::CollapsedMotionModel build(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,const cl::Node& node,
        unsigned steps,bool correlated){
    auto settings=cl::matchedCandidateSettings(false);
    if(correlated){const auto loading=sc::continuousLoading();check(node.covariance[0][0]>0,"correlated prior variance");
        for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)
            settings.initial_motion_input_cross[i][j]=.35*node.covariance[i][0]/std::sqrt(node.covariance[0][0])*loading[j][0];}
    cl::LatentTrajectory original(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=steps;end+=2){auto plan=sc::plan(end);
        for(size_t k=0;k<plan.slots.size();++k)plan.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
        check(original.declare(plan),"csmc original plan");
        for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"csmc original process");
        for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"csmc original factors");}
    return cl::CollapsedMotionModel(original);
}
}
int main(){try{
    probabilityContracts();
    size_t models=0,short_bridge=0,long_rejuvenations=0,fixed_lag_negatives=0,frozen_negatives=0;
    bool revised_early=false,fixed_lag_disagrees=false,frozen_blocks_revision=false,hidden_domain=false;
    sc::Random rng{0xC5C40119A11CE501ULL};
    // Short-prefix bridge (≤4 packets): CSMC lands in exhaustive bank.
    for(unsigned steps:{4U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})
    for(bool overlap:{false,true})for(bool correlated:{false,true}){
        auto fixture=sc::generate(steps,991001,profile);
        if(overlap)for(size_t i=1;i<fixture.records.size();++i)fixture.records[i].packet.start_us=sc::time(i-1);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
            const auto collapsed=build(fixture,scenario,node,steps,correlated);check(collapsed.valid(),"csmc model valid");
            const auto& faults=collapsed.model().faultModel();
            std::vector<double> input(collapsed.inputDimension());
            for(size_t j=0;j<input.size();++j)input[j]=.07*std::sin(double(j+3));
            const auto full=collapsed.point(input,false,true);if(!full.valid||full.packets.empty())continue;
            const size_t cap=std::min<size_t>(full.packets.size(),4);
            const auto point=cl::chronologicalPrefixPoint(full,cap);check(point.valid,"short csmc prefix valid");
            const auto bank=cl::exhaustiveChronologicalRbpf(point,faults);check(bank.valid,"exhaustive oracle for csmc bridge");
            auto exact=cl::sampleChronologicalLabelsExact(point,faults,rng);check(exact.valid,"exact reference for csmc");
            cl::ChronologicalCsmcOptions opt;opt.particles=48;opt.mode=cl::ChronologicalCsmcMode::ConditionalAncestor;
            auto rejuvenated=cl::chronologicalConditionalSmc(point,faults,exact.mask,rng,opt);
            check(rejuvenated.valid,"short-prefix chronological CSMC completes");
            check(rejuvenated.used_full_history,"short-prefix CSMC scores the full history");
            check(cl::chronologicalCsmcMaskInExhaustiveBank(bank,rejuvenated.mask,rejuvenated.component),
                "CSMC ancestor path rebuild matches exhaustive bank component");
            // Fixed-lag negative on the same short prefix.
            cl::ChronologicalCsmcOptions lag_opt=opt;lag_opt.mode=cl::ChronologicalCsmcMode::FixedLagLikelihood;
            lag_opt.lag=1;
            auto lagged=cl::chronologicalConditionalSmc(point,faults,exact.mask,rng,lag_opt);
            check(lagged.valid,"fixed-lag CSMC control completes");
            check(!lagged.used_full_history,"fixed-lag control does not claim full-history scoring");
            if(point.packets.size()>=2){
                fixed_lag_disagrees=fixed_lag_disagrees||
                    std::abs(lagged.log_evidence_estimate-bank.log_evidence)>1e-3||
                    !cl::chronologicalCsmcMaskInExhaustiveBank(bank,lagged.mask,lagged.component,1e-4);
                ++fixed_lag_negatives;
            }
            // Frozen-early negative: early bit locked to reference.
            if(point.packets.size()>=2){
                double p1=-INFINITY,p0=-INFINITY;
                for(const auto& c:bank.components){
                    if(c.fault_mask&1)p1=cl::LatentTrajectory::logAdd(p1,c.log_weight);
                    else p0=cl::LatentTrajectory::logAdd(p0,c.log_weight);}
                const double pf=std::exp(p1-bank.log_evidence);
                if(pf>1e-3&&pf<1-1e-3){
                    cl::ChronologicalCsmcOptions fr=opt;fr.mode=cl::ChronologicalCsmcMode::FrozenEarlyReference;fr.frozen_early=1;
                    const uint64_t seed=pf>=.5?1ULL:0ULL;
                    auto frozen=cl::chronologicalConditionalSmc(point,faults,seed,rng,fr);
                    check(frozen.valid,"frozen-early CSMC control completes");
                    check(((frozen.mask^seed)&1ULL)==0,"frozen-early CSMC never revises bit 0");
                    frozen_blocks_revision=true;++frozen_negatives;
                }
            }
            if(!hidden_domain)hidden_domain=cl::chronologicalCsmcRejectsHiddenDomainSkip(point,faults);
            ++short_bridge;++models;}}
    // Beyond exhaustive (8-step / up to 8 packets): CSMC must complete and may revise early bits.
    for(unsigned steps:{8U})for(auto profile:{sc::Profile::StochasticDrift})for(bool correlated:{false,true}){
        auto fixture=sc::generate(steps,991007,profile);
        for(const auto& scenario:sc::prior()){
            const auto& node=scenario.conditional_prior[0];
            const auto collapsed=build(fixture,scenario,node,steps,correlated);check(collapsed.valid(),"long csmc model");
            const auto& faults=collapsed.model().faultModel();
            std::vector<double> input(collapsed.inputDimension());
            for(size_t j=0;j<input.size();++j)input[j]=.05*std::cos(double(j+2));
            const auto full=collapsed.point(input,false,true);if(!full.valid||full.packets.size()<5)continue;
            // Cap at 8 packets — beyond exhaustive 16-label banks (2^4) used above.
            const size_t cap=std::min<size_t>(full.packets.size(),8);
            check(cap>4,"long prefix exceeds exhaustive short-prefix bank size");
            const auto point=cl::chronologicalPrefixPoint(full,cap);check(point.valid,"long csmc prefix valid");
            check(point.packets.size()>4,"long csmc prefix not exhaustively enumerated in short gate");
            uint64_t reference=0;
            for(size_t at=0;at<point.packets.size();++at)if(rng.uniform()<faults.probability)reference|=uint64_t(1)<<at;
            cl::ChronologicalCsmcOptions opt;opt.particles=64;opt.mode=cl::ChronologicalCsmcMode::ConditionalAncestor;
            for(unsigned draw=0;draw<6;++draw){
                auto result=cl::chronologicalConditionalSmc(point,faults,reference,rng,opt);
                check(result.valid,"longer-than-exhaustive chronological CSMC completes");
                check(result.used_full_history,"long CSMC uses the same full prefix history");
                check(result.packets==point.packets.size(),"long CSMC packet count matches prefix");
                cl::CollapsedGaussian rebuilt;
                check(cl::chronologicalRecursion(point,faults,result.mask,rebuilt),"long CSMC mask rebuilds on full history");
                check(std::abs(rebuilt.log_weight-result.component.log_weight)<1e-10,"ancestor rebuild is self-consistent");
                for(size_t i=0;i<15;++i)check(std::abs(rebuilt.mean[i]-result.component.mean[i])<1e-9,"long CSMC mean self-consistent");
                revised_early=revised_early||result.revised_early_reference;
                // Fixed-lag negative disagrees with full-history rebuild identity on evidence estimate.
                cl::ChronologicalCsmcOptions lag=opt;lag.mode=cl::ChronologicalCsmcMode::FixedLagLikelihood;lag.lag=2;
                auto lagged=cl::chronologicalConditionalSmc(point,faults,reference,rng,lag);
                check(lagged.valid&&!lagged.used_full_history,"long fixed-lag negative completes");
                fixed_lag_disagrees=fixed_lag_disagrees||
                    std::abs(lagged.log_evidence_estimate-result.log_evidence_estimate)>1e-6;
                ++long_rejuvenations;++fixed_lag_negatives;
            }
            ++models;}}
    check(short_bridge>=8,"short-prefix CSMC exhaustive bridge cohort completed");
    check(long_rejuvenations>=6,"longer-than-exhaustive CSMC cohort completed");
    check(revised_early,"conditional ancestor sampling revised an early reference fault bit");
    check(fixed_lag_disagrees,"fixed-lag likelihood deletion disagrees with full-history CSMC");
    check(frozen_blocks_revision,"frozen-early genealogy control locked the early reference bit");
    check(hidden_domain,"hidden domain skip (out-of-order observe) is rejected");
    check(fixed_lag_negatives>=4&&frozen_negatives>=1,"invariant-law negative cohort completed");
    std::cout<<nlohmann::json{{"case","chronological_conditional_smc_ancestor_rejuvenation"},{"passed",true},
        {"checks",checks},{"models",models},{"short_prefix_exhaustive_bridges",short_bridge},
        {"longer_than_exhaustive_rejuvenations",long_rejuvenations},
        {"fixed_lag_negative_draws",fixed_lag_negatives},{"frozen_early_negative_draws",frozen_negatives},
        {"revised_early_reference",revised_early},{"fixed_lag_deletion_rejected",fixed_lag_disagrees},
        {"frozen_old_fault_rejected",frozen_blocks_revision},{"hidden_domain_skip_rejected",hidden_domain},
        {"accuracy_qualified",false},{"cost_qualified",false},{"worker_integration_qualified",false},
        {"confidence_qualified",false},{"resampling_promoted",false}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<"chronological CSMC algebra failed: "<<e.what()<<'\n';return 1;}}

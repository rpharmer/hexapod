#include "support/relative_navigation_chronological_rbpf.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include <iostream>
#include <map>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
// Independent dense prefix Cholesky oracle (same construction as the
// chronological-recursion contracts). Not the sequential RBPF implementation.
cl::CollapsedGaussian densePrefix(const cl::CollapsedMotionPoint& point,const cl::FaultModel& faults,uint64_t mask){
    const size_t n=2*point.packets.size(),rank=point.output_rows[0].size();cl::TrajectorySquare lower(n);std::vector<double> residual(n);
    std::array<std::vector<double>,6> cross;for(auto& row:cross)row.resize(n);double log_prior=0,logdet=0;
    for(size_t i=0;i<point.packets.size();++i){const bool fault=(mask>>i)&1;log_prior+=std::log(fault?faults.probability:1-faults.probability);
        for(size_t axis=0;axis<2;++axis)residual[2*i+axis]=point.packets[i].observed[axis]-point.packets[i].offset[axis];}
    for(size_t i=0;i<n;++i){for(size_t j=0;j<=i;++j){double value=0;for(size_t k=0;k<rank;++k)value+=point.packets[i/2].h[i%2][k]*point.packets[j/2].h[j%2][k];
            if(i/2==j/2)value+=((mask>>(i/2))&1?faults.covariance:point.packets[i/2].camera)[i%2][j%2];
            for(size_t k=0;k<j;++k)value-=lower[i][k]*lower[j][k];
            if(i==j){check(value>0,"dense prefix innovation positive without jitter");lower[i][j]=std::sqrt(value);logdet+=std::log(value);}else lower[i][j]=value/lower[j][j];}
        for(size_t axis=0;axis<6;++axis)for(size_t k=0;k<rank;++k)cross[axis][i]+=point.output_rows[axis][k]*point.packets[i/2].h[i%2][k];}
    for(size_t i=0;i<n;++i){for(size_t j=0;j<i;++j)residual[i]-=lower[i][j]*residual[j];residual[i]/=lower[i][i];
        for(size_t axis=0;axis<6;++axis){for(size_t j=0;j<i;++j)cross[axis][i]-=lower[i][j]*cross[axis][j];cross[axis][i]/=lower[i][i];}}
    double quadratic=0;for(double r:residual)quadratic+=r*r;cl::CollapsedGaussian out;out.mean=point.baseline;out.fault_mask=mask;
    out.log_weight=log_prior-.5*(n*std::log(2*sc::pi)+logdet+quadratic);
    for(size_t axis=0;axis<6;++axis){for(size_t i=0;i<n;++i)out.mean[axis]+=cross[axis][i]*residual[i];
        for(size_t j=0;j<6;++j){for(size_t k=0;k<rank;++k)out.covariance[axis][j]+=point.output_rows[axis][k]*point.output_rows[j][k];
            for(size_t i=0;i<n;++i)out.covariance[axis][j]-=cross[axis][i]*cross[j][i];}}
    return out;
}
void compareComponent(const cl::CollapsedGaussian& a,const cl::CollapsedGaussian& b,const char* why){
    const double tolerance=1e-8+1e-11*std::max(std::abs(a.log_weight),std::abs(b.log_weight));
    check(a.fault_mask==b.fault_mask,"chronological RBPF mask identity");
    check(std::abs(a.log_weight-b.log_weight)<tolerance,why);
    for(size_t i=0;i<15;++i)check(std::abs(a.mean[i]-b.mean[i])<1e-9,"chronological RBPF mean matches dense/oracle");
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)check(std::abs(a.covariance[i][j]-b.covariance[i][j])<1e-10,"chronological RBPF covariance matches dense/oracle");
}
cl::CollapsedMotionModel build(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,const cl::Node& node,unsigned steps,bool correlated){
    auto settings=cl::matchedCandidateSettings(false);
    if(correlated){const auto loading=sc::continuousLoading();check(node.covariance[0][0]>0,"synthetic correlated prior has motion variance");
        for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)settings.initial_motion_input_cross[i][j]=.35*node.covariance[i][0]/std::sqrt(node.covariance[0][0])*loading[j][0];}
    cl::LatentTrajectory original(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=steps;end+=2){auto plan=sc::plan(end);
        for(size_t k=0;k<plan.slots.size();++k)plan.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
        check(original.declare(plan),"chronological RBPF original plan");
        for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"chronological RBPF original process");
        for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"chronological RBPF original factors");}
    return cl::CollapsedMotionModel(original);
}
// Markov-wrong truncation of motion rows. Exhaustive RBPF on the reduced point
// must disagree with the original dense mixture.
bool markovReductionBreaksMixture(const cl::CollapsedMotionPoint& point,const cl::FaultModel& faults){
    if(point.packets.empty()||point.packets.size()>4||point.output_rows[0].size()<4)return false;
    cl::CollapsedMotionPoint reduced=point;const size_t rank=4;
    for(size_t a=0;a<6;++a){reduced.output_rows[a].assign(rank,0);for(size_t k=0;k<rank;++k)reduced.output_rows[a][k]=point.output_rows[a][k];}
    for(size_t p=0;p<reduced.packets.size();++p)for(size_t a=0;a<2;++a){reduced.packets[p].h[a].assign(rank,0);
        for(size_t k=0;k<rank;++k)reduced.packets[p].h[a][k]=point.packets[p].h[a][k];}
    const size_t n=6+2*reduced.packets.size();reduced.joint_mean.assign(reduced.baseline.begin(),reduced.baseline.begin()+6);
    for(const auto& packet:reduced.packets)for(size_t a=0;a<2;++a)reduced.joint_mean.push_back(packet.offset[a]);
    reduced.joint_covariance=cl::TrajectorySquare(n);
    std::vector<std::vector<double>> rows(reduced.output_rows.begin(),reduced.output_rows.end());
    for(const auto& packet:reduced.packets)for(size_t a=0;a<2;++a)rows.push_back(packet.h[a]);
    for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double value=0;for(size_t k=0;k<rank;++k)value+=rows[i][k]*rows[j][k];reduced.joint_covariance[i][j]=reduced.joint_covariance[j][i]=value;}
    const auto wrong=cl::exhaustiveChronologicalRbpf(reduced,faults);const auto oracle=cl::enumerateMotionFaults(point,faults);
    if(!wrong.valid||!oracle.valid)return false;
    return std::abs(wrong.log_evidence-oracle.log_evidence)>1e-4;
}
}
int main(){try{
    size_t models=0,exhaustive_banks=0,prefix_cuts=0,sampled_particles=0,dense_label_comparisons=0;
    size_t optimal_draws=0,frozen_draws=0;
    bool markov_negative=false,prior_omission_negative=false,disorder_negative=false,frozen_genealogy_negative=false;
    sc::Random sample_rng{0xC4010A19C4BFF001ULL};
    for(unsigned steps:{4U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})
    for(bool overlap:{false,true})for(bool correlated:{false,true}){
        auto fixture=sc::generate(steps,990907,profile);
        if(overlap)for(size_t i=1;i<fixture.records.size();++i)fixture.records[i].packet.start_us=sc::time(i-1);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
            const auto collapsed=build(fixture,scenario,node,steps,correlated);check(collapsed.valid(),"collapsed chronological RBPF model valid");
            const auto& faults=collapsed.model().faultModel();
            check(faults.declared&&faults.probability>0&&faults.probability<1&&std::abs(faults.probability-.5)>1e-6,
                "fixture fault prior is interior and not one-half (prior-omission control)");
            std::vector<std::vector<double>> inputs(1,std::vector<double>(collapsed.inputDimension()));
            for(size_t j=0;j<inputs[0].size();++j)inputs[0][j]=.07*std::sin(double(j+1));
            for(unsigned draw=0;draw<2;++draw){std::vector<double> sampled(collapsed.inputDimension());
                for(double& x:sampled)x=sample_rng.normal();
                inputs.push_back(std::move(sampled));}
            for(const auto& input:inputs){
                const auto full=collapsed.point(input,false,true);
                if(!full.valid||full.packets.empty())continue;
                const size_t cap=std::min<size_t>(full.packets.size(),4);
                const auto point=cl::chronologicalPrefixPoint(full,cap);check(point.valid,"short chronological RBPF prefix point valid");
                const auto rbpf=cl::exhaustiveChronologicalRbpf(point,faults);check(rbpf.valid,"exhaustive chronological RBPF bank completes");
                const auto joint=cl::enumerateMotionFaults(point,faults);check(joint.valid,"independent joint fault enumeration completes");
                check(rbpf.components.size()==joint.components.size(),"exhaustive RBPF and joint enumeration same cardinality");
                check(std::abs(rbpf.log_evidence-joint.log_evidence)<1e-8,"exhaustive chronological RBPF evidence matches joint enumeration");
                std::map<uint64_t,cl::CollapsedGaussian> by_mask;
                for(const auto& component:joint.components)by_mask[component.fault_mask]=component;
                double dense_evidence=-INFINITY;
                for(const auto& component:rbpf.components){
                    check(by_mask.count(component.fault_mask)==1,"every RBPF label history appears in joint enumeration");
                    compareComponent(component,by_mask[component.fault_mask],"exhaustive RBPF component matches joint enumeration");
                    const auto dense=densePrefix(point,faults,component.fault_mask);
                    compareComponent(component,dense,"exhaustive RBPF component matches dense prefix oracle");
                    cl::CollapsedGaussian recursive;
                    check(cl::chronologicalRecursion(point,faults,component.fault_mask,recursive),"restart chronological recursion");
                    compareComponent(component,recursive,"incremental RBPF branch matches restart-on-mask recursion");
                    dense_evidence=cl::LatentTrajectory::logAdd(dense_evidence,dense.log_weight);
                    ++dense_label_comparisons;}
                check(std::abs(rbpf.log_evidence-dense_evidence)<1e-8,"exhaustive RBPF evidence matches dense label mixture");
                // Prefix cuts of the incremental bank equal restart-on-prefix mixtures.
                for(size_t cut=1;cut<=point.packets.size();++cut){
                    const auto prefix=cl::chronologicalPrefixPoint(point,cut);check(prefix.valid,"RBPF packet prefix valid");
                    const auto prefix_rbpf=cl::exhaustiveChronologicalRbpf(prefix,faults);
                    const auto prefix_joint=cl::enumerateMotionFaults(prefix,faults);
                    check(prefix_rbpf.valid&&prefix_joint.valid,"prefix exhaustive RBPF/joint complete");
                    check(std::abs(prefix_rbpf.log_evidence-prefix_joint.log_evidence)<1e-8,"prefix exhaustive RBPF matches joint oracle");
                    ++prefix_cuts;}
                const auto omitted=cl::exhaustiveChronologicalRbpfWithoutLabelPrior(point,faults);
                check(omitted.valid,"label-prior omission control completes");
                if(point.packets.size()>=2)prior_omission_negative=prior_omission_negative||
                    std::abs(omitted.log_evidence-joint.log_evidence)>1e-4;
                if(!markov_negative)markov_negative=markovReductionBreaksMixture(point,faults);
                if(!disorder_negative)disorder_negative=cl::disorderedChronologicalRbpfObserveRejected(point,faults);
                // Exact label rejuvenation revises any early bit against the same
                // full short prefix; frozen-prefix genealogy cannot.
                double exact_p0=-INFINITY,exact_p1=-INFINITY;
                for(const auto& component:rbpf.components){
                    if(component.fault_mask&1)exact_p1=cl::LatentTrajectory::logAdd(exact_p1,component.log_weight);
                    else exact_p0=cl::LatentTrajectory::logAdd(exact_p0,component.log_weight);}
                const double exact_p_fault0=std::exp(exact_p1-rbpf.log_evidence);
                for(unsigned draw=0;draw<8;++draw){
                    auto exact=cl::sampleChronologicalLabelsExact(point,faults,sample_rng);
                    check(exact.valid,"exact chronological label rejuvenation completes");
                    check(std::abs(exact.log_weight-rbpf.log_evidence)<1e-8,
                        "exact rejuvenation weight equals exhaustive mixture evidence");
                    check(by_mask.count(exact.mask)==1,"exact rejuvenation path is an exhaustive bank member");
                    compareComponent(exact.component,by_mask[exact.mask],"exact rejuvenation component matches bank");
                    ++optimal_draws;}
                if(point.packets.size()>=2&&exact_p_fault0>1e-3&&exact_p_fault0<1-1e-3){
                    const uint64_t seed=exact_p_fault0>=.5?1ULL:0ULL;
                    unsigned frozen_bit_hits=0;
                    for(unsigned draw=0;draw<12;++draw){
                        auto frozen=cl::sampleChronologicalLabelsFrozenPrefix(point,faults,seed,1,sample_rng);
                        check(frozen.valid,"frozen-prefix genealogy draw completes");
                        check(((frozen.mask^seed)&1ULL)==0,"frozen early fault bit never revised");
                        check(std::abs(frozen.log_weight-rbpf.log_evidence)>1e-4,
                            "frozen conditional mass differs from the unrestricted mixture");
                        frozen_bit_hits+=(frozen.mask&1ULL)?1:0;
                        ++frozen_draws;}
                    frozen_genealogy_negative=frozen_genealogy_negative||
                        (frozen_bit_hits==0||frozen_bit_hits==12);
                }
                ++exhaustive_banks;}
            // Prior-proposal particle: analytic motion at the drawn labels matches oracles.
            for(unsigned draw=0;draw<4;++draw){
                auto sample=cl::sampleChronologicalRbpf(collapsed,sample_rng,false);
                if(!sample.valid){check(sample.particle.domain_zero||!sample.reason.empty(),"unsupported input recorded as domain refusal");continue;}
                check(std::isfinite(sample.particle.log_weight),"sampled chronological RBPF weight finite");
                check(std::abs(sample.particle.log_weight-sample.particle.motion.log_motion_evidence)<1e-14,
                    "prior-label proposal importance weight is motion evidence");
                check(std::abs(sample.component.log_weight-(sample.log_label_proposal+sample.particle.log_weight))<1e-10,
                    "full target weight equals label proposal plus motion evidence");
                const auto point=collapsed.point(sample.particle.input,false,true);check(point.valid,"sampled particle input reconstructs");
                const auto dense=densePrefix(point,faults,sample.particle.mask);
                compareComponent(sample.component,dense,"sampled chronological RBPF matches dense oracle at drawn labels");
                cl::CollapsedGaussian recursive;
                check(cl::chronologicalRecursion(point,faults,sample.particle.mask,recursive),"sampled mask chronological recursion");
                compareComponent(sample.component,recursive,"sampled chronological RBPF matches restart recursion");
                ++sampled_particles;}
            ++models;}}
    check(markov_negative,"Markov row truncation disagrees with the original exhaustive mixture");
    check(prior_omission_negative,"omitting the label prior disagrees with the original-law mixture");
    check(disorder_negative,"out-of-order chronological observe is rejected");
    check(frozen_genealogy_negative,"frozen early-fault genealogy disagrees with interior exact early marginal");
    check(models>=8&&exhaustive_banks>=8&&prefix_cuts>=8&&dense_label_comparisons>=16&&sampled_particles>=4&&
          optimal_draws>=16&&frozen_draws>=12,
        "declared short-prefix chronological RBPF algebra cohort completed");
    std::cout<<nlohmann::json{{"case","chronological_rbpf_short_prefix_algebra"},{"passed",true},{"checks",checks},
        {"models",models},{"exhaustive_banks",exhaustive_banks},{"prefix_cuts",prefix_cuts},
        {"dense_label_comparisons",dense_label_comparisons},{"sampled_particles",sampled_particles},
        {"optimal_label_draws",optimal_draws},{"frozen_prefix_draws",frozen_draws},
        {"markov_reduction_rejected",markov_negative},{"label_prior_omission_rejected",prior_omission_negative},
        {"disordered_observe_rejected",disorder_negative},{"frozen_genealogy_rejected",frozen_genealogy_negative},
        {"accuracy_qualified",false},{"cost_qualified",false},{"worker_integration_qualified",false},
        {"confidence_qualified",false},{"resampling_promoted",false}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<"chronological RBPF algebra failed: "<<e.what()<<'\n';return 1;}}

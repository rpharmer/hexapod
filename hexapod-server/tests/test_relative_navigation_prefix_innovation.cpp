#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_collapsed_motion.hpp"
#include <bit>
#include <iostream>
#include <set>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
bool identical(double a,double b){return std::bit_cast<uint64_t>(a)==std::bit_cast<uint64_t>(b);}
cl::CollapsedMotionModel model(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,
        const cl::Node& node,unsigned steps,bool correlated) {
    auto settings=cl::matchedCandidateSettings(false);
    if(correlated){const auto loading=sc::continuousLoading();check(node.covariance[0][0]>0,"synthetic correlated prior has a nonzero motion variance");
        // Correlate one standardized motion direction with one existing input
        // root, rho=.35. This preserves a PSD joint Gaussian, not diagonal jitter.
        for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)settings.initial_motion_input_cross[i][j]=.35*node.covariance[i][0]/std::sqrt(node.covariance[0][0])*loading[j][0];}
    cl::LatentTrajectory original(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=steps;end+=2){auto plan=sc::plan(end);
        for(size_t k=0;k<plan.slots.size();++k)plan.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
        check(original.declare(plan),"prefix original plan");
        for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"prefix original process");
        for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"prefix original factors");}
    return cl::CollapsedMotionModel(original);
}
cl::CollapsedMotionPoint prefixFactors(cl::CollapsedMotionPoint full,size_t packets){
    full.packets.resize(packets);const size_t n=6+2*packets;full.joint_mean.resize(n);cl::TrajectorySquare covariance(n);
    for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)covariance[i][j]=full.joint_covariance[i][j];
    full.joint_covariance=std::move(covariance);return full;
}
}
int main(){try{size_t cases=0,prefixes=0;bool negative_detected=false;
    for(unsigned steps:{4U,16U,64U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(bool overlap:{false,true})for(bool correlated:{false,true}){
        auto fixture=sc::generate(steps,990901,profile);
        // Synthetic algebra input only; no reference capture or truth is changed.
        if(overlap)for(size_t i=1;i<fixture.records.size();++i)fixture.records[i].packet.start_us=sc::time(i-1);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){const auto full=model(fixture,scenario,node,steps,correlated);check(full.valid(),"full original model valid");
            const auto blocks=full.model().inputInnovationBlocks();check(blocks.size()==steps+1,"explicit initial and process innovation provenance");
            std::vector<double> input(full.inputDimension());for(size_t j=0;j<input.size();++j)input[j]=.07*std::sin(double(j+1));
            const auto original=full.point(input,false,true);check(original.valid,"nonzero original input point valid");
            std::set<unsigned> cuts{2,2*(steps/4),steps-2};cuts.erase(0);
            for(unsigned cut:cuts){if(cut>=steps)continue;const auto prefix=model(fixture,scenario,node,cut,correlated);check(prefix.valid(),"prefix original model valid");
                const auto prefix_blocks=prefix.model().inputInnovationBlocks();check(prefix_blocks.size()==cut+1,"prefix innovation block count");
                const auto split=full.model().gaussianSplit(),short_split=prefix.model().gaussianSplit();
                check(prefix.inputDimension()==blocks[cut].end&&prefix.inputDimension()<full.inputDimension(),"no guessed rank or copied future coordinate in prefix");
                for(size_t j=0;j<prefix.inputDimension();++j){check(split.inputs[j].size()>=short_split.inputs[j].size(),"prefix latent embedding dimension");
                    for(size_t k=0;k<short_split.inputs[j].size();++k)check(identical(split.inputs[j][k],short_split.inputs[j][k]),"prefix Gaussian coordinate map bit identity");
                    for(size_t k=short_split.inputs[j].size();k<split.inputs[j].size();++k)check(split.inputs[j][k]==0,"prefix input has no future process root support");}
                auto changed=input;for(const auto& b:blocks)if(b.frame>cut)for(size_t j=b.begin;j<b.end;++j)changed[j]+=.23*std::cos(double(j+2));
                const auto future=full.point(changed,false,true);check(future.valid,"future-innovation perturbation stays within original domain");
                std::vector<double> small(input.begin(),input.begin()+prefix.inputDimension());const auto past=prefix.point(small,false,true);check(past.valid,"prefix conditional motion point valid");
                const size_t packets=past.packets.size();check(packets<=original.packets.size(),"raw prefix packet count");
                for(size_t at=0;at<packets;++at){check(past.packets[at].sequence==original.packets[at].sequence&&past.packets[at].sequence==future.packets[at].sequence,"packet identity survives full/prefix projection");
                    for(size_t a=0;a<2;++a){check(identical(past.packets[at].offset[a],original.packets[at].offset[a])&&identical(future.packets[at].offset[a],original.packets[at].offset[a]),"future input cannot change a past predicted measurement");
                        check(original.packets[at].h[a]==future.packets[at].h[a],"future input cannot alter past full motion row");
                        for(size_t bt=0;bt<packets;++bt)for(size_t b=0;b<2;++b){const auto i=6+2*at+a,j=6+2*bt+b;
                            check(identical(past.joint_covariance[i][j],original.joint_covariance[i][j])&&identical(future.joint_covariance[i][j],original.joint_covariance[i][j]),"past complete cross-packet covariance is prefix/future invariant");}}}
                const auto embedded=prefixFactors(original,packets);
                for(uint64_t mask:{uint64_t(0),packets==64?UINT64_MAX:(uint64_t(1)<<packets)-1}){cl::MotionPrecision a,b;
                    check(a.rebuild(past,full.model().faultModel(),mask)&&b.rebuild(embedded,full.model().faultModel(),mask),"dense original prefix factors rebuild");
                    check(identical(a.log_likelihood,b.log_likelihood),"prefix/full conditional log evidence bit identity");}
                if(packets){auto wrong=small;wrong[0]+=.31;const auto perturbed=prefix.point(wrong,false,true);
                    if(perturbed.valid)for(size_t a=0;a<2;++a)negative_detected=negative_detected||std::abs(perturbed.packets[0].offset[a]-past.packets[0].offset[a])>1e-12||perturbed.packets[0].h[a]!=past.packets[0].h[a];}
                ++prefixes;}
            ++cases;}}
    check(negative_detected,"changing an actual past innovation is detected, not treated as future-independent");
    std::cout<<nlohmann::json{{"case","original_prefix_innovation_algebra"},{"passed",true},{"checks",checks},{"models",cases},{"prefixes",prefixes},
        {"overlapping_and_nonoverlapping_exposures",true},{"correlated_and_independent_initial_priors",true},
        {"chronological_particle_filter_implemented",false},{"domain_factorization_qualified",false},{"confidence_qualified",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"prefix innovation algebra failed: "<<e.what()<<'\n';return 1;}}

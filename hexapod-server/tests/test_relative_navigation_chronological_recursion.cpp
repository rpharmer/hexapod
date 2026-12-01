#include "support/relative_navigation_chronological_recursion.hpp"
#include "support/relative_navigation_matched_candidate.hpp"
#include "support/relative_navigation_retrospective_faults.hpp"
#include <iostream>

namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
namespace {
size_t checks{};void check(bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);}
// Independent batch Cholesky on the selected packet prefix. No sequential
// Joseph recursion from the implementation under test is reused.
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
void compare(const cl::CollapsedGaussian& a,const cl::CollapsedGaussian& b,const char* why){
    const double tolerance=1e-8+1e-11*std::max(std::abs(a.log_weight),std::abs(b.log_weight));
    check(std::abs(a.log_weight-b.log_weight)<tolerance,why);
    for(size_t i=0;i<15;++i)check(std::abs(a.mean[i]-b.mean[i])<1e-9,"chronological mean matches dense prefix oracle");
    for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)check(std::abs(a.covariance[i][j]-b.covariance[i][j])<1e-10,"chronological covariance matches dense prefix oracle");
}
cl::CollapsedMotionModel build(const sc::Fixture& fixture,const cl::SharedInputScenario& scenario,const cl::Node& node,unsigned steps,bool correlated){
    auto settings=cl::matchedCandidateSettings(false);
    if(correlated){const auto loading=sc::continuousLoading();check(node.covariance[0][0]>0,"synthetic correlated prior has motion variance");
        for(size_t i=0;i<4;++i)for(size_t j=0;j<6;++j)settings.initial_motion_input_cross[i][j]=.35*node.covariance[i][0]/std::sqrt(node.covariance[0][0])*loading[j][0];}
    cl::LatentTrajectory original(settings,scenario,node,sc::nominal(0));
    for(unsigned end=2;end<=steps;end+=2){auto plan=sc::plan(end);
        for(size_t k=0;k<plan.slots.size();++k)plan.slots[k].start_us=fixture.records[end-2+k].packet.start_us;
        check(original.declare(plan),"chronological original plan");
        for(unsigned i=end-1;i<=end;++i)check(original.predict(sc::nominal(i)),"chronological original process");
        for(unsigned i=end-1;i<=end;++i)check(original.update(fixture.records[i-1],sc::time(end)),"chronological original factors");}
    return cl::CollapsedMotionModel(original);
}
// Deliberately Markov-wrong: keep only the final 4 planar motion rows as if
// shared bias/exposure history were disposable. Must break the dense identity.
bool markovReductionBreaks(const cl::CollapsedMotionPoint& point,const cl::FaultModel& faults,uint64_t mask){
    if(point.packets.size()<2||point.output_rows[0].size()<4)return false;
    cl::CollapsedMotionPoint reduced=point;const size_t rank=4;
    for(size_t a=0;a<6;++a){reduced.output_rows[a].assign(rank,0);for(size_t k=0;k<rank;++k)reduced.output_rows[a][k]=point.output_rows[a][k];}
    for(size_t p=0;p<reduced.packets.size();++p)for(size_t a=0;a<2;++a){reduced.packets[p].h[a].assign(rank,0);
        for(size_t k=0;k<rank;++k)reduced.packets[p].h[a][k]=point.packets[p].h[a][k];}
    // Rebuild a false joint from the truncated rows; recursion on it can be
    // internally consistent while disagreeing with the original dense law.
    const size_t n=6+2*reduced.packets.size();reduced.joint_mean.assign(reduced.baseline.begin(),reduced.baseline.begin()+6);
    for(const auto& packet:reduced.packets)for(size_t a=0;a<2;++a)reduced.joint_mean.push_back(packet.offset[a]);
    reduced.joint_covariance=cl::TrajectorySquare(n);
    std::vector<std::vector<double>> rows(reduced.output_rows.begin(),reduced.output_rows.end());
    for(const auto& packet:reduced.packets)for(size_t a=0;a<2;++a)rows.push_back(packet.h[a]);
    for(size_t i=0;i<n;++i)for(size_t j=i;j<n;++j){double value=0;for(size_t k=0;k<rank;++k)value+=rows[i][k]*rows[j][k];reduced.joint_covariance[i][j]=reduced.joint_covariance[j][i]=value;}
    cl::CollapsedGaussian recursive;if(!cl::chronologicalRecursion(reduced,faults,mask,recursive))return false;
    const auto oracle=densePrefix(point,faults,mask);
    return std::abs(recursive.log_weight-oracle.log_weight)>1e-4||std::abs(recursive.mean[0]-oracle.mean[0])>1e-4;
}
}
int main(){try{size_t models=0,prefixes=0,domains=0;bool markov_negative=false,past_innovation_negative=false;
    for(unsigned steps:{4U,16U})for(auto profile:{sc::Profile::StochasticDrift,sc::Profile::StochasticDriftGaps})for(bool overlap:{false,true})for(bool correlated:{false,true}){
        auto fixture=sc::generate(steps,990901,profile);
        if(overlap)for(size_t i=1;i<fixture.records.size();++i)fixture.records[i].packet.start_us=sc::time(i-1);
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior){
            const auto collapsed=build(fixture,scenario,node,steps,correlated);check(collapsed.valid(),"collapsed chronological model valid");
            std::vector<double> input(collapsed.inputDimension());for(size_t j=0;j<input.size();++j)input[j]=.07*std::sin(double(j+1));
            const auto point=collapsed.point(input,false,true);check(point.valid&&!point.packets.empty(),"nonzero fixed-input point supported");
            const auto& faults=collapsed.model().faultModel();
            const std::array<uint64_t,3> masks{0ULL,1ULL,point.packets.size()>=4?5ULL:3ULL};
            for(uint64_t mask:masks){if(point.packets.size()<64&&mask>=(1ULL<<point.packets.size()))continue;
                std::vector<double> prefix_evidence;cl::CollapsedGaussian recursive;
                check(cl::chronologicalRecursion(point,faults,mask,recursive,&prefix_evidence),"chronological recursion completes on original motion coordinates");
                check(prefix_evidence.size()==point.packets.size(),"one incremental evidence per chronological packet");
                const auto oracle=densePrefix(point,faults,mask);compare(recursive,oracle,"full-history chronological evidence matches dense batch");
                cl::MotionPrecision precision;check(precision.rebuild(point,faults,mask,true),"ordered dense precision rebuild");
                double prior=0;for(size_t i=0;i<point.packets.size();++i)prior+=std::log(((mask>>i)&1)?faults.probability:1-faults.probability);
                check(std::abs(recursive.log_weight-(prior+precision.log_likelihood))<1e-8,"chronological total agrees with ordered MotionPrecision plus label prior");
                for(size_t cut=1;cut<=point.packets.size();++cut){const auto prefix=cl::chronologicalPrefixPoint(point,cut);check(prefix.valid,"packet prefix point valid");
                    cl::CollapsedGaussian prefix_recursive,prefix_oracle;std::vector<double> ignored;
                    uint64_t prefix_mask=mask&((cut>=64)?~0ULL:((1ULL<<cut)-1));
                    check(cl::chronologicalRecursion(prefix,faults,prefix_mask,prefix_recursive),"prefix chronological recursion");
                    prefix_oracle=densePrefix(prefix,faults,prefix_mask);compare(prefix_recursive,prefix_oracle,"prefix chronological evidence matches dense prefix oracle");
                    check(std::abs(prefix_evidence[cut-1]-prefix_recursive.log_weight)<1e-8,"incremental chronological evidence equals restart-on-prefix");
                    ++prefixes;}
                if(!markov_negative)markov_negative=markovReductionBreaks(point,faults,mask);}
            // Domain factorization uses inputInnovationBlocks provenance, not a
            // guessed latent layout or exported physical moments.
            const auto& latent=collapsed.model();const auto blocks=latent.inputInnovationBlocks();
            check(blocks.size()==steps+1,"innovation provenance covers initial and every process frame");
            std::vector<double> base_full;check(collapsed.expand(input,base_full),"expand fixed input for domain factorization");
            for(size_t cut:{2U,steps/2,steps-2}){if(cut==0||cut>=steps)continue;
                std::vector<double> future(input.size());bool touched=false;
                for(const auto& block:blocks)if(block.frame>cut)for(size_t j=block.begin;j<block.end;++j){future[j]=.19*std::cos(double(j+3));touched=true;}
                if(!touched)continue;
                check(cl::pastDomainIndependentOfFuture(collapsed,input,cut,future),"past domain/path independent of future innovations");
                auto past=input;for(const auto& block:blocks)if(block.frame>0&&block.frame<=cut&&block.begin<block.end){past[block.begin]+=.27;break;}
                std::vector<double> past_full;cl::LatentTrajectory::Evaluation before,after;
                check(collapsed.expand(past,past_full)&&latent.evaluate(base_full,before,false),"base path for past-innovation negative control");
                if(latent.evaluate(past_full,after,false))for(size_t i=0;i<=cut&&i<before.path.size()&&i<after.path.size();++i)
                    past_innovation_negative=past_innovation_negative||before.path[i]!=after.path[i];
                ++domains;}
            ++models;}}
    check(markov_negative,"Markov row truncation disagrees with the original dense law");
    check(past_innovation_negative,"past innovation changes are detected by the domain factorization control");
    check(models>=24&&prefixes>=48&&domains>=24,"declared short chronology algebra cohort completed");
    std::cout<<nlohmann::json{{"case","chronological_conditional_recursion_algebra"},{"passed",true},{"checks",checks},{"models",models},
        {"prefix_comparisons",prefixes},{"domain_factorization_checks",domains},{"markov_reduction_rejected",markov_negative},
        {"particle_filter_implemented",false},{"accuracy_qualified",false},{"cost_qualified",false},
        {"worker_integration_qualified",false},{"confidence_qualified",false}}.dump()<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<"chronological recursion algebra failed: "<<e.what()<<'\n';return 1;}}

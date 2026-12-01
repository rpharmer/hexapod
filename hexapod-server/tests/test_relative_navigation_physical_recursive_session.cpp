#include "support/relative_navigation_physical_recursive_session.hpp"
#include "support/relative_navigation_chain_comparison.hpp"
#include <fstream>
#include <iostream>
#include <thread>
namespace cl=test_local::relative_navigation::conditional_likelihood;
namespace sc=test_local::relative_navigation::shared_coverage;
using ExposureKnot=test_local::relative_navigation::ExposureKnot;
using json=nlohmann::json;
namespace {
size_t checks{};void check(bool value,const char* reason){++checks;if(!value)throw std::runtime_error(reason);}
std::vector<cl::TrajectoryRecord> records(const sc::Fixture& f,unsigned end){return {f.records[end-2],f.records[end-1]};}
std::vector<ExposureKnot> knots(unsigned end){return {sc::nominal(end-1),sc::nominal(end)};}
cl::PhysicalRecursiveSession begin(bool block_algebra=false,bool split_height=false){cl::PhysicalRecursiveSession s;const auto p=sc::plan(2);
    check(s.start(sc::prior(),sc::nominal(0),{p.epoch,p.stream,p.calibration_revision},false,block_algebra,split_height),"persistent six-node start");return s;}
void equal(const cl::PhysicalNodeResult& a,const cl::PhysicalNodeResult& b){
    check(a.parts.size()==b.parts.size()&&a.predictions==b.predictions&&a.raw_updates==b.raw_updates&&a.missing_updates==b.missing_updates&&a.merges==b.merges,"persistent work equals the one-pass prefix, not prefix replay");
    check(std::abs(a.log_evidence-b.log_evidence)<1e-10,"persistent node evidence equals cold-prefix evidence");
    for(size_t i=0;i<a.parts.size();++i){const auto& x=a.parts[i];const auto& y=b.parts[i];
        check(x.recent_mask==y.recent_mask&&x.nuisance_cell==y.nuisance_cell&&x.state.acquisition_stamps==y.state.acquisition_stamps,"component lineage and separator agree");
        check(std::abs(x.log_weight-y.log_weight)<1e-10&&x.state.mean.size()==y.state.mean.size(),"component mass and dimension agree");
        for(size_t j=0;j<x.state.mean.size();++j){check(std::abs(x.state.mean[j]-y.state.mean[j])<1e-10,"persistent mean parity");
            for(size_t k=0;k<x.state.mean.size();++k)check(std::abs(x.state.covariance[j][k]-y.state.covariance[j][k])<1e-10,"persistent full covariance parity");}}
}
void parity(sc::Profile profile,bool block_algebra,bool split_height=false){const auto f=sc::generate(8,991031,profile);auto session=begin(block_algebra,split_height);
    for(unsigned end=2;end<=8;end+=2){const auto update=session.admit(sc::plan(end),knots(end),records(f,end),sc::time(end));
        check(update.committed&&update.committed_windows==end/2,"one new window committed");
        check(update.retained_components<=(split_height?288:96)&&update.maximum_state_dimension<=78,"physical storage bounded independently of prefix");
        auto prefix=f;prefix.records.resize(end);size_t index=0;
        for(const auto& scenario:sc::prior())for(const auto& node:scenario.conditional_prior)
            equal(session.nodes()[index++],cl::estimatePhysicalGaussianNode(prefix,scenario,node,false,nullptr,split_height));}
    std::this_thread::sleep_for(std::chrono::milliseconds(55));
    check(!session.publication().publishable,"expired output withheld after an actual publication delay");
}
void splitContracts(){const auto original=begin(),split=begin(true,true);
    for(size_t node=0;node<6;++node){const auto& prior=original.nodes()[node].parts.front();const auto& cells=split.nodes()[node].parts;
        check(cells.size()==3,"fixed height rule keeps three positive cells per model node");
        const size_t n=prior.state.mean.size();std::vector<double> mean(n);cl::TrajectorySquare covariance(n);double mass=0;
        for(const auto& part:cells){const double w=std::exp(part.log_weight);check(w>0,"no nuisance cell mass dropped");mass+=w;
            for(size_t i=0;i<n;++i)mean[i]+=w*part.state.mean[i];}
        check(std::abs(mass-1)<1e-14,"split mass reconstructs original prior mass");
        for(const auto& part:cells)for(size_t i=0;i<n;++i)for(size_t j=0;j<n;++j)
            covariance[i][j]+=std::exp(part.log_weight)*(part.state.covariance[i][j]+(part.state.mean[i]-mean[i])*(part.state.mean[j]-mean[j]));
        for(size_t i=0;i<n;++i){check(std::abs(mean[i]-prior.state.mean[i])<1e-14,"split preserves physical prior mean");
            for(size_t j=0;j<n;++j)check(std::abs(covariance[i][j]-prior.state.covariance[i][j])<1e-14,"split preserves all prior cross-covariance");}
        const double sd=std::sqrt(prior.state.covariance[8][8]);std::array<double,7> moments{};
        for(const auto& part:cells){const double m=(part.state.mean[8]-prior.state.mean[8])/sd,v=part.state.covariance[8][8]/(sd*sd);
            std::array<double,7> normal{1,m};for(size_t k=2;k<7;++k)normal[k]=m*normal[k-1]+(k-1)*v*normal[k-2];
            for(size_t k=0;k<7;++k)moments[k]+=std::exp(part.log_weight)*normal[k];}
        const std::array<double,6> expected{1,0,1,0,3,0};
        for(size_t k=0;k<6;++k)check(std::abs(moments[k]-expected[k])<1e-12,"height split preserves moments through degree five");
        check(std::abs(moments[6]-14.25)<1e-10,"sixth moment differs from Gaussian 15: approximation is explicit");
        cl::PhysicalGaussianPart merged;check(!cl::mergePhysicalParts(cells,merged),"nuisance cells cannot be erased by a recent-mask merge");
        auto deterministic=prior;for(size_t j=0;j<n;++j)deterministic.state.covariance[8][j]=deterministic.state.covariance[j][8]=0;
        std::vector<cl::PhysicalGaussianPart> unchanged;check(cl::splitPhysicalHeight(deterministic,unchanged)&&unchanged.size()==1,"deterministic height does not manufacture uncertainty");}
}
void admission(){const auto f=sc::generate(6,991031,sc::Profile::StochasticDrift);auto session=begin();
    check(!session.publication().publishable,"no prior-only output publication");
    check(session.admit(sc::plan(2),knots(2),records(f,2),sc::time(2)).committed,"initial window accepted");
    const auto before=session.nodes();
    auto expect_reject=[&](const cl::CapturePlan& p,const std::vector<ExposureKnot>& k,const std::vector<cl::TrajectoryRecord>& r,uint64_t host){
        check(!session.admit(p,k,r,host).committed&&session.committedWindows()==1,"bad window rejected without commit");
        check(!session.publication().publishable,"failed admission cannot publish the old boundary as a fresh result");
        for(size_t i=0;i<before.size();++i)equal(session.nodes()[i],before[i]);};
    expect_reject(sc::plan(2),knots(2),records(f,2),sc::time(2));
    auto plan=sc::plan(4);++plan.epoch;expect_reject(plan,knots(4),records(f,4),sc::time(4));
    plan=sc::plan(4);++plan.calibration_revision;expect_reject(plan,knots(4),records(f,4),sc::time(4));
    auto r=records(f,4);r.front().packet.mean_rate[0]=NAN;expect_reject(sc::plan(4),knots(4),r,sc::time(4));
    r=records(f,4);r.back().packet.sequence++;expect_reject(sc::plan(4),knots(4),r,sc::time(4));
    r=records(f,4);r.back().evidence=cl::Evidence::ExogenousMissing;r.back().exogenous_missing_qualified=false;
    expect_reject(sc::plan(4),knots(4),r,sc::time(4)); // Failure after a valid first update: all-node atomicity.
    auto k=knots(4);k.back().height_m=.01;expect_reject(sc::plan(4),k,records(f,4),sc::time(4));
    check(session.admit(sc::plan(4),knots(4),records(f,4),sc::time(4)).committed,"rejected window did not consume evidence");
    std::this_thread::sleep_for(std::chrono::milliseconds(55));const auto expired=session.publication();
    check(!expired.publishable&&!expired.posterior.computed&&expired.acquisition_age_seconds>.05,"publication includes elapsed processing and waiting, not just packet age at admission");
    check(session.admit(sc::plan(6),knots(6),records(f,6),sc::time(6)).committed,"numerical bank recovers after a publication deadline miss");
    const auto output=session.publication();
    check(output.publishable==(output.acquisition_age_seconds<=.05),"actual publication guard retains the 50 ms bound");
    check(!output.confidence_qualified&&!output.control_qualified,"timeliness never grants estimator authority");
    auto stale=begin();check(stale.admit(sc::plan(2),knots(2),records(f,2),sc::time(2)).committed,"stale-window control initialized");
    check(!stale.admit(sc::plan(4),knots(4),records(f,4),sc::time(4)+51000).committed,"stale admission rejected");
    check(!stale.admit(sc::plan(4),knots(4),records(f,4),sc::time(4)).committed&&!stale.publication().publishable,
        "a rejected future host time cannot be rolled back to publish stale evidence");
}
json benchmark(const json& source,bool block_algebra,bool split_height){const auto f=cl::matchedCandidateFixture(source);const auto reference=cl::validatedCollapsedRecords(source);
    check(f.records.size()==4||f.records.size()==8||f.records.size()==16,"development inputs only");auto session=begin(block_algebra,split_height);json windows=json::array();
    unsigned withheld=0;cl::PhysicalRecursiveSession::Publication latest;
    for(unsigned end=2;end<=f.records.size();end+=2){const auto update=session.admit(sc::plan(end),knots(end),records(f,end),sc::time(end));
        check(update.committed,"benchmark window numerically committed");latest=session.publication();if(!latest.publishable)++withheld;
        windows.push_back({{"end_frame",end},{"processing_seconds",update.processing_seconds},{"publication_age_seconds",latest.acquisition_age_seconds},
            {"raw_age_at_admission_seconds",latest.raw_age_at_admission_seconds},{"admission_to_publication_seconds",latest.admission_to_publication_seconds},
            {"publishable",latest.publishable},{"retained_components",update.retained_components},{"maximum_state_dimension",update.maximum_state_dimension}});}
    // Score the numerical bank separately even when a deadline withholds output.
    // A cold replay is an equality control, never a source of publishable data.
    const auto numerical=cl::estimatePhysicalGaussianSum(f,false,split_height);check(numerical.computed,"cold numerical comparator computes");
    for(size_t i=0;i<numerical.nodes.size();++i)equal(session.nodes()[i],numerical.nodes[i]);
    double mean=0,cdf=0;for(size_t i=0;i<15;++i){const double variance=reference.posterior.covariance[i][i];
        mean=std::max(mean,std::abs(numerical.posterior.mean[i]-reference.posterior.mean[i])/std::sqrt(variance));
        for(bool inclusive:{false,true})cdf=std::max(cdf,std::abs(numerical.posterior.cdf(i,reference.truth[i],inclusive)-reference.posterior.cdf(i,reference.truth[i],inclusive)));}
    return {{"schema_version",1},{"case","persistent_physical_gaussian_sum_v1"},{"windows",windows},{"withheld_windows",withheld},
        {"block_algebra",block_algebra},{"split_height",split_height},{"exact_Gaussian_prior_density_after_split",!split_height},
        {"same_numerical_posterior_as_cold_prefix",true},{"maximum_mean_difference_over_reference_SD",mean},{"maximum_truth_CDF_difference",cdf},
        {"unchanged_mean_CDF_screen_pass",mean<=.25&&cdf<=.05},{"live_worker_qualified",false},{"confidence_qualified",false},{"control_qualified",false},{"held_out_opened",false}};
}
}
int main(int argc,char** argv){try{
    if(argc>=3&&argc<=5&&std::string(argv[1])=="--source"){bool block=false,split=false;
        for(int i=3;i<argc;++i){const std::string flag=argv[i];if(flag=="--block-algebra"){check(!block,"duplicate block flag");block=true;}
            else if(flag=="--split-height"){check(!split,"duplicate split flag");split=true;}else check(false,"unknown replay flag");}
        check(!split||block,"split screen requires explicit block algebra");
        std::ifstream file(argv[2]);check(bool(file),"source readable");std::cout<<benchmark(json::parse(file),block,split).dump()<<'\n';return 0;}
    check(argc==1,"usage: [--source frozen-reference.json [--block-algebra [--split-height]]]");admission();splitContracts();
    for(bool block:{false,true}){parity(sc::Profile::StochasticDrift,block);parity(sc::Profile::StochasticDriftGaps,block);}
    parity(sc::Profile::StochasticDrift,true,true);parity(sc::Profile::StochasticDriftGaps,true,true);
    std::cout<<json{{"case","persistent_physical_session_contracts"},{"checks",checks},{"passed",true},{"authority",false}}.dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<"physical session: "<<e.what()<<'\n';return 1;}}

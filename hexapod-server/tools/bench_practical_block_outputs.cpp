#include "support/practical_block_episode.hpp"
#include "support/practical_tail_development_fixture.hpp"
#include "support/practical_block_calibration_fixture.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>

namespace t=practical_local::tail;
namespace b=t::block;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
double lower(unsigned covered,unsigned n){const double z=1.6448536269514722,p=double(covered)/n;
    return (p+z*z/(2*n)-z*std::sqrt(p*(1-p)/n+z*z/(4*n*n)))/(1+z*z/n);}
double p95(std::vector<double>& values){if(values.empty())throw std::runtime_error("empty error series");std::sort(values.begin(),values.end());return values[size_t(std::ceil(.95*values.size()))-1];}
t::OutputRegions calibrate(const t::Density& shape){
    std::array<t::OutputRegions,3> groups;
    for(unsigned r=0;r<3;++r){std::vector<t::OutputScores> samples;samples.reserve(2048);
        for(unsigned k=0;k<2048;++k)samples.push_back(b::episode(r,15800000000ULL+r*10000+k,shape,nullptr,true).score);
        groups[r]=t::OutputRegions::fit(shape,samples,b::context(),r+1);
        if(!groups[r].available()||groups[r].rank()!=1947)throw std::runtime_error("calibration group unavailable");
        std::cout<<std::setprecision(17)<<"{\"role\":\"block_calibration\",\"group\":"<<r<<",\"runs\":2048,\"rank\":1947,\"thresholds\":["
            <<groups[r].thresholds()[0]<<','<<groups[r].thresholds()[1]<<','<<groups[r].thresholds()[2]<<"],\"control_authority\":false}"<<std::endl;
    }
    const auto all=t::OutputRegions::envelope(groups);if(!all.available())throw std::runtime_error("fixed envelope incomplete");
    std::cout<<std::setprecision(17)<<"{\"role\":\"block_fixed_envelope\",\"groups\":3,\"records_per_group\":2048,\"thresholds\":["
        <<all.thresholds()[0]<<','<<all.thresholds()[1]<<','<<all.thresholds()[2]<<"],\"runtime_profile_selection\":false,\"control_authority\":false}"<<std::endl;return all;
}
bool evaluate(unsigned r,const t::Density& shape,const t::OutputRegions& region,uint64_t base){
    const auto started=now();std::array<unsigned,3> covered{};std::array<std::array<unsigned,3>,6> bin_covered{};std::array<unsigned,6> bin_count{};
    uint64_t queries=0,available=0,region_available=0,rejected_extent=0;double hs=0,vs=0;std::vector<double> he,ve;std::array<double,6> extent{};
    for(unsigned k=0;k<1000;++k){const uint64_t seed=base+r*10000+k;const auto result=b::episode(r,seed,shape,&region);
        const auto view=t::describeRegions(result.selected,region,shape,b::context(),result.selected_host);const size_t bin=(b::selectedTick(seed)-400)*6/5601;++bin_count[bin];
        for(size_t q=0;q<3;++q){const bool in=view.available&&result.score.values[q]<=region.thresholds()[q];covered[q]+=in;bin_covered[bin][q]+=in;}
        queries+=result.queries;available+=result.available;region_available+=result.region_available;rejected_extent+=result.extent_rejections;
        hs+=result.height_squared;vs+=result.velocity_squared;he.insert(he.end(),result.height_errors.begin(),result.height_errors.end());ve.insert(ve.end(),result.velocity_errors.begin(),result.velocity_errors.end());
        for(size_t q=0;q<6;++q)extent[q]=std::max(extent[q],result.max_extent[q]);
    }
    const double hr=std::sqrt(hs/available),vr=std::sqrt(vs/available),hp=p95(he),vp=p95(ve),av=double(available)/queries,ra=double(region_available)/queries;
    const bool pass=hr<=.01&&hp<=.02&&vr<=.03&&vp<=.06&&av>=.95&&ra>=.95&&lower(covered[0],1000)>=.90&&lower(covered[1],1000)>=.90&&lower(covered[2],1000)>=.90;
    std::cout<<std::setprecision(17)<<"{\"role\":\"all_output_block_evaluation\",\"regime\":"<<r<<",\"trials\":1000,\"covered\":["<<covered[0]<<','<<covered[1]<<','<<covered[2]
        <<"],\"coverage_lower\":["<<lower(covered[0],1000)<<','<<lower(covered[1],1000)<<','<<lower(covered[2],1000)
        <<"],\"height_rmse_m\":"<<hr<<",\"height_p95_m\":"<<hp<<",\"velocity_rmse_mps\":"<<vr<<",\"velocity_p95_mps\":"<<vp
        <<",\"point_availability\":"<<av<<",\"region_availability\":"<<ra<<",\"queries\":"<<queries<<",\"extent_rejections\":"<<rejected_extent<<",\"max_half_widths\":[";
    for(size_t q=0;q<6;++q){if(q)std::cout<<',';std::cout<<extent[q];}std::cout<<"],\"time_bins\":[";
    for(size_t q=0;q<6;++q){if(q)std::cout<<',';std::cout<<"{\"count\":"<<bin_count[q]<<",\"covered\":["<<bin_covered[q][0]<<','<<bin_covered[q][1]<<','<<bin_covered[q][2]<<"]}";}
    std::cout<<"],\"elapsed_us\":"<<now()-started<<",\"metric_gates_passed\":"<<(pass?"true":"false")
        <<",\"point_covariance_and_hard_limits_unchanged\":true,\"native_or_conditional_or_path_coverage_claimed\":false,\"software_admission_passed\":false,\"uncertainty_qualified\":false,\"control_authority\":false}"<<std::endl;
    return pass;
}
bool selfTest(const t::Density& shape){
    if(!b::prepared(shape).available())throw std::runtime_error("prepared real quantile record unavailable");
    std::array<t::OutputRegions,3> groups;
    for(unsigned r=0;r<3;++r){const uint64_t seed=19190000000ULL+r;
        const auto first=b::episode(r,seed,shape,nullptr,true),second=b::episode(r,seed,shape);
        if(first.score.values!=second.score.values||first.selected.mean!=second.selected.mean||first.selected.covariance!=second.selected.covariance||second.available!=second.queries)
            throw std::runtime_error("causal prefix/full replay differs");
        std::vector<t::OutputScores> sample(20,first.score);groups[r]=t::OutputRegions::fit(shape,sample,b::context(),r+1);
    }
    const auto envelope=t::OutputRegions::envelope(groups);if(!envelope.available())throw std::runtime_error("mechanical envelope failed");
    std::cout<<"practical_block_episode_replay profiles=3 prefix_equals_full=true point_available=true statistical_admission_scored=false reference_signature="<<shape.signature()<<"\n";return true;
}
}
int main(int argc,char** argv){
    if(argc!=2||(std::string_view(argv[1])!="--run-development"&&std::string_view(argv[1])!="--self-test"&&std::string_view(argv[1])!="--score-frozen")){
        std::cerr<<"Explicit offline development or mechanical self-test flag required. No hardware or old holdout access.\n";return 2;}
    try{const auto mapped=t::mapExposure(t::development::fixture());const t::Density reference(mapped.law);const auto law=t::standardizedLaw(reference);
        if(!law)throw std::runtime_error("reference law unavailable");const t::Density shape(*law);
        if(!shape.valid()||shape.storedComponents()!=32768)throw std::runtime_error("complete reference identity unavailable");
        if(std::string_view(argv[1])=="--self-test")return selfTest(shape)?0:1;
        const bool frozen=std::string_view(argv[1])=="--score-frozen";
        const auto region=frozen?b::prepared(shape):calibrate(shape);
        if(frozen){
            for(size_t k=0;k<3;++k)std::cout<<std::setprecision(17)<<"{\"role\":\"block_calibration\",\"group\":"<<k
                <<",\"runs\":2048,\"rank\":1947,\"prepared_quantiles\":true,\"thresholds\":["<<b::kCalibrationQuantiles[k][0]<<','
                <<b::kCalibrationQuantiles[k][1]<<','<<b::kCalibrationQuantiles[k][2]<<"],\"control_authority\":false}"<<std::endl;
            std::cout<<std::setprecision(17)<<"{\"role\":\"block_fixed_envelope\",\"groups\":3,\"records_per_group\":2048,\"thresholds\":["
                <<region.thresholds()[0]<<','<<region.thresholds()[1]<<','<<region.thresholds()[2]
                <<"],\"model_signature\":"<<shape.signature()<<",\"runtime_profile_selection\":false,\"control_authority\":false}"<<std::endl;
        }
        bool pass=true;for(unsigned r=0;r<3;++r)pass=evaluate(r,shape,region,frozen?17800000000ULL:16800000000ULL)&&pass;
        std::cout<<"{\"all_metric_gates_passed\":"<<(pass?"true":"false")<<",\"software_admission_passed\":false,\"control_authority\":false}\n";return pass?0:1;
    }catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}
}

#include "support/practical_tail_development_fixture.hpp"
#include <chrono>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string_view>

namespace t=practical_local::tail;
namespace b=practical_local::body_flow;
namespace j=practical_local::joint;
namespace {
uint64_t now(){return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());}
struct Draw {t::Vector nonlinear{},linear{};};
Draw draw(const b::Bundle& input,const t::ExposureMapping& mapping,bool heavy,std::mt19937_64& rng,std::normal_distribution<double>& normal){
    j::InputVector latent{},error{};
    for(double& value:latent){value=normal(rng);if(heavy){const double u=(double(rng()>>11)+.5)*0x1p-53;value*=u<.05?std::sqrt(15.25):.5;}}
    for(size_t i=0;i<j::kInputs;++i)for(size_t k=0;k<=i;++k)error[i]+=mapping.input_factor[i][k]*latent[k];
    auto perturbed=input;for(size_t i=0;i<j::kInputs;++i){if(i==b::RelativeHeading)perturbed.segments[0].offset[3]+=error[i];else perturbed.mean[i]+=error[i];}
    const auto projected=b::project(perturbed);
    if(!projected.value.valid||!projected.available)throw std::runtime_error("development draw unavailable: no discard/redraw allowed");
    Draw result;
    for(size_t i=0;i<3;++i){result.nonlinear[i]=projected.value.mean[i]-mapping.nominal.mean[i];
        for(size_t k=0;k<mapping.law.count;++k)result.linear[i]+=mapping.law.columns[k][i]*latent[mapping.latent_indices[k]];}
    return result;
}
double score(const t::Density& density,t::Vector error){const auto value=density.logDensity(error);if(!value)throw std::runtime_error("density unavailable");return -*value;}
uint64_t p99(std::vector<uint64_t> values){std::sort(values.begin(),values.end());return values[size_t(std::ceil(.99*values.size()))-1];}
bool run(bool heavy){
    const auto input=t::development::fixture();const auto mapping=t::mapExposure(input);
    if(!mapping.valid)throw std::runtime_error(mapping.reason);
    auto law=mapping.law;if(!heavy)law.small_variance=law.large_variance=1;
    const auto begin=now();const t::Density density(law);const auto built=now();if(!density.valid())throw std::runtime_error(density.reason());
    j::Covariance inverse{};if(!j::inverse(mapping.nominal.covariance,inverse))throw std::runtime_error("nominal inverse unavailable");
    std::mt19937_64 calibration_rng(6333399040ULL+unsigned(heavy)),evaluation_rng(7407140864ULL+unsigned(heavy));
    std::normal_distribution<double> calibration_normal,evaluation_normal;std::vector<double> scores;scores.reserve(2048);
    for(unsigned k=0;k<2048;++k)scores.push_back(score(density,draw(input,mapping,heavy,calibration_rng,calibration_normal).nonlinear));
    const t::CalibrationContext context{0x5441494c3139,heavy?2ULL:1ULL,1,true};const auto region=t::calibrate(density,scores,context);
    if(!region.available)throw std::runtime_error(region.reason);
    unsigned gaussian_count=0,tail_count=0,linear_count=0,tail_only=0,gaussian_only=0,shifted_count=0;
    std::vector<uint64_t> cost;cost.reserve(4096);
    for(unsigned k=0;k<4096;++k){const auto sample=draw(input,mapping,heavy,evaluation_rng,evaluation_normal);
        double q=0;for(size_t i=0;i<3;++i)for(size_t z=0;z<3;++z)q+=sample.nonlinear[i]*inverse[i][z]*sample.nonlinear[z];
        const bool original=q<=7.814727903251179;
        const auto start=now();const auto included=region.contains(density,sample.nonlinear,context);cost.push_back(now()-start);
        const auto linear=region.contains(density,sample.linear,context);
        auto shifted=sample.nonlinear;shifted[1]+=.05;const auto biased=region.contains(density,shifted,context);
        if(!included||!linear||!biased)throw std::runtime_error("evaluation context or numeric failure");
        gaussian_count+=original;tail_count+=*included;linear_count+=*linear;shifted_count+=*biased;
        tail_only+=*included&&!original;gaussian_only+=original&&!*included;
    }
    const double coverage=double(tail_count)/4096;
    std::cout<<"{\"role\":\"offline_tail_density_development\",\"law\":\""<<(heavy?"independent_mixture":"gaussian")
        <<"\",\"factors\":"<<law.count<<",\"logical_branches\":"<<density.logicalBranches()<<",\"stored_components\":"<<density.storedComponents()
        <<",\"weight_sum\":"<<density.weightSum()<<",\"storage_bytes\":"<<density.storageBytes()<<",\"build_us\":"<<built-begin
        <<",\"calibration_samples\":2048,\"calibration_rank\":"<<region.rank<<",\"evaluation_samples\":4096,\"original_gaussian_coverage\":"<<double(gaussian_count)/4096
        <<",\"new_density_region_coverage\":"<<coverage<<",\"linear_density_region_coverage\":"<<double(linear_count)/4096
        <<",\"density_only\":"<<tail_only<<",\"gaussian_only\":"<<gaussian_only<<",\"shifted_bias_coverage\":"<<double(shifted_count)/4096
        <<",\"single_density_score_p99_us\":"<<p99(cost)<<",\"elapsed_us\":"<<now()-begin
        <<",\"new_region_not_old_interval_repair\":true,\"software_admission_passed\":false,\"uncertainty_qualified\":false,\"control_authority\":false}"<<std::endl;
    return coverage>=.90;
}
}
int main(int argc,char** argv){
    if(argc!=2||std::string_view(argv[1])!="--run-development-reference"){
        std::cerr<<"Explicit offline development flag required. No hardware, held-out histories or runtime selection.\n";return 2;}
    try{bool pass=run(false);pass=run(true)&&pass;return pass?0:1;}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}

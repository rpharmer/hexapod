#pragma once
#include "practical_body_flow.hpp"
#include "practical_tail_density.hpp"

namespace practical_local::tail {
struct ExposureMapping {
    AffineLaw law{};
    joint::InputCovariance input_factor{};
    joint::Observation nominal{};
    std::array<size_t,kMaxFactors> latent_indices{};
    bool valid{};
    const char* reason{"uninitialized"};
};
// Exact declared COMMON-input error law only. The Cauchy bounds used for
// unknown segment dependence are not a generative probability distribution.
// Reject them here instead of silently pretending they are independent draws.
inline ExposureMapping mapExposure(const body_flow::Bundle& input){
    ExposureMapping out;
    if(input.segment_count!=1){out.reason="only_single_common_error_exposure_supported";return out;}
    for(const auto& row:input.segments[0].covariance)for(double x:row)if(x!=0){out.reason="segment_error_law_not_declared";return out;}
    const auto nominal=body_flow::project(input);
    if(!nominal.value.valid||!nominal.available){out.reason="nominal_projection_unavailable";return out;}
    out.nominal=nominal.value;
    for(size_t i=0;i<joint::kInputs;++i)for(size_t k=0;k<=i;++k){
        double x=input.covariance[i][k];for(size_t q=0;q<k;++q)x-=out.input_factor[i][q]*out.input_factor[k][q];
        if(i==k){if(x<0){out.reason="input_factor_invalid";return out;}out.input_factor[i][k]=std::sqrt(x);}
        else if(out.input_factor[k][k])out.input_factor[i][k]=x/out.input_factor[k][k];
        else if(x!=0){out.reason="zero_variance_cross_term";return out;}
    }
    for(size_t k=0;k<joint::kInputs;++k){
        Vector a{};for(size_t i=0;i<3;++i)for(size_t q=0;q<joint::kInputs;++q)a[i]+=out.nominal.jacobian[i][q]*out.input_factor[q][k];
        // Only identically zero output effects can be integrated away. Never
        // threshold small coefficients, compress to output rank or keep top K.
        if(a==Vector{})continue;
        if(out.law.count==kMaxFactors){out.reason="factor_budget_exceeded";return out;}
        out.latent_indices[out.law.count]=k;out.law.columns[out.law.count++]=a;
    }
    if(!out.law.count){out.reason="no_output_error_factors";return out;}
    out.valid=true;out.reason="single_exposure_full_common_factor_law";return out;
}
} // namespace practical_local::tail

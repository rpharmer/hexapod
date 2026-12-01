#include "support/practical_body_flow.hpp"
#include "support/practical_joint_motion_fixture.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

// New development inputs only: not the frozen states/seeds, not admission.
// A single exposure isolates moment propagation from long-history inference.
namespace b=practical_local::body_flow;
namespace j=practical_local::joint;
namespace s=j::synthetic;
namespace {
unsigned checks{};
void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
b::Bundle fixture(){
    s::Parameters settings;settings.segments_straight=1;
    const auto raw=s::packet(50,0,settings);const auto truth=s::truth(51*.02-.0025,0,settings);
    b::Bundle out;out.sequence=1;out.epoch=1;out.exposure_end_us=raw.exposure_end_us;out.segment_count=1;out.segments[0].duration_us=5000;
    out.camera_x=raw.camera_x;out.camera_y=raw.camera_y;
    out.mean={truth.h,truth.r,truth.p,0,truth.gyro[0],truth.gyro[1],truth.gyro[2],truth.vz,raw.mean[j::FlowX],raw.mean[j::FlowY],1,1,0,0,0,.04,-.03,.08};
    const j::InputVector sd{.007071067811865476,.002,.002,.003,.004,.004,.004,.015,.02,.02,.005,.005,0,0,0,.001,.001,.001};
    for(size_t i=0;i<j::kInputs;++i)out.covariance[i][i]=sd[i]*sd[i];
    out.covariance[b::Height][b::VerticalVelocity]=out.covariance[b::VerticalVelocity][b::Height]=.5*sd[b::Height]*sd[b::VerticalVelocity];
    out.covariance[b::Roll][b::GyroY]=out.covariance[b::GyroY][b::Roll]=.2*sd[b::Roll]*sd[b::GyroY];
    return out;
}
void run(bool heavy){
    const auto input=fixture();const auto baseline=b::project(input);check(baseline.value.valid&&baseline.available,"exposure audit fixture invalid");
    j::Covariance inverse{};check(j::inverse(baseline.value.covariance,inverse),"audit covariance singular");
    j::InputCovariance factor{};
    for(size_t i=0;i<j::kInputs;++i)for(size_t k=0;k<=i;++k){
        double value=input.covariance[i][k];for(size_t q=0;q<k;++q)value-=factor[i][q]*factor[k][q];
        if(i==k){check(value>=0,"input covariance not PSD");factor[i][k]=std::sqrt(value);}
        else if(factor[k][k])factor[i][k]=value/factor[k][k];else check(std::abs(value)<1e-20,"invalid zero-variance row");
    }
    constexpr unsigned count=16384;std::mt19937_64 rng(5276438528ULL+unsigned(heavy));std::normal_distribution<double> normal;
    unsigned linear_covered=0,nonlinear_covered=0,valid=0;double height_remainder_squared=0,velocity_remainder_squared=0;
    j::Vector sum{};j::Covariance second{};
    for(unsigned draw=0;draw<count;++draw){
        j::InputVector latent{},error{};
        for(double& value:latent){value=normal(rng);if(heavy){const double unit=(double(rng()>>11)+.5)*0x1p-53;value*=unit<.05?std::sqrt(15.25):.5;}}
        for(size_t i=0;i<j::kInputs;++i)for(size_t k=0;k<=i;++k)error[i]+=factor[i][k]*latent[k];
        auto perturbed=input;for(size_t i=0;i<j::kInputs;++i){if(i==b::RelativeHeading)perturbed.segments[0].offset[3]+=error[i];else perturbed.mean[i]+=error[i];}
        const auto out=b::project(perturbed);check(!out.control_authority&&!out.uncertainty_qualified,"distribution audit granted authority");
        if(!out.value.valid)continue;++valid;j::Vector linear{},nonlinear{};
        for(size_t i=0;i<3;++i){
            for(size_t k=0;k<j::kInputs;++k)linear[i]+=baseline.value.jacobian[i][k]*error[k];
            nonlinear[i]=out.value.mean[i]-baseline.value.mean[i];sum[i]+=nonlinear[i];
            const double remainder=nonlinear[i]-linear[i];
            if(i==0)height_remainder_squared+=remainder*remainder;else velocity_remainder_squared+=remainder*remainder;
            for(size_t k=0;k<3;++k)second[i][k]+=nonlinear[i]*(out.value.mean[k]-baseline.value.mean[k]);
        }
        double ld=0,nd=0;for(size_t i=0;i<3;++i)for(size_t k=0;k<3;++k){ld+=linear[i]*inverse[i][k]*linear[k];nd+=nonlinear[i]*inverse[i][k]*nonlinear[k];}
        if(ld<=7.814727903251179)++linear_covered;if(nd<=7.814727903251179)++nonlinear_covered;
    }
    check(valid>=count*.99,"single-exposure development frequently outside domain");
    double min_ratio=100,max_ratio=0;
    for(size_t i=0;i<3;++i){const double variance=second[i][i]/valid-(sum[i]/valid)*(sum[i]/valid);
        const double ratio=variance/baseline.value.covariance[i][i];min_ratio=std::min(min_ratio,ratio);max_ratio=std::max(max_ratio,ratio);
        check(std::isfinite(ratio)&&ratio>.75&&ratio<1.25,"development covariance differs strongly from local prediction");}
    const double height_gap=std::sqrt(height_remainder_squared/valid),velocity_gap=std::sqrt(velocity_remainder_squared/valid);
    check(std::isfinite(height_gap)&&height_gap<1e-12,"height nonlinear remainder requires review");
    check(std::isfinite(velocity_gap)&&velocity_gap<.001,"large velocity nonlinear remainder requires review");
    std::cout<<"{\"role\":\"single_exposure_distribution_development\",\"law\":\""<<(heavy?"independent_unit_variance_mixture":"gaussian")
        <<"\",\"independent_inputs\":"<<count<<",\"domain_valid\":"<<valid<<",\"linear_joint_region_coverage\":"<<double(linear_covered)/count
        <<",\"nonlinear_joint_region_coverage\":"<<double(nonlinear_covered)/count<<",\"covariance_ratio_min\":"<<min_ratio<<",\"covariance_ratio_max\":"<<max_ratio
        <<",\"height_nonlinear_remainder_rms_m\":"<<height_gap<<",\"velocity_nonlinear_remainder_rms_mps\":"<<velocity_gap
        <<",\"actual_heldout_cause_proven\":false,\"software_admission_passed\":false,\"control_authority\":false}"<<std::endl;
}
}
int main(){try{run(false);run(true);std::cout<<"single_exposure_distribution checks="<<checks<<" heldout_replayed=false\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

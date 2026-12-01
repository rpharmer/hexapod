#pragma once
#include "relative_navigation_latent_trajectory.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY: constant-cadence original-coordinate schedule, not a larger
// LatentTrajectory cap or a posterior approximation. A two-step ORIGINAL model
// defines/checks both local bases. Long paths keep every independent block.
class OriginalInnovationSchedule {
    size_t frames_{},initial_width_{};
    std::vector<std::vector<double>> initial_basis_,process_basis_,root_;
    std::vector<LatentTrajectory::InputInnovationBlock> blocks_;
    bool valid_{};
public:
    OriginalInnovationSchedule(const ContinuousInputSettings& settings,const SharedInputScenario& scenario,
            const Node& node,const ExposureKnot& initial,const ExposureKnot& first,const ExposureKnot& second,size_t frames){
        if(!frames||frames>512||first.acquisition_us<=initial.acquisition_us||second.acquisition_us<=first.acquisition_us||
           first.acquisition_us-initial.acquisition_us!=second.acquisition_us-first.acquisition_us)return;
        LatentTrajectory prototype(settings,scenario,node,initial);
        if(!prototype.predict(first)||!prototype.predict(second))return;
        const auto split=prototype.gaussianSplit();const auto process=prototype.processBlocks();
        const auto inputs=prototype.inputInnovationBlocks();
        if(!split.valid||process.size()!=3||inputs.size()!=3||process[0].begin!=0)return;
        initial_width_=process[0].end;
        const auto basis=[&](size_t frame,std::vector<std::vector<double>>& result){
            for(size_t i=inputs[frame].begin;i<inputs[frame].end;++i){std::vector<double> local(process[frame].end-process[frame].begin);
                for(size_t j=0;j<split.inputs[i].size();++j){
                    if(j>=process[frame].begin&&j<process[frame].end)local[j-process[frame].begin]=split.inputs[i][j];
                    else if(split.inputs[i][j]!=0)return false;
                }
                result.push_back(std::move(local));
            }return true;
        };
        std::vector<std::vector<double>> check;
        if(!basis(0,initial_basis_)||!basis(1,process_basis_)||!basis(2,check)||check!=process_basis_)return;
        const double dt=(first.acquisition_us-initial.acquisition_us)*1e-6;
        TrajectorySquare q(10);const double density=settings.acceleration_density*settings.acceleration_density;
        for(size_t a=0;a<2;++a){q[a][a]=density*dt*dt*dt/3;q[a][a+2]=q[a+2][a]=density*dt*dt/2;q[a+2][a+2]=density*dt;}
        for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)q[4+i][4+j]=dt*settings.walk_density_covariance[i][j];
        double error=0;if(!momentRoot(q,root_,error)||root_.size()!=process[1].end-process[1].begin||
           root_.size()!=process[2].end-process[2].begin)return;
        frames_=frames;blocks_.push_back({0,0,initial_basis_.size()});
        for(size_t i=1;i<=frames;++i){const size_t begin=initial_basis_.size()+(i-1)*process_basis_.size();
            blocks_.push_back({i,begin,begin+process_basis_.size()});}
        valid_=true;
    }
    bool valid()const{return valid_;}
    size_t frames()const{return frames_;}
    size_t dimension()const{return valid_?initial_basis_.size()+frames_*process_basis_.size():0;}
    size_t originalDimension()const{return valid_?initial_width_+frames_*root_.size():0;}
    const auto& blocks()const{return blocks_;}
    bool expand(const std::vector<double>& input,std::vector<double>& result)const{
        if(!valid_||input.size()!=dimension())return false;
        for(double x:input)if(!std::isfinite(x))return false;
        std::vector<double> z(originalDimension());
        for(size_t i=0;i<initial_basis_.size();++i)for(size_t j=0;j<initial_width_;++j)z[j]+=initial_basis_[i][j]*input[i];
        for(size_t frame=1;frame<=frames_;++frame){const auto& b=blocks_[frame];const size_t offset=initial_width_+(frame-1)*root_.size();
            for(size_t i=b.begin;i<b.end;++i)for(size_t j=0;j<root_.size();++j)z[offset+j]+=process_basis_[i-b.begin][j]*input[i];}
        for(double x:z)if(!std::isfinite(x))return false;
        result=std::move(z);return true;
    }
    // Computes only this block. A replay must separately validate its complete
    // supplied history; no assumption that unrequested future inputs are safe.
    bool noise(size_t frame,const std::vector<double>& input,std::array<double,10>& result)const{
        if(!valid_||!frame||frame>frames_||input.size()!=dimension())return false;
        const auto& b=blocks_[frame];std::vector<double> z(root_.size());
        for(size_t i=b.begin;i<b.end;++i){if(!std::isfinite(input[i]))return false;
            for(size_t j=0;j<root_.size();++j)z[j]+=process_basis_[i-b.begin][j]*input[i];}
        std::array<double,10> out{};
        for(size_t j=0;j<root_.size();++j)for(size_t k=0;k<10;++k)out[k]+=root_[j][k]*z[j];
        for(double x:out)if(!std::isfinite(x))return false;
        result=out;return true;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood

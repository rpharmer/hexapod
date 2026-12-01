#pragma once
#include "relative_navigation_conditional_motion_separator.hpp"
#include "relative_navigation_conditional_blocks.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. A complete fixed original-input / fixed-label likelihood, not a
// fixed-lag approximation of nonlinear history. Gaussian clones alone retire.
// The original batch oracle remains unchanged and independently testable.
struct ChronologicalLikelihoodResult {
    BlockPointStatus status{BlockPointStatus::Invalid};
    BlockRecord record{};
    double log_likelihood{-INFINITY};
    size_t predictions{},observations{},maximum_knots{},retired_knots{};
};
class ChronologicalLikelihood {
    struct Process {
        size_t begin{},end{};
        std::vector<std::vector<double>> root,basis;
    };
    CollapsedMotionModel initial_;
    ContinuousInputSettings settings_;
    Node node_;
    std::vector<ExposureKnot> grid_;
    std::vector<TrajectoryRecord> records_;
    std::vector<Process> process_;
    std::vector<uint64_t> ids_;
    size_t dimension_{};
    bool valid_{};
public:
    ChronologicalLikelihood(const LatentTrajectory& complete,const LatentTrajectory& initial,
            const ContinuousInputSettings& settings):initial_(initial),settings_(settings),node_(complete.node()),
            grid_(complete.grid()),records_(complete.records()) {
        if(!complete.complete()||!initial_.valid()||initial.frames()!=0||grid_.empty()||complete.frames()>64||
           !settings.declared||!settings.faults.declared||!positiveNoise(settings.faults.covariance)||
           settings.faults.probability!=complete.faultModel().probability||settings.faults.covariance!=complete.faultModel().covariance)return;
        const auto split=complete.gaussianSplit();const auto blocks=complete.processBlocks();
        const auto inputs=complete.inputInnovationBlocks();
        if(!split.valid||blocks.size()!=grid_.size()||inputs.size()!=grid_.size()||
           inputs.front().end!=initial_.inputDimension())return;
        for(size_t i=0;i<initial_.inputDimension();++i)for(size_t j=0;j<split.inputs[i].size();++j)
            if(split.inputs[i][j]!=(j<initial_.split().inputs[i].size()?initial_.split().inputs[i][j]:0.))return;
        dimension_=split.inputs.size();
        for(size_t frame=1;frame<grid_.size();++frame){
            const double dt=(grid_[frame].acquisition_us-grid_[frame-1].acquisition_us)*1e-6;
            if(dt<=0||dt>.05||blocks[frame].knot!=frame||inputs[frame].frame!=frame)return;
            // Reconstruct the SAME ten-dimensional root and original local
            // GaussianSplit basis. Factoring Q_input separately rotates u.
            TrajectorySquare q(10);const double density=settings.acceleration_density*settings.acceleration_density;
            for(size_t a=0;a<2;++a){q[a][a]=density*dt*dt*dt/3;q[a][a+2]=q[a+2][a]=density*dt*dt/2;q[a+2][a+2]=density*dt;}
            for(size_t i=0;i<6;++i)for(size_t j=0;j<6;++j)q[4+i][4+j]=dt*settings.walk_density_covariance[i][j];
            Process p;p.begin=inputs[frame].begin;p.end=inputs[frame].end;double error=0;
            if(!momentRoot(q,p.root,error)||p.root.size()!=blocks[frame].end-blocks[frame].begin)return;
            for(size_t i=p.begin;i<p.end;++i){
                std::vector<double> local(p.root.size());
                for(size_t j=0;j<split.inputs[i].size();++j){
                    if(j>=blocks[frame].begin&&j<blocks[frame].end)local[j-blocks[frame].begin]=split.inputs[i][j];
                    else if(split.inputs[i][j]!=0)return;
                }
                p.basis.push_back(std::move(local));
            }
            process_.push_back(std::move(p));
        }
        uint64_t sequence=0,end=grid_.front().acquisition_us;
        for(const auto& r:records_){
            const auto& p=r.packet;
            if(p.sequence<=sequence||p.end_us<=end||p.start_us>=p.end_us||
               (r.evidence!=Evidence::RawRetained&&r.evidence!=Evidence::ExogenousMissing))return;
            sequence=p.sequence;end=p.end_us;
            if(r.evidence==Evidence::RawRetained)ids_.push_back(p.sequence);
        }
        if(ids_.size()>64)return;
        valid_=true;
    }
    bool valid()const{return valid_;}
    size_t inputDimension()const{return dimension_;}
    const auto& ids()const{return ids_;}
    // Identity must match exactly; no discarded high bits or stale labels.
    ChronologicalLikelihoodResult evaluate(const std::vector<double>& input,uint64_t labels,
            const std::vector<uint64_t>& ids)const {
        ChronologicalLikelihoodResult out;
        if(!valid_||ids!=ids_||input.size()!=dimension_||
           (ids_.size()<64&&(labels>>ids_.size())!=0))return out;
        for(double x:input)if(!std::isfinite(x))return out;
        ConditionalMotionSeparator state;
        const std::vector<double> first(input.begin(),input.begin()+initial_.inputDimension());
        if(!startConditionalMotion(initial_,first,state)){out.status=BlockPointStatus::OutsideDomain;return out;}
        size_t record=0,raw=0;out.maximum_knots=1;
        for(size_t frame=1;frame<grid_.size();++frame){
            const auto& p=process_[frame-1];std::vector<double> z(p.root.size());
            for(size_t i=p.begin;i<p.end;++i)for(size_t j=0;j<z.size();++j)z[j]+=p.basis[i-p.begin][j]*input[i];
            std::array<double,10> noise{};
            for(size_t j=0;j<z.size();++j)for(size_t k=0;k<10;++k)noise[k]+=p.root[j][k]*z[j];
            for(double x:noise)if(!std::isfinite(x))return out;
            LatentTrajectory::State a{},b{};
            a[4]=state.knots.back().yaw;
            for(size_t i=0;i<6;++i)a[5+i]=state.knots.back().error[i];
            b=a;for(size_t i=0;i<6;++i)b[5+i]+=noise[4+i];
            for(double x:b)if(!std::isfinite(x))return out;
            ExposureKnot ka,kb;
            if(!LatentTrajectory::correctPhysicalInput(state.knots.back().nominal,a,ka)||
               !LatentTrajectory::correctPhysicalInput(grid_[frame],b,kb)){
                out.status=BlockPointStatus::OutsideDomain;return out;
            }
            std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());
            ConditionalMotionSeparator next;
            // Never rely on advance's capacity-driven automatic retirement.
            if(state.knots.size()>=ConditionalMotionSeparator::maximum_knots||
               !advanceConditionalMotion(state,grid_[frame],input_noise,settings_,next))return out;
            const size_t count=next.knots.size();
            for(size_t i=0;i<2;++i){next.mean[2*(count-1)+i]+=noise[i];next.mean[2*count+i]+=noise[i+2];}
            ExposureMotion ma{},mb{};ma[4]=a[4];mb[4]=next.knots.back().yaw;Pair slice{};
            // Required even when this frame has NO retained camera packet.
            if(!ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice)){
                out.status=BlockPointStatus::OutsideDomain;return out;
            }
            state=std::move(next);++out.predictions;out.maximum_knots=std::max(out.maximum_knots,state.knots.size());
            while(record<records_.size()&&records_[record].packet.end_us==grid_[frame].acquisition_us){
                const auto& r=records_[record++];
                if(r.evidence==Evidence::ExogenousMissing){state.last_sequence=r.packet.sequence;continue;}
                ConditionalMotionExposure factor;ConditionalMotionSeparator updated;
                if(!prepareConditionalMotionExposure(state,node_,r.packet,settings_.faults,factor)||
                   !applyConditionalMotionLabel(state,factor,(labels>>raw)&1?settings_.faults.covariance:r.packet.camera_noise,updated))return out;
                state=std::move(updated);++raw;++out.observations;
            }
            if(record<records_.size()&&records_[record].packet.end_us<grid_[frame].acquisition_us)return out;
            // COMPLETE declared future schedule, including missing exposures;
            // no dependence on labels, values, weights or wall-clock time.
            uint64_t frontier=grid_[frame].acquisition_us;
            for(size_t i=record;i<records_.size();++i)frontier=std::min(frontier,records_[i].packet.start_us);
            if(frontier>=state.knots.front().nominal.acquisition_us){
                ConditionalMotionSeparator selected;
                if(!retireConditionalMotionBefore(state,frontier,selected))return out;
                state=std::move(selected);
            }
        }
        if(record!=records_.size()||raw!=ids_.size()||!std::isfinite(state.log_likelihood)||
           !conditionalMotionOutput(state,node_,out.record))return out;
        for(double x:out.record.mean)if(!std::isfinite(x))return out;
        out.log_likelihood=state.log_likelihood;out.retired_knots=state.retired_knots;
        out.status=BlockPointStatus::Valid;return out;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood

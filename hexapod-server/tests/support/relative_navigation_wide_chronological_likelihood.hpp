#pragma once
#include "relative_navigation_chronological_likelihood.hpp"
#include "relative_navigation_original_fault_history.hpp"
#include "relative_navigation_original_innovation_schedule.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
struct WideChronologicalResult {
    BlockPointStatus status{BlockPointStatus::Invalid};double log_likelihood{-INFINITY};
    std::array<double,15> mean{};std::array<std::array<double,6>,6> covariance{};
    size_t predictions{},observations{},maximum_knots{},retired_knots{};
    // Optional audit output only: original nonlinear inputs/yaw, not sampled
    // Gaussian motion. Every original input and label remains caller-owned.
    std::vector<ConditionalMotionSeparator::Knot> input_path;
};
// TEST ONLY, original constant-20ms synthetic fixture law. No wire/runtime mode,
// no enlarged dense-model cap, no historical nonlinear marginalization.
class WideChronologicalLikelihood {
    ContinuousInputSettings settings_;Node node_;CollapsedMotionModel initial_;
    OriginalInnovationSchedule schedule_;std::vector<TrajectoryRecord> records_;
    std::vector<uint64_t> ids_,suffix_frontier_;size_t frames_{};bool valid_{};
public:
    WideChronologicalLikelihood(const ContinuousInputSettings& settings,const SharedInputScenario& scenario,
            const Node& node,const shared_coverage::Fixture& fixture):settings_(settings),node_(node),
            initial_(LatentTrajectory(settings,scenario,node,shared_coverage::nominal(0))),
            schedule_(settings,scenario,node,shared_coverage::nominal(0),shared_coverage::nominal(1),shared_coverage::nominal(2),fixture.records.size()),
            records_(fixture.records),frames_(records_.size()){
        if(!initial_.valid()||!schedule_.valid()||frames_<4||frames_%2||frames_>512)return;
        for(size_t i=0;i<frames_;++i){const auto& r=records_[i];const auto& p=r.packet;
            const auto plan=shared_coverage::plan(unsigned(2*(i/2+1)));const auto& slot=plan.slots[i%2];
            if(p.sequence!=slot.sequence||p.start_us!=slot.start_us||p.end_us!=slot.end_us||
               p.stream!=plan.stream||p.calibration_revision!=plan.calibration_revision||
               !p.interval_qualified||!p.independent_camera_noise||!positiveNoise(p.camera_noise)||
               p.arrival_us>shared_coverage::time(unsigned(2*(i/2+1)))||
               (r.evidence!=Evidence::RawRetained&&r.evidence!=Evidence::ExogenousMissing)||
               (r.evidence==Evidence::ExogenousMissing&&!r.exogenous_missing_qualified))return;
            for(double x:p.mean_rate)if(!std::isfinite(x))return;
            if(r.evidence==Evidence::RawRetained)ids_.push_back(p.sequence);
        }
        suffix_frontier_.assign(frames_+1,UINT64_MAX);
        for(size_t i=frames_;i-->0;)suffix_frontier_[i]=std::min(records_[i].packet.start_us,suffix_frontier_[i+1]);
        valid_=true;
    }
    bool valid()const{return valid_;}size_t frames()const{return frames_;}
    size_t inputDimension()const{return schedule_.dimension();}
    const auto& ids()const{return ids_;}const auto& schedule()const{return schedule_;}
    const auto& initial()const{return initial_;}
    WideChronologicalResult evaluate(const std::vector<double>& input,const OriginalFaultHistory& labels,bool collect_path=false)const{
        WideChronologicalResult out;
        if(!valid_||input.size()!=inputDimension()||labels.ids()!=ids_)return out;
        for(double x:input)if(!std::isfinite(x))return out;
        ConditionalMotionSeparator state;
        const std::vector<double> first(input.begin(),input.begin()+initial_.inputDimension());
        if(!startConditionalMotion(initial_,first,state)){out.status=BlockPointStatus::OutsideDomain;return out;}
        if(collect_path){out.input_path.reserve(frames_+1);out.input_path.push_back(state.knots.front());}
        out.maximum_knots=1;size_t raw=0;
        for(size_t frame=1;frame<=frames_;++frame){
            std::array<double,10> noise{};if(!schedule_.noise(frame,input,noise))return out;
            LatentTrajectory::State a{},b{};a[4]=state.knots.back().yaw;
            for(size_t i=0;i<6;++i)a[5+i]=state.knots.back().error[i];
            b=a;for(size_t i=0;i<6;++i)b[5+i]+=noise[4+i];
            for(double x:b)if(!std::isfinite(x))return out;
            const auto next_nominal=shared_coverage::nominal(unsigned(frame));ExposureKnot ka,kb;
            if(!LatentTrajectory::correctPhysicalInput(state.knots.back().nominal,a,ka)||
               !LatentTrajectory::correctPhysicalInput(next_nominal,b,kb)){
                out.status=BlockPointStatus::OutsideDomain;return out;
            }
            std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());ConditionalMotionSeparator next;
            if(state.knots.size()>=ConditionalMotionSeparator::maximum_knots||
               !advanceConditionalMotion(state,next_nominal,input_noise,settings_,next))return out;
            const size_t count=next.knots.size();
            for(size_t i=0;i<2;++i){next.mean[2*(count-1)+i]+=noise[i];next.mean[2*count+i]+=noise[2+i];}
            ExposureMotion ma{},mb{};ma[4]=a[4];mb[4]=next.knots.back().yaw;Pair slice{};
            if(!ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice)){out.status=BlockPointStatus::OutsideDomain;return out;}
            state=std::move(next);++out.predictions;out.maximum_knots=std::max(out.maximum_knots,state.knots.size());
            if(collect_path)out.input_path.push_back(state.knots.back());
            const auto& record=records_[frame-1];
            if(record.evidence==Evidence::ExogenousMissing)state.last_sequence=record.packet.sequence;
            else {
                ConditionalMotionExposure factor;ConditionalMotionSeparator updated;
                if(!prepareConditionalMotionExposure(state,node_,record.packet,settings_.faults,factor)||
                   !applyConditionalMotionLabel(state,factor,labels.values()[raw]?settings_.faults.covariance:record.packet.camera_noise,updated))return out;
                state=std::move(updated);++raw;++out.observations;
            }
            const uint64_t frontier=std::min(next_nominal.acquisition_us,suffix_frontier_[frame]);
            ConditionalMotionSeparator selected;if(!retireConditionalMotionBefore(state,frontier,selected))return out;
            state=std::move(selected);
        }
        BlockRecord record;
        if(raw!=ids_.size()||!std::isfinite(state.log_likelihood)||!conditionalMotionOutput(state,node_,record))return out;
        out.mean=record.mean;out.covariance=record.covariance;
        out.status=BlockPointStatus::Valid;out.log_likelihood=state.log_likelihood;
        out.predictions=frames_;out.observations=raw;out.retired_knots=state.retired_knots;
        return out;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood

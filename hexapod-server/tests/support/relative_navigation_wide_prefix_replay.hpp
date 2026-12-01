#pragma once
#include "relative_navigation_wide_chronological_likelihood.hpp"
#include <memory>

namespace test_local::relative_navigation::conditional_likelihood {
class WidePrefixReplay;
// Immutable outside the replay provider. Copies retain exactly the same model,
// observation schedule, complete nonlinear prefix and folded raw labels.
class WidePrefixSnapshot {
    friend class WidePrefixReplay;
    std::shared_ptr<const uint8_t> owner_;
    ConditionalMotionSeparator motion_;
    std::vector<double> input_;
    OriginalFaultHistory labels_;
    size_t frame_{},raw_{},maximum_knots_{};
public:
    size_t frame()const{return frame_;}
    const auto& input()const{return input_;}
    const auto& labels()const{return labels_;}
    const auto& motion()const{return motion_;}
    double logLikelihood()const{return motion_.log_likelihood;}
};
// TEST ONLY. Incremental Gaussian elimination conditional on the COMPLETE
// supplied original nonlinear/label prefix. No old-input/label approximation.
class WidePrefixReplay {
    WideChronologicalLikelihood fixed_;
    ContinuousInputSettings settings_;Node node_;std::vector<TrajectoryRecord> records_;
    std::vector<uint64_t> suffix_frontier_;
    std::shared_ptr<const uint8_t> owner_{std::make_shared<const uint8_t>(0)};
public:
    WidePrefixReplay(const ContinuousInputSettings& settings,const SharedInputScenario& scenario,
            const Node& node,const shared_coverage::Fixture& fixture):fixed_(settings,scenario,node,fixture),
            settings_(settings),node_(node),records_(fixture.records){
        suffix_frontier_.assign(records_.size()+1,UINT64_MAX);
        for(size_t i=records_.size();i-->0;)suffix_frontier_[i]=std::min(records_[i].packet.start_us,suffix_frontier_[i+1]);
    }
    bool valid()const{return fixed_.valid();}
    size_t frames()const{return fixed_.frames();}
    size_t dimensionAt(size_t frame)const{return valid()&&frame<=frames()?fixed_.schedule().blocks()[frame].end:0;}
    const auto& fixed()const{return fixed_;}
    std::vector<uint64_t> idsAt(size_t frame)const{
        if(!valid()||frame>frames())return {};
        const auto& ids=fixed_.ids();return {ids.begin(),std::upper_bound(ids.begin(),ids.end(),frame)};
    }
    BlockPointStatus start(const std::vector<double>& input,WidePrefixSnapshot& result)const{
        if(!valid()||input.size()!=dimensionAt(0))return BlockPointStatus::Invalid;
        for(double x:input)if(!std::isfinite(x))return BlockPointStatus::Invalid;
        WidePrefixSnapshot next;
        if(!startConditionalMotion(fixed_.initial(),input,next.motion_))return BlockPointStatus::OutsideDomain;
        next.owner_=owner_;next.input_=input;next.maximum_knots_=1;result=std::move(next);return BlockPointStatus::Valid;
    }
    BlockPointStatus extend(const WidePrefixSnapshot& before,size_t end,const std::vector<double>& input,
            const OriginalFaultHistory& labels,WidePrefixSnapshot& result)const{
        if(!valid()||before.owner_!=owner_||end<=before.frame_||end>frames()||input.size()!=dimensionAt(end)||
           before.input_.size()!=dimensionAt(before.frame_)||!std::equal(before.input_.begin(),before.input_.end(),input.begin())||
           labels.ids()!=idsAt(end))return BlockPointStatus::Invalid;
        OriginalFaultHistory old;
        if(!labels.prefix(before.labels_.size(),old)||old!=before.labels_)return BlockPointStatus::Invalid;
        for(double x:input)if(!std::isfinite(x))return BlockPointStatus::Invalid;
        // The fixed schedule's noise API expects its full coordinate width.
        // Padding is scratch only: noise() accesses ONLY the requested block;
        // no future domain, observation, prior or likelihood is evaluated.
        std::vector<double> full(fixed_.inputDimension());std::copy(input.begin(),input.end(),full.begin());
        auto next=before;
        for(size_t frame=before.frame_+1;frame<=end;++frame){
            std::array<double,10> noise{};if(!fixed_.schedule().noise(frame,full,noise))return BlockPointStatus::Invalid;
            LatentTrajectory::State a{},b{};a[4]=next.motion_.knots.back().yaw;
            for(size_t i=0;i<6;++i)a[5+i]=next.motion_.knots.back().error[i];
            b=a;for(size_t i=0;i<6;++i)b[5+i]+=noise[4+i];
            for(double x:b)if(!std::isfinite(x))return BlockPointStatus::Invalid;
            const auto nominal=shared_coverage::nominal(unsigned(frame));ExposureKnot ka,kb;
            if(!LatentTrajectory::correctPhysicalInput(next.motion_.knots.back().nominal,a,ka)||
               !LatentTrajectory::correctPhysicalInput(nominal,b,kb))return BlockPointStatus::OutsideDomain;
            std::array<double,6> input_noise{};std::copy_n(noise.begin()+4,6,input_noise.begin());ConditionalMotionSeparator predicted;
            if(next.motion_.knots.size()>=ConditionalMotionSeparator::maximum_knots||
               !advanceConditionalMotion(next.motion_,nominal,input_noise,settings_,predicted))return BlockPointStatus::Invalid;
            const size_t count=predicted.knots.size();
            for(size_t i=0;i<2;++i){predicted.mean[2*(count-1)+i]+=noise[i];predicted.mean[2*count+i]+=noise[2+i];}
            ExposureMotion ma{},mb{};ma[4]=a[4];mb[4]=predicted.knots.back().yaw;Pair slice{};
            if(!ExposureFilter::imageSlice(ka,kb,ma,mb,{},slice))return BlockPointStatus::OutsideDomain;
            next.motion_=std::move(predicted);next.maximum_knots_=std::max(next.maximum_knots_,next.motion_.knots.size());
            const auto& record=records_[frame-1];
            if(record.evidence==Evidence::ExogenousMissing)next.motion_.last_sequence=record.packet.sequence;
            else {
                ConditionalMotionExposure factor;ConditionalMotionSeparator updated;
                if(!prepareConditionalMotionExposure(next.motion_,node_,record.packet,settings_.faults,factor)||
                   !applyConditionalMotionLabel(next.motion_,factor,labels.values()[next.raw_]?settings_.faults.covariance:record.packet.camera_noise,updated))return BlockPointStatus::Invalid;
                next.motion_=std::move(updated);++next.raw_;
            }
            // The FULL declared future frontier, not the terminal frontier of
            // an independently completed short prefix. Keep overlap geometry.
            const uint64_t frontier=std::min(nominal.acquisition_us,suffix_frontier_[frame]);
            ConditionalMotionSeparator selected;
            if(!retireConditionalMotionBefore(next.motion_,frontier,selected))return BlockPointStatus::Invalid;
            next.motion_=std::move(selected);next.frame_=frame;
        }
        if(next.raw_!=labels.size()||!std::isfinite(next.motion_.log_likelihood))return BlockPointStatus::Invalid;
        next.input_=input;next.labels_=labels;result=std::move(next);return BlockPointStatus::Valid;
    }
    BlockPointStatus restart(size_t end,const std::vector<double>& input,const OriginalFaultHistory& labels,WidePrefixSnapshot& result)const{
        if(!valid()||!end||end>frames()||input.size()!=dimensionAt(end))return BlockPointStatus::Invalid;
        WidePrefixSnapshot first;const std::vector<double> initial(input.begin(),input.begin()+dimensionAt(0));
        const auto status=start(initial,first);if(status!=BlockPointStatus::Valid)return status;
        return extend(first,end,input,labels,result);
    }
    WideChronologicalResult output(const WidePrefixSnapshot& state)const{
        WideChronologicalResult out;BlockRecord record;
        if(!valid()||state.owner_!=owner_||!std::isfinite(state.motion_.log_likelihood)||
           !conditionalMotionOutput(state.motion_,node_,record))return out;
        out.mean=record.mean;out.covariance=record.covariance;out.status=BlockPointStatus::Valid;
        out.log_likelihood=state.motion_.log_likelihood;out.predictions=state.frame_;
        out.observations=state.raw_;out.maximum_knots=state.maximum_knots_;out.retired_knots=state.motion_.retired_knots;return out;
    }
};
} // namespace test_local::relative_navigation::conditional_likelihood

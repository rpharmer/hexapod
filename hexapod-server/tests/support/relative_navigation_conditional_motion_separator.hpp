#pragma once
#include "relative_navigation_physical_boundary.hpp"
#include "relative_navigation_collapsed_motion.hpp"
#include "relative_navigation_inline_motion_storage.hpp"

namespace test_local::relative_navigation::conditional_likelihood {
// TEST ONLY. Conditional on a sampled nonlinear input path, pXY/vXY/camera
// bias are Gaussian. Retain six POSITION knots, current velocity and ONE
// persistent camera bias, with complete covariance (2*K+4 <=16). Past
// velocities/bias copies are not used by any future factor and are marginalized
// exactly, not reset or truncated. Nonlinear input uncertainty is not Gaussianized.
struct ConditionalMotionSeparator {
    struct Knot {ExposureKnot nominal;std::array<double,6> error{};double yaw{};};
    InlineMotionBuffer<Knot,6> knots;
    InlineMotionBuffer<double,16> mean;InlineMotionSquare covariance;
    uint64_t last_sequence{},flow_stream{};double log_likelihood{};
    size_t retired_knots{};
    static constexpr size_t maximum_knots=6,maximum_motion_dimension=16;
};
inline bool startConditionalMotion(const CollapsedMotionModel& initial,const std::vector<double>& input,
        ConditionalMotionSeparator& result){
    if(initial.model().frames()!=0)return false;
    const auto point=initial.point(input,false,true);if(!point.valid||point.joint_mean.size()!=6)return false;
    ConditionalMotionSeparator out;ConditionalMotionSeparator::Knot first;
    first.nominal=initial.model().grid().front();first.yaw=point.baseline[6];
    for(size_t i=0;i<6;++i)first.error[i]=point.baseline[7+i];
    out.knots.push_back(first);out.mean=point.joint_mean;out.covariance=point.joint_covariance;
    result=std::move(out);return true;
}
inline bool advanceConditionalMotion(const ConditionalMotionSeparator& old,const ExposureKnot& next,
        const std::array<double,6>& input_noise,const ContinuousInputSettings& settings,ConditionalMotionSeparator& result){
    const size_t count=old.knots.size(),n=old.mean.size();
    if(!count||count>6||n!=2*count+4||old.covariance.n!=n||old.covariance.values.size()!=n*n||!settings.declared||
       !std::isfinite(settings.acceleration_density)||settings.acceleration_density<0)return false;
    const auto& previous=old.knots.back();
    if(next.stream!=previous.nominal.stream||next.calibration_revision!=previous.nominal.calibration_revision||
       next.mount.configured!=previous.nominal.mount.configured||next.mount.position_m!=previous.nominal.mount.position_m||
       next.mount.x!=previous.nominal.mount.x||next.mount.y!=previous.nominal.mount.y||next.sequence<=previous.nominal.sequence||
       next.acquisition_us<=previous.nominal.acquisition_us)return false;
    const double dt=(next.acquisition_us-previous.nominal.acquisition_us)*1e-6;if(dt>.05)return false;
    constexpr std::array<size_t,6> axes{0,1,2,3,11,12};LatentTrajectory::State state{},stepped{};
    const size_t old_position=2*(count-1),old_velocity=2*count,old_bias=old_velocity+2;
    const std::array<size_t,6> old_output{old_position,old_position+1,old_velocity,old_velocity+1,old_bias,old_bias+1};
    for(size_t i=0;i<6;++i){state[axes[i]]=old.mean[old_output[i]];state[5+i]=previous.error[i];}
    state[4]=previous.yaw;std::array<double,10> noise{};
    for(size_t i=0;i<6;++i){if(!std::isfinite(input_noise[i]))return false;noise[4+i]=input_noise[i];}
    if(!physicalStateStep(previous.nominal,next,state,noise,stepped))return false;
    ConditionalMotionSeparator out=old;const size_t skip=count==6?2:0,new_count=count+(skip?0:1),m=2*new_count+4;
    const size_t position=2*(new_count-1),velocity=2*new_count,bias=velocity+2;
    using Coefficient=std::pair<size_t,double>;std::array<InlineMotionBuffer<Coefficient,2>,16> rows;
    for(size_t i=0;i<position;++i)rows[i].push_back({skip+i,1});
    for(size_t axis=0;axis<2;++axis){rows[position+axis].push_back({old_position+axis,1});rows[position+axis].push_back({old_velocity+axis,dt});
        rows[velocity+axis].push_back({old_velocity+axis,1});rows[bias+axis].push_back({old_bias+axis,1});}
    out.mean.assign(m,0);for(size_t i=0;i<m;++i)for(const auto& [j,value]:rows[i])out.mean[i]+=value*old.mean[j];
    for(size_t axis=0;axis<2;++axis){const double acceleration=axis?next.known_world_acceleration.y:next.known_world_acceleration.x;
        out.mean[position+axis]+=.5*dt*dt*acceleration;out.mean[velocity+axis]+=dt*acceleration;}
    out.covariance=InlineMotionSquare(m);
    const double density=settings.acceleration_density*settings.acceleration_density;
    for(size_t i=0;i<m;++i)for(size_t j=0;j<=i;++j){long double value=0;
        for(const auto& [a,x]:rows[i])for(const auto& [b,y]:rows[j])value+=static_cast<long double>(x)*old.covariance[a][b]*y;
        if(i>=position&&i<velocity+2&&j>=position&&j<velocity+2&&(i-position)%2==(j-position)%2){
            if(i<velocity&&j<velocity)value+=density*dt*dt*dt/3;
            else if(i>=velocity&&j>=velocity)value+=density*dt;else value+=density*dt*dt/2;}
        out.covariance[i][j]=out.covariance[j][i]=double(value);}
    if(!detail::covariancePsd(out.covariance,m))return false;
    for(double value:out.mean)if(!std::isfinite(value))return false;
    if(skip){out.knots.erase(out.knots.begin());++out.retired_knots;}
    ConditionalMotionSeparator::Knot knot;knot.nominal=next;knot.yaw=stepped[4];
    for(size_t i=0;i<6;++i)knot.error[i]=stepped[5+i];
    out.knots.push_back(knot);
    result=std::move(out);return true;
}
struct ConditionalMotionExposure {
    std::array<InlineMotionBuffer<double,16>,2> h;Pair offset{},residual{};InlineMotionBuffer<Pair,16> ph;
    std::array<double,2> log_mass{-INFINITY,-INFINITY};double log_predictive{-INFINITY};
    uint64_t sequence{},flow_stream{},start_us{},end_us{};Pair gain{};
};
inline bool sameConditionalInputPath(const ConditionalMotionSeparator& a,const ConditionalMotionSeparator& b){
    if(a.knots.size()!=b.knots.size())return false;
    for(size_t i=0;i<a.knots.size();++i){const auto& x=a.knots[i];const auto& y=b.knots[i];const auto& p=x.nominal;const auto& q=y.nominal;
        if(x.error!=y.error||x.yaw!=y.yaw||p.stream!=q.stream||p.sequence!=q.sequence||p.acquisition_us!=q.acquisition_us||
           p.calibration_revision!=q.calibration_revision||p.roll!=q.roll||p.pitch!=q.pitch||p.height_m!=q.height_m||p.vertical_velocity_mps!=q.vertical_velocity_mps||
           p.body_gyro.x!=q.body_gyro.x||p.body_gyro.y!=q.body_gyro.y||p.body_gyro.z!=q.body_gyro.z||
           p.mount.configured!=q.mount.configured||p.mount.position_m!=q.mount.position_m||p.mount.x!=q.mount.x||p.mount.y!=q.mount.y||
           p.acquisition_qualified!=q.acquisition_qualified||p.known_world_acceleration.x!=q.known_world_acceleration.x||
           p.known_world_acceleration.y!=q.known_world_acceleration.y||p.known_world_acceleration.z!=q.known_world_acceleration.z)return false;}
    return true;
}
inline bool prepareConditionalMotionExposure(const ConditionalMotionSeparator& state,const Node& node,
        const FlowExposure& packet,const FaultModel& faults,ConditionalMotionExposure& result,
        const ConditionalMotionExposure* shared_geometry=nullptr,const ConditionalMotionSeparator* shared_input=nullptr){
    const size_t count=state.knots.size(),n=state.mean.size();
    if(!count||n!=2*count+4||state.covariance.n!=n||state.covariance.values.size()!=n*n||!faults.declared||
       !std::isfinite(faults.probability)||faults.probability<0||faults.probability>1||!positiveNoise(faults.covariance)||
       !positiveNoise(packet.camera_noise)||!packet.stream||(state.flow_stream&&packet.stream!=state.flow_stream)||
       packet.sequence<=state.last_sequence||packet.end_us<=packet.start_us||
       !packet.interval_qualified||!packet.independent_camera_noise||packet.calibration_revision!=state.knots.front().nominal.calibration_revision)return false;
    size_t begin=count,end=count;for(size_t i=0;i<count;++i){if(state.knots[i].nominal.acquisition_us==packet.start_us)begin=i;
        if(state.knots[i].nominal.acquisition_us==packet.end_us)end=i;}
    if(begin>=end||end>=count)return false;
    ConditionalMotionExposure out;out.sequence=packet.sequence;out.flow_stream=packet.stream;out.start_us=packet.start_us;out.end_us=packet.end_us;out.gain=node.gain;
    if(shared_geometry){
        if(!shared_input||!sameConditionalInputPath(state,*shared_input)||shared_geometry->sequence!=packet.sequence||shared_geometry->flow_stream!=packet.stream||
           shared_geometry->start_us!=packet.start_us||shared_geometry->end_us!=packet.end_us||shared_geometry->gain!=node.gain||
           shared_geometry->h[0].size()!=n||shared_geometry->h[1].size()!=n)return false;
        out.h=shared_geometry->h;out.offset=shared_geometry->offset;
    }else{
    for(auto& row:out.h)row.resize(n);
    for(size_t i=begin+1;i<=end;++i){const auto& a=state.knots[i-1];const auto& b=state.knots[i];
        LatentTrajectory::State xa{},xb{};for(size_t j=0;j<6;++j){xa[5+j]=a.error[j];xb[5+j]=b.error[j];}
        ExposureKnot ka,kb;if(!LatentTrajectory::correctPhysicalInput(a.nominal,xa,ka)||!LatentTrajectory::correctPhysicalInput(b.nominal,xb,kb))return false;
        ExposureMotion ma{},mb{};ma[4]=a.yaw;mb[4]=b.yaw;Pair offset{};
        if(!ExposureFilter::imageSlice(ka,kb,ma,mb,{},offset))return false;
        const double dt=(kb.acquisition_us-ka.acquisition_us)*1e-6;
        const double weight=double(kb.acquisition_us-ka.acquisition_us)/(packet.end_us-packet.start_us);
        for(size_t axis=0;axis<2;++axis){if(!std::isfinite(node.gain[axis])||!std::isfinite(packet.mean_rate[axis]))return false;
            out.offset[axis]+=weight*(1-node.gain[axis])*offset[axis];}
        for(size_t direction=0;direction<2;++direction){auto displaced=mb;displaced[direction]=dt;Pair projected{};
            if(!ExposureFilter::imageSlice(ka,kb,ma,displaced,{},projected))return false;
            for(size_t axis=0;axis<2;++axis){const double coefficient=weight*(1-node.gain[axis])*(projected[axis]-offset[axis])/dt;
                out.h[axis][2*i+direction]+=coefficient;out.h[axis][2*(i-1)+direction]-=coefficient;}}}
    for(size_t axis=0;axis<2;++axis)out.h[axis][2*count+2+axis]-=1;
    }
    for(size_t axis=0;axis<2;++axis){out.residual[axis]=packet.mean_rate[axis]-out.offset[axis];
        for(size_t i=0;i<n;++i)out.residual[axis]-=out.h[axis][i]*state.mean[i];}
    out.ph.resize(n);Noise projected{};
    for(size_t i=0;i<n;++i)for(size_t a=0;a<2;++a)for(size_t j=0;j<n;++j)out.ph[i][a]+=state.covariance[i][j]*out.h[a][j];
    for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)for(size_t i=0;i<n;++i)projected[a][b]+=out.h[a][i]*out.ph[i][b];
    for(unsigned bad=0;bad<2;++bad){const double probability=bad?faults.probability:1-faults.probability;if(probability==0)continue;
        auto innovation=bad?faults.covariance:packet.camera_noise;
        for(size_t a=0;a<2;++a)for(size_t b=0;b<2;++b)innovation[a][b]+=projected[a][b];
        if(!positiveNoise(innovation))return false;
        out.log_mass[bad]=std::log(probability)+LatentTrajectory::gaussianLog(out.residual,innovation);
        out.log_predictive=LatentTrajectory::logAdd(out.log_predictive,out.log_mass[bad]);}
    if(!std::isfinite(out.log_predictive))return false;
    result=std::move(out);return true;
}
inline bool applyConditionalMotionLabel(const ConditionalMotionSeparator& prior,const ConditionalMotionExposure& factor,
        const Noise& noise,ConditionalMotionSeparator& result){
    const size_t n=prior.mean.size();if(factor.sequence<=prior.last_sequence||factor.ph.size()!=n||factor.h[0].size()!=n||factor.h[1].size()!=n)return false;
    auto out=prior;InlineMotionBuffer<Pair,16> gain;gain.resize(n);
    const auto update=conditionGaussianPrepared(prior.mean,prior.covariance,factor.h,factor.residual,noise,n,
        factor.ph,gain,out.mean,out.covariance);
    if(!update.valid)return false;
    out.last_sequence=factor.sequence;out.flow_stream=factor.flow_stream;
    out.log_likelihood+=update.log_likelihood;result=std::move(out);return true;
}
template<class Part>inline bool conditionalMotionOutput(const ConditionalMotionSeparator& state,const Node& node,Part& result){
    const size_t count=state.knots.size();
    if(!count||state.mean.size()!=2*count+4||!detail::covariancePsd(state.covariance,state.mean.size()))return false;
    const std::array<size_t,6> axes{2*(count-1),2*(count-1)+1,2*count,2*count+1,2*count+2,2*count+3};
    result=Part{};auto& out=result;
    for(size_t i=0;i<6;++i){out.mean[i]=state.mean[axes[i]];for(size_t j=0;j<6;++j)out.covariance[i][j]=state.covariance[axes[i]][axes[j]];}
    out.mean[6]=state.knots.back().yaw;for(size_t j=0;j<6;++j)out.mean[7+j]=state.knots.back().error[j];
    out.mean[13]=node.gain[0];out.mean[14]=node.gain[1];return true;
}
// Caller must declare a COMPLETE frontier of unconsumed/future exposure
// starts, independent of measured values. Never infer this from low weight,
// a failed gate or wall time. This is exact Gaussian state selection; all
// retired observations remain in the weights and conditional boundary.
inline bool retireConditionalMotionBefore(const ConditionalMotionSeparator& prior,uint64_t declared_frontier,ConditionalMotionSeparator& result){
    const size_t count=prior.knots.size(),n=prior.mean.size();if(!declared_frontier||!count||n!=2*count+4||prior.covariance.n!=n)return false;
    size_t first=count;for(size_t i=0;i<count;++i)if(prior.knots[i].nominal.acquisition_us==declared_frontier){first=i;break;}
    if(first==count)return false;
    const size_t next_count=count-first,m=2*next_count+4;auto out=prior;
    out.mean.assign(m,0.);out.covariance=InlineMotionSquare(m);
    InlineMotionBuffer<size_t,16> axes;for(size_t i=2*first;i<2*count;++i)axes.push_back(i);
    for(size_t i=2*count;i<n;++i)axes.push_back(i);
    for(size_t i=0;i<m;++i){out.mean[i]=prior.mean[axes[i]];for(size_t j=0;j<m;++j)out.covariance[i][j]=prior.covariance[axes[i]][axes[j]];}
    for(size_t i=0;i<first;++i)out.knots.erase(out.knots.begin());
    out.retired_knots+=first;
    if(!detail::covariancePsd(out.covariance,m))return false;
    result=std::move(out);return true;
}
} // namespace test_local::relative_navigation::conditional_likelihood

#include "support/native_qualification_adapter.hpp"
#include "../tools/support/native_gait_forward.hpp"
#include "observation/experimental/native_integrated_pipeline.hpp"
#include <iostream>

namespace n=practical_native;namespace e=n::experimental;namespace f=native_gait_forward;
namespace {
unsigned checks{};void check(bool yes,const char* why){++checks;if(!yes)throw std::runtime_error(why);}
bool contains(n::NativeEnclosure x,double v){return x.lower<=v&&x.upper>=v;}
f::Trajectory trajectory(){std::vector<f::Knot> knots;
    for(uint64_t k=0;k<=240;++k){const double t=double(k)*.005;f::Knot p;p.time_us=1000000+k*5000;p.sequence=k+1;
        p.position={.05*t+.05*(1-std::cos(6*t))/6,0,.174};p.velocity={.05+.05*std::sin(6*t),0,0};
        p.quaternion=f::axis({0,0,1},.05*t);p.omega={0,0,.05};knots.push_back(p);}return f::Trajectory(knots);}
n::HistorySample packet(size_t role,uint64_t cycle,const f::Trajectory& path,const n::NativeEstimatorModel& m,uint64_t uncertainty,uint64_t period=10000){
    f::Geometry geometry;const uint64_t now=1000000+cycle*period;const double time=double(now)*1e-6;const auto s=path.at(time);
    n::HistorySample out;auto& t=out.timing;t.clock_domain=m.descriptor.clock_domain;t.stream=m.descriptor.streams[role];t.sequence=cycle+1;
    t.earliest_end_us=now-uncertainty;t.latest_end_us=now;t.basis=hexapod_bridge::timing::Basis::AcquisitionBoundsUnqualified;
    t.role=std::array<hexapod_bridge::timing::Role,4>{hexapod_bridge::timing::Role::Sonar,hexapod_bridge::timing::Role::ImuRaw,hexapod_bridge::timing::Role::ImuQuaternion,hexapod_bridge::timing::Role::Flow}[role];
    if(role==0)out.values[0]=f::range(s,geometry);
    if(role==1){const auto a=f::force(s,geometry);for(size_t k=0;k<3;++k){out.values[k]=a[k];out.values[k+3]=s.omega[k];}}
    if(role==2)for(size_t k=0;k<4;++k)out.values[k]=s.quaternion[k];
    if(role==3){const auto value=f::flow(path,geometry,time-.02,time);out.values[0]=value[0]/.001;out.values[1]=value[1]/.001;out.quality=100;t.integration_us=20000;}
    return out;
}
void changing(bool uncertain){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;
    // Jerk <=1.81 m/s^3 and yaw 0.05 rad/s for this declared smooth development
    // motion; existing 2.5/.2/.15 temporal bounds and error budgets are retained.
    e::NativeIntegratedPipeline observer(m);const auto path=trajectory();e::IntegratedEstimatorView out;unsigned ready=0;double maximum_width=0;
    for(uint64_t cycle=0;cycle<100;++cycle){const uint64_t now=1000000+cycle*10000+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%10)||(role==3&&(cycle<2||cycle%2)))continue;
            out=observer.process({packet(role,cycle,path,m,uncertain?500:0),m.descriptor.source_epoch},now,now);}
        out=observer.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        if(cycle<30)continue;
        check(out.observations.vertical.available&&out.current_planar.available,"changing-motion integrated candidate unavailable");++ready;
        const auto true_state=path.at(double(now)*1e-6);
        check(contains(out.observations.vertical.state[0],true_state.position[2]),"current height containment");
        for(size_t k=0;k<2;++k){check(contains(out.current_planar.local_velocity_mps[k],true_state.velocity[k]),"current (not mean) velocity containment");
            maximum_width=std::max(maximum_width,out.current_planar.local_velocity_mps[k].upper-out.current_planar.local_velocity_mps[k].lower);}
        check(!out.observations.flow.available,"current velocity relabelled as old exposure mean");
        check(!out.control_authority&&!out.native_qualified&&!out.current_planar.uncertainty_qualified,"test-local candidate granted authority");
        check(out.geometry_spans&&out.acceleration_spans&&out.current_planar.original_flow.integration_us==20000,"proof span/evidence diagnostics missing");
    }
    check(ready==70&&maximum_width<.12,"conditional development width screen failed");
    std::cout<<"integrated_smooth_motion uncertain="<<uncertain<<" ready="<<ready<<" max_current_velocity_full_width_mps="<<maximum_width<<'\n';
    const uint64_t last=2000000;out=observer.process({{},m.descriptor.source_epoch,n::async::Kind::SourceFault},last,last);
    check(!out.current_planar.available&&!out.observations.vertical.available,"source fault retained integrated result");
    out=observer.process({packet(1,101,path,m,0),m.descriptor.source_epoch},2012000,2012000);
    check(!out.current_planar.available&&out.observations.vertical.status==n::VerticalStatus::SourceFault,"faulted producer silently rearmed");
}
void deliveryAndExpiry(bool local_mode=false,bool imu_point=false,bool recenter=false,bool shared=false,bool shared_height=false,bool coupled=false,bool impulse=false){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;
    const bool extended=local_mode||imu_point||shared;const auto path=trajectory();const auto strategy=extended?e::IntegratedVerticalStrategy::RangeRateIntersection:e::IntegratedVerticalStrategy::JointSet;
    const e::IntegratedSpanPolicy spans{extended?1000U:5000U,local_mode,imu_point,recenter,shared,shared_height,coupled,impulse};
    e::NativeIntegratedPipeline normal(m,strategy,extended,true,extended,spans),permuted(m,strategy,extended,true,extended,spans);e::IntegratedEstimatorView a,b;
    for(uint64_t cycle=0;cycle<100;++cycle){const uint64_t now=1000000+cycle*10000+2000;std::vector<n::HistorySample> packets;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%10)||(role==3&&(cycle<2||cycle%2||cycle>60)))continue;packets.push_back(packet(role,cycle,path,m,500));}
        for(const auto& p:packets)normal.process({p,m.descriptor.source_epoch},now,now);
        for(auto i=packets.rbegin();i!=packets.rend();++i)permuted.process({*i,m.descriptor.source_epoch},now,now);
        // Exact duplicates are retained identities, not independent evidence.
        if(cycle==50)normal.process({packets.back(),m.descriptor.source_epoch},now,now);
        a=normal.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        b=permuted.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        if(cycle<30)continue;
        check(a.current_planar.available==b.current_planar.available,"same source history had arrival-order availability");
        check(a.observations.vertical.available&&b.observations.vertical.available,"flow expiry suppressed independent vertical estimate");
        if(a.current_planar.available)for(size_t k=0;k<2;++k){
            check(std::abs(a.current_planar.local_velocity_mps[k].lower-b.current_planar.local_velocity_mps[k].lower)<1e-10&&
                std::abs(a.current_planar.local_velocity_mps[k].upper-b.current_planar.local_velocity_mps[k].upper)<1e-10,"arrival order or duplicate changed integrated enclosure");}
        if(cycle>63)check(!a.current_planar.available,"oldest flow exposure silently refreshed by current IMU");
    }
    check(a.current_planar.error==e::TransportError::Stale,"expired original flow lost diagnostic");
    // A reversed processing clock permanently faults this instance.
    a=normal.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},1000000,1000000);
    check(!a.current_planar.available&&a.observations.vertical.status==n::VerticalStatus::SourceFault,"clock reversal admitted current velocity");
}
void missingCalibration(){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;
    m.descriptor.evidence[size_t(n::Premise::FlowUnitsScale)].state=n::State::Unknown;m.vertical.descriptor=m.descriptor;
    const auto path=trajectory();e::NativeIntegratedPipeline observer(m);e::IntegratedEstimatorView out;
    for(uint64_t cycle=0;cycle<45;++cycle){const auto now=1000000+cycle*10000+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%10)||(role==3&&(cycle<2||cycle%2)))continue;
            observer.process({packet(role,cycle,path,m,0),m.descriptor.source_epoch},now,now);}
        out=observer.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);}
    check(out.observations.height.available&&out.observations.vertical.available&&!out.current_planar.available,"unknown flow calibration either granted velocity or discarded independent height");
    auto corrupt=packet(1,46,path,m,0);corrupt.values[0]=NAN;out=observer.process({corrupt,m.descriptor.source_epoch},1462000,1462000);
    check(!out.current_planar.available&&out.observations.vertical.status==n::VerticalStatus::SourceFault,"invalid packet did not fault integrated history");
}
void rangeIntersection(){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;m.temporal.force_rate_mps3=100000;
    // Deliberately conservative motion premise, unchanged sensor errors. Both
    // candidates get the SAME bound and packets; only use of already-declared
    // range-rate constraints differs. This is not native qualification.
    e::NativeIntegratedPipeline joint(m),range(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true),
        contracted(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true);const auto path=trajectory();
    e::IntegratedEstimatorView a,b;unsigned jr=0,rr=0;double max_width=0;
    for(uint64_t cycle=0;cycle<100;++cycle){const uint64_t now=1000000+cycle*10000+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%10)||(role==3&&(cycle<2||cycle%2)))continue;
            const n::async::Input input{packet(role,cycle,path,m,500),m.descriptor.source_epoch};joint.process(input,now,now);range.process(input,now,now);contracted.process(input,now,now);}
        a=joint.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);b=range.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        const auto c=contracted.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
        if(cycle<30)continue;
        jr+=a.current_planar.available;rr+=b.current_planar.available;check(b.selected_vertical_available&&b.current_planar.available,"range-rate intersection failed conservative-force development case");
        const auto truth=path.at(double(now)*1e-6);check(contains(b.selected_vertical_state[0],truth.position[2]),"range-derived current height lost truth");
        for(size_t k=0;k<2;++k)check(contains(b.current_planar.local_velocity_mps[k],truth.velocity[k]),"range-constrained integrated velocity lost truth");
        check(c.current_planar.available,"linear contraction lost a valid integrated output");
        for(size_t k=0;k<2;++k){const auto x=c.current_planar.local_velocity_mps[k],original=b.current_planar.local_velocity_mps[k];
            check(contains(x,truth.velocity[k]),"linear contraction lost independent trajectory truth");
            check(x.lower>=original.lower&&x.upper<=original.upper,"linear contraction widened complete pipeline result");}
        check(b.range_vertical.original_support[0].latest_end_us<=now&&now-b.range_vertical.original_support[0].earliest_end_us<=150000,"derived vertical renewed sonar age");
        max_width=std::max(max_width,b.current_planar.local_velocity_mps[0].upper-b.current_planar.local_velocity_mps[0].lower);
    }
    check(rr==70&&jr<rr&&max_width<.12,"range/motion constraints failed availability or conditional width screen");
    std::cout<<"range_constraint_development joint_ready="<<jr<<" range_ready="<<rr<<" max_current_velocity_full_width_mps="<<max_width<<'\n';
}
void sameTimeReuse(bool contraction,bool local_mode=false,bool imu_point=false,bool recenter=false,bool shared=false,bool shared_height=false,bool coupled=false,bool impulse=false){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;
    const e::IntegratedSpanPolicy spans{local_mode||imu_point||shared?1000U:5000U,local_mode,imu_point,recenter,shared,shared_height,coupled,impulse};
    const auto path=trajectory();e::NativeIntegratedPipeline cached(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,contraction,spans),
        reference(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,false,contraction,spans);
    unsigned audits=0;
    if(coupled)reference.setCoupledMotionAudit([&](const auto& graph,const auto& offset,const auto& solved){
        ++audits;check(graph.available&&offset.available&&solved.available&&graph.equation.original_flow.sequence==solved.original_flow.sequence&&
            offset.equation.original_flow.sequence==solved.original_flow.sequence,
            "read-only diagnostic hook received invalid/different source graph");});
    double maximum_difference=0;
    const auto interval_equal=[&](n::NativeEnclosure a,n::NativeEnclosure b){maximum_difference=std::max({maximum_difference,std::abs(a.lower-b.lower),std::abs(a.upper-b.upper)});
        return std::abs(a.lower-b.lower)<1e-10&&std::abs(a.upper-b.upper)<1e-10;};
    const auto equal=[&](const e::IntegratedEstimatorView& a,const e::IntegratedEstimatorView& b){
        check(a.current_planar.available==b.current_planar.available&&a.current_planar.error==b.current_planar.error&&
            a.selected_vertical_available==b.selected_vertical_available&&a.observations.vertical.status==b.observations.vertical.status,"same-time cache changed availability/status");
        if(a.selected_vertical_available)for(size_t k=0;k<2;++k)check(interval_equal(a.selected_vertical_state[k],b.selected_vertical_state[k]),"same-time cache changed vertical bounds");
        if(a.current_planar.available)for(size_t k=0;k<2;++k)check(interval_equal(a.current_planar.local_velocity_mps[k],b.current_planar.local_velocity_mps[k]),"same-time cache changed current velocity bounds");
    };
    e::IntegratedEstimatorView a,b;unsigned reused=0;
    for(uint64_t cycle=0;cycle<70;++cycle){const uint64_t now=1000000+cycle*10000+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%10)||(role==3&&(cycle<2||cycle%2)))continue;
            const n::async::Input input{packet(role,cycle,path,m,500),m.descriptor.source_epoch};a=cached.process(input,now,now);b=reference.process(input,now,now);
            check(!a.reused_same_time_evaluation,"new same-time evidence failed to invalidate cache");equal(a,b);}
        const n::async::Input tick{{},m.descriptor.source_epoch,n::async::Kind::Tick};a=cached.process(tick,now,now);b=reference.process(tick,now,now);equal(a,b);
        const bool flow_cycle=cycle>=2&&cycle%2==0;
        check(a.reused_same_time_evaluation==flow_cycle&&!b.reused_same_time_evaluation&&
            (!a.reused_same_time_evaluation||!a.observations.new_flow_evidence),"same-time reuse masqueraded as new measurement");reused+=a.reused_same_time_evaluation;
        if(flow_cycle){const n::async::Input duplicate{packet(3,cycle,path,m,500),m.descriptor.source_epoch};a=cached.process(duplicate,now,now);b=reference.process(duplicate,now,now);equal(a,b);
            check(a.reused_same_time_evaluation&&!a.observations.new_flow_evidence,"exact duplicate bypassed same-time identity reuse");}
        a=cached.process(tick,now+1,now+1);b=reference.process(tick,now+1,now+1);equal(a,b);check(!a.reused_same_time_evaluation,"cache reused across processing-time change");
    }
    check(reused==34,"cache equivalence stream incomplete");
    if(coupled)check(audits>0,"read-only graph audit never exercised");
    const n::async::Input tick{{},m.descriptor.source_epoch,n::async::Kind::Tick};a=cached.process(tick,1722001,1722001);b=reference.process(tick,1722001,1722001);equal(a,b);
    check(!a.current_planar.available&&!a.reused_same_time_evaluation,"cache renewed expired original exposure");
    // A conflicting identity at exactly the cached time must fault BEFORE lookup.
    auto corrupt=packet(1,69,path,m,500);corrupt.values[0]+=.1;
    a=cached.process({corrupt,m.descriptor.source_epoch},1722001,1722001);
    check(!a.current_planar.available&&a.observations.vertical.status==n::VerticalStatus::SourceFault&&!a.reused_same_time_evaluation,"cached result masked conflicting duplicate");
    std::cout<<"same_time_reuse contraction="<<contraction<<" local="<<local_mode<<" imu_point="<<imu_point<<" equivalence_tolerance=1e-10 max_endpoint_difference="<<maximum_difference<<"\n";
}
void contradictoryMotion(){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;
    e::NativeIntegratedPipeline observer(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true);const auto path=trajectory();e::IntegratedEstimatorView out;
    for(uint64_t cycle=0;cycle<=44;++cycle){const uint64_t now=1000000+cycle*10000+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%10)||(role==3&&(cycle<2||cycle%2)))continue;
            auto p=packet(role,cycle,path,m,0);if(cycle==44&&role==1)p.values[0]+=20;
            observer.process({p,m.descriptor.source_epoch},now,now);}
        out=observer.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},now,now);
    }
    check(out.selected_vertical_available&&!out.current_planar.available&&out.current_planar.error==e::TransportError::Invalid,
        "contradictory planar motion premise was saturated/discarded instead of rejected");
    check(out.reused_same_time_evaluation,"invalid final-flow evaluation not cached for identical tick");
}
void localProofs(uint64_t period,uint64_t analysis_period=0,bool imu_point=false,bool recenter=false,bool shared=false,bool shared_height=false,bool coupled=false,bool impulse=false){auto m=native_qualification::candidate(false,true);m.geometry.planar_acceleration_bound_mps2=.31;
    if(!analysis_period)analysis_period=period;
    e::NativeIntegratedPipeline fine(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,{1000,false}),
        local(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,{1000,!imu_point&&!shared,imu_point,recenter,shared,shared_height,coupled,impulse});const auto path=trajectory();
    unsigned ready=0;double max_width=0;
    for(uint64_t cycle=0;cycle<900000/period;++cycle){const uint64_t now=1000000+cycle*period+2000;
        for(size_t role=0;role<4;++role){if((role==0&&cycle%(100000/period))||(role==3&&(cycle<20000/period||cycle%(20000/period))))continue;
            const n::async::Input p{packet(role,cycle,path,m,500,period),m.descriptor.source_epoch};fine.process(p,now,now);local.process(p,now,now);}
        if(cycle*period%analysis_period)continue;
        const n::async::Input tick{{},m.descriptor.source_epoch,n::async::Kind::Tick};const auto a=fine.process(tick,now,now),b=local.process(tick,now,now);
        if(cycle*period<300000)continue;
        check(a.current_planar.available&&b.current_planar.available,"local multi-support pipeline unavailable");++ready;
        const auto truth=path.at(double(now)*1e-6);
        for(size_t k=0;k<2;++k){const auto x=b.current_planar.local_velocity_mps[k],old=a.current_planar.local_velocity_mps[k];
            check(contains(x,truth.velocity[k]),"multi-support pipeline lost independent current truth");
            check(x.lower>=old.lower-1e-12&&x.upper<=old.upper+1e-12,"multi-support widened same-partition result");
            max_width=std::max(max_width,x.upper-x.lower);}
        if(imu_point){check(b.imu_point_velocity.available&&b.independent_body_constraint.available&&b.imu_to_body.available,"point/body mandatory proofs missing");
            const auto ell=f::rotate(f::matrix(truth.quaternion),f::cross(truth.omega,f::Geometry{}.imu_origin));
            for(size_t k=0;k<2;++k)check(contains(b.imu_point_velocity.local_velocity_mps[k],truth.velocity[k]+ell[k]),"typed pipeline IMU-point reference lost");
            check(b.imu_to_body.source.earliest_us==now&&b.imu_to_body.source.evidence[0].latest_end_us<now,"query transform renewed source timestamp");}
        else if(shared){check(b.shared_offset_available&&b.independent_body_constraint.available,"shared exposure/body mandatory proof missing");
            if(coupled)check(b.coupled_motion_available&&b.coupled_motion_passes==16,"coupled motion premise unavailable or bypassed");
            for(const auto& source:b.shared_attitude_endpoints)check(source.role==hexapod_bridge::timing::Role::ImuQuaternion&&source.latest_end_us<=now&&now-source.earliest_end_us<=50000,"shared endpoint source times lost or renewed");}
        else check(b.acceleration_premise_count==4*b.acceleration_spans&&b.original_acceleration_support_count>=4,"multi-support witnesses not retained");
        for(size_t k=0;k<b.original_acceleration_support_count;++k){const auto& source=b.original_acceleration_support[k];const auto role=n::historyRole(source.role);
            check(role&&(*role==1||*role==2)&&source.stream==m.descriptor.streams[*role]&&source.latest_end_us<=now&&now-source.earliest_end_us<=50000,"retained proof source identity/time invalid");}
    }
    check(max_width<.12,"smooth local-proof development width screen failed");
    std::cout<<"local_acceleration_support imu_hz="<<1000000/period<<" analysis_hz="<<1000000/analysis_period<<" imu_point="<<imu_point<<" recenter="<<recenter<<" shared="<<shared<<" shared_height="<<shared_height<<" coupled="<<coupled<<" impulse="<<impulse<<" ready="<<ready<<" max_current_velocity_full_width_mps="<<max_width<<'\n';
    e::NativeIntegratedPipeline invalid(m,e::IntegratedVerticalStrategy::RangeRateIntersection,true,true,true,{500,true});
    const auto bad=invalid.process({{},m.descriptor.source_epoch,n::async::Kind::Tick},1002000,1002000);
    check(!bad.current_planar.available&&bad.observations.vertical.status==n::VerticalStatus::SourceFault,"unsupported numerical partition admitted");
}
}
int main(){try{changing(false);changing(true);deliveryAndExpiry();deliveryAndExpiry(true);deliveryAndExpiry(false,true);deliveryAndExpiry(false,true,true);deliveryAndExpiry(false,false,false,true);deliveryAndExpiry(false,false,false,true,true);deliveryAndExpiry(false,false,false,true,false,true);deliveryAndExpiry(false,false,false,true,false,true,true);missingCalibration();rangeIntersection();sameTimeReuse(false);sameTimeReuse(true);sameTimeReuse(true,true);sameTimeReuse(true,false,true);sameTimeReuse(true,false,true,true);sameTimeReuse(true,false,false,false,true);sameTimeReuse(true,false,false,false,true,true);sameTimeReuse(true,false,false,false,true,false,true);sameTimeReuse(true,false,false,false,true,false,true,true);contradictoryMotion();localProofs(10000);localProofs(5000);localProofs(5000,10000);localProofs(10000,10000,true);localProofs(5000,10000,true);localProofs(10000,10000,true,true);localProofs(5000,10000,true,true);localProofs(10000,10000,false,false,true);localProofs(5000,10000,false,false,true);localProofs(10000,10000,false,false,true,true);localProofs(5000,10000,false,false,true,true);localProofs(10000,10000,false,false,true,false,true);localProofs(5000,10000,false,false,true,false,true);localProofs(10000,10000,false,false,true,false,true,true);localProofs(5000,10000,false,false,true,false,true,true);std::cout<<"native_integrated_pipeline checks="<<checks<<" control_admission=false hardware_io=false\n";return 0;}
catch(const std::exception& x){std::cerr<<x.what()<<'\n';return 1;}}

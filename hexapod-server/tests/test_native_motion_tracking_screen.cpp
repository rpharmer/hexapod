#include "native_motion_tracking_screen.hpp"
#include "native_height_response_screen.hpp"
#include "native_foot_tracking_screen.hpp"
#include "foot_planners.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

static void check(bool value,const char* why){if(!value)throw std::runtime_error(why);}
static RobotState evidence(){
    RobotState s;s.valid=s.has_body_twist_state=s.has_imu=true;s.timestamp_us.value=100000;
    s.estimation_evidence.simulated=s.estimation_evidence.independent_body_gyro=true;
    s.imu.valid=true;s.imu.source=ImuSourceKind::PhysicsSimulation;
    auto& e=s.probabilistic_control;e.enabled=e.applied=e.velocity=true;e.consistent_samples=3;
    e.epoch=1;e.expires_at_us=200000;e.policy="native_atomic_completed_state_probe_v1";return s;
}
static double constant(double dt){
    NativeMotionTrackingScreen tracker;auto s=evidence();BodyTwist r;r.linear_mps.x=.05;
    BodyTwist out;
    for(int n=0;n<int(4/dt);++n)out=tracker.update(s,r,r,true,dt,1,true);
    return out.linear_mps.x;
}
int main(){try{
    {
        // The integrated consumer has a distinct diagnostic name, but the
        // qualified tracking/scheduling equations must remain identical.
        NativeMotionTrackingScreen probe,integrated;
        for(unsigned k=0;k<800;++k){
            auto a=evidence();a.timestamp_us.value+=k*5000;
            a.probabilistic_control.policy="native_coherent_completed_state_probe_v1";
            a.probabilistic_control.height=true;a.probabilistic_control.estimate_us=a.timestamp_us.value;
            a.probabilistic_control.expires_at_us=a.timestamp_us.value+5000;
            a.body_twist_state.body_trans_mps={.02*std::sin(k*.03),.01*std::cos(k*.02),0};
            auto b=a;b.probabilistic_control.policy="native_coherent_completed_state_v1";
            BodyTwist r;r.linear_mps={k<400?.04:-.03,k%160<80?.06:-.04,0};r.angular_radps.z=.1*std::sin(k*.01);
            const auto da=nativeGaitDemand(a,r,probe.diagnostics(),a.timestamp_us.value+5000,true);
            const auto db=nativeGaitDemand(b,r,integrated.diagnostics(),b.timestamp_us.value+5000,true);
            check(da.coordinated==db.coordinated&&da.twist.linear_mps.x==db.twist.linear_mps.x&&
                  da.twist.linear_mps.y==db.twist.linear_mps.y&&da.twist.angular_radps.z==db.twist.angular_radps.z,
                  "integrated policy changed gait demand equations");
            const auto x=probe.update(a,r,r,true,.005,1,true,true,true,true);
            const auto y=integrated.update(b,r,r,true,.005,1,true,true,true,true);
            check(x.linear_mps.x==y.linear_mps.x&&x.linear_mps.y==y.linear_mps.y&&x.angular_radps.z==y.angular_radps.z,
                  "integrated policy changed bounded PI equations");
        }
    }
    {
        auto st=evidence();st.probabilistic_control.height=true;
        st.probabilistic_control.policy="native_coherent_completed_state_probe_v1";
        st.probabilistic_control.estimate_us=100000;
        NativeMotionTrackingScreen t;BodyTwist requested;requested.linear_mps.y=.06;
        t.update(st,requested,requested,true,.005,1,true,true,true,true);
        auto previous=t.diagnostics();
        check(previous.source_epoch==1&&previous.source_query_us==100000,"issued command lost source identity");
        previous.output.linear_mps.y=.08;previous.desired.linear_mps.y=.4;
        auto result=nativeGaitDemand(st,requested,previous,105000,true);
        check(result.coordinated&&result.twist.linear_mps.y==.08,
              "cadence used unbounded desired correction instead of issued command");
        const auto saved=previous;
        for(int variant=0;variant<11;++variant){
            auto bad=st;auto history=previous;uint64_t now=105000;bool selected=true;
            if(variant==0)selected=false;
            if(variant==1)bad.estimation_evidence.simulated=false;
            if(variant==2)bad.probabilistic_control.epoch=2;
            if(variant==3)history.source_query_us=0;
            if(variant==4)history.source_query_us=100001;
            if(variant==5)now=200001;
            if(variant==6){history.source_query_us=1;}
            if(variant==7)history.output.linear_mps.y=std::numeric_limits<double>::quiet_NaN();
            if(variant==8)history.active=false;
            if(variant==9)bad.probabilistic_control.policy="native_atomic_completed_state_probe_v1";
            if(variant==10)bad.probabilistic_control.estimate_us=99999;
            result=nativeGaitDemand(bad,requested,history,now,selected);
            check(!result.coordinated&&result.twist.linear_mps.y==.06,
                  "unavailable source/epoch/time/selection changed scheduler demand");
        }
        check(previous.output.linear_mps.y==saved.output.linear_mps.y&&
              st.probabilistic_control.estimate_us==100000,"scheduling renewed or modified source evidence");
        t.reset();check(!t.diagnostics().source_epoch&&!t.diagnostics().source_query_us,
                        "tracker reset retained a scheduling source");
    }
    // Re-evaluate the original speed*duration law, not an arbitrary enlarged
    // allowance. Constant demand stays identical; deceleration cannot shrink
    // an already consumed plant budget; invalid timing never makes infinity.
    check(std::abs(nativeTrackingStrokeBudget(.012,{.02,0,0},.6,1)-.012)<1e-12,"constant stroke budget changed");
    check(std::abs(nativeTrackingStrokeBudget(.012,{-.08,0,0},.6,1)-.048)<1e-12,"accelerating/reversing stroke retained stale speed");
    check(nativeTrackingStrokeBudget(.048,{.01,0,0},.6,1)==.048,"deceleration shrank consumed allowance");
    check(std::abs(nativeTrackingStrokeBudget(.012,{.03,.04,0},.6,2)-.015)<1e-12,"stroke budget used an axis instead of planar speed");
    check(nativeTrackingStrokeBudget(.012,{.08,0,0},.6,0)==.012,"zero cadence made an unbounded allowance");
    check(nativeTrackingStrokeBudget(.012,{std::numeric_limits<double>::quiet_NaN(),0,0},.6,1)==.012,"nonfinite velocity corrupted budget");
    RobotState no_capture;SwingFootInputs sw;
    sw.anchor={.15,.2,-.14};sw.stance_end={.19,.2,-.14};sw.swing_span=.4;sw.f_hz=1;
    sw.step_length_m=.06;sw.swing_height_m=.03;sw.static_stability_margin_m=.1;
    BodyTwist corrected;corrected.linear_mps.x=.08;corrected.angular_radps.z=.4;
    sw.v_liftoff_body=supportFootVelocityAt(sw.stance_end,corrected);
    const auto swing=resolveSwingPlan(no_capture,corrected,sw);
    Vec3 landing,landing_velocity;evalSwingPlan(swing,1,landing,landing_velocity);
    const auto next_stance_velocity=supportFootVelocityAt(landing,corrected);
    check(std::hypot(landing_velocity.x-next_stance_velocity.x,landing_velocity.y-next_stance_velocity.y)<1e-12,
          "swing touchdown derivative mismatches corrected stance twist");
    auto s=evidence();BodyTwist request;request.linear_mps.x=.1;request.angular_radps.z=.2;
    NativeMotionTrackingScreen tracker;auto first=tracker.update(s,request,request,true,.005,1,true);
    const control_config::LocomotionCommandConfig limits;
    check(first.linear_mps.x<=limits.max_linear_accel_xy_mps2*.005+1e-9&&
          first.angular_radps.z<=limits.max_angular_accel_radps2*.005+1e-9,"feedback bypassed acceleration limits");
    check(tracker.diagnostics().active&&tracker.diagnostics().saturated,"missing active/limit diagnostic");
    check(tracker.diagnostics().integral.x>0,"temporary slew limiting froze useful integral correction");
    check(tracker.diagnostics().output.linear_mps.x==first.linear_mps.x&&
          tracker.diagnostics().output.angular_radps.z==first.angular_radps.z,"diagnostic output is not the emitted PI request");
    check(tracker.diagnostics().desired.linear_mps.x>first.linear_mps.x,"diagnostic failed to distinguish desired and slew-limited output");
    for(int variant=0;variant<10;++variant){
        auto denied=s;if(variant==0)denied.estimation_evidence.simulated=false;
        if(variant==1)denied.probabilistic_control.expires_at_us=99999;
        if(variant==2)denied.probabilistic_control.policy="simulation_statistical_mean_v1";
        if(variant==3)denied.estimation_evidence.independent_body_gyro=false;
        if(variant==4)denied.imu.source=ImuSourceKind::PhysicalUnqualified;
        if(variant==5)denied.probabilistic_control.velocity=false;
        if(variant==6)denied.probabilistic_control.epoch=0;
        if(variant==7)denied.probabilistic_control.applied=false;
        if(variant==8)denied.probabilistic_control.consistent_samples=2;
        if(variant==9)denied.valid=false;
        auto out=tracker.update(denied,request,request,true,.005,1,true);
        check(!tracker.diagnostics().active&&out.linear_mps.x==request.linear_mps.x,"unavailable evidence activated PI");
        check(vecNorm(tracker.diagnostics().output.linear_mps)==0,"invalid evidence retained an active output diagnostic");
    }
    {
        auto state = evidence();
        BodyTwist walk{};
        walk.linear_mps.x = .05;
        NativeMotionTrackingScreen tracker;
        for (int tick = 0; tick < 20; ++tick) tracker.update(state, walk, walk, true, .005, 1., true);
        const double learned = tracker.diagnostics().integral.x;
        check(learned > 0.0, "the walking trace must exercise integral memory");
        for (int tick = 0; tick < 20; ++tick) {
            tracker.update(state, {}, {}, true, .005, 1., true, true, false, false, false, true);
            const auto held = tracker.diagnostics();
            check(held.integral.x == learned && held.desired.linear_mps.x == 0.0,
                  "a measured support hold must preserve integral memory without applying it");
        }
        tracker.update(state, walk, walk, true, .005, 1., true, true);
        check(tracker.diagnostics().integral.x > learned, "ordinary stance must resume tracking from preserved memory");
    }
    check(std::abs(constant(.005)-constant(.01))<.001,"constant-input integral depends excessively on cadence");
    for (const double direction : {-1.0, 1.0}) {
        BodyTwist request;
        request.linear_mps.x = direction * .05;
        for (const double speed : {-.15, .15}) {
            auto state = evidence();
            state.body_twist_state.body_trans_mps.x = direction * speed;
            NativeMotionTrackingScreen baseline, bounded;
            baseline.update(state, request, request, true, .005, 1., true);
            bounded.update(state, request, request, true, .005, 1., true, false, false, false, true);
            const auto normal = baseline.diagnostics();
            const auto limited = bounded.diagnostics();
            const double removed_p = speed < 0.0 ? direction * -speed : 0.0;
            check(std::abs(normal.desired.linear_mps.x - limited.desired.linear_mps.x - removed_p) < 1e-12,
                  "opposing feedback limit should preserve same-direction braking");
            check(normal.integral.x == limited.integral.x,
                  "opposing feedback limit should preserve signed integral error");
        }
    }
    {
        auto state=evidence();
        state.probabilistic_control.policy="native_coherent_completed_state_v1";
        for(const double requested_y:{-.10,-.06,-.03,.03,.06,.10}){
            BodyTwist request;
            request.linear_mps.y=requested_y;
            state.body_twist_state.body_trans_mps.y=requested_y;
            NativeMotionTrackingScreen bundle,reference;
            state.probabilistic_control.native_simulation_bundle=false;
            reference.update(state,request,request,true,.005,1,true,true,true,true);
            state.probabilistic_control.native_simulation_bundle=true;
            bundle.update(state,request,request,true,.005,1,true,true,true,true);
            const double want=bundle.diagnostics().desired.linear_mps.y;
            const double original=reference.diagnostics().desired.linear_mps.y;
            check(original==kNativeLateralFeedforward*requested_y,"reference fit changed");
            if(std::abs(requested_y)<=.06){
                check(want==original,"calibrated lateral response changed");
            }else{
                const double correction=std::copysign((kNativeLateralFeedforward-1.)*.06,requested_y);
                check(std::abs(want-(requested_y+correction))<1e-12,"lateral correction exceeded calibrated span");
                NativeMotionTrackingScreen overspeed;
                state.body_twist_state.body_trans_mps.y=2*requested_y;
                overspeed.update(state,request,request,true,.005,1,true,true,true,true);
                const auto diagnostics=overspeed.diagnostics();
                const double nominal=diagnostics.desired.linear_mps.y-diagnostics.integral.y;
                check(std::abs(nominal-std::copysign(kNativeLateralFeedforward*.06,requested_y))<1e-12,
                      "lateral overspeed should shed only the uncalibrated increment");
            }
        }
    }
    {
        auto st=evidence();st.probabilistic_control.policy="native_coherent_completed_state_probe_v1";
        BodyTwist r;r.linear_mps={.02,.06,0};r.angular_radps.z=.1;
        NativeMotionTrackingScreen nominal,pulse;
        nominal.update(st,r,r,true,.005,1,true,false,true,true);
        st.body_twist_state.body_trans_mps.y=.1;
        pulse.update(st,r,r,true,.005,1,true,false,true,true);
        const auto a=nominal.diagnostics(),b=pulse.diagnostics();
        check(std::abs(a.desired.linear_mps.y-(kNativeLateralFeedforward*.06+.0003))<1e-12,
              "integral comparator changed identified nominal response");
        check(std::abs(a.desired.linear_mps.y-b.desired.linear_mps.y-.0005)<1e-12,
              "lateral contact pulse retained an algebraic proportional path");
        check(a.desired.linear_mps.x==b.desired.linear_mps.x&&
              a.desired.angular_radps.z==b.desired.angular_radps.z,"lateral comparator changed other axes");
        check(b.integral.y<0&&st.body_twist_state.body_trans_mps.y==.1,
              "lateral comparator discarded evidence or modified posterior");
        NativeMotionTrackingScreen without_fit,baseline;
        without_fit.update(st,r,r,true,.005,1,true,false,false,true);
        baseline.update(st,r,r,true,.005,1,true,false,false,false);
        check(without_fit.diagnostics().desired.linear_mps.y==baseline.diagnostics().desired.linear_mps.y,
              "integral comparator activated without identified nominal response");
        st.probabilistic_control.policy="native_atomic_completed_state_probe_v1";
        NativeMotionTrackingScreen ordinary,ordinary_flagged;
        ordinary.update(st,r,r,true,.005,1,true,false,true,false);
        ordinary_flagged.update(st,r,r,true,.005,1,true,false,true,true);
        check(ordinary.diagnostics().desired.linear_mps.y==ordinary_flagged.diagnostics().desired.linear_mps.y,
              "ordinary policy used coherent integral comparator");
        // Synthetic first-order unit plant: checks correction sign/cadence,
        // not a substitute for the articulated gait or uncertainty campaign.
        double finals[2]{};
        for(unsigned variant=0;variant<2;++variant){
            const double dt=variant?.01:.005;double velocity=0;
            NativeMotionTrackingScreen controller;auto input=evidence();
            input.probabilistic_control.policy="native_coherent_completed_state_probe_v1";
            BodyTwist target;target.linear_mps.y=.06;
            for(unsigned n=0;n<unsigned(4/dt);++n){
                input.body_twist_state.body_trans_mps.y=velocity;
                const auto out=controller.update(input,target,target,true,dt,1,true,false,true,true);
                velocity+=(-std::expm1(-dt/.12))*(out.linear_mps.y/kNativeLateralFeedforward-velocity);
                check(std::abs(out.linear_mps.y)<=limits.max_abs_linear_y_mps,
                      "integral comparator bypassed command cap");
            }
            finals[variant]=velocity;
            check(std::abs(velocity-.06)<.002,"integral comparator has wrong steady correction sign");
        }
        check(std::abs(finals[0]-finals[1])<.001,"integral comparator changes excessively with cadence");
    }
    {
        auto st=evidence();st.probabilistic_control.policy="native_coherent_completed_state_probe_v1";
        BodyTwist r;r.linear_mps={.02,.06,0};r.angular_radps.z=.1;
        NativeMotionTrackingScreen nominal,identified;
        nominal.update(st,r,r,true,.005,1,true,false,false);
        identified.update(st,r,r,true,.005,1,true,false,true);
        const auto a=nominal.diagnostics(),b=identified.diagnostics();
        check(std::abs(b.desired.linear_mps.y-a.desired.linear_mps.y-
                       (kNativeLateralFeedforward-1)*r.linear_mps.y)<1e-12,
              "lateral identification changed feedback rather than nominal reference");
        check(a.integral.y==b.integral.y&&a.desired.linear_mps.x==b.desired.linear_mps.x&&
              a.desired.angular_radps.z==b.desired.angular_radps.z,"lateral feed-forward changed other axes or integral gain");
        check(vecNorm(b.output.linear_mps)<=limits.max_linear_accel_xy_mps2*.005+1e-12,
              "identified reference bypassed acceleration bound");
        st.body_twist_state.body_trans_mps.y=.01;
        NativeMotionTrackingScreen pulse;
        pulse.update(st,r,r,true,.005,1,true,false,true);
        check(std::abs((b.desired.linear_mps.y-pulse.diagnostics().desired.linear_mps.y)-.01005)<1e-12,
              "nominal lateral feed-forward amplified measured contact pulse");
        st=evidence();NativeMotionTrackingScreen ordinary,flagged;
        ordinary.update(st,r,r,true,.005,1,true,false,false);
        flagged.update(st,r,r,true,.005,1,true,false,true);
        check(ordinary.diagnostics().desired.linear_mps.y==flagged.diagnostics().desired.linear_mps.y,
              "ordinary state policy used coherent-only calibration");
        st.estimation_evidence.simulated=false;
        flagged.update(st,r,r,true,.005,1,true,false,true);
        check(!flagged.diagnostics().active,"physical evidence used lateral calibration");
    }
    {
        auto st=evidence();st.probabilistic_control.height=true;
        NativeHeightResponseScreen height(.1);
        check(height.update(st,.01,100000,true)==.01,"height command initialization jumped");
        const auto step=height.update(st,0,105000,true);
        check(std::abs(step-.01*std::exp(-.005/.1))<1e-12,"height correction used wrong bandwidth");
        check(st.probabilistic_control.estimate_us==0&&st.body_twist_state.body_trans_m.z==0,
              "command filter mutated estimator evidence");
        check(height.update(st,.002,110000,false)==.002,"height response bypassed default-off guard");
        height.update(st,.01,115000,true);
        st.probabilistic_control.epoch=2;
        check(height.update(st,.003,120000,true)==.003,"height response carried an old epoch correction");
        check(height.update(st,.004,200001,true)==.004,"expired height evidence retained command memory");
        for(unsigned variant=0;variant<4;++variant){
            auto good=evidence();good.probabilistic_control.height=true;
            NativeHeightResponseScreen fenced(.1);fenced.update(good,.01,100000,true);
            auto bad=good;
            if(variant==0)bad.estimation_evidence.simulated=false;
            if(variant==1)bad.probabilistic_control.height=false;
            if(variant==2)bad.probabilistic_control.applied=false;
            if(variant==3)bad.imu.source=ImuSourceKind::PhysicalUnqualified;
            check(fenced.update(bad,.002,105000,true)==.002,"ineligible height evidence used command memory");
            check(fenced.update(good,.003,110000,true)==.003,"height response silently reused fenced history");
        }
        double final[2]{};
        for(unsigned variant=0;variant<2;++variant){
            NativeHeightResponseScreen response(.1);auto input=evidence();input.probabilistic_control.height=true;
            input.probabilistic_control.expires_at_us=2000000;
            response.update(input,0,100000,true);
            const uint64_t dt=variant?10000:5000;
            for(uint64_t time=100000+dt;time<=1100000;time+=dt)final[variant]=response.update(input,.01,time,true);
        }
        check(std::abs(final[0]-final[1])<1e-12,"height response depends on control cadence");
    }
    for(bool stop:{false,true}){
        NativeMotionTrackingScreen axes;auto st=evidence();BodyTwist r;r.linear_mps={.04,.04,0};
        for(unsigned i=0;i<100;++i)axes.update(st,r,r,true,.005,1,true,true);
        const double y_before=axes.diagnostics().integral.y;
        r.linear_mps.x=stop?0:-.04; // Whole-vector dot product is >=0.
        axes.update(st,r,r,true,.005,1,true,true);
        check(std::abs(axes.diagnostics().integral.x-(stop?0:-.0002))<1e-12,
              "turning reference retained a stopped/reversed component's integral");
        check(axes.diagnostics().integral.y>y_before,"one-axis reset erased continuing-axis correction");
    }
    {
        NativeHeightReferenceTransport reference;auto st=evidence();st.probabilistic_control.height=true;
        const auto at=[&](uint64_t time){st.timestamp_us.value=time;st.probabilistic_control.estimate_us=time;return reference.update(st,time,true);};
        st.body_twist_state.body_trans_m.z=.14;st.body_twist_state.body_trans_mps.z=.1;
        check(at(100000).clear,"height reference startup kept previous anchors");
        st.body_twist_state.body_trans_m.z=.1405;
        auto heave=at(105000);
        check(heave.active&&!heave.clear&&std::abs(heave.shift_m)<1e-12,"real heave moved ground anchors");
        st.body_twist_state.body_trans_m.z=.151;
        check(std::abs(at(110000).shift_m-.01)<1e-12,"height correction was not transported to anchors");
        st.probabilistic_control.epoch=2;
        check(at(115000).clear,"reference transport crossed source epochs");
        check(at(115000).clear,"duplicate control time was integrated twice");
        check(at(170001).clear,"reference transport guessed motion across a gap");
        st.estimation_evidence.simulated=false;
        const auto denied=reference.update(st,175000,true);
        check(!denied.active&&denied.clear,"physical source retained experimental references");
        st=evidence();st.probabilistic_control.height=true;st.body_twist_state.body_trans_m.z=.14;
        st.body_twist_state.twist_pos_rad.y=.3;st.body_twist_state.body_trans_mps={.1,0,0};
        at(100000);
        st.body_twist_state.body_trans_m.z-=.1*std::sin(.3)*.005;
        check(std::abs(at(105000).shift_m)<1e-12,"reference transport mistook body Z for world vertical");
        check(!reference.update(st,110000,false).active,"reference transport activated by default");
        reference.reset();st=evidence();st.probabilistic_control.height=true;
        st.body_twist_state.body_trans_m.z=.14;st.body_twist_state.body_trans_mps={0,0,.1};
        st.probabilistic_control.estimate_us=95000;
        check(!reference.update(st,100000,true).active,"missing completed-time velocity was invented");
        st.timestamp_us.value=105000;st.probabilistic_control.estimate_us=100000;st.body_twist_state.body_trans_mps.z=.2;
        check(reference.update(st,105000,true).active,"matched completed-time velocity was rejected");
        st.timestamp_us.value=110000;st.probabilistic_control.estimate_us=105000;
        st.body_twist_state.body_trans_mps.z=.3;st.body_twist_state.body_trans_m.z=.14075;
        const auto aligned=reference.update(st,110000,true);
        check(std::abs(aligned.shift_m)<1e-12,"completed-height transport used current rather than completed-time velocity");
        check(std::abs(aligned.geometry_height_m-.142)<1e-12,"joint FK used delayed rather than sample-time geometry");
        check(st.body_twist_state.body_trans_m.z==.14075&&st.probabilistic_control.estimate_us==105000,
              "geometry alignment retagged or changed the completed posterior");
        st.timestamp_us.value=115000;st.probabilistic_control.estimate_us=110000;
        st.body_twist_state.body_trans_mps.z=.4;st.body_twist_state.body_trans_m.z=.152;
        const auto corrected=reference.update(st,115000,true);
        check(std::abs(corrected.shift_m-.01)<1e-12,"delayed height correction was mixed with real heave");
        check(std::abs(corrected.geometry_height_m-.15375)<1e-12,"contact geometry missed observed post-query heave");
    }
    tracker.reset();request.angular_radps.z=0;double v=0;
    for(int n=0;n<1600;++n){s.body_twist_state.body_trans_mps.x=v;
        auto out=tracker.update(s,request,request,true,.005,1,true);v+=.005*(.5*out.linear_mps.x-v)/.12;}
    check(v>.09&&v<.105,"integral failed to remove steady velocity droop");
    request.linear_mps.x=-.1;s.body_twist_state.body_trans_mps.x=0;
    tracker.update(s,request,request,true,.005,1,true);
    check(std::abs(tracker.diagnostics().integral.x-(-.1*.005))<1e-10,"reversal carried forward integral memory");
    tracker.reset();request.linear_mps.x=10;
    for(int n=0;n<1000;++n){auto out=tracker.update(s,request,request,true,.005,1,true);
        check(out.linear_mps.x<=.500000001,"velocity cap bypassed");}
    check(std::abs(tracker.diagnostics().integral.x)<1e-10,"saturated command wound up integral");
    tracker.update(s,request,request,false,.005,1,true);check(!tracker.diagnostics().active,"stand did not reset PI");
    tracker.update(s,request,request,true,.005,1,false);check(!tracker.diagnostics().active,"default-off screen activated");
    tracker.reset();s.body_twist_state.body_trans_mps.x=1;
    s.body_twist_state.twist_vel_radps.z=2;
    const auto bounded=tracker.update(s,request,request,true,.005,1,true);
    check(std::abs(bounded.linear_mps.x)<=limits.max_abs_linear_x_mps&&
          std::abs(bounded.angular_radps.z)<=limits.max_abs_angular_z_radps,
          "measured initialization bypassed hard command limits");
    std::cout<<"native motion tracking screen tests passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}

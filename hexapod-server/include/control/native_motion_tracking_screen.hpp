#pragma once

#include "locomotion_command.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

// Development-only native simulation controller. This does not grant source
// authority and never changes the probabilistic estimator or its evidence.
inline bool nativeMotionPiSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_MOTION_PI_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline bool nativePiComponentResetSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_PI_COMPONENT_RESET_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline bool nativeLateralFeedforwardSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_LATERAL_FEEDFORWARD_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

// Development-only nominal inverse response, frozen before transition replays.
// Through-origin least squares of four signed/speed step profiles,
// using complete gait-cycle averages, not the failed short-transition scores.
// See native-lateral-step-response-20261106-01/cycle-analysis.json.
inline constexpr double kNativeLateralFeedforward = 1.7205249025782072;
inline constexpr double kNativeLateralCalibrationMaxMps = 0.06;

inline bool nativeLateralIntegralSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_LATERAL_INTEGRAL_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline bool nativeGaitDemandSelected() {
    static const bool selected=[] {
        const char* value=std::getenv("HEXAPOD_NATIVE_GAIT_DEMAND_SCREEN");
        return value&&std::strcmp(value,"1")==0;
    }();
    return selected;
}

inline bool nativeCoherentCompletedPolicy(const char* policy){
    return policy&&(std::strcmp(policy,"native_coherent_completed_state_probe_v1")==0||
                    std::strcmp(policy,"native_coherent_completed_state_v1")==0);
}

inline bool nativeMotionTrackingEvidence(const RobotState& est) {
    const auto& e=est.probabilistic_control;
    return est.valid&&est.has_body_twist_state&&est.estimation_evidence.simulated&&
        e.enabled&&e.applied&&e.velocity&&e.epoch&&e.consistent_samples>=3&&e.expires_at_us>=est.timestamp_us.value&&
        e.policy&&(std::strcmp(e.policy,"native_atomic_completed_state_probe_v1")==0||
                   std::strcmp(e.policy,"native_completed_delayed_state_probe_v1")==0||
                   nativeCoherentCompletedPolicy(e.policy)||
                   std::strcmp(e.policy,"native_variable_lag_completed_state_probe_v1")==0)&&
        est.estimation_evidence.independent_body_gyro&&est.has_imu&&est.imu.valid&&
        est.imu.source==ImuSourceKind::PhysicsSimulation;
}

struct NativeMotionTrackingDiagnostics {
    bool active{},saturated{};
    Vec3 integral{}; // x/y: m/s, z: yaw rad/s (not Cartesian Z)
    double filtered_yaw_rate_radps{};
    BodyTwist desired{},output{}; // diagnostics only: before/after velocity and slew limits
    uint64_t source_epoch{},source_query_us{};
};

struct NativeGaitDemand {BodyTwist twist{};bool coordinated{};};

// Test-local scheduling input, not another PI update or a new observation.
// Use the last actually issued bounded command; never today's unbounded want.
// Its original source identity/time must still match valid coherent evidence.
inline NativeGaitDemand nativeGaitDemand(const RobotState& state,const BodyTwist& shaped,
    const NativeMotionTrackingDiagnostics& previous,uint64_t now,bool selected){
    const auto& e=state.probabilistic_control;
    if(!selected||!nativeMotionTrackingEvidence(state)||!e.height||
       !nativeCoherentCompletedPolicy(e.policy)||
       !previous.active||!previous.source_query_us||previous.source_epoch!=e.epoch||
       e.estimate_us!=state.timestamp_us.value||
       !now||now<state.timestamp_us.value||now>e.expires_at_us||
       previous.source_query_us>e.estimate_us||now<previous.source_query_us||
       now-previous.source_query_us>50000)return {shaped,false};
    const auto& v=previous.output;
    for(double x:{v.linear_mps.x,v.linear_mps.y,v.linear_mps.z,
                  v.angular_radps.x,v.angular_radps.y,v.angular_radps.z})
        if(!std::isfinite(x))return {shaped,false};
    return {previous.output,true};
}

class NativeMotionTrackingScreen {
public:
    explicit NativeMotionTrackingScreen(control_config::LocomotionCommandConfig limits={}):limits_(limits){}
    void reset(){integral_={};output_={};previous_request_={};initialized_=false;epoch_=0;filtered_yaw_=0;diagnostics_={};}
    NativeMotionTrackingDiagnostics diagnostics()const{return diagnostics_;}
    BodyTwist update(const RobotState& est,const BodyTwist& request,const BodyTwist& baseline,
                     bool walking,double dt,double stance_s,bool selected,bool component_reset=false,
                     bool lateral_feedforward=false,bool lateral_integral=false,
                     bool bound_opposing_feedback=false,bool hold_integral=false){
        if(!selected||!walking||!nativeMotionTrackingEvidence(est)||!(dt>0&&dt<=.05)||
           !(stance_s>0&&std::isfinite(stance_s))){reset();return baseline;}
        const Vec3 measured{est.body_twist_state.body_trans_mps.x,est.body_twist_state.body_trans_mps.y,
                            est.body_twist_state.twist_vel_radps.z};
        for(double x:{measured.x,measured.y,measured.z,request.linear_mps.x,request.linear_mps.y,request.angular_radps.z})
            if(!std::isfinite(x)){reset();return baseline;}
        if(epoch_!=est.probabilistic_control.epoch){reset();epoch_=est.probabilistic_control.epoch;}
        if(!initialized_){output_=request;output_.linear_mps.x=measured.x;output_.linear_mps.y=measured.y;
            output_.angular_radps.z=measured.z;output_=clampLocomotionTwist(output_,limits_);
            filtered_yaw_=measured.z;initialized_=true;}
        // Outer yaw tracking should not chase every alternating-support gyro
        // pulse. Fixed prospective bandwidth: reuse the existing command-filter
        // time constant; raw gyro remains the safety and frame-transport input.
        const double alpha=limits_.filter_time_constant_s>0?-std::expm1(-dt/limits_.filter_time_constant_s):1;
        filtered_yaw_+=alpha*(measured.z-filtered_yaw_);
        // Carry vector memory into the current body axes; never integrate
        // different heading frames as though their x/y directions were fixed.
        const double a=-measured.z*dt,c=std::cos(a),s=std::sin(a);
        const auto rotate=[&](Vec3 p){return Vec3{c*p.x-s*p.y,s*p.x+c*p.y,p.z};};
        integral_=rotate(integral_);
        output_.linear_mps=rotate(output_.linear_mps);
        // A contact exchange can own the stance output while the requested
        // route is unchanged. Preserve tracking memory across that interval.
        if (!hold_integral) {
            if(component_reset){
                // A turn of the velocity vector may stop/reverse one axis while
                // the whole-vector dot product remains positive. Do not retain
                // that axis's old drive correction or erase the continuing axis.
                if(previous_request_.linear_mps.x!=0&&previous_request_.linear_mps.x*request.linear_mps.x<=0)integral_.x=0;
                if(previous_request_.linear_mps.y!=0&&previous_request_.linear_mps.y*request.linear_mps.y<=0)integral_.y=0;
            }else if(std::hypot(previous_request_.linear_mps.x,previous_request_.linear_mps.y)>1e-12&&
               previous_request_.linear_mps.x*request.linear_mps.x+previous_request_.linear_mps.y*request.linear_mps.y<=0)
                integral_.x=integral_.y=0;
            if(previous_request_.angular_radps.z!=0&&previous_request_.angular_radps.z*request.angular_radps.z<=0)integral_.z=0;
            previous_request_=request;
        }
        const Vec3 error{request.linear_mps.x-measured.x,request.linear_mps.y-measured.y,request.angular_radps.z-filtered_yaw_};
        const Vec3 before=integral_;
        // Reference only: do not amplify measured contact/gyro pulses. Only
        // the coherent test-local state policy may use this unqualified fit.
        const bool identified_lateral=lateral_feedforward&&nativeCoherentCompletedPolicy(est.probabilistic_control.policy);
        const double lateral_scale=identified_lateral?kNativeLateralFeedforward:1.;
        const double lateral_request=request.linear_mps.y;
        double lateral_nominal=lateral_scale*lateral_request;
        // The native simulation fit was measured through signed 0.06 m/s.
        // Carry larger requests through at unit gain above that range.
        if(identified_lateral&&est.probabilistic_control.native_simulation_bundle&&
           std::abs(lateral_request)>kNativeLateralCalibrationMaxMps){
            const double excess=std::abs(lateral_request)-kNativeLateralCalibrationMaxMps;
            const double calibrated=lateral_scale*kNativeLateralCalibrationMaxMps;
            const double along_request=std::copysign(1.,lateral_request)*measured.y;
            // Shed only the extra demand when a support spell already drives
            // faster than the extended reference.
            const double shed=std::clamp(along_request-(calibrated+excess),0.,excess);
            lateral_nominal=std::copysign(calibrated+excess-shed,lateral_request);
        }
        // Causal comparator: nominal inverse response supplies the immediate
        // lateral request. Integral action corrects persistent displacement
        // loss without reacting algebraically to every contact velocity pulse.
        // No extra filter lag, fitted gain, altered observation or safety gate.
        const double lateral_p=identified_lateral&&lateral_integral?0.:error.y;
        // Fixed prospective rule: unit P gain, integral time = current stance
        // duration. No fitted gain sweep or retrospective score window change.
        if (!hold_integral) {
            integral_.x=std::clamp(integral_.x+dt*error.x/stance_s,-limits_.max_abs_linear_x_mps,limits_.max_abs_linear_x_mps);
            integral_.y=std::clamp(integral_.y+dt*error.y/stance_s,-limits_.max_abs_linear_y_mps,limits_.max_abs_linear_y_mps);
            integral_.z=std::clamp(integral_.z+dt*error.z/stance_s,-limits_.max_abs_angular_z_radps,limits_.max_abs_angular_z_radps);
        }
        // During a wrong-way contact pulse, keep the immediate longitudinal
        // correction at its zero-speed value. The integral still sees the
        // signed error and can correct a persistent shortfall.
        const double longitudinal_p=bound_opposing_feedback&&request.linear_mps.x*measured.x<0.
            ?request.linear_mps.x:error.x;
        auto desired=[&]{
            const Vec3 tracking_integral = hold_integral ? Vec3{} : integral_;
            auto v=request;
            v.linear_mps.x+=longitudinal_p+tracking_integral.x;
            v.linear_mps.y=lateral_nominal+lateral_p+tracking_integral.y;
            v.angular_radps.z+=error.z+tracking_integral.z;
            return v;
        };
        auto limit=[&](const BodyTwist& v){auto out=clampLocomotionTwist(v,limits_);
            double dx=out.linear_mps.x-output_.linear_mps.x,dy=out.linear_mps.y-output_.linear_mps.y;
            const double n=std::hypot(dx,dy),bound=limits_.max_linear_accel_xy_mps2*dt;
            if(bound>0&&n>bound){dx*=bound/n;dy*=bound/n;}
            out.linear_mps.x=output_.linear_mps.x+dx;out.linear_mps.y=output_.linear_mps.y+dy;
            const double wbound=limits_.max_angular_accel_radps2*dt;
            if(wbound>0)out.angular_radps.z=std::clamp(out.angular_radps.z,output_.angular_radps.z-wbound,output_.angular_radps.z+wbound);
            // Measurement initialization / frame transport must not leave the
            // command outside an axis cap while the slew state catches up.
            return clampLocomotionTwist(out,limits_);};
        auto want=desired(),out=limit(want);
        const auto velocity_limited=clampLocomotionTwist(want,limits_);
        // Conditional integration at hard velocity limits. Acceleration is a
        // dynamic output state, not algebraic clipping: freezing I on each
        // brief slew phase biases periodic stance/swing tracking. I remains
        // explicitly bounded and output still obeys the same acceleration cap.
        if(error.x*(want.linear_mps.x-velocity_limited.linear_mps.x)>0)integral_.x=before.x;
        if(error.y*(want.linear_mps.y-velocity_limited.linear_mps.y)>0)integral_.y=before.y;
        if(error.z*(want.angular_radps.z-velocity_limited.angular_radps.z)>0)integral_.z=before.z;
        want=desired();out=limit(want);
        diagnostics_={true,std::hypot(want.linear_mps.x-out.linear_mps.x,want.linear_mps.y-out.linear_mps.y)>1e-12||
            std::abs(want.angular_radps.z-out.angular_radps.z)>1e-12,integral_};
        diagnostics_.filtered_yaw_rate_radps=filtered_yaw_;
        diagnostics_.desired=want;diagnostics_.output=out;
        diagnostics_.source_epoch=est.probabilistic_control.epoch;
        diagnostics_.source_query_us=est.probabilistic_control.estimate_us;
        output_=out;return out;
    }
private:
    control_config::LocomotionCommandConfig limits_;
    Vec3 integral_{};
    BodyTwist output_{},previous_request_{};
    bool initialized_{};
    uint64_t epoch_{};
    double filtered_yaw_{};
    NativeMotionTrackingDiagnostics diagnostics_{};
};

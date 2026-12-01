"""Independent analytic forward measurements for the frozen interval study.

No estimator, posterior, native trace or exposed development data is imported.
The existing forward motion/sensor functions are reused, not the point packet
generator: COM force is the exact world velocity increment in endpoint axes.
"""
import math
import random

from generate_practical_probabilistic_trial import (
    G, START_US, CAMERA, SONAR, motion_variant, sensor_values, rotation, mv,
    transpose, integrate, context_noise_model,
)

PROFILE="world_mean_imu_endpoint_body_reconstruction_v1"
REGIMES=("nominal","twice_variance_range","persistent_shared_errors")


def candidate_model():
    noise=context_noise_model();white=[row[:] for row in noise["white_covariance"]]
    for a in range(9):
        for b in range(a+1):
            white[a][b]+=(1.7**2-1)*noise["white_loading"][a][0]*noise["white_loading"][b][0]
            white[b][a]=white[a][b]
    return {"range_sd":math.sqrt(2)*.005,"range_bias_sd":.0017,"flow_sd":.000015,
            "accel_process_density":.03,"persistent_sd":[x*1.7 for x in noise["persistent_sd"]],"white":white}


def generate(spec):
    if spec["regime"] not in REGIMES:raise ValueError("unsupported interval noise regime")
    seed=spec["seed"];scenario=spec["scenario"];variant=spec["motion_variant"];regime=spec["regime"]
    noise=random.Random(seed^0x7151A);delivery=random.Random(seed^0x101DE)
    phase=random.Random(seed^0xD913E).uniform(-math.pi,math.pi)
    trajectory=lambda t:motion_variant(scenario,t,phase,variant)
    model=context_noise_model();scale=1.7 if regime=="persistent_shared_errors" else 1.
    persistent=[noise.gauss(0,sd)*scale for sd in model["persistent_sd"]]
    range_bias=noise.gauss(0,.001)*scale
    events=[];refs=[];flow_error=0.;moment_error=0.;path=0.;previous=None
    def event(kind,k,values,start=None):
        at=START_US+k*5000
        events.append({"kind":kind,"sequence":k+1 if kind=="imu" else k//20+1 if kind=="range" else k//4,
                       "epoch":1,"acquired_start_us":at if start is None else start,"acquired_end_us":at,
                       "delivered_us":at+delivery.randint(0,20000),"values":values})
    for k in range(2401):
        t=k*.005;state=trajectory(t)
        velocity=state["velocity"];r,p=state["rpy"][:2]
        yaw_rate=(math.sin(r)*state["gyro"][1]+math.cos(r)*state["gyro"][2])/math.cos(p)
        if not (.1<=state["position"][2]<=.2 and math.hypot(*velocity[:2])<=.2 and
                math.acos(max(-1.,min(1.,math.cos(r)*math.cos(p))))<=math.radians(15) and abs(yaw_rate)<=1):
            raise ValueError("analytic source outside frozen envelope")
        if previous is None:
            world_acceleration=state["acceleration"][:]
        else:
            world_acceleration=[(a-b)/.005 for a,b in zip(velocity,previous["velocity"])]
            # Position moment is private diagnostics, never a filter input.
            moment_error=max(moment_error,max(abs(state["position"][a]-previous["position"][a]-.0025*(velocity[a]+previous["velocity"][a])) for a in range(3)))
            path+=integrate(lambda s:[math.hypot(*trajectory(s)["velocity"][:2])],t-.005,t,4)[0]
        world_acceleration[2]+=G
        force=mv(transpose(rotation(state["rpy"])),world_acceleration)
        latent=[noise.gauss(0,1) for _ in range(10)];latent[0]*=scale
        truth=state["rpy"]+state["gyro"]+force
        event("imu",k,[x+persistent[a]+sum(model["white_loading"][a][j]*latent[j] for j in range(10)) for a,x in enumerate(truth)],
              None if k==0 else START_US+(k-1)*5000)
        if k%20==0:
            sd=.005*math.sqrt(2 if regime=="twice_variance_range" else 1)
            event("range",k,[sensor_values(state)[1]+range_bias+noise.gauss(0,sd)])
        if k and k%4==0:
            flow=integrate(lambda s:sensor_values(trajectory(s))[2],t-.02,t,16)
            finer=integrate(lambda s:sensor_values(trajectory(s))[2],t-.02,t,32)
            flow_error=max(flow_error,max(abs(a-b) for a,b in zip(flow,finer)))
            event("flow",k,[x+noise.gauss(0,.000015) for x in flow],START_US+k*5000-20000)
        refs.append({"query_us":START_US+k*5000,"height_m":state["position"][2],"velocity_xy_mps":velocity[:2],
                     "tilt_rp_rad":state["rpy"][:2],"position_xy_m":state["position"][:2],"path_length_m":path,
                     "measurement_window":k>=400})
        previous=state
    if flow_error>1e-9:raise ValueError("source flow quadrature did not converge")
    events.sort(key=lambda e:(e["delivered_us"],e["acquired_end_us"],e["kind"],e["sequence"]))
    inputs={"schema":"practical-interval-development-v1","profile_id":PROFILE,"frame":"local_gravity_aligned_initial_heading",
            "epoch":1,"trial":"interval-q-"+spec["trial_key"],"start_us":START_US,"gravity_mps2":G,
            "camera_m":CAMERA,"sonar_m":SONAR,"model":candidate_model(),"events":events,
            "queries_us":[ref["query_us"] for ref in refs]}
    diagnostics={"max_flow_quadrature_difference_rad":flow_error,"max_unmeasured_position_moment_discrepancy_m":moment_error,
                 "source_specific_force_operator":"exact_world_delta_velocity_in_endpoint_body_axes",
                 "flow_source":"analytic_motion_Simpson16_vs32_not_candidate_reconstruction",
                 "state_reference_selection":"fixed_before_candidate_not_retrospective_old_truth"}
    return inputs,refs,diagnostics

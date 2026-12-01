"""Software-only interval-IMU development study; no runtime or qualification grant.

Generate private scoring references separately from candidate-visible sensor
inputs. Flow is an explicitly declared interpolation/quadrature model of saved
plant knots, NOT proof of the unresolved native trajectory between those knots.
"""
import argparse
import hashlib
import json
import math
import random
from pathlib import Path
import subprocess

from generate_practical_probabilistic_trial import context_noise_model, integrate, rotation, sensor_values, mv

ROOT=Path(__file__).resolve().parents[2]
PROFILE="world_mean_imu_endpoint_body_reconstruction_v1"
FLAGS={"software_qualified":False,"uncertainty_qualified":False,"hardware_qualified":False,
       "control_authority":False,"joint_package_admission":False}
CAMERA=[.035,.01,.04]
SONAR=[.02,-.01,.015]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read_json(path):
    def pairs(items):
        out={}
        for k,v in items:
            if k in out:raise ValueError("duplicate JSON key")
            out[k]=v
        return out
    return json.loads(Path(path).read_text(),object_pairs_hook=pairs,
                      parse_constant=lambda _:(_ for _ in ()).throw(ValueError("nonfinite JSON")))


def write(path,value):
    with Path(path).open("x") as out:json.dump(value,out,allow_nan=False,sort_keys=True,indent=2)


def vector(value,n=3):
    if not isinstance(value,list) or len(value)!=n or any(type(x) not in (int,float) or not math.isfinite(x) for x in value):
        raise ValueError("finite fixed-size vector required")
    return value


def load_trace(path):
    path=Path(path)
    if path.stat().st_size>32*1024*1024:raise ValueError("trace too large")
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    header,*states=rows
    if header.get("kind")!="C5_plant_truth_not_native_packets" or header.get("schema_version")!=1 or \
       header.get("imu_sampling_revision") not in (None,1) or header.get("dt_us")!=5000 or len(states)<41 or len(states)>4000:
        raise ValueError("unsupported trace kind/size/cadence")
    for k,s in enumerate(states):
        if type(s.get("time_us")) is not int or s["time_us"]<=0 or s.get("imu_valid") is not True:
            raise ValueError("missing/invalid acquisition/IMU")
        if k and (s["time_us"]-states[k-1]["time_us"]!=5000 or s["sequence"]<=states[k-1]["sequence"]):
            raise ValueError("trace gap/reordering")
        for field in ("position_world_m","velocity_world_mps","rpy_rad","gyro_body_radps","specific_force_body_mps2"):
            vector(s[field])
        if header.get("imu_sampling_revision")==1:
            if s.get("imu_acceleration_operator")!="physics_world_mean_endpoint_body_at_com" or \
               not isinstance(s.get("imu_integration_interval_s"),(int,float)) or \
               not math.isfinite(s["imu_integration_interval_s"]) or abs(s["imu_integration_interval_s"]-.005)>1e-9:
                raise ValueError("unsupported or missing typed IMU interval operator")
    return header,states


def interpolate(a,b,u):
    state={"position":[(1-u)*x+u*y for x,y in zip(a["position_world_m"],b["position_world_m"])],
           "velocity":[(1-u)*x+u*y for x,y in zip(a["velocity_world_mps"],b["velocity_world_mps"])],
           "acceleration":[0.,0.,0.],
           "gyro":[(1-u)*x+u*y for x,y in zip(a["gyro_body_radps"],b["gyro_body_radps"])],
           "rpy":[x+u*math.remainder(y-x,2*math.pi) for x,y in zip(a["rpy_rad"],b["rpy_rad"])]}
    return state


def generate(trace,directory,gravity,regime=None,seed=None):
    directory=Path(directory)
    if directory.exists():raise ValueError("bundle directory must be unused")
    if not math.isfinite(gravity) or not 9<gravity<10:raise ValueError("explicit gravity required")
    if (regime is None)!=(seed is None) or regime not in (None,"nominal","twice_variance_range","persistent_shared_errors"):
        raise ValueError("explicit supported noise regime and seed must be supplied together")
    if seed is not None and (type(seed) is not int or seed<0 or seed>=2**63):raise ValueError("bounded nonnegative seed required")
    header,states=load_trace(trace)
    directory.mkdir()
    # A declared initial-heading navigation frame is not necessarily world XY.
    # Rotate BOTH the source kinematics and scoring truth, never just one side.
    # This is a coordinate gauge chosen for a simulator, not measured world yaw.
    yaw0=states[0]["rpy_rad"][2];origin=states[0]["position_world_m"][:2]
    c,s=math.cos(yaw0),math.sin(yaw0);local=[]
    for state in states:
        entry=dict(state);px,py,pz=state["position_world_m"];vx,vy,vz=state["velocity_world_mps"]
        entry["position_world_m"]=[c*(px-origin[0])+s*(py-origin[1]),-s*(px-origin[0])+c*(py-origin[1]),pz]
        entry["velocity_world_mps"]=[c*vx+s*vy,-s*vx+c*vy,vz]
        entry["rpy_rad"]=state["rpy_rad"][:2]+[math.remainder(state["rpy_rad"][2]-yaw0,2*math.pi)]
        local.append(entry)
    states=local
    start=states[0]["time_us"];events=[];references=[];flow=[0.,0.];flow_coarse=[0.,0.]
    max_quadrature=0.;max_dv=0.;max_position_moment_error=0.

    def event(kind,k,end,values,begin=None):
        events.append({"kind":kind,"sequence":k,"epoch":1,"acquired_start_us":end if begin is None else begin,
                       "acquired_end_us":end,"delivered_us":end,"values":values})

    for k,s in enumerate(states):
        t=s["time_us"];R=rotation(s["rpy_rad"])
        # Only the initial attitude/rate seed has zero duration. Its force is
        # NEVER extrapolated by the interval candidate. Subsequent force records
        # retain their actual backwards acquisition interval.
        event("imu",k+1,t,s["rpy_rad"]+s["gyro_body_radps"]+s["specific_force_body_mps2"],t-5000 if k else t)
        if k%20==0:
            beam=mv(R,[0.,0.,-1.]);origin=mv(R,SONAR)
            event("range",k//20+1,t,[-(s["position_world_m"][2]+origin[2])/beam[2]])
        if k:
            a=states[k-1]
            fine=integrate(lambda u:sensor_values(interpolate(a,s,u))[2],0.,1.,8)
            coarse=integrate(lambda u:sensor_values(interpolate(a,s,u))[2],0.,1.,4)
            for axis in range(2):flow[axis]+=.005*fine[axis];flow_coarse[axis]+=.005*coarse[axis]
            # Audit the bridge operator against endpoint velocities. Nonzero
            # external assimilation/correction jumps must not be called IMU data.
            force_world=mv(R,s["specific_force_body_mps2"]);force_world[2]-=gravity
            dv=[s["velocity_world_mps"][axis]-a["velocity_world_mps"][axis] for axis in range(3)]
            max_dv=max(max_dv,max(abs(dv[axis]-.005*force_world[axis]) for axis in range(3)))
            max_position_moment_error=max(max_position_moment_error,max(abs(
                s["position_world_m"][axis]-a["position_world_m"][axis]-.005*a["velocity_world_mps"][axis]-.5*.005*dv[axis])
                for axis in range(3)))
        if k and k%4==0:
            max_quadrature=max(max_quadrature,max(abs(x-y) for x,y in zip(flow,flow_coarse)))
            event("flow",k//4,t,flow,t-20000);flow=[0.,0.];flow_coarse=[0.,0.]
        references.append({"query_us":t,"height_m":s["position_world_m"][2],
                           "velocity_xy_mps":s["velocity_world_mps"][:2],"tilt_rp_rad":s["rpy_rad"][:2],
                           "measurement_window":s["measurement_window"],"fault":s["fault"],"mode":s["mode"]})
    if max_quadrature>1e-8:raise ValueError("source exposure quadrature did not converge")
    noise=context_noise_model();white=[row[:] for row in noise["white_covariance"]]
    for a in range(9):
        for b in range(a+1):
            white[a][b]+=(1.7**2-1)*noise["white_loading"][a][0]*noise["white_loading"][b][0];white[b][a]=white[a][b]
    if regime is not None:
        # One persistent draw per TRIAL; a shared white draw per IMU packet.
        # Never infer noise/prior settings from this draw or from scoring truth.
        rng=random.Random(f"interval-development/{Path(trace).stem}/{regime}/{seed}")
        persistent_scale=1.7 if regime=="persistent_shared_errors" else 1.
        persistent=[rng.gauss(0,sd)*persistent_scale for sd in noise["persistent_sd"]]
        range_bias=rng.gauss(0,.001)*persistent_scale
        for e in events:
            if e["kind"]=="imu":
                latent=[rng.gauss(0,1) for _ in range(10)]
                if regime=="persistent_shared_errors":latent[0]*=1.7
                e["values"]=[v+persistent[a]+sum(noise["white_loading"][a][k]*latent[k] for k in range(10))
                             for a,v in enumerate(e["values"])]
            elif e["kind"]=="range":e["values"][0]+=range_bias+rng.gauss(0,.005*math.sqrt(2 if regime=="twice_variance_range" else 1))
            else:e["values"]=[v+rng.gauss(0,.000015) for v in e["values"]]
    # Same sensor/process uncertainty envelope as the point development filter.
    # This is NOT evidence that its interval reinterpretation is calibrated.
    model={"range_sd":math.sqrt(2)*.005,"range_bias_sd":.0017,"flow_sd":.000015,
           "accel_process_density":.03,"persistent_sd":[x*1.7 for x in noise["persistent_sd"]],"white":white}
    inputs={"schema":"practical-interval-development-v1","profile_id":PROFILE,
            "frame":"local_gravity_aligned_initial_heading","epoch":1,
            "trial":Path(trace).stem+(f"-{regime}-{seed}" if regime is not None else "-noiseless"),
            "start_us":start,"gravity_mps2":gravity,"camera_m":CAMERA,"sonar_m":SONAR,
            "model":model,"events":sorted(events,key=lambda e:(e["delivered_us"],e["acquired_end_us"],
                {"imu":0,"range":1,"flow":2}[e["kind"]])),"queries_us":[s["time_us"] for s in states]}
    write(directory/"inputs.json",inputs);write(directory/"references.json",references)
    result={"schema":"practical-interval-development-bundle-v1","source_trace":str(Path(trace).resolve()),
            "source_sha256":sha(trace),"inputs_sha256":sha(directory/"inputs.json"),
            "references_sha256":sha(directory/"references.json"),"gravity_mps2":gravity,
            "world_from_local_yaw_rad":yaw0,"source_origin_xy_world_m":origin,
            "source_flow_operator":"piecewise_linear_plant_knots_8_vs_4_subdivisions_simpson_per_5ms",
            "unresolved_native_trajectory_qualified":False,"added_sensor_noise":regime is not None,"noise_regime":regime,"seed":seed,
            "max_source_quadrature_difference_rad":max_quadrature,
            "max_bridge_dv_conservation_error_mps":max_dv,
            "max_unmeasured_position_moment_discrepancy_m":max_position_moment_error,
            "position_moment_discrepancy_is_a_measurement":False,
            "conservation_audit_before_added_noise":True,
            "source_operator_evidence":"trace_v1_sampling_revision_1" if header.get("imu_sampling_revision")==1 else "legacy_v1_source_audit_plus_increment_check_not_admission",
            "physics_corrections_enabled":header.get("physics_corrections_enabled","unknown_in_legacy_trace"),
            "imu_interval_conservation_pass":max_dv<1e-5,"knots":len(states),**FLAGS}
    write(directory/"manifest.json",result);return result


def percentile(values,p=.95):
    return sorted(values)[max(0,math.ceil(len(values)*p)-1)] if values else None


def score(rows,references):
    if len(rows)!=len(references):raise ValueError("candidate query count differs")
    h=[];v=[];tilt=[];useful=0;expected=0;max_age=0;peak_retained=0;peak_apps=0;compute=[]
    coverage={"height":0,"velocity":0,"tilt":0}
    for row,ref in zip(rows,references):
        if row["query_us"]!=ref["query_us"] or row["profile_id"]!=PROFILE:raise ValueError("wrong query/profile")
        for key in ("control_authority","uncertainty_qualified","software_qualified","joint_package_admission"):
            if row.get(key) is not False:raise ValueError("candidate attempted authority promotion")
        if row.get("physical_qualified") is not False:raise ValueError("candidate attempted physical qualification")
        peak_retained=max(peak_retained,row["retained"]);peak_apps=max(peak_apps,row["last_replay_applications"])
        compute.append(row["compute_us"])
        if not ref["measurement_window"]:continue
        expected+=1;useful+=bool(row["available"])
        if "mean_h_vx_vy" not in row:continue
        mean=vector(row["mean_h_vx_vy"]);angle=vector(row["tilt_rp_rad"],2)
        age=row["query_us"]-row["estimate_us"]
        if age<0:raise ValueError("future estimate")
        max_age=max(max_age,age)
        # Compare to the QUERY truth, not a retrospectively cherry-picked older
        # reference. The actual state timestamp is separately reported.
        h.append(abs(mean[0]-ref["height_m"]))
        v.append(math.hypot(mean[1]-ref["velocity_xy_mps"][0],mean[2]-ref["velocity_xy_mps"][1]))
        tilt.append(math.degrees(math.hypot(*(math.remainder(a-b,2*math.pi) for a,b in zip(angle,ref["tilt_rp_rad"])))))
        if row["available"]:
            covariance=row["covariance_h_vx_vy"];tc=row["tilt_covariance_rp"]
            coverage["height"]+=h[-1]<=1.959963984540054*math.sqrt(covariance[0][0])
            def contained(error,p,limit):
                det=p[0][0]*p[1][1]-p[0][1]*p[1][0]
                return det>0 and (p[1][1]*error[0]**2-2*p[0][1]*error[0]*error[1]+p[0][0]*error[1]**2)/det<=limit
            vc=[[covariance[a][b] for b in (1,2)] for a in (1,2)]
            coverage["velocity"]+=contained([mean[a+1]-ref["velocity_xy_mps"][a] for a in range(2)],vc,5.99146454710798)
            coverage["tilt"]+=contained([math.remainder(angle[a]-ref["tilt_rp_rad"][a],2*math.pi) for a in range(2)],tc,-2*math.log1p(-.99))
    rms=lambda x:math.sqrt(sum(a*a for a in x)/len(x)) if x else None
    metrics={"expected_window_queries":expected,"numeric_window_queries":len(h),"useful_window_queries":useful,
             "availability":useful/expected if expected else 0,"height_rmse_m":rms(h),"height_p95_m":percentile(h),
             "height_max_m":max(h) if h else None,"velocity_rmse_mps":rms(v),"velocity_p95_mps":percentile(v),
             "tilt_p95_deg":percentile(tilt),"max_estimate_age_us":max_age,
             "peak_retained":peak_retained,"peak_applications":peak_apps,"compute_p99_us":percentile(compute,.99)}
    complete=bool(expected and len(h)==expected)
    gates={"numeric_complete":complete,"availability_95_percent":metrics["availability"]>=.95,
           "height_rmse_10mm":complete and rms(h)<=.010,"height_p95_20mm":complete and percentile(h)<=.020,
           "velocity_rmse_30mmps":complete and rms(v)<=.030,"velocity_p95_60mmps":complete and percentile(v)<=.060,
           "tilt_p95_2deg":complete and percentile(tilt)<=2,"bounded_history":peak_retained<=256 and peak_apps<=256}
    return {"metrics":metrics,"development_gates":gates,"development_pass":all(gates.values()),
            "supplementary_old_oracle_max_height_10mm":complete and max(h)<=.010,
            "diagnostic_correlated_tick_coverage":{k:n/expected if expected else 0 for k,n in coverage.items()},
            "tick_coverage_is_independent_trajectory_evidence":False,"statistical_coverage_scored":False,**FLAGS}


def compare(bundle,candidate,directory):
    bundle=Path(bundle);directory=Path(directory);candidate=Path(candidate).resolve()
    if directory.exists():raise ValueError("comparison directory must be unused")
    manifest=read_json(bundle/"manifest.json")
    for name in ("inputs","references"):
        if sha(bundle/f"{name}.json")!=manifest[f"{name}_sha256"]:raise ValueError("bundle checksum mismatch")
    if not manifest["imu_interval_conservation_pass"]:raise ValueError("bridge increment inconsistency; inspect corrections/frame/gravity first")
    directory.mkdir();refs=read_json(bundle/"references.json");reports={}
    for name,args in (("interval",[]),("forward_mean_diagnostic",["--forward-mean-diagnostic"])):
        with (directory/f"{name}.jsonl").open("x") as out,(directory/f"{name}.stderr").open("x") as err:
            child=subprocess.run([str(candidate),str((bundle/"inputs.json").resolve())]+args,stdout=out,stderr=err,timeout=30)
        if child.returncode:raise ValueError(f"{name} candidate failed; artifacts retained")
        reports[name]=score([json.loads(x) for x in (directory/f"{name}.jsonl").read_text().splitlines()],refs)
    result={"schema":"practical-interval-comparison-v1","bundle_manifest_sha256":sha(bundle/"manifest.json"),
            "candidate_sha256":sha(candidate),"reports":reports,"decision":"development_only_not_admission",**FLAGS}
    write(directory/"comparison.json",result);return result


def main():
    parser=argparse.ArgumentParser(description=__doc__);sub=parser.add_subparsers(dest="command",required=True)
    gen=sub.add_parser("generate");gen.add_argument("--trace",type=Path,required=True);gen.add_argument("--output-dir",type=Path,required=True)
    gen.add_argument("--gravity-mps2",type=float,required=True)
    gen.add_argument("--noise-regime",choices=("nominal","twice_variance_range","persistent_shared_errors"))
    gen.add_argument("--seed",type=int)
    run=sub.add_parser("compare");run.add_argument("--bundle",type=Path,required=True);run.add_argument("--candidate",type=Path,required=True)
    run.add_argument("--output-dir",type=Path,required=True)
    args=parser.parse_args()
    try:
        result=generate(args.trace,args.output_dir,args.gravity_mps2,args.noise_regime,args.seed) if args.command=="generate" else compare(args.bundle,args.candidate,args.output_dir)
        print(json.dumps(result,allow_nan=False,indent=2))
    except (ValueError,OSError,KeyError,subprocess.TimeoutExpired) as error:parser.exit(2,f"interval study rejected: {error}\n")


if __name__=="__main__":main()

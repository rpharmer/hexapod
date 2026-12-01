"""Independent analytic forward sensor generator for DEVELOPMENT, not qualification.

No estimator/projection code is imported. Public inputs and private references
are separate artifacts; the seed, regime and motion label never enter inputs.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import random

from audit_practical_probabilistic_contract import CONTRACT, read_json, validate


G = 9.80665
START_US = 1000000
CAMERA = [.035, .010, .040]
SONAR = [.020, -.010, .015]
CONTEXT_ORDER = ["roll", "pitch", "yaw", "gyro_x", "gyro_y", "gyro_z",
                 "specific_force_x", "specific_force_y", "specific_force_z"]
SCHEMA = "practical-probabilistic-development-trial-v1"
MOTION_VARIANTS = ("nominal", "height_low", "height_high", "tilt_turn", "rapid_changes")


def encoded(value):
    return (json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False) + "\n").encode()


def digest(value):
    return hashlib.sha256(encoded(value)).hexdigest()


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
            [-sp, cp*sr, cp*cr]]


def mv(a, x):
    return [sum(row[k]*x[k] for k in range(3)) for row in a]


def transpose(a):
    return [list(x) for x in zip(*a)]


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def ramp(t):
    """Position/velocity/acceleration of a one-second smooth speed ramp."""
    if t < 1:
        return .5*t-math.sin(math.pi*t)/(2*math.pi), .5*(1-math.cos(math.pi*t)), .5*math.pi*math.sin(math.pi*t)
    return t-.5, 1., 0.


def motion(scenario, t, phase=0.):
    """Analytic chassis pose derivatives; not an inverse measurement model."""
    if t < 0 or t > 12.000001:
        raise ValueError("motion requested outside trial")
    x, speed, acceleration = ramp(t)
    direction = {"forward": [1., 0.], "reverse": [-1., 0.],
                 "strafe_left": [0., 1.], "strafe_right": [0., -1.],
                 "diagonal": [math.sqrt(.5), math.sqrt(.5)],
                 "heave_tilt": [1., 0.]}.get(scenario, [0., 0.])
    scale = .05 if scenario == "heave_tilt" else .12
    pos = [scale*x*d for d in direction]
    vel = [scale*speed*d for d in direction]
    acc = [scale*acceleration*d for d in direction]
    if scenario == "changing_velocity":
        pos = [.10*(1-math.cos(1.7*t))/1.7+.025*(1-math.cos(3.7*t))/3.7,
               .06*(math.cos(phase)-math.cos(.9*t+phase))/.9]
        vel = [.10*math.sin(1.7*t)+.025*math.sin(3.7*t), .06*math.sin(.9*t+phase)]
        acc = [.17*math.cos(1.7*t)+.0925*math.cos(3.7*t), .054*math.cos(.9*t+phase)]
    elif scenario == "moving_start":
        vel = [.12*math.cos(phase), .12*math.sin(phase)]
        pos, acc = [v*t for v in vel], [0., 0.]
    if scenario == "stationary":
        r = p = y = rd = pd = yd = 0.
        height, vz, az = .14, 0., 0.
    else:
        h_amp, r_amp, p_amp = (.012, .09, .07) if scenario == "heave_tilt" else (.004, .025, .02)
        height, vz, az = .14+h_amp*math.sin(2.4*t), 2.4*h_amp*math.cos(2.4*t), -2.4**2*h_amp*math.sin(2.4*t)
        r, rd = r_amp*math.sin(1.4*t), 1.4*r_amp*math.cos(1.4*t)
        p, pd = p_amp*math.sin(1.1*t), 1.1*p_amp*math.cos(1.1*t)
        y_amp = .6 if scenario == "turn_in_place" else .15
        y, yd = y_amp*math.sin(.6*t), .6*y_amp*math.cos(.6*t)
    omega = [rd-yd*math.sin(p), pd*math.cos(r)+yd*math.sin(r)*math.cos(p),
             -pd*math.sin(r)+yd*math.cos(r)*math.cos(p)]
    return {"position": pos+[height], "velocity": vel+[vz], "acceleration": acc+[az],
            "rpy": [r, p, y], "gyro": omega}


def sensor_values(state):
    r = rotation(state["rpy"])
    rt = transpose(r)
    # IMU is at the chassis origin in this explicit software profile.
    specific = mv(rt, [state["acceleration"][0], state["acceleration"][1], state["acceleration"][2]+G])
    axis, cam, sonar = mv(r, [0., 0., -1.]), mv(r, CAMERA), mv(r, SONAR)
    height = state["position"][2]
    distance = -(height+sonar[2])/axis[2]
    depth = -(height+cam[2])/axis[2]
    body_v = mv(rt, state["velocity"])
    lever = cross(state["gyro"], CAMERA)
    camera_v = [body_v[i]+lever[i] for i in range(3)]
    spin = cross(state["gyro"], [0., 0., -1.])
    return specific, distance, [camera_v[0]/depth+spin[0], -camera_v[1]/depth-spin[1]]


def motion_variant(scenario, t, phase=0., variant="nominal"):
    """Analytic DEVELOPMENT edges of the same declared sensor/motion profile.

    This label stays private. Neither candidate configuration nor noise priors
    receive it. Position, acceleration and body gyro remain derived from the
    same analytic trajectory, not estimator-provided motion or truth smoothing.
    """
    if variant not in MOTION_VARIANTS or variant == "rapid_changes" and scenario != "changing_velocity":
        raise ValueError("unsupported motion variant/scenario")
    state = motion(scenario, t, phase)
    if variant == "nominal":
        return state
    factor = 1.35 if scenario == "changing_velocity" else 1.6
    for key in ("position", "velocity", "acceleration"):
        state[key][:2] = [v*factor for v in state[key][:2]]
    if variant in ("height_low", "height_high"):
        base = .105 if variant == "height_low" else .195
        amplitude = 0. if scenario == "stationary" else .003
        state["position"][2] = base+amplitude*math.sin(2.4*t)
        state["velocity"][2] = 2.4*amplitude*math.cos(2.4*t)
        state["acceleration"][2] = -2.4**2*amplitude*math.sin(2.4*t)
        return state
    if scenario == "stationary":
        return state
    if variant == "tilt_turn":
        ra, pa, ya, rf, pf, yf = .20, .16, 1.5, 1.4, 1.1, .6
        ha, hf = .012, 2.4
    else:
        ra, pa, ya, rf, pf, yf = .09, .07, .6, 2.7, 2.2, 1.2
        ha, hf = .012, 4.
        state["position"][:2] = [.14*(1-math.cos(3*t))/3+.035*(1-math.cos(7*t))/7,
                                 .07*(math.cos(phase)-math.cos(2.4*t+phase))/2.4]
        state["velocity"][:2] = [.14*math.sin(3*t)+.035*math.sin(7*t), .07*math.sin(2.4*t+phase)]
        state["acceleration"][:2] = [.42*math.cos(3*t)+.245*math.cos(7*t), .168*math.cos(2.4*t+phase)]
    r, p, y = ra*math.sin(rf*t), pa*math.sin(pf*t), ya*math.sin(yf*t)
    rd, pd, yd = ra*rf*math.cos(rf*t), pa*pf*math.cos(pf*t), ya*yf*math.cos(yf*t)
    state["rpy"] = [r, p, y]
    state["gyro"] = [rd-yd*math.sin(p), pd*math.cos(r)+yd*math.sin(r)*math.cos(p),
                     -pd*math.sin(r)+yd*math.cos(r)*math.cos(p)]
    state["position"][2] = .14+ha*math.sin(hf*t)
    state["velocity"][2] = ha*hf*math.cos(hf*t)
    state["acceleration"][2] = -ha*hf*hf*math.sin(hf*t)
    return state


def integrate(function, start, end, steps=16):
    if type(steps) is not int or steps <= 0 or steps % 2 or end < start:
        raise ValueError("even positive Simpson step count required")
    values = [function(start+(end-start)*k/steps) for k in range(steps+1)]
    return [sum((1 if k in (0, steps) else 4 if k % 2 else 2)*v[i]
                for k, v in enumerate(values))*(end-start)/(3*steps) for i in range(len(values[0]))]


def context_noise_model():
    # One shared latent plus nine independent white latents. Sharing is explicit
    # across force/gyro/attitude within a packet; persistent draws span a trial.
    shared = [.0004, -.0003, .0002, .0002, -.0001, .00015, .003, -.002, .001]
    independent = [.0007]*3+[.0008]*3+[.010]*3
    loading = [[shared[i]]+[independent[i] if j == i else 0. for j in range(9)] for i in range(9)]
    covariance = [[sum(loading[i][k]*loading[j][k] for k in range(10)) for j in range(9)] for i in range(9)]
    return {"order": CONTEXT_ORDER, "white_loading": loading, "white_covariance": covariance,
            "persistent_sd": [.001]*3+[.0005]*3+[.010]*3,
            "range_white_sd_m": .005, "range_persistent_sd_m": .001,
            "flow_integral_white_sd_rad": .000015}


def make_trial(scenario, regime, seed, *, noiseless=False, delivery="jittered", contract=None, variant="nominal"):
    contract = validate(contract or read_json(Path(__file__).resolve().parents[2] / CONTRACT))
    if scenario not in contract["scenarios"] or regime not in contract["regimes"]:
        raise ValueError("unsupported scenario/regime")
    if type(seed) is not int or not 0 <= seed < 2**63 or delivery not in ("jittered", "ordered"):
        raise ValueError("invalid seed/delivery")
    # Validate even when a malformed request would fail before generation.
    motion_variant(scenario, 0., variant=variant)
    trajectory = lambda t: motion_variant(scenario, t, phase, variant)
    noise, delays = random.Random(seed ^ 0x519273A), random.Random(seed ^ 0x194A260)
    phase = random.Random(seed ^ 0x834131).uniform(-math.pi, math.pi)
    domain = f"development/{scenario}/{regime}/{seed}"+("" if variant == "nominal" else "/"+variant)
    identity = hashlib.sha256(domain.encode()).hexdigest()[:20]
    trial = "dev-"+identity
    model = context_noise_model()
    persistent_scale = 1.7 if regime == "persistent_shared_errors" else 1.
    persistent = [noise.gauss(0, sd)*persistent_scale for sd in model["persistent_sd"]]
    range_bias = noise.gauss(0, model["range_persistent_sd_m"])*persistent_scale
    refs, aux, events, flow_checks = [], [], [], []
    timing = contract["timing"]
    duration, period = contract["startup"]["trial_duration_us"], timing["query_period_us"]
    coverage_index = contract["startup"]["allowance_us"]//period + seed % ((duration-contract["startup"]["allowance_us"])//period+1)
    path_length = 0.
    sequences = {"imu": 0, "range": 0, "flow": 0}

    def event(kind, elapsed, values, start=None):
        sequences[kind] += 1
        acquired = START_US+elapsed
        delay = 2000 if delivery == "ordered" else delays.randint(0, timing["max_nominal_delivery_delay_us"])
        events.append({"kind": kind, "sequence": sequences[kind], "epoch": 1,
                       "acquired_start_us": acquired if start is None else START_US+start,
                       "acquired_end_us": acquired, "delivered_us": acquired+delay,
                       "values": values})

    for index, elapsed in enumerate(range(0, duration+1, period)):
        t = elapsed*1e-6
        state = trajectory(t)
        force, distance, _ = sensor_values(state)
        if math.hypot(*state["velocity"][:2]) > contract["envelope"]["max_planar_speed_mps"]:
            raise ValueError("generated speed exceeds envelope")
        env = contract["envelope"]
        r, p = state["rpy"][:2]
        yaw_rate = (math.sin(r)*state["gyro"][1]+math.cos(r)*state["gyro"][2])/math.cos(p)
        if not env["min_chassis_height_m"] <= state["position"][2] <= env["max_chassis_height_m"] or math.acos(max(-1., min(1., math.cos(r)*math.cos(p)))) > math.radians(env["max_tilt_deg"]) or abs(yaw_rate) > env["max_yaw_rate_radps"]:
            raise ValueError("generated height/tilt/yaw rate exceeds envelope")
        ref = {"trial": trial, "scenario": scenario, "regime": regime, "epoch": 1,
               "trial_start_us": START_US, "query_us": START_US+elapsed, "coverage_query": index == coverage_index,
               "height_m": state["position"][2], "velocity_xy_mps": state["velocity"][:2],
               "frame": contract["frames"]["navigation"], "profile_id": contract["profiles"]["software"]["id"]}
        refs.append(ref)
        if index:
            path_length += integrate(lambda s: [math.hypot(*trajectory(s)["velocity"][:2])], t-period*1e-6, t, 4)[0]
        aux.append({"trial": trial, "epoch": 1, "query_us": ref["query_us"],
                    "tilt_rp_rad": state["rpy"][:2], "position_xy_m": state["position"][:2],
                    "path_length_m": path_length})
        if elapsed % timing["imu_period_us"] == 0:
            latent = [noise.gauss(0, 1.) for _ in range(10)]
            if regime == "persistent_shared_errors":
                latent[0] *= 1.7
            values = state["rpy"]+state["gyro"]+force
            if not noiseless:
                values = [v+persistent[i]+sum(model["white_loading"][i][k]*latent[k] for k in range(10)) for i, v in enumerate(values)]
            event("imu", elapsed, values)
        if elapsed % timing["range_period_us"] == 0:
            sd = model["range_white_sd_m"]*math.sqrt(2. if regime == "twice_variance_range" else 1.)
            error = noise.gauss(0, sd)+range_bias
            event("range", elapsed, [distance+(0. if noiseless else error)])
        exposure = timing["flow_exposure_us"]
        if elapsed and elapsed % exposure == 0:
            start = t-exposure*1e-6
            image = integrate(lambda s: sensor_values(trajectory(s))[2], start, t)
            finer = integrate(lambda s: sensor_values(trajectory(s))[2], start, t, 32)
            quadrature_difference = max(abs(a-b) for a, b in zip(image, finer))
            if quadrature_difference > 1e-9:
                raise ValueError("development quadrature convergence screen failed")
            values = [v+(0. if noiseless else noise.gauss(0, model["flow_integral_white_sd_rad"])) for v in image]
            event("flow", elapsed, values, elapsed-exposure)
            flow_checks.append({"end_us": START_US+elapsed, "quadrature_difference_rad": quadrature_difference,
                                "exposure_mean_velocity_xy_mps": [(state["position"][i]-trajectory(start)["position"][i])/(exposure*1e-6) for i in range(2)]})
    events.sort(key=lambda e: (e["delivered_us"], e["acquired_end_us"], e["kind"], e["sequence"]))
    inputs = {"schema": SCHEMA, "trial": trial, "epoch": 1,
              "frame": contract["frames"]["navigation"], "profile_id": contract["profiles"]["software"]["id"],
              "trial_start_us": START_US, "duration_us": duration, "query_period_us": period,
              "mounts": {"imu_origin_m": [0., 0., 0.], "camera_origin_m": CAMERA, "sonar_origin_m": SONAR,
                         "camera_x_body": [1., 0., 0.], "camera_y_body": [0., -1., 0.], "beam_body": [0., 0., -1.]},
              "gravity_mps2": G, "context_noise_model": model,
              "events": events, "queries_us": [r["query_us"] for r in refs]}
    manifest = {"schema": SCHEMA, "scope": "development_only_not_qualification", "trial": trial,
                "scenario": scenario, "regime": regime, "seed": seed,
                "noiseless_control": noiseless, "delivery": delivery,
                "start_us": START_US, "duration_us": duration, "query_period_us": period,
                "query_count": len(refs), "coverage_query_us": refs[coverage_index]["query_us"],
                "event_counts": sequences, "flow_quadrature": "Simpson16_vs32_development_convergence_not_rigorous_error_bound",
                "contract_sha256": digest(contract), "generator_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                "artifact_sha256": {"inputs.json": digest(inputs), "references.json": digest(refs), "auxiliary-references.json": digest(aux)},
                "private_flow_diagnostics": flow_checks,
                "software_qualified": False, "hardware_qualified": False, "control_authority": False}
    if variant != "nominal":
        manifest["motion_variant"] = variant
    return inputs, refs, aux, manifest


def write_trial(directory, bundle):
    """Exclusive generated artifacts, not repository source editing."""
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=False)
    for filename, value in zip(("inputs.json", "references.json", "auxiliary-references.json", "manifest.json"), bundle):
        with (directory/filename).open("xb") as stream:
            stream.write(encoded(value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--regime", default="nominal")
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--delivery", choices=("jittered", "ordered"), default="jittered")
    parser.add_argument("--motion-variant", choices=MOTION_VARIANTS, default="nominal")
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    try:
        bundle = make_trial(args.scenario, args.regime, args.seed, delivery=args.delivery, variant=args.motion_variant)
        write_trial(args.output_dir, bundle)
        print(json.dumps({"scope": "development_only", "output_dir": str(args.output_dir),
                          "query_count": len(bundle[1]), "events": len(bundle[0]["events"]), "control_authority": False}))
    except (ValueError, OSError) as error:
        parser.exit(2, f"generator rejected: {error}\n")


if __name__ == "__main__":
    main()

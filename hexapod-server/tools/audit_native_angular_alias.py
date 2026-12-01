#!/usr/bin/env python3
"""E36 constructive two-exposure angular alias, offline and not admission.

Unlike an LP extremum, these are explicit continuous rigid-body motions.
Exact piecewise-polynomial gyro histories and outward interval integration
check a synthetic model-class pair, NOT a reconstruction of retained packets.
The optional force integrals are identical before the last acquisition.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path

import audit_native_motion_enclosure as m

require = m.p.require
I = m.I
G = F("9.80665")
PERIOD, EXPOSURE, END, DELAY = F(".005"), F(".02"), F(".04"), F(".002")
ACCEL, JERK, PEAK = F(239), F(600000), F(".285")
RAMP, TARGET_ACCEL = F(".000125"), F("9.65")
ROOT = Path(__file__).resolve().parents[2]
ADAPTER = ROOT/"hexapod-server/tests/support/native_qualification_adapter.hpp"
ADAPTER_SHA = "5adb63fcfed7cf85161beb51d0e3cd1b716bb8628f197d6b65689e3c19da0aa9"


def sine_point(x):
    require(abs(x) <= F(1, 100), "small-angle certificate domain exceeded")
    # Taylor's theorem with |sin^(10)| <= 1; no libm enclosure assumption.
    value = sum(((-1)**k*x**(2*k+1)/math.factorial(2*k+1) for k in range(5)), F(0))
    error = abs(x)**10/math.factorial(10)
    return I(value-error, value+error)


def trig(theta):
    # sin is increasing on this domain, cos is decreasing in |theta|.
    require(theta.abs_max() <= F(1, 100), "angle outside proved trig domain")
    lo, hi = sine_point(theta.lo), sine_point(theta.hi)
    sine = I(lo.lo, hi.hi)
    def cosine_point(x):
        value = sum(((-1)**k*x**(2*k)/math.factorial(2*k) for k in range(5)), F(0))
        error = abs(x)**9/math.factorial(9)
        return I(value-error, value+error)
    near = F(0) if theta.lo <= 0 <= theta.hi else min(abs(theta.lo), abs(theta.hi))
    far = theta.abs_max()
    return sine, I(cosine_point(far).lo, cosine_point(near).hi)


def segments():
    q = ACCEL/JERK
    hold = PEAK/ACCEL-q
    rise = hold+2*q
    plateau = PERIOD-2*rise
    require(hold > 0 and plateau > 0, "invalid jerk-limited pulse")
    shape = [(q, JERK), (hold, 0), (q, -JERK), (plateau, 0),
             (q, -JERK), (hold, 0), (q, JERK)]
    area = PEAK*(PERIOD-rise)
    theta, omega, alpha, time = -4*area, F(0), F(0), F(0)
    out = []
    for cycle in range(8):
        for dt, jerk in shape:
            out.append((time, dt, theta, omega, alpha, jerk))
            theta += omega*dt+alpha*dt**2/2+jerk*dt**3/6
            omega += alpha*dt+jerk*dt**2/2
            alpha += jerk*dt
            time += dt
        require(omega == alpha == 0 and time == (cycle+1)*PERIOD, "pulse endpoints not exact")
    require(theta == 4*area and time == END, "angle accumulation mismatch")
    out.append((END, q, theta, F(0), F(0), -JERK))
    dt = DELAY-q
    out.append((END+q, dt, theta-JERK*q**3/6, -JERK*q*q/2, -ACCEL, 0))
    return out


def orientation(segment, local, sign):
    _, _, theta, omega, alpha, jerk = segment
    # local is either an exact point or an interval of nonnegative times.
    return (sign*(theta+omega*local+alpha*local*local/2+jerk*local*local*local/6),
            sign*(omega+alpha*local+jerk*local*local/2), sign*(alpha+jerk*local), sign*jerk)


def bounds_default():
    # Diagnostic declaration, explicitly below the recorded TURN bounds.
    # A retained report supplied on the CLI is checked, never silently replaced.
    return {"attitude_rate_radps": F("1.2692926263346922"),
            "gyro_rate_radps2": F("356.39830248552397"),
            "angular_jerk_radps3": F("613395.5367317884"),
            "force_rate_mps3": F("61003.89807785808"),
            "range_rate_mps": F(".07586828758940127"),
            "planar_component_acceleration_mps2": F("9.661997937244799")}


def certify(sign, step, bounds):
    require(sign in (-1, 1) and F(0) < step <= F(".0001"), "invalid integration settings")
    maxima = {key: F(0) for key in bounds}
    maxima.update(attitude_error_rad=F(0), force_norm_mps2=G)
    coeff, offset = [I(), I()], [I(), I()]
    # IMU state: x velocity here excludes its unknown constant initial value.
    vx, vz, z = I(), I(), I(F(".214"))
    body_v, body_z, body_vz = None, None, None
    az_end, ax_end, theta_end = None, None, None
    panels = 0
    range0 = None
    flow_angle = [F(0), F(0)]
    for segment in segments():
        start, duration, *_ = segment
        count = math.ceil(duration/step)
        points = {F(k)*duration/count for k in range(count+1)}
        if start == END:
            points.add(RAMP)
        points = sorted(points)
        for left, right in zip(points, points[1:]):
            h, mid = right-left, (right+left)/2
            theta, w, alpha, jerk = orientation(segment, I(left, right), sign)
            theta_mid, _, _, _ = orientation(segment, I(mid), sign)
            s, c = trig(theta)
            sm, cm = trig(theta_mid)
            maxima["attitude_error_rad"] = max(maxima["attitude_error_rad"], theta.abs_max())
            maxima["attitude_rate_radps"] = max(maxima["attitude_rate_radps"], w.abs_max())
            maxima["gyro_rate_radps2"] = max(maxima["gyro_rate_radps2"], alpha.abs_max())
            maxima["angular_jerk_radps3"] = max(maxima["angular_jerk_radps3"], abs(jerk))
            if start < END:
                a_ix, a_iz = G*s, G*(c-1)
                vxi, vzi = vx+a_ix*I(0, h), vz+a_iz*I(0, h)
                zi = z+vz*I(0, h)+a_iz*I(0, h*h/2)
                # Camera-IMU z offsets coincide, x offset is -5 mm.
                depth_height = zi+F(".005")*s
                require(depth_height.lo > F(".2"), "nonpositive/incorrect camera depth")
                index = int(start/EXPOSURE)
                coeff[index] += c*c/depth_height*h
                offset[index] += (c*vxi-s*vzi)*c/depth_height*h
                ta, _, _, _ = orientation(segment, left, sign)
                tb, _, _, _ = orientation(segment, right, sign)
                flow_angle[index] += tb-ta
                # Whole-panel rigid lever acceleration, not endpoint samples.
                lx, lz = alpha*F(".04")-w.square()*F(".04"), -alpha*F(".04")-w.square()*F(".04")
                ax_body = a_ix-c*lx-s*lz
                maxima["planar_component_acceleration_mps2"] = max(maxima["planar_component_acceleration_mps2"], ax_body.abs_max())
                # Sonar-IMU offset (-.02, .015-.04); range derivative exact.
                range_rate = vzi/c+zi*s*w/(c*c)+F(".02")*w/(c*c)
                maxima["range_rate_mps"] = max(maxima["range_rate_mps"], range_rate.abs_max())
                if range0 is None:
                    t0, _, _, _ = orientation(segment, F(0), sign)
                    ss, cc = trig(I(t0))
                    range0 = z/cc+F(".02")*ss/cc-F(".025")
                # Validated midpoint acceleration integration, with analytic
                # second derivative bound; position uses a Lipschitz remainder.
                second_x = G*(c*alpha-s*w.square()).abs_max()
                second_z = G*(s*alpha+c*w.square()).abs_max()
                err_x, err_z = second_x*h**3/24, second_z*h**3/24
                z += vz*h+G*(cm-1)*h*h/2+I(-1, 1)*G*(s*w).abs_max()*h**3/4
                vx += G*sm*h+I(-err_x, err_x)
                vz += G*(cm-1)*h+I(-err_z, err_z)
            else:
                if body_v is None:
                    theta_end = sign*segments()[-2][2]
                    se, ce = trig(I(theta_end))
                    ax_end, az_end = G*se, G*(ce-1)
                    # At END omega=alpha=0 exactly; v_Bx=v_Ix.
                    body_v, body_vz = vx, vz
                    body_z = z+se*F(".04")-ce*F(".04")
                    endpoint_delta_vx = vx
                tau = I(start+left-END, start+right-END)
                fraction = tau/RAMP if tau.hi <= RAMP else I(1)
                ax = ax_end+(sign*TARGET_ACCEL-ax_end)*fraction
                az = az_end*(1-fraction)
                jx = (sign*TARGET_ACCEL-ax_end)/RAMP if tau.hi <= RAMP else I()
                jz = -az_end/RAMP if tau.hi <= RAMP else I()
                fx = c*ax-s*(az+G)+alpha*F(".04")-w.square()*F(".04")
                fz = s*ax+c*(az+G)-alpha*F(".04")-w.square()*F(".04")
                fdx = c*jx-s*jz-w*(s*ax+c*(az+G))+jerk*F(".04")-2*w*alpha*F(".04")
                fdz = s*jx+c*jz+w*(c*ax-s*(az+G))-jerk*F(".04")-2*w*alpha*F(".04")
                maxima["force_norm_mps2"] = max(maxima["force_norm_mps2"], m.norm_bound([fx, I(), fz]))
                maxima["force_rate_mps3"] = max(maxima["force_rate_mps3"], m.norm_bound([fdx, I(), fdz]))
                maxima["planar_component_acceleration_mps2"] = max(maxima["planar_component_acceleration_mps2"], ax.abs_max())
                bzi = body_z+body_vz*I(0, h)+az*I(0, h*h/2)
                bvzi = body_vz+az*I(0, h)
                zi = bzi-s*F(".04")+c*F(".04")
                vzi = bvzi-w*(c*F(".04")+s*F(".04"))
                rr = vzi/c+zi*s*w/(c*c)+F(".02")*w/(c*c)
                maxima["range_rate_mps"] = max(maxima["range_rate_mps"], rr.abs_max())
                tm = (start+mid-END)
                fr = tm/RAMP if tm <= RAMP else F(1)
                axm, azm = ax_end+(sign*TARGET_ACCEL-ax_end)*fr, az_end*(1-fr)
                body_z += body_vz*h+azm*h*h/2+I(-1, 1)*jz.abs_max()*h**3/4
                body_v += axm*h
                body_vz += azm*h
            panels += 1
    for key, cap in bounds.items():
        require(maxima[key] <= cap, "motion contract exceeded: "+key+" "+str(float(maxima[key])))
    require(maxima["attitude_error_rad"] <= F(".004") and maxima["force_norm_mps2"] <= 45,
            "attitude/force envelope exceeded")
    # Select a rational constant initial velocity by the first exposure's
    # enclosed affine flow equation, then validate BOTH exposures independently.
    root = (I(flow_angle[0])-offset[0])/coeff[0]
    initial_v = (root.lo+root.hi)/2
    flows = [coeff[k]*initial_v+offset[k]-flow_angle[k] for k in range(2)]
    require(all(x.abs_max() <= F(".000003") for x in flows), "same zero-flow packet not supported")
    require(abs(initial_v) < F(".1"), "unexpected initial velocity")
    # Initial vertical prior 30 ms earlier: constant theta, f_I=(0,0,g).
    theta0 = sign*segments()[0][2]
    ss, cc = trig(I(theta0))
    prior_h = I(F(".214"))+G*(cc-1)*F(".03")**2/2+ss*F(".04")-cc*F(".04")
    prior_vz = -G*(cc-1)*F(".03")
    require(prior_h.lo >= F(".17") and prior_h.hi <= F(".18") and prior_vz.abs_max() <= F(".15"), "vertical prior violated")
    require((prior_vz/cc).abs_max() <= bounds["range_rate_mps"] and
            (G*ss).abs_max() <= bounds["planar_component_acceleration_mps2"], "constant-angle prehistory outside motion contract")
    return {"sign": sign, "panels": panels, "initial_imu_vx_mps": initial_v,
            "endpoint_vx_mps": endpoint_delta_vx+initial_v,
            "current_vx_mps": body_v+initial_v, "flow_integrals_rad": flows,
            "initial_range_m": range0, "maximum": maxima,
            "initial_height_m": prior_h, "initial_vertical_velocity_mps": prior_vz}


def encode(value):
    if isinstance(value, I):
        return [float(value.lo), float(value.hi)]
    if isinstance(value, F):
        return float(value)
    if isinstance(value, dict):
        return {k: encode(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [encode(v) for v in value]
    return value


def independent_check(motion):
    """Binary64 RK4 cross-check via the chassis and general 3-D lever chain.

    Not a second interval proof: the independent formulation checks the signs,
    origins and numerical scale of the continuous certificate above.
    """
    sign, initial_v = motion["sign"], float(motion["initial_imu_vx_mps"])
    ri, rc = [.04, -.025, .04], [.035, .01, .04]
    def cross(a, b):
        return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
    def rotation(angle):
        # Independently use the unit quaternion matrix, not the reduced flow
        # or range identities used by the interval path.
        q, y = math.cos(angle/2), math.sin(angle/2)
        return [[1-2*y*y, 0, 2*q*y], [0, 1, 0], [-2*q*y, 0, 1-2*y*y]]
    def rotate(r, v, transpose=False):
        return [sum((r[j][i] if transpose else r[i][j])*v[j] for j in range(3)) for i in range(3)]
    th0 = float(sign*segments()[0][2])
    rz0 = rotate(rotation(th0), ri)[2]
    # state = chassis position, velocity, and two accumulated flow integrals.
    state = [0., 0., .214-rz0, initial_v, 0., 0., 0., 0.]
    peak_force_reconstruction_error = 0.
    se, ce = math.sin(-th0), math.cos(-th0)
    ax_end, az_end = float(G)*se, float(G)*(ce-1)
    for segment in segments():
        start, duration, *_ = segment
        count = math.ceil(duration/F(".000005"))
        points = {F(k)*duration/count for k in range(count+1)}
        if start == END:
            points.add(RAMP)
        points = sorted(points)
        def rhs(local, value):
            nonlocal peak_force_reconstruction_error
            theta, omega, alpha, _ = orientation(segment, local, sign)
            r = rotation(float(theta));w, al = [0., float(omega), 0.], [0., float(alpha), 0.]
            lever = [a+b for a, b in zip(cross(al, ri), cross(w, cross(w, ri)))]
            if start < END:
                target = rotate(r, [0., 0., float(G)])
                rigid = rotate(r, lever)
                acc = [target[k]-rigid[k]-(float(G) if k == 2 else 0.) for k in range(3)]
                back = rotate(r, [acc[0], acc[1], acc[2]+float(G)], True)
                peak_force_reconstruction_error = max(peak_force_reconstruction_error,
                    max(abs(back[k]+lever[k]-(float(G) if k == 2 else 0.)) for k in range(3)))
            else:
                f = min(float((start+local-END)/RAMP), 1.)
                acc = [ax_end+(sign*float(TARGET_ACCEL)-ax_end)*f, 0., az_end*(1-f)]
            cam_v = [a+b for a, b in zip(rotate(r, value[3:6], True), cross(w, rc))]
            cam_h = value[2]+rotate(r, rc)[2]
            beam = rotate(r, [0., 0., -1.])
            depth = cam_h/(-beam[2])
            flow = [cam_v[0]/depth-float(omega), -cam_v[1]/depth]
            return value[3:6]+acc+flow if start < END else value[3:6]+acc+[0., 0.]
        for left, right in zip(points, points[1:]):
            h = float(right-left);mid = (left+right)/2
            k1 = rhs(left, state)
            k2 = rhs(mid, [v+h*k/2 for v, k in zip(state, k1)])
            k3 = rhs(mid, [v+h*k/2 for v, k in zip(state, k2)])
            k4 = rhs(right, [v+h*k for v, k in zip(state, k3)])
            state = [v+h*(a+2*b+2*c+d)/6 for v, a, b, c, d in zip(state, k1, k2, k3, k4)]
        if start+duration == EXPOSURE:
            first_flow = state[6:8]
    flows = [first_flow[0], state[6]-first_flow[0]]
    require(all(box.lo <= F(value) <= box.hi for value, box in zip(flows, motion["flow_integrals_rad"])),
            "independent 3-D flow calculation outside continuous certificate")
    require(motion["current_vx_mps"].lo <= F(state[3]) <= motion["current_vx_mps"].hi,
            "independent chassis integration outside velocity certificate")
    require(peak_force_reconstruction_error < 1e-12 and abs(state[7]) < 1e-14, "independent lever-chain mismatch")
    return {"method": "general quaternion/3-D lever chain, chassis RK4, at most 5 us steps",
            "is_interval_proof": False, "flow_integrals_rad": flows, "current_vx_mps": state[3],
            "peak_IMU_force_reconstruction_error_mps2": peak_force_reconstruction_error}


def audit(bounds, step):
    require(hashlib.sha256(ADAPTER.read_bytes()).hexdigest() == ADAPTER_SHA,
            "native candidate changed; re-review geometry, errors, gravity and prior")
    plus, minus = certify(1, step, bounds), certify(-1, step, bounds)
    checks = [independent_check(plus), independent_check(minus)]
    gap = plus["current_vx_mps"]-minus["current_vx_mps"]
    require(gap.lo > F(".12"), "constructed pair does not establish the intended control-width counterexample")
    range_gap = plus["initial_range_m"]-minus["initial_range_m"]
    require(range_gap.abs_max()/2 < F(".001"), "common initial range outside original error")
    return encode({"schema_version": 1, "kind": "E36_two_exposure_rigid_angular_alias_not_qualification",
        "proof": "exact gyro polynomials plus outward interval continuous dynamics and optical integrals",
        "scope": "synthetic two-exposure startup model class; not retained packet or indefinite-history impossibility",
        "imu_period_us": 5000, "flow_exposure_us": 20000, "query_delay_us": 2000,
        "force_integral_semantics": "hypothetical uniform sensor-axis integrals equal exactly before END",
        "same_raw_force_and_gyro_samples": True, "same_nominal_identity_attitude_with_original_error": True,
        "common_zero_flow_observations_with_original_error": True,
        "common_initial_range_with_original_error": True,
        "velocity_full_width_lower_bound_mps": gap,
        "crosses_unchanged_012_limit": gap.lo > F(".12"),
        "bounds": bounds, "integration_max_step_s": step, "motions": [plus, minus],
        "independent_chassis_cross_checks": checks,
        "identical_observation_recipe": {"time_origin_us": 1000000, "vertical_prior_us": 970000,
            "raw_gyro_and_quaternion_sample_times_us": list(range(1000000, 1040001, 5000)),
            "specific_force_mps2": [0, 0, G], "gyro_radps": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0],
            "flow_end_times_us": [1020000, 1040000], "flow_rad": [0, 0],
            "sonar_acquisition_us": 1000000,
            "sonar_reading_with_5mm_bias_m": (plus["initial_range_m"]+minus["initial_range_m"])/2+F(".005"),
            "uniform_force_integrals_mps": [0, 0, G*PERIOD], "query_us": 1042000,
            "older_flow_observations_available": False},
        "matches_retained_gait_packets": False, "explains_entire_retained_interval": False,
        "indefinite_history_impossibility_proved": False,
        "observer_invoked": False, "native_qualified": False, "uncertainty_qualified": False,
        "production_contract_changed": False, "sensor_rate_changed": False,
        "control_admission": False, "physical_operations": False})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion-report", type=Path)
    parser.add_argument("--step-us", type=int, default=20)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    paths = [Path(__file__), Path(m.__file__), Path(m.p.__file__), ADAPTER]
    if args.motion_report is not None:
        paths.append(args.motion_report)
    source_guard = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    bounds = bounds_default()
    if args.motion_report:
        data = args.motion_report.read_bytes()
        report = json.loads(data)
        require(report["kind"] == "E14_exact_reference_motion_enclosure_not_qualification", "wrong motion report")
        for key in bounds:
            bounds[key] = min(bounds[key], F(report["continuous_reference_bounds"][key]))
    if args.self_test:
        require(args.motion_report is None, "self-test takes no retained report")
        for x in (F(0), F("-.004"), F(".004")):
            s, c = trig(I(x))
            require(s.lo <= F(math.sin(float(x))) <= s.hi and c.lo <= F(math.cos(float(x))) <= c.hi,
                    "trig sanity check")
        require(len(segments()) == 58 and segments()[-1][0]+segments()[-1][1] == END+DELAY, "pulse schedule")
        for wrong in (I(F("-.02"), F(".02")), I(F(".011"))):
            try:
                trig(wrong)
            except ValueError:
                pass
            else:
                raise ValueError("out-of-domain trigonometric proof accepted")
        print("E36 angular alias construction/trig self-test passed; full certificate requires explicit run")
        return
    result = audit(bounds, F(args.step_us, 1000000))
    require(source_guard == {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
            "source/input changed during continuous certificate")
    result["source_sha256"] = source_guard
    if args.motion_report:
        result["motion_report_sha256"] = hashlib.sha256(data).hexdigest()
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()

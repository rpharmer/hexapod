#!/usr/bin/env python3
"""E31 independent finite-exposure yaw/translation/nonzero-lever challenge.

Closed-form references use rational arctan/log series, not an estimator or
the retained gait scorer. Changing-axis order/remainder tests are separately
required by E30; this challenge alone is not retained-source qualification.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import audit_native_rotation_graph as a
from support import native_shared_angular_graph as g
from support import native_small_angle_lift as l


def atan_bounds(x):
    l.require(0 <= x <= F(1, 10), "analytic arctan domain")
    total = sum(((-1)**k*x**(2*k+1)/(2*k+1) for k in range(20)), F(0))
    return total, total+x**41/41


def log1p_bounds(x):
    l.require(0 <= x <= F(1, 10), "analytic logarithm domain")
    total = sum(((-1)**(k+1)*x**k/k for k in range(1, 21)), F(0))
    return total, total+x**21/21


def plus(x, y):
    return x[0]+y[0], x[1]+y[1]


def times(x, value):
    return tuple(sorted((x[0]*value, x[1]*value)))


def minus(x, y):
    return plus(x, times(y, -1))


def fixture(nonzero_error=False, start_us=1000000, exposure_sequence=1):
    header, frame, footer = a.analytic_fixture()
    k, velocity, height = F(3, 10), (F(1, 10), F(-3, 100), F(0)), F(174, 1000)
    model = {"attitude_base_error_rad": .004, "reference_angle_error_rad": .001,
             "imu_mount_angle_error_rad": .001, "camera_mount_angle_error_rad": .001,
             "attitude_rate_radps": .61, "imu_origin_body_m": [.04, -.025, .04], "imu_origin_error_m": .0005,
             "camera_origin_body_m": [.035, .01, .04], "camera_origin_error_m": .0005,
             "body_from_imu_wxyz": [1, 0, 0, 0], "body_from_camera_wxyz": [0, 1, 0, 0],
             "accelerometer_bias_sensor": [0, 0, 0], "bias_norm_error_mps2": .002,
             "gravity_magnitude_mps2": [9.80565, 9.80765]}
    ri, rc = l.vector(model["imu_origin_body_m"]), l.vector(model["camera_origin_body_m"])
    depth = height+rc[2]
    start, end, origin = start_us, start_us+20000, 1000000

    def at(time):
        t = F(time-origin, 1000000)
        q = (F(1), F(0), F(0), k*t)
        rotation = l.rotation(q)
        gyro = (F(0), F(0), 2*k/(1+(k*t)**2))
        body = l.matvec(rotation, velocity)
        lever = l.matvec(rotation, l.cross(gyro, ri))
        return q, gyro, body, lever

    def iw(time):
        return times(atan_bounds(k*F(time-origin, 1000000)), 2)

    def primitive(time):
        t = F(time-origin, 1000000)
        b = plus((-t, -t), times(atan_bounds(k*t), 2/k))
        log = times(log1p_bounds((k*t)**2), 1/k)
        return (plus(times(b, velocity[0]), times(log, -velocity[1])),
                plus(times(log, velocity[0]), times(b, velocity[1])))

    qt, wt, vt, lt = at(end)
    nodes, attitudes, support = [], {}, [s for s in frame["support"] if s["role"] not in (3, 4)]
    for time in range(start, end+1, 5000):
        sequence = (time-origin)//5000+1
        q, w, body, lever = at(time)
        attitude = {"role": 4, "sequence": sequence, "stream": header["streams"][2], "clock_domain": header["clock_domain"],
                    "earliest_end_us": time, "latest_end_us": time}
        raw = dict(attitude, role=3, stream=header["streams"][1])
        support.extend([attitude, raw])
        error = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero_error else (F(0),)*3
        inverse = (F(1), *(-v/2 for v in error))
        # Quaternion products remain rational; normalization cancels from
        # the nominal rotation. The actual acquisition error is precisely
        # the same nonzero right-Cayley rotation at this test's acquisitions.
        scalar = q[0]*inverse[0]-l.dot(q[1:], inverse[1:])
        crossed = l.cross(q[1:], inverse[1:])
        observed = (scalar, *(q[0]*inverse[j+1]+inverse[0]*q[j+1]+crossed[j] for j in range(3)))
        attitudes[sequence] = {"sequence": sequence, "earliest_end_us": time, "latest_end_us": time, "values": list(observed)+[0, 0]}
        relative = [[-.02, .02]]*2 if time != end else [[0, 0]]*2
        nodes.append({"time_us": time, "body": relative, "IMU": relative,
                      "lever": [[-.1, .1]]*2, "gyro": [[-.001, .001], [-.001, .001], l.rounded_box(w[2]-F(1, 1000), w[2]+F(1, 1000))],
                      "lever_map": [[-1, 1]]*6, "gyro_source": raw, "attitude_source": attitude})
    edges, force, source_error2 = [], [], F(0)
    duration = F(1, 200)
    for index in range(4):
        left, right = start+index*5000, start+(index+1)*5000
        w0, w1 = at(left)[1][2], at(right)[1][2]
        integral_w = minus(iw(right), iw(left))
        a0, a1 = k*F(left-origin, 1000000), k*F(right-origin, 1000000)
        w2 = times(plus(minus(atan_bounds(a1), atan_bounds(a0)),
                       (a1/(1+a1*a1)-a0/(1+a0*a0),)*2), 2*k)
        alpha = w1-w0
        fx = plus(plus(times(integral_w, -velocity[1]), (-alpha*ri[1],)*2), times(w2, -ri[0]))
        fy = plus(plus(times(integral_w, velocity[0]), (alpha*ri[0],)*2), times(w2, -ri[1]))
        fz = (F(9.80665)*duration,)*2
        measured = [float((lo+hi)/2) for lo, hi in (fx, fy, fz)]
        source_error2 = max(source_error2, sum((max(abs(F(v)-lo), abs(F(v)-hi))**2 for v, (lo, hi) in zip(measured, (fx, fy, fz))), F(0)))
        force.append({"start_us": left, "end_us": right, "sensor_axis_integral_mps": measured})
        edges.append({"dt_s": l.rounded_box(duration, duration), "body_a": [[-1, 1]]*2,
                      "body_delta": [l.rounded_box(-duration, duration)]*2, "IMU_delta": [l.rounded_box(-2*duration, 2*duration)]*2,
                      "A": [[-10, 10]]*4, "gyro": [[-.001, .001], [-.001, .001], l.rounded_box(min(w0, w1)-F(1, 1000), max(w0, w1)+F(1, 1000))],
                      "gyro_coefficient": [[-10, 10]]*6, "nongyro_offset": [[-.01, .01]]*2,
                      "gyro_source": nodes[index]["gyro_source"], "attitude_source": nodes[index]["attitude_source"]})
    gyro_integral = minus(iw(end), iw(start))
    flow = [plus((velocity[0]*F(1, 50)/depth,)*2, times(gyro_integral, -rc[1]/depth)),
            plus((-velocity[1]*F(1, 50)/depth,)*2, times(gyro_integral, -rc[0]/depth))]
    for source in support:
        if source["role"] == 1:
            source.update(sequence=exposure_sequence, earliest_end_us=end, latest_end_us=end)
    frame.update(sequence=exposure_sequence, earliest_end_us=end, latest_end_us=end, evaluated_us=end+2000,
                 nodes=nodes, edges=edges, support=support, gyro_integral=[[0, 0], [0, 0], l.rounded_box(*gyro_integral)],
                 gyro_attitude_support=[nodes[0]["attitude_source"], nodes[-1]["attitude_source"]], angular_acceleration_bound_radps2=.1,
                 integrated_camera_matrix=[[-.2, .2]]*4, body_endpoint=[[-.5, .5]]*2, current_velocity=[[-.5, .5]]*2,
                 motion=[[-.1, .1]]*2, offset=[[-.1, .1]]*2,
                 angle=[l.rounded_box(lo-F(3e-6), hi+F(3e-6)) for lo, hi in flow], after=[[0, 0]]*2)
    frame = json.loads(json.dumps(frame))  # Exercise the real JSON box schema.
    a.validate([header, frame, footer])
    l.require(source_error2 <= F(1e-7)**2, "analytic source exceeds unchanged integral error")
    return header, frame, attitudes, model, force, at, primitive, iw


def scenario(solver, nonzero_error, linked_gyro=False):
    header, frame, attitudes, model, force, at, primitive, iw = fixture(nonzero_error)
    results = {}
    if solver:
        for cloned in (False, True):
            hook = g.AngularHook(frame, header, attitudes, model, force, 30, cloned, linked_gyro=linked_gyro)
            p, current = a.build(frame, True, (), hook)
            vt, lt = at(1020000)[2:]
            # Fix independently known nodal values and integral means to the
            # closed-form trajectory. Auxiliary moments remain hull variables.
            # This screen is consistency plus endpoint containment, not a
            # proof that the outer LP represents every nonlinear equality.
            def fixed(p2, state):
                original_count = len(p2.bounds)
                hook(p2, state)
                beta = l.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
                angle_box = l.rounded_box(-beta, beta)
                variables = [k for k in range(original_count, len(p2.bounds)) if p2.bounds[k] == angle_box]
                l.require(len(variables) == 3*hook.diagnostics["angle_variable_families"], "analytic witness cannot identify angle variables uniquely")
                actual_error = (F(1, 1000), F(-1, 500), F(1, 1000)) if nonzero_error else (F(0),)*3
                for k, variable in enumerate(variables):
                    p2.row({variable: 1}, l.rounded_box(actual_error[k % 3], actual_error[k % 3]))
                for index, node in enumerate(frame["nodes"]):
                    q, w, body, lever = at(node["time_us"])
                    for axis in range(2):
                        p2.row({state["body"][index][axis]: 1}, l.rounded_box(body[axis]-vt[axis], body[axis]-vt[axis]))
                        value = body[axis]+lever[axis]-vt[axis]-lt[axis]
                        p2.row({state["IMU"][index][axis]: 1}, l.rounded_box(value, value))
                        p2.row({state["lever"][index][axis]: 1}, l.rounded_box(lever[axis], lever[axis]))
                    for axis in range(3):
                        p2.row({state["gyro"][index][axis]: 1}, l.rounded_box(w[axis], w[axis]))
                for k, edge in enumerate(frame["edges"]):
                    lo, hi = minus(iw(frame["nodes"][k+1]["time_us"]), iw(frame["nodes"][k]["time_us"]))
                    p2.row({state["gyro_mean"][k][2]: 1}, l.rounded_box(lo*200, hi*200))
                    for axis in range(2):
                        p2.row({state["gyro_mean"][k][axis]: 1}, (0, 0))
                    left, right = primitive(frame["nodes"][k]["time_us"]), primitive(frame["nodes"][k+1]["time_us"])
                    for axis in range(2):
                        lo, hi = minus(right[axis], left[axis])
                        p2.row({state["body_integral"][k][axis]: 1}, l.rounded_box(lo-vt[axis]/200, hi-vt[axis]/200))
            witness, witness_current = a.build(frame, True, (), fixed)
            witness.solve({witness_current[0]: 1})
            axes = []
            for axis, variable in enumerate(current):
                lo, low = p.solve({variable: 1})
                hi, high = p.solve({variable: 1}, -1)
                l.require(F(lo) <= vt[axis] <= F(hi), "finite-exposure nonlinear reference excluded")
                axes.append({"enclosure": [lo, hi], "min_info": low, "max_info": high})
            results["cloned" if cloned else "shared"] = {"axes": axes, "diagnostics": hook.diagnostics,
                                                         "closed_form_nodal_and_moment_consistency": True,
                                                         "actual_angle_errors_fixed_only_in_separate_consistency_screen": True}
    return results


def run(solver):
    results = {"zero_error": scenario(solver, False), "nonzero_error": scenario(solver, True)}
    paths = [Path(__file__), Path(g.__file__), Path(l.__file__), Path(a.__file__), Path(a.h.__file__)]
    return {"kind": "E31_finite_exposure_angular_lift_challenge_not_qualification", "schema_version": 1,
            "source_sha256": {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths},
            "flow_exposures_per_scenario": 1, "force_cells_per_scenario": 4, "nonzero_IMU_and_camera_origins": True,
            "closed_form_source": "continuous rational yaw rate, co-rotating translation, constant body height; rational arctan/log enclosures",
            "changing_axis_remainder_challenges_separate_E30": True, "results": results,
            "nonlinear_feasibility_proved": False, "control_admission": False, "physical_operations": False}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    args = parser.parse_args()
    l.require(args.self_test or args.self_test_solver, "select explicit challenge mode")
    print(json.dumps(run(args.self_test_solver), allow_nan=False))

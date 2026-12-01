"""Independent interval Taylor source for E22 force/camera integrals.

All polynomial derivatives, quaternion normalization, angular acceleration,
centrifugal terms and Gauss nodes are enclosed. No estimator is imported.
The existing optical-flow jet algebra remains unchanged.
"""
from fractions import Fraction as F
import math

import audit_native_motion_enclosure as m
import audit_native_position_enclosure as p
from support.native_source_quadrature import J, image_jets, rotate


def derivatives(power, start, end, order=6):
    """Exact rational time polynomial -> whole-span derivative enclosures."""
    p.require(F(0) <= start <= end and 0 <= order <= 6, "invalid polynomial interval/order")
    domain = m.I(start, end)
    result = []
    for k in range(order+1):
        row = []
        for axis in range(len(power[0])):
            value = m.I()
            for j in range(len(power)-1, k-1, -1):
                value = value*domain + power[j][axis]*F(math.factorial(j), math.factorial(j-k))
            row.append(value)
        result.append(row)
    return result


def inertial_jets(position, orientation, geometry, order=4):
    """Only force needs two more derivatives than its requested jet order."""
    p.require(type(order) is int and 0 <= order <= 4 and len(position) == len(orientation) == order+3,
              "force proof needs exactly two additional derivative orders")
    p.require(geometry["body_from_imu_wxyz"] == [1, 0, 0, 0], "unsupported force source mount")
    raw = [J([orientation[k][a]/math.factorial(k) for k in range(order+3)]) for a in range(4)]
    norm = sum((x.square() for x in raw), J([0]*(order+3))).sqrt()
    p.require(norm.c[0].lo > F(1, 2), "force normalization not proved positive")
    normal = [q/norm for q in raw]
    q = [x.truncate(order) for x in normal]
    q1 = [x.derivative().truncate(order) for x in normal]
    q2 = [x.derivative().derivative() for x in normal]
    w = [2*x for x in m.product(m.conjugate(q), q1)[1:]]
    alpha = [2*(x+y) for x, y in zip(m.product(m.conjugate(q1), q1)[1:], m.product(m.conjugate(q), q2)[1:])]
    acceleration = [J([position[k+2][a]/math.factorial(k) for k in range(order+1)]) for a in range(3)]
    acceleration[2] = acceleration[2]+geometry["gravity_mps2"]
    r = m.matrix(q)
    ri = [J([v]+[0]*order) for v in geometry["imu_origin_body_m"]]
    rotational = [x+y for x, y in zip(m.cross(alpha, ri), m.cross(w, m.cross(w, ri)))]
    force = [x+y for x, y in zip(rotate(r, acceleration, True), rotational)]
    return {"force": force, "gyro": w, "alpha": alpha, "quaternion": q, "rotation": r, "origin": ri}


def source_jets(position, orientation, geometry):
    p.require(len(position) == len(orientation) == 7, "force proof requires derivatives through order six")
    inertial = inertial_jets(position, orientation, geometry)
    force, w, alpha, q, r, ri = (inertial[key] for key in ("force", "gyro", "alpha", "quaternion", "rotation", "origin"))
    # The explicit E22 declaration uses identity IMU and sonar mounts and
    # the same downward camera as the established independent source.
    p.require(geometry["body_from_imu_wxyz"] == [1, 0, 0, 0]
              and geometry["body_from_sonar_wxyz"] == [1, 0, 0, 0]
              and geometry["body_from_camera_wxyz"] == [0, 1, 0, 0], "unsupported source mount")
    rs = [J([v, 0, 0, 0, 0]) for v in geometry["sonar_origin_body_m"]]
    height = J([position[k][2]/math.factorial(k) for k in range(5)])+rotate(r, rs)[2]
    zero = J([0]*5)
    beam = rotate(r, [zero, zero, J([-1, 0, 0, 0, 0])])
    p.require((-beam[2]).c[0].lo > F(1, 10), "source sonar ray not downward")
    sonar = height/(-beam[2])+geometry["range_bias_m"]
    velocity = [J([position[k+1][a]/math.factorial(k) for k in range(5)]) for a in range(3)]
    return {"force": force, "image": image_jets(position[:6], orientation[:6], geometry),
            "gyro": w, "alpha": alpha, "quaternion": q, "range": [sonar], "velocity": velocity,
            "imu_lever_velocity": rotate(r, m.cross(w, ri))}


def integrate(power, orientation, geometry, start, end, panels=2):
    """Composite two-node Gauss with certified node and fourth-derivative bounds."""
    p.require(type(panels) is int and 1 <= panels <= 128 and F(0) <= start < end, "invalid quadrature panels/domain")
    h = (end-start)/panels
    root_third = m.root(m.I(F(1, 3)))
    total = {key: [m.I() for _ in range(size)] for key, size in (("force", 3), ("image", 2))}
    remainder = {key: [F(0)]*len(value) for key, value in total.items()}
    for panel in range(panels):
        left, right = start+panel*h, start+(panel+1)*h
        whole = source_jets(derivatives(power, left, right), derivatives(orientation, left, right), geometry)
        midpoint = (left+right)/2
        delta = root_third*m.I(h/2)
        nodes = [m.I(midpoint)-delta, m.I(midpoint)+delta]
        at = [source_jets(derivatives(power, node.lo, node.hi), derivatives(orientation, node.lo, node.hi), geometry) for node in nodes]
        for key, values in total.items():
            for axis in range(len(values)):
                error = 24*whole[key][axis].c[4].abs_max()*h**5/4320
                values[axis] = values[axis]+(at[0][key][axis].c[0]+at[1][key][axis].c[0])*(h/2)+m.I(-error, error)
                remainder[key][axis] += error
    return total, remainder


def integrate_force(power, orientation, geometry, start, end, panels=2, diagnostics=None):
    """Same certified Gauss rule; skip camera terms and unused node derivatives.

    Whole-panel force fourth derivatives still require quaternion order six.
    Gauss node values only require quaternion order two. No remainder or
    nonlinear term is removed; no sampled error estimate is substituted.
    """
    p.require(type(panels) is int and 1 <= panels <= 128 and F(0) <= start < end, "invalid force quadrature domain")
    h = (end-start)/panels
    root_third = m.root(m.I(F(1, 3)))
    total, remainder = [m.I() for _ in range(3)], [F(0)]*3
    for panel in range(panels):
        left, right = start+panel*h, start+(panel+1)*h
        whole = inertial_jets(derivatives(power, left, right), derivatives(orientation, left, right), geometry)["force"]
        if diagnostics is not None:
            diagnostics["force_norm_upper_mps2"] = max(diagnostics.get("force_norm_upper_mps2", F(0)), m.norm_bound([x.c[0] for x in whole]))
        delta = root_third*m.I(h/2)
        midpoint = (left+right)/2
        nodes = [m.I(midpoint)-delta, m.I(midpoint)+delta]
        at = [inertial_jets(derivatives(power, node.lo, node.hi, 2), derivatives(orientation, node.lo, node.hi, 2), geometry, 0)["force"] for node in nodes]
        for axis in range(3):
            error = 24*whole[axis].c[4].abs_max()*h**5/4320
            total[axis] = total[axis]+(at[0][axis].c[0]+at[1][axis].c[0])*(h/2)+m.I(-error, error)
            remainder[axis] += error
    return total, remainder


def self_test():
    geometry = {"gravity_mps2": 9.80665, "imu_origin_body_m": [.04, -.025, .04],
                "sonar_origin_body_m": [.02, -.01, .015], "camera_origin_body_m": [.035, .01, .04],
                "body_from_imu_wxyz": [1, 0, 0, 0], "body_from_sonar_wxyz": [1, 0, 0, 0],
                "body_from_camera_wxyz": [0, 1, 0, 0], "range_bias_m": .005}
    position = [[F(0), F(0), F(1, 5)], [F(1, 10), F(0), F(0)], [F(3, 2), F(0), F(0)]]
    orientation = [[F(1), F(0), F(0), F(0)]]
    result, error = integrate(position, orientation, geometry, F(0), F(1, 50))
    for value, exact in zip(result["force"], (F(3, 50), F(0), F(9.80665)/50)):
        p.require(value.lo <= exact <= value.hi, "constant exact force integral excluded")
    p.require(all(x == 0 for values in error.values() for x in values), "constant/linear source has spurious fourth derivative")
    # Scalar q normalization must not be differentiated as a constant norm.
    orientation = [[F(1), F(0), F(0), F(0)], [F(1), F(0), F(0), F(0)]]
    at = source_jets(derivatives(position, F(0), F(1, 100)), derivatives(orientation, F(0), F(1, 100)), geometry)
    for value in at["gyro"]:
        p.require(value.c[0].lo <= 0 <= value.c[0].hi, "normalization lost zero physical gyro")
    # Nonconstant orientation has a nonzero rotational force contribution.
    orientation = [[F(1), F(0), F(0), F(0)], [F(0), F(3, 10), F(0), F(0)], [F(0), F(0), F(1, 5), F(0)]]
    at = source_jets(derivatives(position, F(1, 10), F(1, 10)), derivatives(orientation, F(1, 10), F(1, 10)), geometry)
    p.require(m.norm_bound([x.c[0] for x in at["gyro"]]) > F(1, 2), "changing-axis challenge vacuous")
    rejected = 0
    for bad in (0, 129):
        try:
            integrate(position, orientation, geometry, F(0), F(1, 50), bad)
        except ValueError:
            rejected += 1
    p.require(rejected == 2, "unbounded/empty quadrature accepted")
    # Independent rational closed form for q_raw=(1,a*t,0,0). Its rotation
    # matrix, gyro, alpha, force and pinhole flow have no square roots.
    # Check ALL Taylor coefficients through fourth order, not only f(t0).
    def multiply(a, b):
        return [sum((a[j]*b[k-j] for j in range(k+1)), F(0)) for k in range(5)]

    def divide(a, b):
        result = []
        for k in range(5):
            result.append((a[k]-sum((result[j]*b[k-j] for j in range(k)), F(0)))/b[0])
        return result

    def add(a, b):
        return [x+y for x, y in zip(a, b)]

    def scale(a, k):
        return [x*k for x in a]

    a, one = F(3, 10), [F(1), F(0), F(0), F(0), F(0)]
    simple_q = [[F(1), F(0), F(0), F(0)], [F(0), a, F(0), F(0)]]
    for numerator in range(10):
        t0 = F(numerator, 100)
        t = [t0, F(1), F(0), F(0), F(0)]
        a2t2 = scale(multiply(t, t), a*a)
        denominator = add(one, a2t2)
        sine = divide(scale(t, 2*a), denominator)
        cosine = divide(add(one, scale(a2t2, -1)), denominator)
        w = divide(scale(one, 2*a), denominator)
        alpha = divide(scale(t, -4*a**3), multiply(denominator, denominator))
        ri = list(map(p.fraction, geometry["imu_origin_body_m"]))
        rc = list(map(p.fraction, geometry["camera_origin_body_m"]))
        gravity = p.fraction(geometry["gravity_mps2"])
        force_y = add(add(scale(sine, gravity), scale(alpha, -ri[2])), scale(multiply(w, w), -ri[1]))
        force_z = add(add(scale(cosine, gravity), scale(alpha, ri[1])), scale(multiply(w, w), -ri[2]))
        depth = divide(add(add(scale(one, F(1, 5)), scale(sine, rc[1])), scale(cosine, rc[2])), cosine)
        image_x = divide(add(scale(one, F(1, 10)), scale(t, 3)), depth)
        image_y = add(divide(scale(w, rc[2]), depth), scale(w, -1))
        actual = source_jets(derivatives(position, t0, t0), derivatives(simple_q, t0, t0), geometry)
        for jet, exact in ((actual["force"][1], force_y), (actual["force"][2], force_z),
                           (actual["image"][0], image_x), (actual["image"][1], image_y)):
            for interval, value in zip(jet.c, exact):
                p.require(interval.lo <= value <= interval.hi, "closed-form rational force/flow Taylor coefficient excluded")
    # Different execution paths must enclose the same integrals. With only
    # unused computations removed, interval endpoints/remainders are identical.
    for panels in (1, 2, 4):
        original, errors = integrate(position, orientation, geometry, F(0), F(1, 50), panels)
        fast, fast_errors = integrate_force(position, orientation, geometry, F(0), F(1, 50), panels)
        p.require(all(a.lo == b.lo and a.hi == b.hi for a, b in zip(original["force"], fast))
                  and errors["force"] == fast_errors, "force-only path changed certified interval/remainder")
    return {"exact_rational_force_flow_coefficient_checks": 200, "force_only_equivalence_cases": 3}

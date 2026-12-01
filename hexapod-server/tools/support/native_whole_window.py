"""Necessary whole-window ground-footprint enclosures, offline only.

The two integral kernels retain arbitrary within-cell covariance. In
particular, neither an image integral nor a force integral is a point sample.
All arithmetic enclosures use the existing rational-checked interval class.
No optimizer, reference trajectory, or constructed candidate is consulted.
"""
from fractions import Fraction as F

import audit_native_motion_enclosure as m
from support import native_ground_footprint as g
from support import native_small_angle_lift as l

I = m.I


def box(values):
    return I(*values)


def symmetric(radius):
    l.require(radius >= 0, "negative allowance")
    return I(-radius, radius)


def intersect(*values):
    lo, hi = max(v.lo for v in values), min(v.hi for v in values)
    l.require(lo <= hi, "inconsistent necessary enclosures; retain prior, not an empty admitted state")
    return I(lo, hi)


def hull(values):
    l.require(values, "empty enclosure family")
    return I(min(v.lo for v in values), max(v.hi for v in values))


def norm(vector):
    return m.norm_bound([m.as_i(x) for x in vector])


def rotation_box(quaternion, angle):
    # ||R-Rnom||_2 <= angle implies this componentwise necessary box.
    return [[I(x)+symmetric(angle) for x in row] for row in l.rotation(quaternion)]


def rate_matrix(matrix,depth):
    l.require(depth.lo > 0 and matrix[2][2].hi < 0,"positive depth/downward interval camera required")
    return [[depth*(matrix[r][a]-matrix[r][2]*matrix[2][a]/matrix[2][2])
             for a in range(2)] for r in range(2)]


def weighted_integral(coefficient, integral, value_bounds, duration, coefficient_rates=None):
    """Integral K(t) f(t), enclosing the unobserved covariance by Gruss.

    Each component obeys |E[Kf]-E[K]E[f]| <= osc(K) osc(f)/4.
    E[K] is enclosed by the SAME all-time coefficient range; the remainder
    cannot be omitted even if the observed integral of f is exactly zero.
    """
    duration = F(duration)
    l.require(duration > 0 and len(coefficient) > 0 and
              all(len(row) == len(integral) == len(value_bounds) for row in coefficient), "weighted integral domain")
    for observed, possible in zip(integral, value_bounds):
        intersect(observed/duration, possible)
    if coefficient_rates is not None:
        l.require(len(coefficient_rates) == len(coefficient) and all(len(row) == len(integral) and min(row) >= 0 for row in coefficient_rates),"coefficient rate dimensions/sign")
    out, radii = [], []
    for axis,row in enumerate(coefficient):
        radius = F(0)
        for j,(k,f) in enumerate(zip(row,value_bounds)):
            allowance = (k.hi-k.lo)*(f.hi-f.lo)*duration/4
            if coefficient_rates is not None:
                # Cov = (1/(2h)) double_integral (K(t)-K(s))(f(t)-f(s)).
                # integral integral |t-s| = h^3/3. This proof needs only
                # Lipschitz K; it does NOT assert a pointwise rate for f.
                allowance = min(allowance,F(coefficient_rates[axis][j])*(f.hi-f.lo)*duration**2/6)
            radius += allowance
        out.append(sum((k*f for k,f in zip(row,integral)), I())+symmetric(radius))
        radii.append(radius)
    return out,radii


def force_increment(left_rotation, right_rotation, integral, duration, speed, acceleration, force_cap, observation_error):
    """Enclose integral R(t) f(t) using both real endpoint attitudes.

    Rlin interpolates the two TRUE rotations. The rotation interpolation
    defect is <= (alpha_max+omega_max^2) t(h-t)/2 in operator norm.
    The affine part's covariance with arbitrary force is <= W Fmax h^2/4.
    Endpoint attitude uncertainty is retained in the interval matrices.
    """
    h,W,A,B = map(F,(duration,speed,acceleration,force_cap))
    l.require(h > 0 and min(W,A,B,F(observation_error)) >= 0, "force increment domain")
    average = [[(a+b)/2 for a,b in zip(x,y)] for x,y in zip(left_rotation,right_rotation)]
    radius = W*B*h*h/4+(A+W*W)*B*h**3/12+F(observation_error)
    return [value+symmetric(radius) for value in g.mv(average,integral)],radius


def trapezoid_velocity_remainder(acceleration, durations):
    """For a Lipschitz velocity, |integral v - trapezoids(v)| <= A sum h^2/4.

    This uses the original BODY acceleration cap, not IMU force norm or a
    fitted trajectory's smaller acceleration. Divide by span for v(T).
    """
    durations = list(map(F,durations));a = F(acceleration)
    l.require(durations and min(durations) > 0 and a >= 0, "trapezoid domain")
    return a*sum((h*h for h in durations), F(0))/4


def closure_terms(displacement, offsets, force_increments, levers, durations, acceleration, tail, offset_difference=None):
    """Exact endpoint closure plus necessary trapezoid error.

    displacement = Delta G, offsets = [H(S),H(T)] with H=R rc+L d.
    Delta v_body = integral R_sensor f_sensor + g*h - Delta lever_IMU.
    Horizontal gravity is identically zero in the frozen gravity frame.
    The query tail is the unchanged old enclosure, not another observation.
    """
    durations = list(map(F,durations));span = sum(durations, F(0))
    l.require(span > 0 and len(force_increments) == len(durations) and
              len(levers) == len(durations)+1 and len(offsets) == 2 and
              len(displacement) == len(tail) == 2 and all(len(row) >= 2 for row in [*offsets,*levers,*force_increments]), "window dimensions")
    difference = offset_difference if offset_difference is not None else [offsets[1][a]-offsets[0][a] for a in range(2)]
    l.require(len(difference) == 2,"offset dimensions")
    flow = [v/span for v in displacement];offset = [-v/span for v in difference]
    force,lever_term = [I(),I()],[I(),I()]
    elapsed = F(0)
    lever_coefficients = [F(0)]*len(levers)
    for k,h in enumerate(durations):
        weight = elapsed+h/2
        for a in range(2):
            force[a] += weight/span*force_increments[k][a]
        lever_coefficients[k] += weight/span
        lever_coefficients[k+1] -= weight/span
        elapsed += h
    # Combine equal-time lever occurrences BEFORE interval evaluation. A
    # repeated lever cannot acquire a different value in the neighbouring cell.
    for coefficient,lever in zip(lever_coefficients,levers):
        for a in range(2):lever_term[a] += coefficient*lever[a]
    radius = trapezoid_velocity_remainder(acceleration,durations)/span
    return {"flow":flow,"camera_offset":offset,"weighted_force":force,"weighted_imu_lever":lever_term,
            "trapezoid_remainder":[symmetric(radius)]*2,"query_tail":tail},radius


def close_window(displacement, offsets, force_increments, levers, durations, acceleration, tail, offset_difference=None):
    terms,radius = closure_terms(displacement,offsets,force_increments,levers,durations,acceleration,tail,offset_difference)
    return [sum((value[a] for value in terms.values()),I()) for a in range(2)],radius


class Geometry:
    """Outer geometry from actual retained packets and declared uncertainties.

    A repeated static calibration is NOT assumed independent physically.
    Interval evaluation relaxes those correlations outward; it never fixes
    or shrinks any shared calibration explanation to a nominal value.
    """
    def __init__(self, context, limits):
        self.c,self.limits = context,limits
        self.model,self.policy,self.geometry = context["model"],context["policy"],context["geometry"]
        self.q = {r["acquired_us"]:r for r in context["supports"] if r["role"] == "imu_quaternion"}
        self.raw = {r["acquired_us"]:r for r in context["supports"] if r["role"] == "imu_raw"}
        self.sonar = [r for r in context["supports"] if r["role"] == "sonar"]
        self.angle = F(self.model["attitude_base_error_rad"])*F(context["attitude_error_factor"])+F(self.model["reference_angle_error_rad"])
        self.mount = F(self.policy["mount_angle_error_rad"])
        self.origin = F(self.policy["origin_error_m"])
        self.W,self.A = F(limits["angular_speed"]),F(limits["angular_acceleration"])
        l.require(self.q and set(self.q) == set(self.raw) and self.sonar, "incomplete retained geometry support")
        l.require(self.geometry["body_from_imu_wxyz"] == [1,0,0,0] and
                  self.geometry["body_from_sonar_wxyz"] == [1,0,0,0] and
                  self.geometry["body_from_camera_wxyz"] == [0,1,0,0], "unsupported nominal mount; no silent approximation")

    def nearest(self,t):
        return min(self.q,key=lambda s:(abs(F(t)-s),s))

    def state(self,t,gap=F(0)):
        t = F(t);key = self.nearest(t)
        delta = (abs(t-key)+gap)/1000000
        q = self.q[key]["values"][:4]
        sensor = rotation_box(q,self.angle+self.W*delta)
        body = rotation_box(q,self.angle+self.mount+self.W*delta)
        nominal = l.rotation(q);camera_nominal = [[row[0],-row[1],-row[2]] for row in nominal]
        camera = [[I(x)+symmetric(self.angle+2*self.mount+self.W*delta) for x in row] for row in camera_nominal]
        # r is the sonar ray length before nominal/shared range bias.
        ranges = []
        for row in self.sonar:
            uncertainty = F(self.policy["range_base_error_m"])+F(self.policy["range_bias_error_m"])
            uncertainty += F(self.limits["range_rate"])*(abs(t-row["acquired_us"])+gap)/1000000
            ranges.append(I(F(row["values"][0])-F(self.geometry["range_bias_m"]))+symmetric(uncertainty))
        r = intersect(*ranges)
        sonar_direction_z = I(nominal[2][2])+symmetric(self.angle+2*self.mount+self.W*delta)
        d = [row[2] for row in camera]
        l.require(d[2].hi < 0 and r.lo > 0, "positive downward depth not established")
        rc,rs = [list(map(F,self.geometry[key])) for key in ("camera_origin_body_m","sonar_origin_body_m")]
        camera_minus_sonar = [I(a-b)+symmetric(2*self.origin) for a,b in zip(rc,rs)]
        cz = r*sonar_direction_z+g.mv(body,camera_minus_sonar)[2]
        l.require(cz.lo > 0,"camera above ground not established")
        depth = -cz/d[2]
        # H = R rc + L d. Independent interval occurrences are an OUTER
        # relaxation of shared static rc, rs, bias and mounts, not a fit.
        camera_origin = [I(v)+symmetric(self.origin) for v in rc]
        h = g.add(g.mv(body,camera_origin),g.scale(d,depth))
        K = rate_matrix(camera,depth)
        return {"sensor":sensor,"body":body,"camera":camera,"depth":depth,"K":K,"H":h,"range":r,
                "sonar_direction_z":sonar_direction_z,"camera_height":cz}

    def offset_difference(self,start,end):
        """Delta H, keeping shared origins constant and using range-rate.

        Symmetric product/quotient difference identities are exact. No
        correlated-error cancellation between independent attitude samples
        is assumed. The constant range bias vanishes from the physical rate.
        """
        a,b = self.state(start),self.state(end);span = F(end-start,1000000)
        rotation_change = min(F(2),self.W*span)
        dR = [[intersect(y-x,symmetric(rotation_change)) for x,y in zip(ra,rb)] for ra,rb in zip(a["body"],b["body"])]
        def origin_delta(vector,error):
            return [v+symmetric(rotation_change*error) for v in g.mv(dR,list(map(F,vector)))]
        rc,rs = [self.geometry[key] for key in ("camera_origin_body_m","sonar_origin_body_m")]
        drc = origin_delta(rc,self.origin)
        drcs = origin_delta([F(x)-F(y) for x,y in zip(rc,rs)],2*self.origin)
        rb = (a["range"]+b["range"])/2
        br = (a["sonar_direction_z"]+b["sonar_direction_z"])/2
        delta_range = intersect(b["range"]-a["range"],symmetric(F(self.limits["range_rate"])*span))
        delta_beam = intersect(b["sonar_direction_z"]-a["sonar_direction_z"],symmetric(rotation_change))
        delta_height = rb*delta_beam+br*delta_range+drcs[2]
        delta_height = intersect(delta_height,b["camera_height"]-a["camera_height"])
        da,db = [row[2] for row in a["camera"]],[row[2] for row in b["camera"]]
        delta_d = [intersect(y-x,symmetric(rotation_change)) for x,y in zip(da,db)]
        mean_d = [(x+y)/2 for x,y in zip(da,db)]
        mean_cz = (a["camera_height"]+b["camera_height"])/2
        out = []
        for axis in range(2):
            delta_u = (delta_d[axis]*mean_d[2]-mean_d[axis]*delta_d[2])/(da[2]*db[2])
            mean_u = (da[axis]/da[2]+db[axis]/db[2])/2
            value = drc[axis]-mean_cz*delta_u-mean_u*delta_height
            out.append(intersect(value,b["H"][axis]-a["H"][axis]))
        return out

    def coefficient_rates(self,states):
        """All-time derivative bound on K=L(Axy-dxy Azxy/dz).

        Derivative of a unit-vector component x is <= W sqrt(1-x^2).
        Fixed mount, origin and bias errors do not change with time. They
        still contribute to the all-time state boxes used in every factor.
        """
        def component_rate(value):
            smallest = F(0) if value.lo <= 0 <= value.hi else min(abs(value.lo),abs(value.hi))
            return self.W*m.sqrt_endpoint(max(F(0),1-smallest**2),True)
        rc,rs = [self.geometry[key] for key in ("camera_origin_body_m","sonar_origin_body_m")]
        gap_origin = norm([F(x)-F(y) for x,y in zip(rc,rs)])+2*self.origin
        result = [[F(0)]*2 for _ in range(2)]
        for state in states:
            A,depth = state["camera"],state["depth"];d = [r[2] for r in A]
            dzmin = -d[2].hi
            czrate = F(self.limits["range_rate"])*state["sonar_direction_z"].abs_max()
            czrate += state["range"].abs_max()*component_rate(state["sonar_direction_z"])+self.W*gap_origin
            Lrate = czrate/dzmin+state["camera_height"].abs_max()*component_rate(d[2])/dzmin**2
            for i in range(2):
                for j in range(2):
                    B = A[i][j]-d[i]*A[2][j]/d[2]
                    Brate = component_rate(A[i][j])+(component_rate(d[i])*A[2][j].abs_max()+d[i].abs_max()*component_rate(A[2][j]))/dzmin
                    Brate += d[i].abs_max()*A[2][j].abs_max()*component_rate(d[2])/dzmin**2
                    result[i][j] = max(result[i][j],Lrate*B.abs_max()+depth.hi*Brate)
        return result

    def lever(self,t):
        l.require(t in self.raw and t in self.q, "lever endpoint is not an actual acquisition")
        state = self.state(t);ri = list(map(F,self.geometry["imu_origin_body_m"]))
        # Express body-fixed IMU origin in sensor axes. This retains both
        # origin and IMU mount error rather than erasing the physical lever.
        error = self.origin+self.mount*norm(ri)
        r = [I(v)+symmetric(error) for v in ri]
        w = [I(F(v))+symmetric(F(self.policy["gyro_base_error_radps"])) for v in self.raw[t]["values"][3:]]
        return g.mv(state["sensor"],g.cross(w,r))

    def exposure(self,frame,velocity_nodes=None):
        start,end = frame["nodes"][0]["time_us"],frame["latest_end_us"]
        # Every point in a 5ms partition lies within 2.5ms of its centre.
        # The nearest REAL attitude may lie another 2.5ms away. Never
        # introduce a midpoint quaternion observation.
        cells = [self.state(F(a+b,2),F(b-a,2)) for a,b in zip(range(start,end,5000),range(start+5000,end+1,5000))]
        l.require(len(cells) == 4,"unsupported exposure partition")
        K = [[hull([c["K"][i][j] for c in cells]) for j in range(2)] for i in range(2)]
        depth = hull([c["depth"] for c in cells]);r = hull([c["range"] for c in cells])
        # Necessary absolute image-rate bound. Do not substitute the
        # absolute observed integral: a zero mean can hide large excursions.
        h = F(end-start,1000000);a = F(self.limits["body_acceleration"])
        vxy = [box(v)+symmetric(a*h) for v in frame["body_endpoint"]]
        if velocity_nodes is not None:
            # Every time is <= h_IMU/2 from a REAL endpoint. These boxes
            # follow from the previous certified CURRENT bound, the same
            # force integrals and lever identities; not from a candidate.
            for axis in range(2):
                propagated = hull([velocity_nodes[t][axis] for t in range(start,end+1,5000)])+symmetric(a*F(1,400))
                vxy[axis] = intersect(vxy[axis],propagated)
        rs = norm(self.geometry["sonar_origin_body_m"])+self.origin
        vz = F(self.limits["range_rate"])+self.W*(r.abs_max()+rs)
        camera_speed = norm([*vxy,symmetric(vz)])+self.W*(norm(self.geometry["camera_origin_body_m"])+self.origin)
        image_cap = camera_speed/depth.lo+self.W
        values = [symmetric(image_cap),symmetric(image_cap)]
        row = next(row for row in self.c["supports"] if row["role"] == "flow" and row["sequence"] == frame["sequence"])
        integral = [I(F(v)*F(self.geometry["raw_to_angular_integral"]))+symmetric(F(e))
                    for v,e in zip(row["values"][:2],self.policy["flow_integral_error_rad"])]
        rates = self.coefficient_rates(cells)
        displacement,remainder = weighted_integral(K,integral,values,h,rates)
        return displacement,{"sequence":frame["sequence"],"start_us":start,"end_us":end,
            "depth_m":intervals([depth])[0],"image_rate_absolute_cap_radps":m.p.up(image_cap),
            "coefficient_boxes_m": [intervals(row) for row in K],
            "coefficient_rate_caps_mps": [[m.p.up(v) for v in row] for row in rates],
            "all_time_body_velocity_mps":intervals(vxy),
            "covariance_remainder_m":[m.p.up(v) for v in remainder],"displacement_m":intervals(displacement)}


def intervals(values):
    return [[float(v.lo),float(v.hi)] for v in values]


def velocity_conditioning(current,tail,force_increments,levers,stamps):
    """Necessary past velocity from SAME retained forces and certified prior.

    The lever difference telescopes. Old samples are not made fresh, and
    the two-ms current-to-exposure-end tail is retained unchanged.
    """
    l.require(len(current) == len(tail) == 2 and len(stamps) == len(levers) == len(force_increments)+1,"conditioning dimensions")
    endpoint = [box(v)-t for v,t in zip(current,tail)]
    result = {stamps[-1]:endpoint};suffix = [I(),I()]
    for k in range(len(force_increments)-1,-1,-1):
        suffix = [s+f for s,f in zip(suffix,force_increments[k][:2])]
        result[stamps[k]] = [endpoint[a]-suffix[a]+levers[-1][a]-levers[k][a] for a in range(2)]
    return result


def audit(context,limits,prior=None):
    geo = Geometry(context,limits);frames = context["frames"]
    start,end = frames[0]["nodes"][0]["time_us"],frames[-1]["latest_end_us"]
    stamps = list(range(start,end+1,5000));increments,force_details = [],[]
    for a,b in zip(stamps,stamps[1:]):
        h = F(b-a,1000000)
        # Actual sensor-axis integral + shared-bias norm uncertainty. Unit
        # rotation means its observation-error norm needs no sqrt(3) factor.
        integral = [I(F(v)-F(bias)*h) for v,bias in zip(context["force_integrals"][a],context["model"]["accelerometer_bias_sensor"])]
        error = F(1,10000000)+F(context["model"]["bias_norm_error_mps2"])*h
        value,remainder = force_increment(geo.state(a)["sensor"],geo.state(b)["sensor"],integral,h,
                                        limits["angular_speed"],limits["angular_acceleration"],limits["force_norm"],error)
        increments.append(value)
        force_details.append({"start_us":a,"end_us":b,"rotation_covariance_and_interpolation_radius_mps":m.p.up(remainder),
                              "increment_mps":intervals(value)})
    durations = [F(b-a,1000000) for a,b in zip(stamps,stamps[1:])]
    levers = [geo.lever(t) for t in stamps]
    offsets = [geo.state(t)["H"] for t in (start,end)]
    tail = list(map(box,frames[-1]["after"]))
    conditioned = velocity_conditioning(prior,tail,increments,levers,stamps) if prior is not None else None
    flow,details = [I(),I()],[]
    for frame in frames:
        value,detail = geo.exposure(frame,conditioned);details.append(detail)
        flow = [a+b for a,b in zip(flow,value)]
    difference = geo.offset_difference(start,end)
    result,remainder = close_window(flow,offsets,increments,levers,durations,limits["body_acceleration"],tail,difference)
    terms,_ = closure_terms(flow,offsets,increments,levers,durations,limits["body_acceleration"],tail,difference)
    return {"current_velocity_enclosure_mps":intervals(result),"max_full_width_mps":m.p.up(max(v.hi-v.lo for v in result)),
        "start_us":start,"end_us":end,"query_us":context["query_us"],"flow_exposures":details,"force_cells":force_details,
        "ground_displacement_m":intervals(flow),"endpoint_camera_offsets_m":[intervals(h[:2]) for h in offsets],
        "camera_offset_difference_m":intervals(difference),
        "body_trapezoid_velocity_radius_mps":m.p.up(remainder),"unchanged_query_tail_mps":intervals(tail),
        "velocity_contributions_mps":{key:intervals(value) for key,value in terms.items()},
        "same_nominal_mounts_only_not_zero_mount_error":True,"within_cell_covariance_retained":True,
        "static_calibration_correlations_relaxed_outward":True,"candidate_specific_caps_used":False,
        "past_velocity_conditioned_on_existing_certified_bound":prior is not None,
        "gravity_horizontal_exactly_zero_in_declared_local_frame":True}

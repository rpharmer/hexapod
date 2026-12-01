"""Necessary component image-rate bounds on the unchanged retained model.

Offline only. Point gyro observations are expanded by the declared angular
acceleration over the WHOLE cell. No reference motion or fitted peak is read.
The camera lever and rotation terms are combined before interval evaluation.
"""
from fractions import Fraction as F

from support import native_shared_footprint as shared

w, g, I, l = shared.w, shared.w.g, shared.I, shared.l


def component_rate(value, speed):
    """A unit-vector component x obeys |x'| <= W sqrt(1-x*x)."""
    smallest = F(0) if value.lo <= 0 <= value.hi else min(abs(value.lo), abs(value.hi))
    l.require(smallest <= 1 and F(speed) >= 0, "unit component/rate domain")
    return F(speed)*w.m.sqrt_endpoint(max(F(0), 1-smallest**2), True)


def image_rate(body_velocity_world, omega_body, rotation, camera_mount, origin, depth):
    """Exact combined identity, for rational points OR outward intervals."""
    camera = shared.mm(rotation, camera_mount)
    axes = shared.transpose(camera_mount)
    beam = axes[2]
    out = []
    for j in range(2):
        lever = g.cross(origin, axes[j])
        spin = g.cross(beam, axes[j])
        coefficient = [a/depth+b for a,b in zip(lever,spin)]
        out.append(sum((camera[k][j]*body_velocity_world[k] for k in range(3)), 0)/depth
                   + g.dot(coefficient, omega_body))
    return out


def weighted_radius(rates, caps, duration):
    rates, caps, h = list(map(F,rates)), list(map(F,caps)), F(duration)
    l.require(len(rates) == len(caps) == 2 and min(rates+caps) >= 0 and h > 0,
              "component midpoint remainder domain")
    return sum((a*b for a,b in zip(rates,caps)),F(0))*h*h/4


def conditioned_nodes(context, limits, prior):
    geo = w.Geometry(context,limits)
    stamps = sorted(geo.q);increments = []
    l.require(stamps == list(range(context["flow_start_us"],context["end_us"]+1,5000)),
              "conditioning must use the original real acquisitions")
    for a,b in zip(stamps,stamps[1:]):
        h = F(b-a,1000000)
        integral = [I(F(x)-F(bias)*h) for x,bias in
                    zip(context["force_integrals"][a], context["model"]["accelerometer_bias_sensor"])]
        error = F(1,10000000)+F(context["model"]["bias_norm_error_mps2"])*h
        inc,_ = w.force_increment(geo.state(a)["sensor"],geo.state(b)["sensor"],integral,h,
                                 limits["angular_speed"],limits["angular_acceleration"],limits["force_norm"],error)
        increments.append(inc)
    tail = list(map(w.box,context["frames"][-1]["after"]))
    return w.velocity_conditioning(prior["combined_enclosure_mps"],tail,increments,
                                   [geo.lever(t) for t in stamps],stamps)


class Envelope:
    def __init__(self,context,limits,prior):
        self.geo = w.Geometry(context,limits)
        self.nodes = conditioned_nodes(context,limits,prior)
        self.c,self.limits = context,limits
        self.B = w.rotation_box(context["geometry"]["body_from_camera_wxyz"],self.geo.mount)
        self.Bs = w.rotation_box(context["geometry"]["body_from_sonar_wxyz"],self.geo.mount)
        self.Bi = w.rotation_box(context["geometry"]["body_from_imu_wxyz"],self.geo.mount)
        self.rc,self.rs = [[I(F(v))+w.symmetric(self.geo.origin) for v in
                           context["geometry"][name]] for name in ("camera_origin_body_m","sonar_origin_body_m")]

    def gyro(self,t,gap):
        """All retained true acquisitions constrain every time in this cell."""
        result = [w.symmetric(self.geo.W) for _ in range(3)]
        for stamp,row in self.geo.raw.items():
            sensor = [I(F(v))+w.symmetric(F(self.geo.policy["gyro_base_error_radps"])) for v in row["values"][3:]]
            body = g.mv(self.Bi,sensor)
            distance = (abs(F(t)-stamp)+F(gap))/1000000
            for j in range(3):result[j] = w.intersect(result[j],body[j]+w.symmetric(self.geo.A*distance))
        return result

    def cell(self,t,gap,frame):
        state = self.geo.state(t,gap);omega = self.gyro(t,gap)
        acceleration = F(self.limits["body_acceleration"])
        h = F(frame["latest_end_us"]-frame["nodes"][0]["time_us"],1000000)
        vxy = []
        for axis in range(2):
            candidates = [w.box(frame["body_endpoint"][axis])+w.symmetric(acceleration*h)]
            for stamp,velocity in self.nodes.items():
                distance = (abs(F(t)-stamp)+F(gap))/1000000
                candidates.append(velocity[axis]+w.symmetric(acceleration*distance))
            vxy.append(w.intersect(*candidates))
        R = state["body"]
        beam = g.mv(R,[row[2] for row in self.Bs])[2]
        beam = w.intersect(beam,state["sonar_direction_z"])
        # Differentiate the true sonar height, retaining vertical motion.
        beam_dot = g.mv(R,g.cross(omega,[row[2] for row in self.Bs]))[2]
        beam_dot = w.intersect(beam_dot,w.symmetric(component_rate(beam,self.geo.W)))
        lever_dot = g.mv(R,g.cross(omega,self.rs))[2]
        vz = w.symmetric(F(self.limits["range_rate"]))*beam+state["range"]*beam_dot-lever_dot
        values = image_rate([*vxy,vz],omega,R,self.B,self.rc,state["depth"])
        # An independent norm bound is also valid; intersect, never pick a
        # fitted gyro axis or assume independent terms have cancelling signs.
        A = shared.mm(R,self.B);axes = shared.transpose(self.B)
        for j in range(2):
            coeff = [a/state["depth"]+b for a,b in zip(g.cross(self.rc,axes[j]),g.cross(axes[2],axes[j]))]
            translation = sum((A[k][j]*v for k,v in enumerate([*vxy,vz])),I())/state["depth"]
            values[j] = w.intersect(values[j],translation+w.symmetric(self.geo.W*w.norm(coeff)))
        return values,{"body_velocity_mps":w.intervals([*vxy,vz]),"gyro_body_radps":w.intervals(omega)}

    def exposure(self,frame,old_scalar):
        start,end = frame["nodes"][0]["time_us"],frame["latest_end_us"]
        cells = []
        for a in range(start,end,1000):
            value,detail = self.cell(F(2*a+1000,2),F(500),frame)
            cells.append((value,detail))
        values = [w.intersect(w.hull([x[0][j] for x in cells]),w.symmetric(F(old_scalar))) for j in range(2)]
        return [x.abs_max() for x in values],{"start_us":start,"end_us":end,
            "component_image_rate_radps":w.intervals(values),"cell_count":len(cells),
            "all_time_body_velocity_mps":w.intervals([w.hull([w.box(x[1]["body_velocity_mps"][j]) for x in cells]) for j in range(3)]),
            "all_time_gyro_body_radps":w.intervals([w.hull([w.box(x[1]["gyro_body_radps"][j]) for x in cells]) for j in range(3)]),
            "old_scalar_cap_radps":float(old_scalar)}


def append_closure(p,context,limits,records,prior,link_point_depth=False):
    """Same coarse closure and named geometry; sharper proved remainder only."""
    l.require(not link_point_depth,"stopped depth-link experiment must stay off")
    geometry = shared.SharedGeometry(p,context,limits,records,prior)
    envelope = Envelope(context,limits,prior)
    before = len(p.rows);rows = [{},{}];constants = [F(0),F(0)];remainders = [I(),I()];details = []
    for hook in records["hooks"]:
        frame,state = hook.frame,hook.recorded_state
        a,b = frame["nodes"][0]["time_us"],frame["latest_end_us"];h = F(b-a,1000000)
        point = geometry.point((a+b)//2)
        for k,edge in enumerate(frame["edges"]):
            dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"],1000000)
            for axis in range(2):
                l.add_term(rows[axis],state["body_integral"][k][axis],1)
                l.add_term(rows[axis],state["endpoint"][axis],dt)
        _,detail = geometry.outer.exposure(frame)
        previous = next(x for x in prior["analysis"]["flow_exposures"] if x["sequence"] == frame["sequence"])
        l.require(previous["start_us"] == a and previous["end_us"] == b,"crossed original exposure")
        cap = min(F(detail["image_rate_absolute_cap_radps"]),F(previous["image_rate_absolute_cap_radps"]))
        caps,derived = envelope.exposure(frame,cap)
        rates = [[F(x) for x in row] for row in detail["coefficient_rate_caps_mps"]]
        observed = next(x for x in context["supports"] if x["role"] == "flow" and x["sequence"] == frame["sequence"])
        obs = [F(x)*F(context["geometry"]["raw_to_angular_integral"]) for x in observed["values"][:2]]
        for axis in range(2):
            measurement = F(0)
            for j in range(2):
                c,r = shared.add_affine(p,rows[axis],point["K"][axis][j]*obs[j],-1)
                constants[axis] += c;remainders[axis] += r
                measurement += point["K"][axis][j].interval().abs_max()*F(context["policy"]["flow_integral_error_rad"][j])
            remainders[axis] += w.symmetric(weighted_radius(rates[axis],caps,h)+measurement)
        details.append(dict(derived,sequence=frame["sequence"],coefficient_rate_caps_mps=detail["coefficient_rate_caps_mps"],
                            component_caps_radps=[w.m.p.up(x) for x in caps]))
    first,last = geometry.point(context["flow_start_us"]),geometry.point(context["end_us"])
    for axis in range(2):
        c,r = shared.add_affine(p,rows[axis],last["H"][axis]-first["H"][axis])
        constants[axis] += c;remainders[axis] += r
        rhs = -I(constants[axis])-remainders[axis];p.row(rows[axis],(float(rhs.lo),float(rhs.hi)))
    ordered = sorted(geometry.points)
    for a,b in zip(ordered,ordered[1:]):
        radius = F(b-a,1000000)*F(limits["range_rate"])
        p.row({geometry.points[b]["range_id"]:1,geometry.points[a]["range_id"]:-1},l.rounded_box(-radius,radius))
    return {"new_rows":len(p.rows)-before,"shared_calibration_variables":geometry.variables,
        "shared_points":[{"time_us":t,"range_id":x["range_id"],"original_angle_ids":x["angle_ids"]} for t,x in sorted(geometry.points.items())],
        "exposures":details,"closure_remainder_m":w.intervals(remainders),
        "conditioned_current_enclosure_mps":prior["combined_enclosure_mps"],
        "conditioning_proof":prior["component_conditioning_proof"],
        "original_body_integrals_reused":True,"original_attitude_variables_reused":True,
        "combined_lever_spin_before_bounding":True,"point_gyro_expanded_over_whole_cell":True,
        "unchanged_two_ms_tail":True,"control_admission":False}

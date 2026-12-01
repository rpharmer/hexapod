"""Whole-window closure on the ORIGINAL shared-state variables, offline only.

Affine Taylor arithmetic keeps named graph variables and explicitly encloses
all nonlinear remainders. A time integral is never evaluated at its midpoint:
the midpoint coefficient has a separate all-time variation allowance.
"""
from fractions import Fraction as F
import json

import audit_native_attitude_norm as norm
from support import native_combined_dependency_cuts as combined
from support import native_historical_conditioning as history
from support import native_shared_moment_psd as psd
from support import native_whole_window as w

l,I = w.l,w.I


class Affine:
    """f = nominal + sum a_j (x_j-mid_j) + remainder, outward throughout."""
    def __init__(self,program,nominal=0,coefficients=None,remainder=None):
        self.p,self.n,self.a,self.r = program,F(nominal),dict(coefficients or {}),I() if remainder is None else remainder

    @classmethod
    def variable(cls,p,k):
        l.require(type(k) is int and 0 <= k < len(p.bounds),"foreign affine variable")
        lo,hi = map(F,p.bounds[k]);return cls(p,(lo+hi)/2,{k:F(1)})

    def convert(self,value):
        other = value if isinstance(value,Affine) else Affine(self.p,value)
        l.require(other.p is self.p,"mixed affine graph contexts");return other

    def linear_range(self):
        out = I()
        for k,c in self.a.items():
            lo,hi = map(F,self.p.bounds[k]);mid = (lo+hi)/2
            out += I(lo-mid,hi-mid)*c
        return out

    def interval(self):return I(self.n)+self.linear_range()+self.r

    def __add__(self,other):
        other = self.convert(other);coeff = dict(self.a)
        for k,v in other.a.items():l.add_term(coeff,k,v)
        return Affine(self.p,self.n+other.n,{k:v for k,v in coeff.items() if v},self.r+other.r)

    __radd__ = __add__

    def __neg__(self):return Affine(self.p,-self.n,{k:-v for k,v in self.a.items()},-self.r)
    def __sub__(self,other):return self+-self.convert(other)
    def __rsub__(self,other):return self.convert(other)+-self

    def __mul__(self,other):
        other = self.convert(other);coeff = {k:v*other.n for k,v in self.a.items()}
        for k,v in other.a.items():l.add_term(coeff,k,v*self.n)
        remainder = self.n*other.r+other.n*self.r+(self.linear_range()+self.r)*(other.linear_range()+other.r)
        return Affine(self.p,self.n*other.n,{k:v for k,v in coeff.items() if v},remainder)

    __rmul__ = __mul__

    def reciprocal(self):
        domain = self.interval();l.require(self.n and (domain.lo > 0 or domain.hi < 0),"affine reciprocal through zero")
        delta = self.linear_range()+self.r
        remainder = -self.r/(self.n*self.n)+delta.square()/(self.n*self.n*domain)
        return Affine(self.p,1/self.n,{k:-v/(self.n*self.n) for k,v in self.a.items()},remainder)

    def __truediv__(self,other):return self*self.convert(other).reciprocal()

    def equation(self):
        constant = self.n
        for k,c in self.a.items():constant -= c*sum(map(F,self.p.bounds[k]))/2
        return dict(self.a),constant,self.r


def affine_rotation(c):
    """Exact rational normalized quaternion (1,c/2), not I+[c]x."""
    x,y,z = [v/2 for v in c];one = x.convert(1);d = one+x*x+y*y+z*z
    return [[(one+x*x-y*y-z*z)/d,2*(x*y-z)/d,2*(x*z+y)/d],
            [2*(x*y+z)/d,(one-x*x+y*y-z*z)/d,2*(y*z-x)/d],
            [2*(x*z-y)/d,2*(y*z+x)/d,(one-x*x-y*y+z*z)/d]]


def transpose(a):return list(map(list,zip(*a)))
def mv(a,b):return [sum((x*y for x,y in zip(row,b)),0) for row in a]
def mm(a,b):return [[sum((x*y for x,y in zip(row,col)),0) for col in zip(*b)] for row in a]


def add_affine(p,entries,target,sign=1):
    coeff,constant,remainder = target.equation()
    for k,v in coeff.items():l.add_term(entries,k,F(sign)*v)
    return F(sign)*constant,F(sign)*remainder


def midpoint_variation_radius(coefficient_rates,value_cap,duration):
    rates = list(map(F,coefficient_rates));cap,h = F(value_cap),F(duration)
    l.require(rates and min(rates) >= 0 and cap >= 0 and h > 0,"midpoint variation domain")
    return sum(rates,F(0))*cap*h*h/4


def depth_product_radius(rate,duration,minimum_depth):
    rate,h,depth = map(F,(rate,duration,minimum_depth))
    l.require(rate >= 0 and h > 0 and depth > 0,"point-depth link domain")
    # |L(endpoint)*integral(1/L)-h| <= Lip(L)*h^2/(2 Lmin).
    return rate*h*h/(2*depth)


def binding_manifest(p,current,records,context):
    hooks = records["hooks"];nodes = {};frames = []
    for hook in hooks:
        frame,state = hook.frame,hook.recorded_state
        frames.append({"sequence":frame["sequence"],"end_us":frame["latest_end_us"],
            "endpoint":state["endpoint"],"current":state["current"],
            "body_integral":state["body_integral"]})
        for k,node in enumerate(frame["nodes"]):
            t = node["time_us"]
            if t in nodes:continue
            nodes[t] = {"time_us":t,"frame_sequence":frame["sequence"],"frame_node":k,
                        "attitude_source":node["attitude_source"]}
            for name in ("body","IMU","lever","gyro"):
                size = 3 if name == "gyro" else 2
                nodes[t][name] = []
                for a in range(size):
                    expression = history.temporal.expression(state,name,k,a)
                    l.require(all(F(v).denominator == 1 for v in expression.values()),"noninteger original state-origin binding")
                    nodes[t][name].append(sorted((j,int(v)) for j,v in expression.items()))
    return {"schema_version":1,"kind":"source_bound_retained_state_bindings_not_qualification",
        "source_trace_sha256":context["source_trace_sha256"],"sequence":context["sequence"],
        "query_us":context["query_us"],"factor_sequences":[f["sequence"] for f in context["frames"]],
        "coordinate_frame":"fixed_local_gravity_frame","angle_convention":"right_Cayley_on_local_from_IMU_sensor_rotation",
        "baseline_variables":len(p.bounds),"baseline_rows":len(p.rows),"baseline_rows_sha256":psd.row_digest(p.rows),
        "current_variables":current,"nodes":[nodes[t] for t in sorted(nodes)],"frames":frames,
        "control_admission":False,"physical_operations":False}


def reconstruct(context,paths,bundle):
    header = json.loads(paths["graph"].read_text().splitlines()[0])
    packets = [json.loads(s) for s in paths["packets"].read_text().splitlines()]
    model = dict(context["model"],attitude_base_error_rad=float(F(context["model"]["attitude_base_error_rad"])*F(context["attitude_error_factor"])))
    projected = {r["start_us"]:r for r in json.loads(paths["parent"].read_text())["projection"]["rows"]}
    observations = {r["start_us"]:r for r in json.loads(paths["force_report"].read_text())["segments"]}
    forces = {}
    for frame in context["frames"]:
        chosen = norm.a.selected(frame,projected)
        forces[frame["sequence"]] = {"projected":chosen,"raw":[observations[r["start_us"]] for r in chosen]}
    attitudes = history.angular.source_index(packets)
    build = lambda:history.build(header,context["frames"],attitudes,model,forces,
                                json.loads(paths["parent"].read_text())["force_norm_bound_mps2"],norm.NormProgram)
    (p,current,_),records = combined.build_recorded(build);p.apply_cuts()
    l.require(p.bounds == [tuple(x) for x in bundle["baseline_variable_bounds"]] and
              psd.row_digest(p.rows) == bundle["baseline_rows_sha256"],"frozen baseline rows/variables not exactly reproduced")
    l.require(bundle["baseline_objective_order"] == ["x_min","x_max","y_min","y_max"] and
              [x["objective"] for x in bundle["final_numerical_primals"]] == [[[current[0],1]],[[current[0],1]],[[current[1],1]],[[current[1],1]]],"frozen current-variable binding changed")
    bindings = binding_manifest(p,current,records,context)
    combined.apply(p,combined.rows(p,records,"pairs"))
    moments = psd.Moments(p,records["products"]);blocks = []
    for row in bundle["blocks"]:
        selection = dict(row["selection"],radius=F(*map(int,row["selection"]["radius"])))
        block = moments.block(selection);blocks.append(block)
        l.require(block["variables"] == row["variables"] and sorted([i,j,k] for (i,j),k in block["products"].items()) == sorted(row["products"]),"frozen moment binding changed")
    l.require(p.bounds == [tuple(x) for x in bundle["final_bounds"]],"frozen lifted variable boxes changed")
    if "complete_stored_rows" in bundle:
        l.require(psd.row_digest(p.rows) == bundle["final_rows_sha256"],"frozen full-cone linear equations not reproduced")
    return p,current,records,blocks,bindings


class SharedGeometry:
    def __init__(self,p,context,limits,records,prior):
        self.p,self.c,self.outer = p,context,w.Geometry(context,limits)
        self.registry = records["hooks"][0].registry
        self.header = records["hooks"][0].context
        self.source = {n["time_us"]:n["attitude_source"] for h in records["hooks"] for n in h.frame["nodes"]}
        self.variables = {};self.points = {};self.depth_links = []
        def error(key,radius,size):
            radius = F(radius);ids = [p.variable(l.rounded_box(-radius,radius)) for _ in range(size)]
            self.variables[key] = ids;return [Affine.variable(p,k) for k in ids]
        policy = context["policy"]
        self.mount_imu = affine_rotation(error("imu_mount",l.radius(policy["mount_angle_error_rad"]),3))
        cam_error = affine_rotation(error("camera_mount",l.radius(policy["mount_angle_error_rad"]),3))
        self.mount_camera = [[*row] for row in cam_error]
        self.mount_camera[1] = [-x for x in cam_error[1]];self.mount_camera[2] = [-x for x in cam_error[2]]
        self.mount_sonar = affine_rotation(error("sonar_mount",l.radius(policy["mount_angle_error_rad"]),3))
        self.rc = [x+y for x,y in zip(context["geometry"]["camera_origin_body_m"],error("camera_origin",policy["origin_error_m"],3))]
        self.rs = [x+y for x,y in zip(context["geometry"]["sonar_origin_body_m"],error("sonar_origin",policy["origin_error_m"],3))]
        self.bias = error("range_bias",policy["range_bias_error_m"],1)[0]
        self.sonar_error = {r["sequence"]:error("sonar_error_"+str(r["sequence"]),policy["range_base_error_m"],1)[0]
                            for r in context["supports"] if r["role"] == "sonar"}
        self.prior = prior

    def link_depth(self,t,moments):
        p = self.p;point = self.point(t);depth = point["depth"]
        domain = w.intersect(self.outer.state(t)["depth"],depth.interval())
        var = p.variable((float(domain.lo),float(domain.hi)));row = {var:F(1)}
        coeff,constant,remainder = depth.equation()
        for k,v in coeff.items():l.add_term(row,k,-v)
        rhs = I(constant)+remainder;p.row(row,(float(rhs.lo),float(rhs.hi)))
        point["depth_id"] = var
        l.require(moments.program is p,"foreign inverse-depth moment registry")
        for a,b in sorted(moments.cells):
            if t not in (a,b):continue
            key = ("scalar",("inverse_depth_integral",a,b))
            l.require(key in moments.variables,"missing original inverse-depth integral identity")
            inverse = moments.variables[key];state = self.outer.state(F(a+b,2),F(b-a,2))
            W = self.outer.W
            def component_rate(v):
                smallest = F(0) if v.lo <= 0 <= v.hi else min(abs(v.lo),abs(v.hi))
                return W*w.m.sqrt_endpoint(max(F(0),1-smallest**2),True)
            geometry = self.c["geometry"]
            gap = w.norm([F(x)-F(y) for x,y in zip(geometry["camera_origin_body_m"],geometry["sonar_origin_body_m"])])+2*self.outer.origin
            czrate = F(self.outer.limits["range_rate"])*state["sonar_direction_z"].abs_max()
            czrate += state["range"].abs_max()*component_rate(state["sonar_direction_z"])+W*gap
            dz = state["camera"][2][2];dmin = -dz.hi
            rate = czrate/dmin+state["camera_height"].abs_max()*component_rate(dz)/dmin**2
            h = F(b-a,1000000);radius = depth_product_radius(rate,h,state["depth"].lo)
            product = l.product(p,var,inverse)
            p.row({product:1},l.rounded_box(h-radius,h+radius))
            self.depth_links.append({"time_us":t,"start_us":a,"end_us":b,"depth_id":var,
                "original_inverse_depth_integral_id":inverse,"point_times_integral_id":product,
                "rate_cap_mps":w.m.p.up(rate),"product_error_s":w.m.p.up(radius)})

    def point(self,t):
        if t in self.points:return self.points[t]
        l.require(t in self.source and t in self.outer.q,"geometry anchor is not an original acquisition")
        p = self.p;source = self.source[t];q = self.outer.q[t]["values"][:4]
        before = len(p.bounds);ids = self.registry.get(source,self.header,q,"whole_window")
        l.require(len(p.bounds) == before,"cloned/missing original acquisition angle")
        RI = mm(l.rotation(q),affine_rotation([Affine.variable(p,k) for k in ids]))
        R = mm(RI,transpose(self.mount_imu));camera = mm(R,self.mount_camera);beam = mm(R,self.mount_sonar)[2][2]
        bound = self.outer.state(t)["range"]
        k = p.variable((float(bound.lo),float(bound.hi)));r = Affine.variable(p,k)
        for row in self.outer.sonar:
            # r + shared bias + observation error equals the recorded range,
            # apart from the ORIGINAL motion-rate allowance to this time.
            value = r+self.bias+self.sonar_error[row["sequence"]]
            coeff,constant,remainder = value.equation()
            centre = F(row["values"][0])-F(self.c["geometry"]["range_bias_m"])
            gap = F(abs(t-row["acquired_us"]),1000000)*F(self.outer.limits["range_rate"])
            rhs = I(centre-constant)+w.symmetric(gap)-remainder
            p.row(coeff,(float(rhs.lo),float(rhs.hi)))
        cz = r*beam+mv(R,[x-y for x,y in zip(self.rc,self.rs)])[2]
        d = [row[2] for row in camera];depth = -cz/d[2]
        H = [x+depth*y for x,y in zip(mv(R,self.rc),d)]
        K = [[depth*(camera[i][j]-d[i]*camera[2][j]/d[2]) for j in range(2)] for i in range(2)]
        self.points[t] = {"range_id":k,"angle_ids":list(ids),"H":H,"K":K,"depth":depth}
        return self.points[t]


def append_closure(p,context,limits,records,prior,link_point_depth=False):
    """Integral of EXISTING absolute body velocities + Delta H = Delta G."""
    geometry = SharedGeometry(p,context,limits,records,prior)
    before = len(p.rows);rows = [{},{}];constants = [F(0),F(0)];remainders = [I(),I()]
    details = [];start = context["flow_start_us"];end = context["end_us"]
    for hook in records["hooks"]:
        frame,state = hook.frame,hook.recorded_state
        a,b = frame["nodes"][0]["time_us"],frame["latest_end_us"];mid = (a+b)//2;h = F(b-a,1000000)
        point = geometry.point(mid)
        # Original absolute body integral: relative integral + dt*v_endpoint.
        for k,edge in enumerate(frame["edges"]):
            dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"],1000000)
            for axis in range(2):
                l.add_term(rows[axis],state["body_integral"][k][axis],1)
                l.add_term(rows[axis],state["endpoint"][axis],dt)
        _,detail = geometry.outer.exposure(frame)  # absolute cap, no candidate fit
        rates = [[F(x) for x in row] for row in detail["coefficient_rate_caps_mps"]]
        previous = next(row for row in prior["analysis"]["flow_exposures"] if row["sequence"] == frame["sequence"])
        l.require(previous["start_us"] == a and previous["end_us"] == b,"crossed prior exposure cap")
        cap = min(F(detail["image_rate_absolute_cap_radps"]),F(previous["image_rate_absolute_cap_radps"]))
        observed = next(r for r in context["supports"] if r["role"] == "flow" and r["sequence"] == frame["sequence"])
        obs = [F(v)*F(context["geometry"]["raw_to_angular_integral"]) for v in observed["values"][:2]]
        for axis in range(2):
            rate_error = midpoint_variation_radius(rates[axis],cap,h)
            measurement_error = F(0)
            for j in range(2):
                c,r = add_affine(p,rows[axis],point["K"][axis][j]*obs[j],-1)
                constants[axis] += c;remainders[axis] += r
                measurement_error += point["K"][axis][j].interval().abs_max()*F(context["policy"]["flow_integral_error_rad"][j])
            remainders[axis] += w.symmetric(rate_error+measurement_error)
        details.append({"sequence":frame["sequence"],"midpoint_us":mid,"coefficient_rate_caps_mps":detail["coefficient_rate_caps_mps"],
                        "image_rate_absolute_cap_radps":float(cap)})
    first,last = geometry.point(start),geometry.point(end)
    for axis in range(2):
        c,r = add_affine(p,rows[axis],last["H"][axis]-first["H"][axis])
        constants[axis] += c;remainders[axis] += r
        rhs = -I(constants[axis])-remainders[axis]
        p.row(rows[axis],(float(rhs.lo),float(rhs.hi)))
    # The same unknown ray length changes only within the declared range rate.
    ordered = sorted(geometry.points)
    for a,b in zip(ordered,ordered[1:]):
        radius = F(b-a,1000000)*F(limits["range_rate"])
        p.row({geometry.points[b]["range_id"]:1,geometry.points[a]["range_id"]:-1},l.rounded_box(-radius,radius))
    if link_point_depth:
        moments = records["hooks"][0].moments
        for t in ordered:geometry.link_depth(t,moments)
    return {"new_rows":len(p.rows)-before,"shared_calibration_variables":geometry.variables,
        "shared_points":[{"time_us":t,"range_id":x["range_id"],"original_angle_ids":x["angle_ids"]} for t,x in sorted(geometry.points.items())],
        "exposures":details,"closure_remainder_m":w.intervals(remainders),
        "point_depth_to_original_inverse_depth_integral_links":geometry.depth_links,
        "original_body_integrals_reused":True,"original_attitude_variables_reused":True,
        "whole_window_scalar_interval_added_instead_of_shared_equation":False,
        "midpoint_coefficient_has_explicit_within_cell_rate_remainder":True,"control_admission":False}

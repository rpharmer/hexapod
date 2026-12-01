"""Signed continuous gyro transport; offline necessary bounds, not samples.

Rdot_sensor = R_sensor * skew(omega_sensor). Derivative intervals are valid
throughout each integration cell. Direct interval sums do not subtract two
independent prefixes. No angular-jerk bound or new sensor reading is used.
"""
from fractions import Fraction as F

from support import native_coefficient_change as previous

w,I,l,g = previous.w,previous.I,previous.l,previous.g
BASE_CHANGE,BASE_APPEND = previous.coefficient_change,previous.append_closure


def skew(v):return [[I(),-v[2],v[1]],[v[2],I(),-v[0]],[-v[1],v[0],I()]]


class Transport:
    def __init__(self,geo):
        self.geo = geo;self.cache = {}
        self.start,self.end = min(geo.q),max(geo.q)

    def gyro(self,t,gap):
        result = [w.symmetric(self.geo.W) for _ in range(3)]
        for stamp,row in self.geo.raw.items():
            radius = F(self.geo.policy["gyro_base_error_radps"])+self.geo.A*(abs(F(t)-stamp)+F(gap))/1000000
            for j,v in enumerate(row["values"][3:]):result[j] = w.intersect(result[j],I(F(v))+w.symmetric(radius))
        return result

    def derivative(self,t,gap):
        t,gap = F(t),F(gap);key = (t,gap)
        l.require(gap >= 0 and self.start <= t-gap <= t+gap <= self.end,"gyro transport outside retained window")
        if key not in self.cache:
            R = self.geo.state(t,gap)["sensor"];omega = self.gyro(t,gap)
            derivative = previous.component.shared.mm(R,skew(omega))
            for i in range(3):
                for j in range(3):
                    derivative[i][j] = w.intersect(derivative[i][j],
                        w.symmetric(previous.component.component_rate(R[i][j],self.geo.W)))
            self.cache[key] = (derivative,omega)
        return self.cache[key][0]

    def integral(self,start,end):
        a,b = sorted((F(start),F(end)));result = [[I() for _ in range(3)] for _ in range(3)]
        l.require(self.start <= a <= b <= self.end,"gyro integral outside retained window")
        while a < b:
            right = min(b,a+500);mid,gap = (a+right)/2,(right-a)/2
            derivative = self.derivative(mid,gap);dt = (right-a)/1000000
            for i in range(3):
                for j in range(3):result[i][j] += dt*derivative[i][j]
            a = right
        return result if F(end) >= F(start) else [[-x for x in row] for row in result]

    def difference(self,anchor,t,gap=0):
        anchor,t,gap = map(F,(anchor,t,gap))
        l.require(gap >= 0 and self.start <= anchor <= self.end and
                  self.start <= t-gap <= t+gap <= self.end,"rotation difference outside retained window")
        result = self.integral(anchor,t)
        tail = self.derivative(t,gap) if gap else [[I() for _ in range(3)] for _ in range(3)]
        a,b = self.geo.state(anchor)["sensor"],self.geo.state(t,gap)["sensor"]
        radius = min(F(2),self.geo.W*(abs(t-anchor)+gap)/1000000)
        for i in range(3):
            for j in range(3):
                allowance = min(self.geo.W,tail[i][j].abs_max())*gap/1000000
                result[i][j] = w.intersect(result[i][j]+w.symmetric(allowance),b[i][j]-a[i][j],w.symmetric(radius))
        return result

    def manifest(self):
        def rational(v):return [str(v.numerator),str(v.denominator)]
        return {"integration":"direct whole-cell interval derivative sums, no independent-prefix subtraction",
            "retained_start_us":self.start,"retained_end_us":self.end,
            "raw_acquisition_times_us":sorted(self.geo.raw),"quaternion_acquisition_times_us":sorted(self.geo.q),
            "maximum_integration_cell_us":500,"invented_angular_jerk_bound":False,
            "derivative_cells":[{"centre_us":rational(t),"half_width_us":rational(gap),
                "derivative_per_s":[w.intervals(row) for row in value[0]],
                "gyro_sensor_radps":w.intervals(value[1])} for (t,gap),value in sorted(self.cache.items())]}


def coefficient_change(geo,transport,anchor,t,gap=0):
    """Same paired geometry, with a stronger necessary SENSOR difference."""
    a,b = geo.state(anchor),geo.state(t,gap)
    change = min(F(2),geo.W*(abs(F(t)-F(anchor))+F(gap))/1000000)
    delta_sensor = transport.difference(anchor,t,gap)
    delta_body = [[w.intersect(delta_sensor[i][j]+w.symmetric(change*geo.mount),
                              b["body"][i][j]-a["body"][i][j],w.symmetric(change)) for j in range(3)] for i in range(3)]
    delta_camera = [[w.intersect(delta_sensor[i][j]*(1 if j == 0 else -1)+w.symmetric(2*change*geo.mount),
        b["camera"][i][j]-a["camera"][i][j],w.symmetric(change)) for j in range(3)] for i in range(3)]
    delta_beam = w.intersect(delta_sensor[2][2]+w.symmetric(2*change*geo.mount),
                            b["sonar_direction_z"]-a["sonar_direction_z"],w.symmetric(change))
    delta_range = w.intersect(b["range"]-a["range"],w.symmetric(F(geo.limits["range_rate"])*(abs(F(t)-anchor)+F(gap))/1000000))
    origin = [F(x)-F(y) for x,y in zip(geo.geometry["camera_origin_body_m"],geo.geometry["sonar_origin_body_m"])]
    delta_origin = g.mv(delta_body,origin)[2]+w.symmetric(change*2*geo.origin)
    delta_height = previous.product_change([a["range"],b["range"]],
        [a["sonar_direction_z"],b["sonar_direction_z"]],delta_range,delta_beam)+delta_origin
    delta_height = w.intersect(delta_height,b["camera_height"]-a["camera_height"])
    A,B = a["camera"],b["camera"]
    delta_depth = -previous.quotient_change([a["camera_height"],b["camera_height"]],
        [A[2][2],B[2][2]],delta_height,delta_camera[2][2])
    delta_depth = w.intersect(delta_depth,b["depth"]-a["depth"])
    old = BASE_CHANGE(geo,anchor,t,gap);result = []
    for i in range(2):
        ratio = [A[i][2]/A[2][2],B[i][2]/B[2][2]]
        delta_ratio = previous.quotient_change([A[i][2],B[i][2]],[A[2][2],B[2][2]],delta_camera[i][2],delta_camera[2][2])
        row = []
        for j in range(2):
            q = [A[i][j]-ratio[0]*A[2][j],B[i][j]-ratio[1]*B[2][j]]
            dq = delta_camera[i][j]-previous.product_change(ratio,[A[2][j],B[2][j]],delta_ratio,delta_camera[2][j])
            dk = previous.product_change([a["depth"],b["depth"]],q,delta_depth,dq)
            row.append(w.intersect(dk,old[i][j]))
        result.append(row)
    return result


def append_closure(p,context,limits,records,prior,link_point_depth=False):
    old = previous.coefficient_change;transports = {}
    def transported(geo,anchor,t,gap=0):
        if geo not in transports:transports[geo] = Transport(geo)
        return coefficient_change(geo,transports[geo],anchor,t,gap)
    try:
        previous.coefficient_change = transported
        added = BASE_APPEND(p,context,limits,records,prior,link_point_depth)
    finally:previous.coefficient_change = old
    added.update(signed_gyro_rotation_transport=True,rotation_transport=[t.manifest() for t in transports.values()],
                 rotation_conditioning_proof=prior["rotation_conditioning_proof"],
                 gyro_point_observations_used_as_whole_cell_values=False)
    return added

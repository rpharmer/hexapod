"""Sensor-conditioned coefficient changes, offline necessary enclosures only.

Shared mounts/origins remain unknown but CONSTANT. Point attitude errors are
never cancelled. Symmetric product/quotient differences are exact identities.
All interval operations retain outward rational-checked endpoints.
"""
from fractions import Fraction as F

from support import native_component_image_rate as component

w,I,l,g = component.w,component.I,component.l,component.g
BASE_APPEND = component.append_closure


def product_change(a,b,da,db):
    """a,b are endpoint pairs; da,db are independently valid differences."""
    return (a[0]+a[1])/2*db+(b[0]+b[1])/2*da


def quotient_change(a,b,da,db):
    return (da*(b[0]+b[1])/2-(a[0]+a[1])/2*db)/(b[0]*b[1])


def clipped_lipschitz_integral(radius,rate,start,end,anchor):
    """Exact integral min(radius, rate*|t-anchor|), times in seconds."""
    radius,rate,a,b,m = map(F,(radius,rate,start,end,anchor))
    l.require(radius >= 0 and rate >= 0 and a < b,"coefficient-change integral domain")
    if rate == 0 or radius == 0:return F(0)
    def positive(x,y):
        l.require(0 <= x <= y,"absolute-time split domain")
        cut = radius/rate
        return rate*max(F(0),min(y,cut)**2-min(x,cut)**2)/2+radius*max(F(0),y-max(x,cut))
    if b <= m:return positive(m-b,m-a)
    if a >= m:return positive(a-m,b-m)
    return positive(0,m-a)+positive(0,b-m)


def coefficient_change(geo,anchor,t,gap=0):
    """K(time)-K(anchor) for every time in [t-gap,t+gap].

    Delta R_sensor includes both independent point errors. Multiplication by
    an unknown fixed mount costs ||Delta R||*mount_error, NOT two independent
    mount errors. The same argument applies to fixed body-frame origins.
    """
    a,b = geo.state(anchor),geo.state(t,gap)
    distance = (abs(F(t)-F(anchor))+F(gap))/1000000
    change = min(F(2),geo.W*distance)
    delta_sensor = [[w.intersect(y-x,w.symmetric(change)) for x,y in zip(ra,rb)]
                    for ra,rb in zip(a["sensor"],b["sensor"])]
    delta_body = [[w.intersect(delta_sensor[i][j]+w.symmetric(change*geo.mount),
                              b["body"][i][j]-a["body"][i][j],w.symmetric(change))
                   for j in range(3)] for i in range(3)]
    # Nominal camera mount diag(1,-1,-1); two fixed mount errors relative
    # to the IMU sensor. Geometry already rejects other nominal mounts.
    delta_camera = [[w.intersect(delta_sensor[i][j]*(1 if j == 0 else -1)+w.symmetric(2*change*geo.mount),
                                b["camera"][i][j]-a["camera"][i][j],w.symmetric(change))
                     for j in range(3)] for i in range(3)]
    delta_beam = w.intersect(delta_sensor[2][2]+w.symmetric(2*change*geo.mount),
                            b["sonar_direction_z"]-a["sonar_direction_z"],w.symmetric(change))
    delta_range = w.intersect(b["range"]-a["range"],w.symmetric(F(geo.limits["range_rate"])*distance))
    origin = [F(x)-F(y) for x,y in zip(geo.geometry["camera_origin_body_m"],geo.geometry["sonar_origin_body_m"])]
    delta_origin = g.mv(delta_body,origin)[2]+w.symmetric(change*2*geo.origin)
    delta_height = product_change([a["range"],b["range"]],
        [a["sonar_direction_z"],b["sonar_direction_z"]],delta_range,delta_beam)+delta_origin
    delta_height = w.intersect(delta_height,b["camera_height"]-a["camera_height"])
    A,B = a["camera"],b["camera"]
    depth_change = -quotient_change([a["camera_height"],b["camera_height"]],
        [A[2][2],B[2][2]],delta_height,delta_camera[2][2])
    depth_change = w.intersect(depth_change,b["depth"]-a["depth"])
    result = []
    for i in range(2):
        ratio = [A[i][2]/A[2][2],B[i][2]/B[2][2]]
        ratio_change = quotient_change([A[i][2],B[i][2]],[A[2][2],B[2][2]],
                                      delta_camera[i][2],delta_camera[2][2])
        row = []
        for j in range(2):
            q = [A[i][j]-ratio[0]*A[2][j],B[i][j]-ratio[1]*B[2][j]]
            dq = delta_camera[i][j]-product_change(ratio,[A[2][j],B[2][j]],ratio_change,delta_camera[2][j])
            dk = product_change([a["depth"],b["depth"]],q,depth_change,dq)
            row.append(w.intersect(dk,b["K"][i][j]-a["K"][i][j]))
        result.append(row)
    return result


def variation(envelope,frame,detail):
    a,b = detail["start_us"],detail["end_us"];anchor = F(a+b,2)
    rates = [[F(x) for x in row] for row in detail["coefficient_rate_caps_mps"]]
    caps = list(map(F,detail["component_caps_radps"]))
    old = [component.weighted_radius(row,caps,F(b-a,1000000)) for row in rates]
    radii = [F(0),F(0)];cells = []
    for start in range(a,b,1000):
        end = start+1000;t,gap = F(start+end,2),F(end-start,2)
        change = coefficient_change(envelope.geo,anchor,t,gap)
        image,_ = envelope.cell(t,gap,frame)
        local_caps = [min(v.abs_max(),cap) for v,cap in zip(image,caps)]
        for i in range(2):
            for j in range(2):
                radii[i] += local_caps[j]*clipped_lipschitz_integral(change[i][j].abs_max(),rates[i][j],
                    F(start,1000000),F(end,1000000),anchor/1000000)
        cells.append({"start_us":start,"end_us":end,"coefficient_change_m":[w.intervals(row) for row in change],
                      "image_caps_radps":[w.m.p.up(v) for v in local_caps]})
    l.require(all(0 <= x <= y for x,y in zip(radii,old)),"coefficient-change bound enlarged old allowance")
    return radii,{"sequence":frame["sequence"],"anchor_us":int(anchor),
        "old_variation_radius_m":[w.m.p.up(x) for x in old],
        "new_variation_radius_m":[w.m.p.up(x) for x in radii],"cells":cells},old


def append_closure(p,context,limits,records,prior,link_point_depth=False):
    """Tighten ONLY the two newly added coarse closure bounds, not old rows."""
    before = len(p.rows);added = BASE_APPEND(p,context,limits,records,prior,link_point_depth)
    envelope = component.Envelope(context,limits,prior)
    reduction = [F(0),F(0)];proofs = []
    for hook,detail in zip(records["hooks"],added["exposures"]):
        l.require(hook.frame["sequence"] == detail["sequence"],"crossed coefficient exposure")
        radii,proof,old = variation(envelope,hook.frame,detail);proofs.append(proof)
        for axis in range(2):reduction[axis] += old[axis]-radii[axis]
    updates = []
    for axis in range(2):
        required = {k[axis] for hook in records["hooks"] for k in hook.recorded_state["body_integral"]}
        candidates = [i for i in range(before,len(p.rows)) if required <= p.rows[i][0].keys()]
        l.require(len(candidates) == 1,"ambiguous new coarse closure row")
        index = candidates[0];entries,bounds = p.rows[index]
        l.require(all(F(entries[k]) == 1 for k in required),"changed absolute body-integral coefficients")
        # Original row endpoints already include outward rounding. Removing
        # an EXACT nonnegative allowance preserves that slack; round outward
        # again. Nothing in the baseline graph or affine equation is replaced.
        new = I(F(bounds[0])+reduction[axis],F(bounds[1])-reduction[axis])
        p.rows[index] = (entries,(float(new.lo),float(new.hi)))
        rem = added["closure_remainder_m"][axis]
        added["closure_remainder_m"][axis] = w.intervals([I(F(rem[0])+reduction[axis],F(rem[1])-reduction[axis])])[0]
        updates.append({"axis":axis,"row_index":index,"old_bounds":list(bounds),"new_bounds":[float(new.lo),float(new.hi)]})
    added.update(sensor_conditioned_coefficient_change=True,coefficient_change_exposures=proofs,
        tightened_new_rows=updates,coefficient_conditioning_proof=prior["coefficient_conditioning_proof"],
        point_attitude_errors_cancelled=False,only_genuinely_fixed_mounts_and_origins_shared=True,
        additional_graph_variables_or_readings=0)
    return added

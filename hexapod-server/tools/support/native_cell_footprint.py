"""Necessary sub-exposure image integrals on the existing 1ms graph cells.

No extra observations: their sum obeys the ORIGINAL 20ms image integral.
Existing inverse-depth/body/gyro moments are reused, and distributivity is
explicit for pointwise acquisition error times a sum of integrals.
"""
from fractions import Fraction as F

from support import native_shared_footprint as base

l,I,w = base.l,base.I,base.w
COARSE_APPEND = base.append_closure  # Keep the implementation, not the scoped workflow hook.


def distance_integral(start,end,anchor):
    a,b,t = [F(x,1000000) for x in (start,end,anchor)]
    l.require(a < b,"empty covariance cell")
    if t <= a:return ((b-t)**2-(a-t)**2)/2
    if t >= b:return ((t-a)**2-(t-b)**2)/2
    return ((t-a)**2+(b-t)**2)/2


def lookup(registry,key):
    l.require(key in registry.variables,"missing original physical moment: "+str(key))
    return registry.variables[key]


def append_closure(p,context,limits,records,prior,link_point_depth=False):
    l.require(not link_point_depth,"cell-image pilot does not stack the stopped depth-link branch")
    before_rows,before_vars = len(p.rows),len(p.bounds)
    coarse = COARSE_APPEND(p,context,limits,records,prior,False)
    coarse_bounds,coarse_rows = list(p.bounds),list(p.rows)
    geometry = base.SharedGeometry(p,context,limits,records,prior)
    moments = records["hooks"][0].moments
    l.require(moments.program is p and all(h.moments is moments for h in records["hooks"]),"cloned physical moment registry")
    cache = {key[1]:value for key,value in moments.variables.items() if key[0] == "product"}
    def product(a,b):
        key = tuple(sorted((a,b)))
        if key not in cache:cache[key] = l.product(p,a,b)
        return cache[key]
    K_ids = {}
    def coefficient_ids(t):
        if t in K_ids:return K_ids[t]
        point = geometry.point(t);state = geometry.outer.state(t);out = [[],[]]
        for i in range(2):
            for j in range(2):
                value = point["K"][i][j];domain = w.intersect(value.interval(),state["K"][i][j])
                k = p.variable((float(domain.lo),float(domain.hi)));out[i].append(k)
                coeff,constant,remainder = value.equation();row = {k:F(1)}
                for v,c in coeff.items():l.add_term(row,v,-c)
                rhs = I(constant)+remainder;p.row(row,(float(rhs.lo),float(rhs.hi)))
        K_ids[t] = out;return out
    closure = [{},{}];variation = [F(0),F(0)];cell_records=[];distribution_records=[];weighted_groups={}
    for hook in records["hooks"]:
        frame,state,model = hook.frame,hook.recorded_state,hook.model
        seq = frame["sequence"]
        previous = next(row for row in prior["analysis"]["flow_exposures"] if row["sequence"] == seq)
        l.require((previous["start_us"],previous["end_us"]) == (frame["nodes"][0]["time_us"],frame["latest_end_us"]),"crossed image cap")
        cap = F(previous["image_rate_absolute_cap_radps"]);rates = previous["coefficient_rate_caps_mps"]
        registry = hook.registry;beta = registry.bound;Rcamera = l.rotation(model["body_from_camera_wxyz"])
        axes = [l.matvec(Rcamera,tuple(F(k == j) for k in range(3))) for j in range(2)]
        beam = l.matvec(Rcamera,(F(0),F(0),F(1)));origin = list(map(F,model["camera_origin_body_m"]))
        origin_norm = l.norm_upper([(v,v) for v in origin]);groups={};phis=[[],[]]
        for k,edge in enumerate(frame["edges"]):
            a,b = frame["nodes"][k]["time_us"],frame["nodes"][k+1]["time_us"];h = F(b-a,1000000)
            source = edge["attitude_source"];q = hook.attitudes[source["sequence"]]["values"][:4]
            R = l.rotation(q);count = len(p.bounds);c = registry.get(source,hook.context,q,"cell_image")
            l.require(len(p.bounds) == count,"cell image cloned an acquisition variable")
            inverse = lookup(moments,("scalar",("inverse_depth_integral",a,b)))
            absolute=[]
            for axis in range(2):
                rel = lookup(moments,("integrated_product",("relative_body",seq,a,b,axis)))
                endprod = lookup(moments,("product",tuple(sorted((state["endpoint"][axis],inverse)))))
                absolute.append(lookup(moments,("sum",tuple(sorted((rel,endprod))))))
            wg = [lookup(moments,("integrated_product",("weighted_gyro",seq,a,b,j))) for j in range(3)]
            gi = [lookup(moments,("scale",state["gyro_mean"][k][j],h)) for j in range(3)]
            group = groups.setdefault(source["sequence"],{"c":c,"absolute":[[],[]],"products":[[[] for _ in range(3)] for _ in range(2)]})
            for axis in range(2):group["absolute"][axis].append(absolute[axis])
            absolute_boxes = [(F(x[0])+F(p.bounds[state["endpoint"][j]][0]),F(x[1])+F(p.bounds[state["endpoint"][j]][1])) for j,x in enumerate(state["body_point"][k])]
            velocity_norm = l.norm_upper(absolute_boxes);gyro_norm = l.norm_upper(edge["gyro"])
            gap = F(max(abs(a-source["earliest_end_us"]),abs(b-source["earliest_end_us"])),1000000)
            inverse_upper = F(hook.diagnostics["inverse_depth_ranges"][k][1])
            angular = beta*beta/2+F(model["imu_mount_angle_error_rad"])+F(model["camera_mount_angle_error_rad"])+F(model["attitude_rate_radps"])*gap
            radius = angular*velocity_norm*inverse_upper*h
            radius += gyro_norm*(F(model["camera_mount_angle_error_rad"])*origin_norm+F(model["camera_origin_error_m"]))*inverse_upper*h
            radius += 2*F(model["camera_mount_angle_error_rad"])*gyro_norm*h
            anchor = min(geometry.outer.q,key=lambda t:(abs(F(a+b,2)-t),t));coeffs = coefficient_ids(anchor)
            for axis,camera_axis in enumerate(axes):
                value = p.variable(l.rounded_box(-cap*h,cap*h));phis[axis].append(value);row={value:F(1)}
                nominal,linear = l.rotated_vector(R,camera_axis)
                for j in range(2):
                    l.add_term(row,absolute[j],-nominal[j])
                    for d in range(3):
                        prod = product(c[d],absolute[j])
                        if axis == 0:group["products"][j][d].append(prod)
                        l.add_term(row,prod,-linear[j][d])
                lever,spin = l.cross(origin,camera_axis),l.cross(beam,camera_axis)
                for j in range(3):l.add_term(row,wg[j],-lever[j]);l.add_term(row,gi[j],-spin[j])
                lo,hi = map(F,edge["nongyro_offset"][axis]);p.row(row,l.rounded_box(lo*h-radius,hi*h+radius))
                for output in range(2):
                    weighted=product(coeffs[output][axis],value)
                    l.add_term(closure[output],weighted,-1)
                    weighted_groups.setdefault((anchor,output,axis),[]).append((value,weighted))
            for axis in range(2):
                l.add_term(closure[axis],state["body_integral"][k][axis],1)
                l.add_term(closure[axis],state["endpoint"][axis],h)
                variation[axis] += sum(map(F,rates[axis]),F(0))*cap*distance_integral(a,b,anchor)
            cell_records.append({"sequence":seq,"start_us":a,"end_us":b,"coefficient_anchor_us":anchor,
                "original_attitude_variables":list(c),"original_inverse_depth_integral_id":inverse,
                "image_integral_ids":[phis[j][-1] for j in range(2)]})
        observed = next(r for r in context["supports"] if r["role"] == "flow" and r["sequence"] == seq)
        for axis in range(2):
            centre = F(observed["values"][axis])*F(context["geometry"]["raw_to_angular_integral"])
            error = F(context["policy"]["flow_integral_error_rad"][axis])
            p.row({v:1 for v in phis[axis]},l.rounded_box(centre-error,centre+error))
        for source,group in groups.items():
            for axis in range(2):
                original_sum = lookup(moments,("sum",tuple(sorted(group["absolute"][axis]))))
                for d in range(3):
                    original_product = lookup(moments,("product",tuple(sorted((group["c"][d],original_sum)))))
                    row = {original_product:F(-1)}
                    terms = group["products"][axis][d]
                    for v in terms:l.add_term(row,v,1)
                    p.row(row,(0,0));distribution_records.append({"source_sequence":source,"original_product":original_product,"cell_products":terms})
    first,last = geometry.point(context["flow_start_us"]),geometry.point(context["end_us"])
    remainders=[]
    for axis in range(2):
        constant,remainder = base.add_affine(p,closure[axis],last["H"][axis]-first["H"][axis])
        remainder += w.symmetric(variation[axis]);rhs = -I(constant)-remainder
        p.row(closure[axis],(float(rhs.lo),float(rhs.hi)));remainders.append(remainder)
    times = sorted(geometry.points)
    for a,b in zip(times,times[1:]):
        radius = F(b-a,1000000)*F(limits["range_rate"])
        p.row({geometry.points[b]["range_id"]:1,geometry.points[a]["range_id"]:-1},l.rounded_box(-radius,radius))
    calibration_links=[]
    for name,variables in geometry.variables.items():
        previous=coarse["shared_calibration_variables"][name]
        l.require(len(previous) == len(variables),"changed shared calibration dimension")
        for old,new in zip(previous,variables):p.row({old:1,new:-1},(0,0));calibration_links.append([old,new])
    for point in coarse["shared_points"]:
        t=point["time_us"];l.require(t in geometry.points,"coarse geometry point lost")
        p.row({point["range_id"]:1,geometry.points[t]["range_id"]:-1},(0,0))
    weighted_distribution=[]
    for (t,output,axis),pairs in sorted(weighted_groups.items()):
        lower=sum((F(p.bounds[value][0]) for value,_ in pairs),F(0));upper=sum((F(p.bounds[value][1]) for value,_ in pairs),F(0))
        total=p.variable(l.rounded_box(lower,upper));row={total:F(1)}
        for value,_ in pairs:l.add_term(row,value,-1)
        p.row(row,(0,0));aggregate=product(K_ids[t][output][axis],total);row={aggregate:F(-1)}
        for _,weighted in pairs:l.add_term(row,weighted,1)
        p.row(row,(0,0));weighted_distribution.append({"time_us":t,"coefficient_id":K_ids[t][output][axis],"image_sum_id":total,"aggregate_product_id":aggregate})
    l.require(p.bounds[:len(coarse_bounds)] == coarse_bounds and p.rows[:len(coarse_rows)] == coarse_rows,"cell continuation replaced coarse shared equations")
    return {"new_rows":len(p.rows)-before_rows,"new_variables":len(p.bounds)-before_vars,
        "original_body_integrals_reused":True,"original_attitude_variables_reused":True,
        "no_additional_observations":True,"original_exposure_integrals_not_split_as_new_measurements":True,
        "existing_one_ms_cells":cell_records,"same_product_distributivity":distribution_records,
        "coarse_shared_closure_retained":coarse,"same_calibration_identity_links":calibration_links,
        "coefficient_times_image_sum_distributivity":weighted_distribution,
        "shared_calibration_variables":geometry.variables,"coefficient_variables":[{"time_us":t,"ids":K_ids[t]} for t in sorted(K_ids)],
        "within_cell_variation_radius_m":[w.m.p.up(v) for v in variation],"closure_remainder_m":w.intervals(remainders),
        "control_admission":False}

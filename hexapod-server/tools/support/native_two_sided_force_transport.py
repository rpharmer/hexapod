"""Necessary two-endpoint transport of an arbitrary bounded force density.

For rotations R with ||R'||<=W and ||R''||<=H=A+W^2, let L be its endpoint
linear interpolant and F=int f, ||f||<=B. Then
 int R f - (R0+RT)F/2
 = int (R-L)f + (RT-R0) int (t/T-1/2)f.
The two terms have norms <= B H T^3/12 and B W T^2/4. No constant-force,
midpoint observation, covariance cancellation or mean-times-mean assumption.
Every original start-anchored inequality remains in the graph.
"""
from fractions import Fraction as F

from support import native_shared_angular_graph as original
from support import native_small_angle_lift as l

BASE = original.AngularHook


def remainders(force_cap,rate,alpha,duration):
    b,w,a,t = map(l.number,(force_cap,rate,alpha,duration))
    l.require(b >= 0 and w >= 0 and a >= 0 and t > 0,"invalid transport derivative domain")
    return {"one_sided":b*w*t*t/2,
            "symmetric":b*w*t*t/4+b*(a+w*w)*t**3/12,
            "rotation_second_derivative_norm_bound":a+w*w}


def constrain(hook,program,state):
    frame,model,registry = hook.frame,hook.model,hook.registry
    l.require(registry is not None and registry.program is program and not registry.clone_terms,
              "two-sided force requires the same original-acquisition error registry")
    node_at = {node["time_us"]:k for k,node in enumerate(frame["nodes"])}
    records = []
    for observation in hook.force:
        start,end = observation["start_us"],observation["end_us"]
        l.require(start in node_at and end in node_at,"force endpoints absent; no interpolated attitude")
        first,last = node_at[start],node_at[end]
        anchors = []
        for index,time in ((first,start),(last,end)):
            source = frame["nodes"][index]["attitude_source"]
            observed = hook.attitudes.get(source["sequence"])
            l.require(observed is not None and source["earliest_end_us"] == source["latest_end_us"] == time and
                      observed["earliest_end_us"] == observed["latest_end_us"] == time,
                      "force endpoint is not an actual original acquisition")
            q = observed["values"][:4]
            anchors.append((l.rotation(q),registry.get(source,hook.context,q,"force")))
        duration = F(end-start,1000000)
        corrected = tuple(F(v)-F(b)*duration for v,b in zip(observation["sensor_axis_integral_mps"],model["accelerometer_bias_sensor"]))
        error = F(1e-7)+F(model["bias_norm_error_mps2"])*duration
        common = error+registry.bound**2*l.norm_upper([(v,v) for v in corrected])/2
        geometry = remainders(hook.force_cap,model["attitude_rate_radps"],
                               frame["angular_acceleration_bound_radps2"],duration)
        for mode,weights in (("right",(F(0),F(1))),("symmetric",(F(1,2),F(1,2)))):
            remainder = common+geometry["one_sided" if mode == "right" else "symmetric"]
            for axis in range(2):
                row = {state["IMU"][last][axis]:F(1),state["IMU"][first][axis]:F(-1)}
                constant = F(0)
                for weight,(rotation,variables) in zip(weights,anchors):
                    base,coefficient = l.rotated_vector(rotation,corrected)
                    constant += weight*base[axis]
                    for k in range(3):l.add_term(row,variables[k],-weight*coefficient[axis][k])
                program.row(row,l.rounded_box(constant-remainder,constant+remainder))
        records.append({"start_us":start,"end_us":end,"one_sided_transport_radius_mps":float(geometry["one_sided"]),
                        "symmetric_transport_radius_mps":float(geometry["symmetric"]),
                        "symmetric_strictly_tighter_radius":geometry["symmetric"] < geometry["one_sided"]})
    return records


def build_augmented(build):
    l.require(original.AngularHook is BASE,"nested/foreign force-transport instrumentation")
    instances = []
    class Recorder(BASE):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs);instances.append(self)
        def __call__(self,program,state):
            super().__call__(program,state)
            self.captured_state = state;self.captured_program = program
    try:
        original.AngularHook = Recorder
        program,current,diagnostics = build()
    finally:
        original.AngularHook = BASE
    old_bounds,old_rows = list(program.bounds),list(program.rows)
    records = []
    for hook in instances:
        l.require(hook.captured_program is program,"foreign force graph capture")
        records.extend(constrain(hook,program,hook.captured_state))
    l.require(instances and program.bounds == old_bounds and program.rows[:len(old_rows)] == old_rows,
              "two-sided force rows replaced original equations/boxes")
    return program,current,dict(diagnostics,two_sided_force_transport={"exposures":records,
        "added_rows":len(program.rows)-len(old_rows),"original_row_prefix_retained":True,"new_variables":0})

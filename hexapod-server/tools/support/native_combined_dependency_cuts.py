"""One bounded conjunction of the three separately tested necessary kernels."""
from support import native_projected_product_cuts as products
from support import native_gyro_norm_constraints as gyro
from support import native_two_sided_force_transport as force

l = products.l


def build_recorded(build):
    original = force.original.AngularHook
    l.require(original is force.BASE,"nested/foreign combined capture")
    hooks = []
    class Recorder(original):
        def __init__(self,*args,**kwargs):
            super().__init__(*args,**kwargs);hooks.append(self)
        def __call__(self,program,state):
            super().__call__(program,state)
            self.recorded_program = program;self.recorded_state = state
    try:
        force.original.AngularHook = Recorder
        result,point_products = products.build_recorded(build)
    finally:
        force.original.AngularHook = original
    p = result[0]
    l.require(hooks and all(h.recorded_program is p for h in hooks),"foreign/missing combined graph")
    return result,{"products":point_products,"gyro":[(h.frame,h.recorded_state,h.model) for h in hooks],"hooks":hooks}


def families(program,records):
    return [*products.families(program,records["products"]),*gyro.families(program,records["gyro"])]


def rows(program,records,mode="pairs"):
    result = products.rows(program,records["products"],mode)
    offset = len(products.families(program,records["products"]))
    for entries,box,identity in gyro.rows(program,records["gyro"],mode):
        result.append((entries,box,dict(identity,family=identity["family"]+offset)))
    offset += len(gyro.families(program,records["gyro"]))
    captured = []
    old_row = program.row
    old_bounds,old_rows = list(program.bounds),list(program.rows)
    try:
        program.row = lambda entries,box:captured.append((dict(entries),box))
        for hook in records["hooks"]:force.constrain(hook,program,hook.recorded_state)
    finally:
        program.row = old_row
    l.require(program.bounds == old_bounds and program.rows == old_rows,"force-row capture mutated baseline")
    result.extend((entries,box,{"family":offset+k,"kernel":"two_sided_force"})
                  for k,(entries,box) in enumerate(captured))
    return result


def census(cuts,primal):
    return products.census(cuts,primal)


def apply(program,cuts):
    result = products.apply(program,cuts)
    result["explicit_conjunction"] = ["same_angle_ball_point_products","same_gyro_rate_norms","two_sided_force_transport"]
    return result

"""E34 additional moment hulls from certified consequences of the old graph.

Keep every old row. Contract variable boxes, derive WHOLE-CELL point bounds
from nodal values and unchanged acceleration, then add a second necessary
angular/moment relaxation with the SAME original-acquisition angle registry.
Neither observation errors nor motion envelopes are retuned.
"""
import time
from fractions import Fraction as F

from support import native_linear_bound_propagation as b
from support import native_shared_angular_graph as g
from support import native_small_angle_lift as l


def refined_state(program, state, frame):
    point = []
    for k, edge in enumerate(frame["edges"]):
        dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"], 1000000)
        point.append([])
        for axis in range(2):
            old = state["body_point"][k][axis]
            candidate = b.point_velocity_bounds(program.bounds[state["body"][k][axis]],
                                                 program.bounds[state["body"][k+1][axis]], edge["body_a"][axis], dt)
            lo, hi = max(old[0], candidate[0]), min(old[1], candidate[1])
            l.require(lo <= hi, "refined pointwise motion domain empty")
            point[-1].append((lo, hi))
    return dict(state, body_point=point)


class RefinementHook(g.AngularHook):
    def __call__(self, program, state):
        started = time.perf_counter()
        if self.registry is None:
            self.registry = l.AttitudeVariables(program, F(self.model["attitude_base_error_rad"])+F(self.model["reference_angle_error_rad"]), self.clone_terms)
        super().__call__(program, state)
        original = dict(self.diagnostics)
        propagation = b.apply(program, 8)
        # Integral means remain separate from these pointwise envelopes.
        # Fresh auxiliary hull variables are outer representations of the
        # same physical moments, not independent sensor observations.
        refined = refined_state(program, state, self.frame)
        super().__call__(program, refined)
        self.diagnostics.update(refinement={
            "propagation": propagation, "first_pass": original,
            "maximum_original_point_width_mps": max(hi-lo for row in state["body_point"] for lo, hi in row),
            "maximum_derived_point_width_mps": max(hi-lo for row in refined["body_point"] for lo, hi in row),
            "original_rows_replaced": False, "same_acquisition_angle_registry": True,
            "integral_mean_used_as_pointwise_bound": False,
            "sensor_or_motion_errors_changed": False, "elapsed_s": time.perf_counter()-started})

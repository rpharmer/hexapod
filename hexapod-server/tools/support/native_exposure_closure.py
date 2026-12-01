"""Necessary footprint closure per ORIGINAL exposure, not a finer time grid.

Each measured image integral has its own displacement identity. Boundaries
reuse one geometry object, its original calibration/attitude variables and
its unknown ray lengths. Only missing original-exposure boundary ray lengths
are introduced. Old global closure and all within-exposure covariance remain.
"""
from fractions import Fraction as F

from support import native_shared_footprint as shared

l, w, I = shared.l, shared.w, shared.I


def append(p, context, limits, records, geometry, inherited):
    l.require(geometry.p is p and geometry.c == context,
              "foreign geometry/program/context for exposure closure")
    old_rows, old_bounds = list(p.rows), list(p.bounds)
    old_points = set(geometry.points)
    rows, details = [], []
    proofs = {x["sequence"]: x for x in inherited["coefficient_change_exposures"]}
    observations = {x["sequence"]: x for x in context["supports"] if x["role"] == "flow"}
    l.require(len(proofs) == len(observations) == len(records["hooks"]) == 8,
              "missing/duplicate original exposure or coefficient proof")
    for hook in records["hooks"]:
        frame, state = hook.frame, hook.recorded_state
        a, b = frame["nodes"][0]["time_us"], frame["latest_end_us"]
        seq, mid = frame["sequence"], F(a+b, 2)
        l.require(mid.denominator == 1 and int(mid) in old_points,
                  "missing original midpoint geometry; no new reading")
        proof = proofs[seq]
        l.require(proof["anchor_us"] == int(mid) and
                  [x["start_us"] for x in proof["cells"]] == list(range(a, b, 1000)) and
                  proof["cells"][-1]["end_us"] == b,
                  "coefficient variation belongs to another exposure")
        left, right, centre = geometry.point(a), geometry.point(b), geometry.point(int(mid))
        observed = observations[seq]
        image = [F(x)*F(context["geometry"]["raw_to_angular_integral"]) for x in observed["values"][:2]]
        row_ids, remainder_boxes = [], []
        for axis in range(2):
            row = {}
            for k in range(len(frame["edges"])):
                h = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"], 1000000)
                l.add_term(row, state["body_integral"][k][axis], 1)
                l.add_term(row, state["endpoint"][axis], h)
            target = right["H"][axis]-left["H"][axis]
            measurement = F(0)
            for j in range(2):
                target -= centre["K"][axis][j]*image[j]
                measurement += centre["K"][axis][j].interval().abs_max()*F(context["policy"]["flow_integral_error_rad"][j])
            constant, remainder = shared.add_affine(p, row, target)
            # Stored values were rounded UP by the signed-transport proof.
            # Reuse that independently replayed allowance; do not pretend
            # the integral's unobserved time shape is a constant reading.
            variation = F(proof["new_variation_radius_m"][axis])
            l.require(variation >= 0, "negative inherited covariance allowance")
            remainder += w.symmetric(variation+measurement)
            rhs = -I(constant)-remainder
            row_ids.append(len(p.rows));p.row(row, (float(rhs.lo), float(rhs.hi)))
            remainder_boxes.append([float(remainder.lo), float(remainder.hi)])
        rows.extend(row_ids)
        details.append({"sequence": seq, "start_us": a, "end_us": b,
            "midpoint_us": int(mid), "rows": row_ids,
            "shared_boundary_range_ids": [left["range_id"], right["range_id"]],
            "remainder_m": remainder_boxes})
    ordered = sorted(geometry.points)
    for a, b in zip(ordered, ordered[1:]):
        radius = F(b-a, 1000000)*F(limits["range_rate"])
        p.row({geometry.points[b]["range_id"]: 1, geometry.points[a]["range_id"]: -1},
              l.rounded_box(-radius, radius))
    l.require(p.rows[:len(old_rows)] == old_rows and p.bounds[:len(old_bounds)] == old_bounds,
              "exposure continuation changed frozen rows/boxes")
    return {"added_rows": len(p.rows)-len(old_rows), "added_variables": len(p.bounds)-len(old_bounds),
        "original_exposure_rows": details,
        "new_boundary_points": [{"time_us": t, "range_id": geometry.points[t]["range_id"],
            "original_angle_ids": geometry.points[t]["angle_ids"]} for t in ordered if t not in old_points],
        "same_geometry_object_and_calibration": True, "original_body_integrals_reused": True,
        "global_closure_retained": True, "inherited_signed_covariance_retained": True,
        "new_sensor_readings": 0, "new_time_partition": False, "control_admission": False}

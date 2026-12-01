"""Additional necessary E32 relations over nonadjacent original acquisitions.

Uses the SAME physical acquisition variables and the unchanged general E32
quaternion remainder, including noncommuting axes and mounting uncertainty.
No gyro integral is an extra independent observation. Old rows stay intact.
"""
from fractions import Fraction as F

from support import native_endpoint_gyro_lift as endpoint
from support import native_small_angle_lift as lift


def constrain(program, state, frame, context, attitudes, model):
    lift.require(model["body_from_imu_wxyz"] == [1, 0, 0, 0], "unsupported span nominal mount")
    groups = {}
    for (_, family), group in program.angle_groups.items():
        identity, sharing = family
        lift.require(sharing == "shared" and identity not in groups,
                     "span closure requires unique shared acquisition variables")
        lift.require(len(group["variables"]) == 3, "span acquisition dimension")
        groups[identity] = group
    beta = lift.radius(F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))

    def acquisition(node):
        source = node["attitude_source"]
        at = node["time_us"]
        lift.require(source["clock_domain"] == context["clock_domain"] and
                     source["earliest_end_us"] == source["latest_end_us"] == at,
                     "span requires exact original node acquisition")
        packet = attitudes.get(source["sequence"])
        lift.require(packet is not None and packet["earliest_end_us"] == packet["latest_end_us"] == at,
                     "span attitude missing from original packets")
        key = (tuple(context["clock_domain"]), tuple(source["stream"]),
               context["epoch"], context["profile_revision"], source["sequence"])
        group = groups.get(key)
        lift.require(group is not None and group["radius"] == beta,
                     "span cannot create or shrink acquisition variables")
        return group["variables"], packet["values"][:4]

    acquisitions = []
    for k, node in enumerate(frame["nodes"]):
        source = node["attitude_source"]
        lift.require(source["clock_domain"] == context["clock_domain"] and
                     source["earliest_end_us"] == source["latest_end_us"],
                     "span requires exact original acquisition metadata")
        # Analysis nodes can be 1 ms apart while sensors acquire at 5 ms.
        # A nearest-support attitude is NOT a measurement at that node.
        if source["earliest_end_us"] == node["time_us"]:
            acquisitions.append((k, acquisition(node)))
    lift.require(len(acquisitions) >= 3, "insufficient actual span acquisitions")
    spans = []
    for i in range(len(acquisitions)):
        for j in range(i+2, len(acquisitions)):
            first, (c0, q0) = acquisitions[i]
            last, (c1, q1) = acquisitions[j]
            start, end = frame["nodes"][first]["time_us"], frame["nodes"][last]["time_us"]
            relations = endpoint.relation(q0, q1, model["attitude_rate_radps"],
                        F(end-start, 1000000), beta, model["imu_mount_angle_error_rad"])
            for axis, relation in enumerate(relations):
                row = {}
                for k in range(first, last):
                    dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"], 1000000)
                    lift.add_term(row, state["gyro_mean"][k][axis], dt)
                for j in range(3):
                    lift.add_term(row, c0[j], -relation["start"][j])
                    lift.add_term(row, c1[j], -relation["end"][j])
                center, radius = relation["constant"], relation["radius"]
                program.row(row, lift.rounded_box(center-radius, center+radius))
            spans.append({"start_us": start, "end_us": end,
                          "maximum_relation_radius_rad": float(max(r["radius"] for r in relations))})
    return {"nonadjacent_spans": spans, "added_rows": 3*len(spans),
            "new_independent_observations": 0, "original_error_bounds_changed": False,
            "all_original_rows_retained": True, "control_admission": False}

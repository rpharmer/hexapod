"""E32 optional endpoint-gyro rows; caller supplies its SAME angle registry."""
from fractions import Fraction as F

from support import native_endpoint_gyro_lift as e
from support import native_small_angle_lift as l


def constrain(program, state, frame, context, attitudes, model, registry):
    l.require(model["body_from_imu_wxyz"] == [1, 0, 0, 0], "linked body gyro requires supported nominal mount")
    node_at = {row["time_us"]: k for k, row in enumerate(frame["nodes"])}
    # The canonical support table omits its repeated clock label. Use the
    # matching FULL stamp already validated on a node/edge/gyro endpoint,
    # never manufacture a clock or retime an original observation.
    full = {(row["role"], row["sequence"]): row for row in
            [*(node["attitude_source"] for node in frame["nodes"]),
             *(edge["attitude_source"] for edge in frame["edges"]), *frame["gyro_attitude_support"]]}
    sources = {}
    for support in frame["support"]:
        if support["role"] != 4 or support["earliest_end_us"] not in node_at:
            continue
        source = full.get((support["role"], support["sequence"]))
        l.require(source is not None and all(source[name] == support[name] for name in
                  ("stream", "earliest_end_us", "latest_end_us")), "endpoint lacks a matching validated full stamp")
        at = source["earliest_end_us"]
        l.require(source["latest_end_us"] == at and at not in sources, "uncertain/duplicate endpoint gyro support")
        original = attitudes.get(source["sequence"])
        l.require(original is not None and original["earliest_end_us"] == original["latest_end_us"] == at,
                  "endpoint attitude absent from original packets")
        sources[at] = source
    times = sorted(sources)
    l.require(len(times) >= 2, "insufficient original endpoint support; no gyro fallback")
    result = []
    for start, end in zip(times, times[1:]):
        first, last = sources[start], sources[end]
        q0, q1 = (attitudes[source["sequence"]]["values"][:4] for source in (first, last))
        c0, c1 = (registry.get(source, context, q, "gyro") for source, q in ((first, q0), (last, q1)))
        duration = F(end-start, 1000000)
        relations = e.relation(q0, q1, model["attitude_rate_radps"], duration, registry.bound, model["imu_mount_angle_error_rad"])
        for axis, relation in enumerate(relations):
            row = {}
            for k in range(node_at[start], node_at[end]):
                dt = F(frame["nodes"][k+1]["time_us"]-frame["nodes"][k]["time_us"], 1000000)
                l.add_term(row, state["gyro_mean"][k][axis], dt)
            for j in range(3):
                l.add_term(row, c0[j], -relation["start"][j])
                l.add_term(row, c1[j], -relation["end"][j])
            center, radius = relation["constant"], relation["radius"]
            program.row(row, l.rounded_box(center-radius, center+radius))
        result.append({"start_us": start, "end_us": end, "start_sequence": first["sequence"], "end_sequence": last["sequence"],
                       "maximum_relation_radius_rad": float(max(row["radius"] for row in relations))})
    return result

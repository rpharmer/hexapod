"""E33 offline composition of adjacent original E32 exposure graphs.

Relative velocities in different frames have different endpoint origins.
Only ABSOLUTE states at identical physical times may be equated. Every old
row stays, and every old support age is checked at the latest evaluation.
"""
from fractions import Fraction as F

import audit_native_rotation_graph as a
from support import native_shared_angular_graph as g
from support import native_small_angle_lift as l


def canonical(context, frames):
    l.require(1 <= len(frames) <= 2, "unsupported temporal horizon length")
    result = sorted(frames, key=lambda frame: frame["latest_end_us"])
    a.validate([context, *result, {"kind": "E16_complete", "frames": len(result),
                                 "original_flow_queries": len(result), "all_original_queries_available": True}])
    identities, sequences = {}, set()
    for frame in result:
        a.validate_frame(context, frame)
        l.require(frame["sequence"] not in sequences, "duplicate temporal exposure ID")
        sequences.add(frame["sequence"])
        for source in frame["support"]:
            key = source["role"], source["sequence"]
            l.require(key not in identities or identities[key] == source, "conflicting shared temporal support ID")
            identities[key] = source
    reason = a.h.window_available(result)
    l.require(reason is None, "unavailable temporal window: "+str(reason))
    for first, last in zip(result, result[1:]):
        l.require(first["sequence"] < last["sequence"] and
                  first["latest_end_us"] == last["nodes"][0]["time_us"],
                  "only adjacent chronological exposures supported; no interpolation")
    return result


def expression(state, name, node, axis):
    row = {}
    if name == "body":
        l.add_term(row, state["body"][node][axis], 1)
        l.add_term(row, state["endpoint"][axis], 1)
    elif name == "IMU":
        l.add_term(row, state["IMU"][node][axis], 1)
        l.add_term(row, state["endpoint"][axis], 1)
        l.add_term(row, state["lever"][-1][axis], 1)
    else:
        l.add_term(row, state[name][node][axis], 1)
    return row


def equate(program, first, last):
    row = dict(first)
    for variable, coefficient in last.items():
        l.add_term(row, variable, -coefficient)
    program.row(row, (0, 0))


def build(context, frames, attitudes, model, forces, force_cap, clone_temporal=False, witness=None, common_moment_refinement=False):
    frames = canonical(context, frames)
    l.require(set(forces) == {frame["sequence"] for frame in frames}, "missing/extra temporal force inputs")
    program = a.h.HorizonProgram()
    registry = l.AttitudeVariables(program, F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
    common = None
    if common_moment_refinement:
        from support import native_moment_registry, native_refined_angular_graph
        l.require(not clone_temporal, "common late refinement requires shared chronological physical states")
        common = native_moment_registry.MomentRegistry()
    states, hooks, at_time, shared_nodes = [], [], {}, 0
    current = None
    for frame in frames:
        item = forces[frame["sequence"]]
        hook = g.AngularHook(frame, context, attitudes, model, item["raw"], force_cap, linked_gyro=True,
                             registry=None if clone_temporal else registry, moments=common)
        capture = {}

        def collect(p, state):
            hook(p, state)
            capture.update(state)
            if witness is not None:
                witness(p, state, frame)

        program, current = a.build(frame, True, item["projected"], collect, program)
        states.append(capture)
        hooks.append(hook)
        for k, node in enumerate(frame["nodes"]):
            time = node["time_us"]
            if not clone_temporal and time in at_time:
                previous, index = at_time[time]
                for name in ("body", "IMU", "lever", "gyro"):
                    for axis in range(3 if name == "gyro" else 2):
                        equate(program, expression(previous, name, index, axis), expression(capture, name, k, axis))
                shared_nodes += 1
            at_time[time] = (capture, k)
    # An earlier evaluated state can coincide with an actual node of the
    # second exposure. This is an identity, not an invented extrapolation.
    shared_queries = 0
    if not clone_temporal:
        for frame, state in zip(frames[:-1], states[:-1]):
            found = at_time.get(frame["evaluated_us"])
            if found is not None:
                other, k = found
                for axis in range(2):
                    equate(program, {state["current"][axis]: F(1)}, expression(other, "body", k, axis))
                shared_queries += 1
    refinement = None
    if common is not None:
        # All original graphs AND equal-time identities precede propagation.
        original_rows = len(program.rows)
        propagation = native_refined_angular_graph.b.apply(program, 8)
        for frame, state, hook in zip(frames, states, hooks):
            hook(program, native_refined_angular_graph.refined_state(program, state, frame))
        refinement = {"after_chronological_linking": True, "original_rows_retained": original_rows,
                      "propagation": propagation, "moments": common.statistics()}
    return program, current, {
        "exposure_sequences": [frame["sequence"] for frame in frames],
        "latest_evaluation_us": frames[-1]["evaluated_us"],
        "oldest_original_fast_age_us": max(frames[-1]["evaluated_us"]-source["earliest_end_us"]
                                            for frame in frames for source in frame["support"] if source["role"] != 2),
        "shared_node_count": shared_nodes, "shared_previous_query_count": shared_queries,
        "cloned_temporal_states": clone_temporal,
        "distinct_shared_acquisitions": 0 if clone_temporal else len(registry.identities),
        "frames": [hook.diagnostics for hook in hooks],
        "common_moment_refinement": refinement,
        "old_support_retimed": False, "control_admission": False,
    }

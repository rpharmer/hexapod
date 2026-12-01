"""Offline persistent-factor experiment, NOT the E33 freshness contract.

Each factor must have been valid when originally evaluated. Only a fresh
latest factor can support a current output. Past factors are constraints on
past states, never fresh observations. Original E33/E38 builders are frozen.
This development method supports a single uninterrupted synthetic epoch only;
fault recovery, marginalized priors and hardware timing are not implemented.
"""
from fractions import Fraction as F

import audit_native_rotation_graph as a
from support import native_shared_angular_graph as angular
from support import native_small_angle_lift as lift
from support import native_temporal_angular_graph as temporal
from support import native_moment_registry, native_refined_angular_graph

ROLE = {1: "flow", 2: "sonar", 3: "imu_raw", 4: "imu_quaternion"}


def canonical(context, frames):
    lift.require(1 <= len(frames) <= 8, "unsupported historical conditioning length")
    ordered = sorted(frames, key=lambda row: row["latest_end_us"])
    a.validate([context, *ordered, {"kind": "E16_complete", "frames": len(ordered),
               "original_flow_queries": len(ordered), "all_original_queries_available": True}])
    identities = {}
    for frame in ordered:
        # validate() checked EVERY frame at its immutable original evaluation.
        for source in frame["support"]:
            key = source["role"], source["sequence"]
            lift.require(key not in identities or identities[key] == source,
                         "conflicting historical source identity")
            identities[key] = source
    for left, right in zip(ordered, ordered[1:]):
        lift.require(left["evaluated_us"] < right["evaluated_us"] and
                     left["latest_end_us"] == right["nodes"][0]["time_us"],
                     "historical gap/order; no invented dynamics")
    reason = a.h.window_available([ordered[-1]])
    lift.require(reason is None, "latest observation cannot renew freshness: "+str(reason))
    return ordered


def packet_admissions(frames, packets):
    """Join immutable original supports to actual packets and receipt times."""
    indexed = {}
    for row in packets[1:]:
        lift.require(row.get("type") == "packet" and row.get("role") in ROLE.values(),
                     "fault/unknown event: persistent-factor recovery unsupported")
        key = row["role"], row["sequence"]
        lift.require(key not in indexed, "duplicate original packet identity")
        lift.require(type(row["arrival_us"]) is int and
                     row["arrival_us"] >= row["latest_end_us"], "invalid original arrival")
        indexed[key] = row
    count = 0
    for frame in frames:
        for source in frame["support"]:
            packet = indexed.get((ROLE[source["role"]], source["sequence"]))
            lift.require(packet is not None and all(packet[k] == source[k] for k in
                         ("earliest_end_us", "latest_end_us")), "historical support packet mismatch")
            lift.require(packet["arrival_us"] <= frame["evaluated_us"],
                         "historical factor uses a packet not yet arrived at original admission")
            count += 1
    return {"original_admission_checks": count, "future_packets_used": False,
            "packet_timestamps_changed": False, "fault_recovery_supported": False}


def build(context, frames, attitudes, model, forces, force_cap, program_factory,
          witness=None):
    """Conjunction of unchanged per-exposure equations and equal-time states.

    A physical trajectory satisfying all original factors has a consistent
    absolute velocity at each shared node; thus these identities cannot
    exclude it. This implication is conditional on the original relaxations,
    not a new claim of complete nonlinear or articulated feasibility.
    """
    frames = canonical(context, frames)
    lift.require(set(forces) == {row["sequence"] for row in frames},
                 "missing/extra historical force inputs")
    program = program_factory()
    registry = lift.AttitudeVariables(program, F(model["attitude_base_error_rad"])+F(model["reference_angle_error_rad"]))
    moments = native_moment_registry.MomentRegistry()
    states, hooks, at_time = [], [], {}
    shared_nodes = 0
    for frame in frames:
        item = forces[frame["sequence"]]
        hook = angular.AngularHook(frame, context, attitudes, model, item["raw"], force_cap,
                                   linked_gyro=True, registry=registry, moments=moments)
        captured = {}

        def collect(p, state):
            hook(p, state)
            captured.update(state)
            if witness is not None:
                witness(p, state, frame)

        program, current = a.build(frame, True, item["projected"], collect, program)
        states.append(captured)
        hooks.append(hook)
        for k, node in enumerate(frame["nodes"]):
            time = node["time_us"]
            if time in at_time:
                previous, index = at_time[time]
                for name in ("body", "IMU", "lever", "gyro"):
                    for axis in range(3 if name == "gyro" else 2):
                        temporal.equate(program, temporal.expression(previous, name, index, axis),
                                        temporal.expression(captured, name, k, axis))
                shared_nodes += 1
            at_time[time] = captured, k
    shared_queries = 0
    for frame, state in zip(frames[:-1], states[:-1]):
        found = at_time.get(frame["evaluated_us"])
        if found is not None:
            other, k = found
            for axis in range(2):
                temporal.equate(program, {state["current"][axis]: F(1)},
                                temporal.expression(other, "body", k, axis))
            shared_queries += 1
    original_rows = len(program.rows)
    propagation = native_refined_angular_graph.b.apply(program, 8)
    for frame, state, hook in zip(frames, states, hooks):
        hook(program, native_refined_angular_graph.refined_state(program, state, frame))
    now = frames[-1]["evaluated_us"]
    return program, current, {
        "development_retention_contract": "historical_factors_v1_not_E33_fresh_window",
        "exposure_sequences": [row["sequence"] for row in frames],
        "latest_evaluation_us": now,
        "oldest_original_fast_age_us": max(now-source["earliest_end_us"] for row in frames
                                          for source in row["support"] if source["role"] != 2),
        "current_only_freshness_check": True, "all_original_admissions_validated": True,
        "old_support_retimed": False, "shared_node_count": shared_nodes,
        "shared_previous_query_count": shared_queries, "original_rows_retained": original_rows,
        "distinct_shared_acquisitions": len(registry.identities),
        "refinement": {"propagation": propagation, "moments": moments.statistics()},
        "control_admission": False, "physical_operations": False}

#!/usr/bin/env python3
"""Offline E8 shared-state exposure relaxation. Never an estimator input.

The optional HiGHS dependency is analysis-only. These numerical LP extrema
are not certified physical enclosures or nonlinear feasibility certificates.
"""
import argparse
import copy
import hashlib
import json
import math
import time
from fractions import Fraction
from pathlib import Path

from audit_native_coupled_lp import Program, box, boxes, intersection

KIND = "E8_chronological_exposures_linear_relaxation_not_qualification"
ROLE_INDEX = {2: 0, 3: 1, 4: 2, 1: 3}


def rounded(value, upper=False):
    """Directed binary64 enclosure of an exact rational, without epsilon knobs."""
    value = Fraction(value)
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("unbounded rational conversion")
    needs_step = Fraction(result) < value if upper else Fraction(result) > value
    if needs_step:
        result = math.nextafter(result, math.inf if upper else -math.inf)
    return result


def add(a, b):
    return rounded(Fraction(a[0])+Fraction(b[0])), rounded(Fraction(a[1])+Fraction(b[1]), True)


def scale(a, value):
    values = [Fraction(x)*Fraction(value) for x in a]
    return rounded(min(values)), rounded(max(values), True)


def product(a, b):
    values = [Fraction(x)*Fraction(y) for x in a for y in b]
    return rounded(min(values)), rounded(max(values), True)


def integer(value, low=1):
    if type(value) is not int or value < low:
        raise ValueError("invalid integer identity/time")
    return value


def identity(value, size):
    if not isinstance(value, list) or len(value) != size or not any(value):
        raise ValueError("invalid identity length/value")
    if any(type(x) is not int or not 0 <= x <= 255 for x in value):
        raise ValueError("invalid identity byte")


def validate_header(h):
    if h.get("kind") != KIND or h.get("schema_version") != 1:
        raise ValueError("unsupported E8 schema")
    counterfactual = h.get("geometry_counterfactual", "none")
    if counterfactual not in ("none", "exact-rigid"):
        raise ValueError("unknown geometry counterfactual")
    if counterfactual != "none":
        if h.get("original_model_bound") is not False or h.get("original_input_profile_revision") not in (1002, 1003) or h["profile_revision"] != h["original_input_profile_revision"]+100:
            raise ValueError("counterfactual profile/scope mismatch")
        policy = h.get("geometry_counterfactual_policy_sha256")
        if not isinstance(policy, str) or len(policy) != 64 or any(x not in "0123456789abcdef" for x in policy):
            raise ValueError("counterfactual policy identity")
    elif h.get("profile_revision") in (1102, 1103):
        raise ValueError("optimistic model cannot masquerade as original bounds")
    for key in ("truth_passed_to_dump", "qualification_admitted", "physical_operations",
                "shared_calibration_variables_explicit", "per_sample_errors_assumed_constant"):
        if h.get(key) is not False:
            raise ValueError("unsupported scope/model")
    if h.get("coordinate_frame") != "same_local_gravity_frame":
        raise ValueError("coordinate frame mismatch")
    for key in ("packets_sha256", "candidate_contract_sha256", "source_trace_sha256"):
        value = h[key]
        if not isinstance(value, str) or len(value) != 64 or any(x not in "0123456789abcdef" for x in value):
            raise ValueError("invalid context hash")
    for key in ("geometry_sha256", "temporal_sha256", "inertial_sha256"):
        identity(h[key], 32)
    identity(h["clock_domain"], 16)
    integer(h["profile_revision"])
    integer(h["epoch"])
    if len(h["streams"]) != 4 or len({tuple(x) for x in h["streams"]}) != 4:
        raise ValueError("stream identity count/uniqueness")
    for value in h["streams"]:
        identity(value, 16)


def validate_frame(h, f):
    if f.get("kind") != "E8_exposure":
        raise ValueError("source fault/unknown event cannot reuse prior")
    for key in ("profile_revision", "epoch", "clock_domain", "geometry_sha256", "temporal_sha256", "inertial_sha256"):
        if f[key] != h[key]:
            raise ValueError("exposure context changed; prior cannot be reused")
    integer(f["sequence"])
    end = integer(f["latest_end_us"])
    if f["earliest_end_us"] != end:
        raise ValueError("uncertain exposure unsupported; no midpoint substitution")
    duration = integer(f["integration_us"])
    now = integer(f["evaluated_us"])
    if duration > 40000 or end <= duration or now < end or now-end > 50000:
        raise ValueError("invalid/future/stale exposure")
    nodes, edges = f["nodes"], f["edges"]
    if not 1 <= len(edges) <= 64 or len(nodes) != len(edges)+1:
        raise ValueError("graph dimensions")
    if nodes[0]["time_us"] != end-duration or nodes[-1]["time_us"] != end:
        raise ValueError("exposure node endpoints")
    for k, node in enumerate(nodes):
        integer(node["time_us"])
        if k and node["time_us"] <= nodes[k-1]["time_us"]:
            raise ValueError("node order")
        for key in ("body", "IMU", "lever"):
            boxes(node[key], 2)
    for key in ("body", "IMU"):
        if any(box(x) != (0, 0) for x in nodes[-1][key]):
            raise ValueError("nonzero relative endpoint")
    for k, edge in enumerate(edges):
        dt = (nodes[k+1]["time_us"]-nodes[k]["time_us"])*1e-6
        lo, hi = box(edge["dt_s"])
        if lo <= 0 or not lo <= dt <= hi:
            raise ValueError("edge duration")
        for key in ("body_a", "body_delta", "IMU_delta"):
            boxes(edge[key], 2)
        boxes(edge["A"], 4)
    for key in ("angle", "offset", "body_endpoint", "motion", "after", "current_velocity"):
        boxes(f[key], 2)
    unique, roles = {}, set()
    for source in f["support"]:
        role = source["role"]
        if role not in ROLE_INDEX or source["stream"] != h["streams"][ROLE_INDEX[role]]:
            raise ValueError("support role/stream mismatch")
        seq = integer(source["sequence"])
        lo, hi = integer(source["earliest_end_us"]), integer(source["latest_end_us"])
        if lo > hi or hi > now or now-lo > (150000 if role == 2 else 50000):
            raise ValueError("invalid/future/stale original support")
        key = role, seq
        if key in unique:
            raise ValueError("duplicate/conflicting support ID")
        unique[key] = source
        roles.add(role)
    if roles != set(ROLE_INDEX):
        raise ValueError("missing original role")


def canonical(h, frames):
    """Offline ordering only; original evaluations/acquisitions are not changed."""
    validate_header(h)
    by_sequence, support = {}, {}
    for f in frames:
        validate_frame(h, f)
        seq = f["sequence"]
        if seq in by_sequence and by_sequence[seq] != f:
            raise ValueError("conflicting exposure ID")
        by_sequence[seq] = f
        for s in f["support"]:
            key = s["role"], s["sequence"]
            if key in support and support[key] != s:
                raise ValueError("conflicting shared support ID")
            support[key] = s
    out = sorted(by_sequence.values(), key=lambda f: f["latest_end_us"])
    for left, right in zip(out, out[1:]):
        if left["sequence"] >= right["sequence"] or left["latest_end_us"] >= right["latest_end_us"]:
            raise ValueError("reversed sequence/clock")
    return out


def window_available(frames):
    if not 1 <= len(frames) <= 2:
        return "unsupported_horizon_length"
    now = frames[-1]["evaluated_us"]
    for f in frames:
        if f["evaluated_us"] > now:
            return "prior_proof_evaluated_in_future"
        if now-f["earliest_end_us"] > 50000:
            return "expired_original_flow"
        for s in f["support"]:
            if now-s["earliest_end_us"] > (150000 if s["role"] == 2 else 50000):
                return "expired_original_support"
    for left, right in zip(frames, frames[1:]):
        if right["nodes"][0]["time_us"] > left["latest_end_us"]:
            return "gap_no_invented_dynamics"
    edges = sorted({(f["nodes"][k]["time_us"], f["nodes"][k+1]["time_us"]) for f in frames for k in range(len(f["edges"]))})
    if any(right[0] < left[1] for left, right in zip(edges, edges[1:])):
        return "partial_partition_overlap_no_interpolation"
    return None


def terms(*entries):
    out = {}
    for key, value in entries:
        out[key] = out.get(key, 0)+value
    return out


class HorizonProgram(Program):
    """Enclose numerically tiny terms before HiGHS would silently drop them."""
    def __init__(self):
        super().__init__()
        status, self.small = self.h.getOptionValue("small_matrix_value")
        if status != self.hs.HighsStatus.kOk or not math.isfinite(self.small) or self.small <= 0:
            raise RuntimeError("unknown numerical matrix threshold")
        self.enclosed_tiny_terms = 0

    def row(self, entries, bounds):
        factor = max([abs(Fraction(c)) for c in entries.values()]+[Fraction(1)])
        scaled = {k: Fraction(c)/factor for k, c in entries.items() if c}
        kept, remainder = {}, (0., 0.)
        for key, value in scaled.items():
            if abs(value) <= self.small:
                remainder = add(remainder, scale(self.bounds[key], value))
                self.enclosed_tiny_terms += 1
            else:
                converted = float(value)
                kept[key] = converted
                remainder = add(remainder, scale(self.bounds[key], value-Fraction(converted)))
        relaxed = add(scale(bounds, 1/factor), scale(remainder, -1))
        super().row(kept, relaxed)

    def solve(self, objective, sign=1):
        retried = False
        try:
            primal, info = super().solve(objective, sign)
        except RuntimeError:
            # Discard only the optimizer's numerical basis, never a physical
            # constraint, contact, observation, variable or equation.
            initial_status = self.h.modelStatusToString(self.h.getModelStatus())
            if self.h.clearSolver() != self.hs.HighsStatus.kOk:
                raise RuntimeError("same-model cold numerical restart failed")
            primal, info = super().solve(objective, sign)
            retried = True
            info["initial_nonoptimal_numerical_status"] = initial_status
        # Any finite row multipliers yield a valid Lagrangian lower bound
        # after minimizing the exact remaining coefficient over finite boxes.
        # No assumption of numerically feasible dual multipliers is needed.
        dual = self.h.getSolution().row_dual
        residual = [Fraction(objective.get(k, 0))*sign for k in range(len(self.bounds))]
        lower = Fraction(0)
        for multiplier, (entries, bounds) in zip(dual, self.rows):
            y = Fraction(multiplier)
            lower += min(y*Fraction(bounds[0]), y*Fraction(bounds[1]))
            for key, value in entries.items():
                residual[key] -= y*Fraction(value)
        for value, bounds in zip(residual, self.bounds):
            lower += min(value*Fraction(bounds[0]), value*Fraction(bounds[1]))
        bound = rounded(lower) if sign == 1 else rounded(-lower, True)
        info["numerical_primal_objective"] = primal
        info["exact_rational_Lagrangian_bound"] = bound
        info["certificate_gap_from_numerical_primal"] = abs(primal-bound)
        info["same_model_cold_numerical_restart"] = retried
        return bound, info


def solve_window(frames):
    """Shared absolute nodes/J integrals, separate original flow equations."""
    if window_available(frames):
        raise ValueError("unavailable original window")
    p, bounds, edge_data = HorizonProgram(), {}, {}
    for f in frames:
        for node in f["nodes"]:
            at = node["time_us"]
            absolute = [add(f["body_endpoint"][a], node["body"][a]) for a in range(2)]
            candidate = {"body": absolute, "IMU": [add(absolute[a], node["lever"][a]) for a in range(2)], "lever": node["lever"]}
            if at not in bounds:
                bounds[at] = candidate
            else:
                for key in candidate:
                    bounds[at][key] = [intersection(x, y) for x, y in zip(bounds[at][key], candidate[key])]
        for k, edge in enumerate(f["edges"]):
            key = f["nodes"][k]["time_us"], f["nodes"][k+1]["time_us"]
            if key not in edge_data:
                edge_data[key] = {name: edge[name] for name in ("body_a", "body_delta", "IMU_delta")}
            else:
                for name in edge_data[key]:
                    edge_data[key][name] = [intersection(x, y) for x, y in zip(edge_data[key][name], edge[name])]
    ordered_edges = sorted(edge_data)
    for left, right in zip(ordered_edges, ordered_edges[1:]):
        if right[0] < left[1]:
            raise ValueError("partially overlapping partitions unsupported; no interpolation")
    state = {at: {key: [p.variable(x) for x in value] for key, value in data.items()} for at, data in sorted(bounds.items())}
    for data in state.values():
        for axis in range(2):
            p.row(terms((data["IMU"][axis], 1), (data["body"][axis], -1), (data["lever"][axis], -1)), (0, 0))
    integral, point = {}, {}
    for (l, r), edge in sorted(edge_data.items()):
        dt = Fraction(r-l, 1000000)
        integral[l, r], point[l, r] = [], []
        for axis in range(2):
            a = edge["body_a"][axis]
            p.row(terms((state[r]["body"][axis], 1), (state[l]["body"][axis], -1)), edge["body_delta"][axis])
            p.row(terms((state[r]["IMU"][axis], 1), (state[l]["IMU"][axis], -1)), edge["IMU_delta"][axis])
            left, right = bounds[l]["body"][axis], bounds[r]["body"][axis]
            point[l, r].append(intersection(add(left, product(a, (0, dt))), add(right, scale(product(a, (0, dt)), -1))))
            j = p.variable(intersection(add(scale(left, dt), scale(a, dt*dt/2)), add(scale(right, dt), scale(a, -dt*dt/2))))
            p.row(terms((j, 1), (state[l]["body"][axis], -dt)), scale(a, dt*dt/2))
            p.row(terms((j, 1), (state[r]["body"][axis], -dt)), scale(a, -dt*dt/2))
            integral[l, r].append(j)
    for f in frames:
        end = f["latest_end_us"]
        for node in f["nodes"][:-1]:
            at = node["time_us"]
            for name in ("body", "IMU"):
                for axis in range(2):
                    p.row(terms((state[at][name][axis], 1), (state[end][name][axis], -1)), node[name][axis])
        for row in range(2):
            flow, motion, remainder, h_remainder = {}, {}, (0., 0.), (0., 0.)
            for k, edge in enumerate(f["edges"]):
                l, r = f["nodes"][k]["time_us"], f["nodes"][k+1]["time_us"]
                dt = Fraction(r-l, 1000000)
                for axis in range(2):
                    coefficient = edge["A"][2*row+axis]
                    mid = sum(coefficient)*.5
                    j, vend = integral[l, r][axis], state[end]["body"][axis]
                    flow[j] = flow.get(j, 0)+Fraction(mid)
                    motion[j] = motion.get(j, 0)-Fraction(mid)
                    motion[vend] = motion.get(vend, 0)+Fraction(mid)*dt
                    delta = add(coefficient, (-mid, -mid))
                    remainder = add(remainder, scale(product(delta, point[l, r][axis]), dt))
                    a = edge_data[l, r]["body_a"][axis]
                    relative = intersection(add(f["nodes"][k]["body"][axis], product(a, (0, dt))),
                                            add(f["nodes"][k+1]["body"][axis], scale(product(a, (0, dt)), -1)))
                    h_remainder = add(h_remainder, scale(product(delta, relative), -dt))
            target = add(add(f["angle"][row], scale(f["offset"][row], -1)), scale(remainder, -1))
            p.row(flow, target)
            p.row(motion, add(f["motion"][row], scale(h_remainder, -1)))
    latest, results = frames[-1], []
    for axis in range(2):
        objective = {state[latest["latest_end_us"]]["body"][axis]: 1}
        lo, lower = p.solve(objective)
        hi, upper = p.solve(objective, -1)
        endpoint = intersection((lo, hi), latest["body_endpoint"][axis])
        current = intersection(add(endpoint, latest["after"][axis]), latest["current_velocity"][axis])
        results.append({"axis": axis, "endpoint": endpoint, "current_velocity": current, "min_info": lower, "max_info": upper})
    return {"sequence": latest["sequence"], "end_us": latest["latest_end_us"], "evaluated_us": latest["evaluated_us"],
            "exposures": len(frames), "variables": len(p.bounds), "constraints": len(p.rows), "results": results,
            "enclosed_tiny_terms": p.enclosed_tiny_terms,
            "solver_version": p.h.version(), "original_endpoint": latest["body_endpoint"], "original_current": latest["current_velocity"]}


def validate_manifest(h, frames, checksum, manifest):
    if manifest.get("horizon_dump_sha256") != checksum or manifest.get("horizon_frames") != len(frames):
        raise ValueError("truncated/modified horizon or manifest count mismatch")
    for key in ("packets_sha256", "source_trace_sha256", "candidate_contract_sha256"):
        if manifest[key] != h[key]:
            raise ValueError("manifest/source identity mismatch")
    if manifest.get("qualification_admitted") is not False or manifest.get("physical_operations") is not False:
        raise ValueError("manifest authority mismatch")
    if manifest.get("all_queries_available") is not True:
        raise ValueError("incomplete source replay cannot become a successful-only graph campaign")
    mode = h.get("geometry_counterfactual", "none")
    tag = manifest.get("geometry_counterfactual")
    if mode == "none":
        if tag is not None:
            raise ValueError("counterfactual manifest relabelled as original")
    elif not isinstance(tag, dict) or tag.get("mode") != mode or tag.get("policy_sha256") != h["geometry_counterfactual_policy_sha256"] or tag.get("model_profile_revision") != h["profile_revision"] or tag.get("original_input_profile_revision") != h["original_input_profile_revision"] or tag.get("original_model_bound") is not False or tag.get("physical_or_qualified_bounds") is not False:
        raise ValueError("counterfactual manifest context mismatch")


def require_counterfactual_opt_in(header, allowed):
    if header.get("geometry_counterfactual", "none") != "none" and not allowed:
        raise ValueError("optimistic geometry requires explicit --allow-geometry-counterfactual; not original-model bounds")


def load(path, manifest_path, allow_geometry_counterfactual=False):
    # Reject duplicate JSON keys rather than hiding a conflicting identity.
    def object_pairs(pairs):
        out = {}
        for key, value in pairs:
            if key in out:
                raise ValueError("duplicate JSON key")
            out[key] = value
        return out
    content = path.read_bytes()
    rows = [json.loads(line, object_pairs_hook=object_pairs,
                       parse_constant=lambda x: (_ for _ in ()).throw(ValueError("nonfinite JSON"))) for line in content.splitlines()]
    if len(rows) < 2:
        raise ValueError("empty/incomplete horizon")
    checksum = hashlib.sha256(content).hexdigest()
    manifest = json.loads(manifest_path.read_bytes(), object_pairs_hook=object_pairs)
    validate_manifest(rows[0], rows[1:], checksum, manifest)
    require_counterfactual_opt_in(rows[0], allow_geometry_counterfactual)
    return rows[0], canonical(rows[0], rows[1:]), checksum


def analytic_header():
    return {"kind": KIND, "schema_version": 1, "truth_passed_to_dump": False, "qualification_admitted": False,
            "physical_operations": False, "shared_calibration_variables_explicit": False, "per_sample_errors_assumed_constant": False,
            "coordinate_frame": "same_local_gravity_frame", "packets_sha256": "a"*64, "candidate_contract_sha256": "b"*64,
            "source_trace_sha256": "c"*64, "geometry_sha256": [1]*32, "temporal_sha256": [2]*32, "inertial_sha256": [3]*32,
            "clock_domain": [1]*16, "streams": [[k]*16 for k in (1, 2, 3, 4)], "profile_revision": 1, "epoch": 1}


def analytic_frame(sequence, end, acceleration=0., start_velocity=.1, uncertain_flow=False):
    duration, start = 20000, end-20000
    finish = start_velocity+acceleration*.02
    nodes = [{"time_us": at, "body": [[acceleration*(at-end)*1e-6]*2, [0, 0]],
              "IMU": [[acceleration*(at-end)*1e-6]*2, [0, 0]], "lever": [[0, 0], [0, 0]]} for at in (start, end)]
    support = [{"role": role, "stream": analytic_header()["streams"][ROLE_INDEX[role]], "sequence": sequence if role == 1 else end,
                "earliest_end_us": end, "latest_end_us": end} for role in ROLE_INDEX]
    angle = .02*(start_velocity+finish)/2
    return {**{key: analytic_header()[key] for key in ("profile_revision", "epoch", "clock_domain", "geometry_sha256", "temporal_sha256", "inertial_sha256")},
            "kind": "E8_exposure", "sequence": sequence, "earliest_end_us": end, "latest_end_us": end,
            "integration_us": duration, "evaluated_us": end+2000, "nodes": nodes,
            "edges": [{"dt_s": [.02, .02], "body_a": [[acceleration]*2, [0, 0]], "body_delta": [[acceleration*.02]*2, [0, 0]],
                       "IMU_delta": [[acceleration*.02]*2, [0, 0]], "A": [[1, 1], [0, 0], [0, 0], [1, 1]]}],
            "angle": [[-.02, .02] if uncertain_flow else [angle, angle], [0, 0]], "offset": [[0, 0], [0, 0]],
            "body_endpoint": [[-1, 1], [-1, 1]], "motion": [[acceleration*.0002]*2, [0, 0]],
            "after": [[acceleration*.002]*2, [0, 0]], "current_velocity": [[-2, 2], [-2, 2]], "support": support}


def alias_frame(sequence, end):
    """Outer graph of the independently tested 100/200 Hz C2 pulse family."""
    f = analytic_frame(sequence, end, start_velocity=0.)
    f["nodes"] = [{"time_us": at, "body": [[-20*(end-at)*1e-6, 20*(end-at)*1e-6]]*2,
                   "IMU": [[-20*(end-at)*1e-6, 20*(end-at)*1e-6]]*2, "lever": [[0, 0], [0, 0]]}
                  for at in range(end-20000, end+1, 1000)]
    f["edges"] = [{"dt_s": [.001, .001], "body_a": [[-20, 20]]*2,
                   "body_delta": [[-.02, .02]]*2, "IMU_delta": [[-.02, .02]]*2,
                   "A": [[1, 1], [0, 0], [0, 0], [1, 1]]} for _ in range(20)]
    f["motion"], f["after"] = [[-.004, .004]]*2, [[-.04, .04]]*2
    return f


def self_test(solver=False):
    h = analytic_header()
    first, second = analytic_frame(1, 1020000), analytic_frame(2, 1040000, uncertain_flow=True)
    expected = canonical(h, [first, second])
    manifest = {"horizon_dump_sha256": "d"*64, "horizon_frames": 2, "qualification_admitted": False, "all_queries_available": True,
                "physical_operations": False, **{key: h[key] for key in ("packets_sha256", "source_trace_sha256", "candidate_contract_sha256")}}
    validate_manifest(h, expected, "d"*64, manifest)
    optimistic = {**h, "profile_revision": 1103, "original_input_profile_revision": 1003,
                  "geometry_counterfactual": "exact-rigid", "geometry_counterfactual_policy_sha256": "e"*64, "original_model_bound": False}
    validate_header(optimistic)
    require_counterfactual_opt_in(optimistic, True)
    try:
        require_counterfactual_opt_in(optimistic, False)
    except ValueError:
        pass
    else:
        raise AssertionError("optimistic geometry silently admitted as original")
    hidden = dict(optimistic)
    del hidden["geometry_counterfactual"]
    try:
        validate_header(hidden)
    except ValueError:
        pass
    else:
        raise AssertionError("optimistic profile scope tag removed")
    for field, value in (("horizon_frames", 1), ("horizon_dump_sha256", "e"*64), ("source_trace_sha256", "f"*64), ("all_queries_available", False)):
        bad = {**manifest, field: value}
        try:
            validate_manifest(h, expected, "d"*64, bad)
        except ValueError:
            continue
        raise AssertionError("truncated/modified fixture manifest accepted")
    if canonical(h, [second, first, first]) != expected:
        raise AssertionError("offline order/duplicate canonicalization")
    if window_available(expected):
        raise AssertionError("valid two-exposure window expired")
    for variant in range(12):
        header, frames = copy.deepcopy(h), copy.deepcopy(expected)
        if variant == 0:
            frames[1]["earliest_end_us"] -= 1
        elif variant == 1:
            frames[1]["nodes"][0]["body"][0] = [float("nan"), 1]
        elif variant == 2:
            frames[1]["support"][0]["stream"] = [9]*16
        elif variant == 3:
            frames.append(copy.deepcopy(first)); frames[-1]["angle"][0][0] += .1
        elif variant == 4:
            frames[1]["kind"] = "source_fault"
        elif variant == 5:
            frames[1]["evaluated_us"] = frames[1]["latest_end_us"]-1
        elif variant == 6:
            header["epoch"] = 0
        elif variant == 7:
            frames[1]["support"][0]["earliest_end_us"] -= 200000
        elif variant == 8:
            frames[1]["sequence"] = 0
        elif variant == 9:
            frames[1]["epoch"] += 1
        elif variant == 10:
            frames[1]["clock_domain"] = [7]*16
        else:
            frames[1]["geometry_sha256"] = [8]*32
        try:
            canonical(header, frames)
        except (KeyError, ValueError):
            continue
        raise AssertionError("corrupt/source-invalid horizon accepted")
    stale = [first, analytic_frame(4, 1080000)]
    if window_available(stale) != "expired_original_flow":
        raise AssertionError("old proof timestamp renewed")
    gap = [first, analytic_frame(3, 1060000)]
    if window_available(gap) != "gap_no_invented_dynamics":
        raise AssertionError("unobserved gap dynamics invented")
    late = copy.deepcopy(expected)
    late[0]["evaluated_us"] = 1050000
    if window_available(late) != "prior_proof_evaluated_in_future":
        raise AssertionError("late proof used before original evaluation")
    old_support = copy.deepcopy(expected)
    old_support[0]["support"][2]["earliest_end_us"] = old_support[0]["support"][2]["latest_end_us"] = 984000
    canonical(h, old_support)
    if window_available(old_support) != "expired_original_support":
        raise AssertionError("prior support age renewed by later exposure")
    overlap = [first, analytic_frame(2, 1030000)]
    if window_available(overlap) != "partial_partition_overlap_no_interpolation":
        raise AssertionError("incompatible time partitions interpolated")
    for value in (Fraction(1, 10), Fraction(-1, 10), Fraction(1, 10**400), Fraction(-1, 10**400)):
        if not Fraction(rounded(value)) <= value <= Fraction(rounded(value, True)):
            raise AssertionError("directed rational conversion lost value")
    if solver:
        alone, joined = solve_window([second]), solve_window(expected)
        width = lambda result: result["results"][0]["endpoint"][1]-result["results"][0]["endpoint"][0]
        if width(alone) < 1.9 or width(joined) > 1e-8 or abs(joined["results"][0]["endpoint"][0]-.1) > 1e-9:
            raise AssertionError("shared state failed to recover constant velocity")
        moving = [analytic_frame(1, 1020000, .2, .1), analytic_frame(2, 1040000, -.1, .104)]
        result = solve_window(moving)
        if max(abs(x-.102) for x in result["results"][0]["endpoint"]) > 1e-9:
            raise AssertionError("acceleration/reversal chronological identity")
        changing = [analytic_frame(1, 1020000), analytic_frame(2, 1040000, uncertain_flow=True)]
        changing[1]["edges"][0]["A"][0] = [1, 1.2]
        changing[1]["angle"][0] = [.002, .0024]
        result = solve_window(changing)
        if not result["results"][0]["endpoint"][0] <= .1 <= result["results"][0]["endpoint"][1]:
            raise AssertionError("changing matrix remainder discarded truth")
        for hz in (100, 200):
            aliases = [alias_frame(1, 1020000), alias_frame(2, 1040000)]
            result = solve_window(aliases)
            low, high = result["results"][0]["endpoint"]
            terminal = 80/(9*hz)
            if low > -terminal or high < terminal:
                raise AssertionError("chronological LP discarded a valid cadence alias")
        p = HorizonProgram()
        x = p.variable((-.1, .1))
        y = p.variable((-1, 1))
        p.row({x: 1, y: Fraction(1, 10**12)}, (0, 0))
        low, _ = p.solve({x: 1})
        high, _ = p.solve({x: 1}, -1)
        if low > -1e-12 or high < 1e-12 or p.enclosed_tiny_terms != 1:
            raise AssertionError("tiny coefficient was removed without enclosure")
    return {"schema_and_identity_self_test": "pass", "solver_self_test": "pass" if solver else "not_requested",
            "qualification_admitted": False, "physical_operations": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", nargs="?", type=Path)
    parser.add_argument("--self-test-schema", action="store_true")
    parser.add_argument("--self-test-solver", action="store_true")
    parser.add_argument("--score-truth", type=Path, help="separate scorer only; never passed to solve_window")
    parser.add_argument("--window", type=int, choices=(1, 2), default=2)
    parser.add_argument("--manifest", type=Path, help="required original export report containing SHA256/count/source IDs")
    parser.add_argument("--verify-only", action="store_true", help="validate complete fixture and original manifest without optimizer")
    parser.add_argument("--allow-geometry-counterfactual", action="store_true", help="explicitly admit separately identified optimistic diagnostic, never original-model bounds")
    args = parser.parse_args()
    if args.self_test_schema or args.self_test_solver:
        print(json.dumps(self_test(args.self_test_solver), allow_nan=False))
        return
    if args.fixture is None:
        parser.error("fixture required")
    if args.manifest is None:
        parser.error("--manifest ORIGINAL_EXPORT_REPORT required")
    h, frames, checksum = load(args.fixture, args.manifest, args.allow_geometry_counterfactual)
    if args.verify_only:
        print(json.dumps({"fixture_integrity": "pass", "fixture_sha256": checksum, "frames": len(frames), "geometry_counterfactual": h.get("geometry_counterfactual", "none"), "qualification_admitted": False}))
        return
    truths, truth_sha = {}, None
    if args.score_truth:
        content = args.score_truth.read_bytes()
        rows = [json.loads(x) for x in content.splitlines()]
        if rows[0]["source_trace_sha256"] != h["source_trace_sha256"]:
            raise ValueError("scorer reference source mismatch")
        truths = {x["time_us"]: x for x in rows[1:]}
        truth_sha = hashlib.sha256(content).hexdigest()
    costs, results, unavailable, misses, endpoint_misses, references = [], [], {}, 0, 0, 0
    for index, current in enumerate(frames):
        # Use the identical post-first-exposure query set for one/two-window
        # comparisons. This is declared warmup, not truth/width-based selection.
        if index < 1:
            continue
        window = frames[index+1-args.window:index+1]
        reason = window_available(window)
        if reason:
            unavailable[reason] = unavailable.get(reason, 0)+1
            continue
        begin = time.perf_counter_ns()
        try:
            result = solve_window(window)
        except RuntimeError as error:
            raise RuntimeError("LP failed at original exposure sequence " + str(current["sequence"])) from error
        costs.append((time.perf_counter_ns()-begin)/1000)
        results.append(result)
        if truths:
            reference = truths[result["end_us"]]
            if reference["analysis_reference_available"]:
                if reference["analysis_time_us"] != result["evaluated_us"]:
                    raise ValueError("scorer analysis-time mismatch")
                references += 1
                for axis, row in enumerate(result["results"]):
                    actual = reference["analysis_velocity_world_mps"][axis]
                    misses += not row["current_velocity"][0] <= actual <= row["current_velocity"][1]
                    endpoint = reference["velocity_world_mps"][axis]
                    endpoint_misses += not row["endpoint"][0] <= endpoint <= row["endpoint"][1]
    if not results:
        raise ValueError("no available windows")
    costs.sort()
    maxima = lambda name: max(row[name][1]-row[name][0] for result in results for row in result["results"])
    original = max(x[1]-x[0] for result in results for x in result["original_current"])
    print(json.dumps({"schema_version": 1, "kind": "E8_shared_exposure_LP_diagnostic_not_qualification",
                      "fixture_sha256": checksum, "truth_sha256": truth_sha, "window_exposures": args.window,
                      "geometry_counterfactual": h.get("geometry_counterfactual", "none"),
                      "geometry_counterfactual_policy_sha256": h.get("geometry_counterfactual_policy_sha256"),
                      "original_model_bound": h.get("geometry_counterfactual", "none") == "none",
                      "guaranteed_upper_bound_on_shared_parameter_solver_gain": False,
                      "frames": len(frames), "available_windows": len(results), "unavailable": unavailable,
                      "warmup_frames_omitted": 1,
                      "scored_references": references, "current_velocity_component_reference_misses": misses,
                      "endpoint_velocity_component_reference_misses": endpoint_misses,
                      "max_current_velocity_full_width_mps": maxima("current_velocity"),
                      "max_original_current_velocity_full_width_mps_same_queries": original,
                      "max_endpoint_full_width_mps": maxima("endpoint"), "solver_version": results[0]["solver_version"],
                      "all_build_and_4_optimizations_p99_us": costs[int(.99*(len(costs)-1))],
                      "all_build_and_4_optimizations_total_us": math.fsum(costs),
                      "max_variables": max(x["variables"] for x in results), "max_constraints": max(x["constraints"] for x in results),
                      "max_numerically_tiny_terms_enclosed_not_silently_dropped": max(x["enclosed_tiny_terms"] for x in results),
                      "max_checked_primal_violation": max(row[key]["max_checked_primal_violation"] for result in results for row in result["results"] for key in ("min_info", "max_info")),
                      "shared_calibration_variables_explicit": False, "floating_point_dual_bounds_certified": False,
                      "stored_LP_extrema_exact_rational_Lagrangian_certified": True,
                      "LP_assembly_interval_operations_directed_rational": True,
                      "max_certificate_gap_from_numerical_primal": max(row[key]["certificate_gap_from_numerical_primal"] for result in results for row in result["results"] for key in ("min_info", "max_info")),
                      "same_model_cold_numerical_restarts": sum(row[key]["same_model_cold_numerical_restart"] for result in results for row in result["results"] for key in ("min_info", "max_info")),
                      "continuous_time_nonlinear_feasibility_proved": False, "fed_back_to_observer": False,
                      "qualification_admitted": False, "physical_operations": False}, allow_nan=False, sort_keys=True))


if __name__ == "__main__":
    main()

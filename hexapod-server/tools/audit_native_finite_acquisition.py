#!/usr/bin/env python3
"""Join explicit response declarations to W2 sources, offline only.

The original smooth-source packet contract is NOT changed or admitted here.
Sensor-axis boxcar means cannot be rotated at a single time to recover a
world-frame force integral when orientation and force are correlated.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path

import native_acquisition_contract as ac
import check_native_paired_source as independent
import pair_native_dynamics_packets as generator


def transport(window, exposures, geometry):
    """Numerical nonlinear transport consistency; not a rigorous certificate."""
    rows = []
    mount = independent.rotation(geometry["body_from_imu_wxyz"])
    for row in exposures:
        start, end = row["start_us"], row["end_us"]
        dt = (end-start)*1e-6
        _, r0, vb0, om0 = independent.state(window, start)
        _, r1, vb1, om1 = independent.state(window, end)
        v0, v1 = independent.mv(r0, vb0), independent.mv(r1, vb1)
        lever0 = independent.mv(r0, independent.w.cross(om0, geometry["imu_origin_body_m"]))
        lever1 = independent.mv(r1, independent.w.cross(om1, geometry["imu_origin_body_m"]))
        gravity = [0, 0, -geometry["gravity_mps2"]*dt]
        sensor_integral = independent.add(row["regular_specific_force_integral_sensor_mps"],
                                           row["boundary_specific_force_integral_sensor_mps"])
        naive = independent.mv(r1, independent.mv(mount, sensor_integral))
        # Independently integrate rotating force, including all jumps. Different
        # quadrature than the source's closed-form regular-force calculation.
        world = [0.]*3
        cursor = start
        while cursor < end:
            right = min(end, (cursor//window[0]["dt_us"]+1)*window[0]["dt_us"])
            for k in range(12):
                center = cursor+(k+.5)*(right-cursor)/12
                half = (right-cursor)/24
                for sign in (-1, 1):
                    t = center+sign*half/math.sqrt(3)
                    f, _, _, _, _, rotation, _ = independent.sensor_values(window, t, geometry)
                    world = independent.add(world, independent.times(
                        independent.mv(rotation, independent.mv(mount, f)), half*1e-6))
            cursor = right
        for i, transition in enumerate(window[1:-1]):
            t = i*window[0]["dt_us"]
            if not start <= t < end: continue
            dv = independent.mv(independent.C, independent.sub(transition["v_next"][:3], transition["v"][:3]))
            dom = independent.times(independent.mv(independent.C,
                                     independent.sub(transition["v_next"][3:6], transition["v"][3:6])), -1)
            body_impulse = independent.add(dv, independent.w.cross(dom, geometry["imu_origin_body_m"]))
            rotation = independent.state(window, t, left=False)[1]
            world = independent.add(world, independent.mv(rotation, body_impulse))
        delta = independent.sub(v1, v0)
        recovered = independent.add(independent.add(world, gravity), independent.sub(lever0, lever1))
        naive_recovered = independent.add(independent.add(naive, gravity), independent.sub(lever0, lever1))
        rows.append({"start_us": start, "end_us": end,
                     "nonlinear_transport_residual_mps": independent.w.distance(delta, recovered),
                     "world_integral_check_residual_mps": independent.w.distance(world, row["world_specific_force_integral_mps"]),
                     "rotate_mean_at_endpoint_error_mps": independent.w.distance(delta, naive_recovered),
                     "lever_velocity_change_mps": independent.w.distance(lever0, lever1)})
    ac.need(rows and max(r["nonlinear_transport_residual_mps"] for r in rows) < 1e-8,
            "nonlinear force/rotation/lever transport failed")
    return {"rows": rows, "quadrature_error_certified": False,
            "max_nonlinear_transport_residual_mps": max(r["nonlinear_transport_residual_mps"] for r in rows),
            "max_rotate_mean_at_endpoint_error_mps": max(r["rotate_mean_at_endpoint_error_mps"] for r in rows),
            "max_lever_velocity_change_mps": max(r["lever_velocity_change_mps"] for r in rows)}


def audit(window, packets, exposures, references, contract, source_sha, exposure_sha):
    check = independent.audit(window, packets, exposures, references, contract)
    source = generator.Source(window, packets[0]["geometry"])
    packet_rows = [r for r in packets[1:-1] if r["role"] == "imu_raw"]
    acquisitions = [{key: row[key] for key in ("sequence", "earliest_end_us", "latest_end_us", "arrival_us")}
                    for row in packet_rows]
    declarations = {"point": ac.declaration(source_sha, acquisitions),
                    "uniform_mean": ac.declaration(exposure_sha, acquisitions, "uniform"),
                    "uniform_integral": ac.declaration(exposure_sha, acquisitions, "uniform", "integral"),
                    "unknown": ac.declaration(source_sha, acquisitions, "unknown_response")}
    values = {name: ac.evaluate(value, source, 1000000) for name, value in declarations.items()}
    worst = 0.
    for i, (packet, exposure) in enumerate(zip(packet_rows, exposures[1:-1])):
        expected = exposure["mean_specific_force_sensor_mps2"]+exposure["mean_gyro_sensor_radps"]
        ac.need(len(packet_rows) == len(exposures)-2, "different point/exposure streams")
        for name, target in (("point", packet["values"]), ("uniform_mean", expected),
                             ("uniform_integral", [x*.005 for x in expected])):
            candidate = values[name]["evaluations"][i]["alternatives"][0]["values"]
            residual = max(abs(x-y) for x, y in zip(candidate, target))
            ac.need(residual < 1e-10, "source declaration/payload mismatch")
            worst = max(worst, residual)
    ac.need(values["unknown"]["evaluations"] is None, "unknown response coerced to point or uniform")
    mixed = copy.deepcopy(declarations["point"])
    other = copy.deepcopy(declarations["uniform_mean"]["responses"][0]);other["id"] = "boxcar-alternative"
    mixed["responses"].append(other)
    all_responses = ac.evaluate(mixed, source, 1000000)
    ac.need(all(len(r["alternatives"]) == 2 for r in all_responses["evaluations"]), "kernel alternative lost")
    # A family is a hypothetical source response, not a claim that two
    # different observed values belong to the same packet. Keep it unselected.
    declarations["point_or_uniform_hypothesis"] = mixed
    return declarations, {"kind": "finite_acquisition_source_bridge_not_native_admission", "schema_version": 1,
        "acquisitions": len(acquisitions), "paired_source_check": check,
        "worst_declared_payload_residual": worst,
        "unknown_response": values["unknown"], "point_and_uniform_both_retained": True,
        "nonlinear_transport": transport(window, exposures[1:-1], packets[0]["geometry"]),
        "old_native_source_contract_changed": False, "original_retained_packet_witness": False,
        "native_profile_admitted": False, "control_admission": False, "physical_operations": False}


def self_test():
    ac.self_test()
    records, geometry = generator.fixture(True)
    source = generator.Source(records, geometry)
    acquisition = [{"sequence": 1, "earliest_end_us": 1020000, "latest_end_us": 1020000, "arrival_us": 1022000}]
    point = ac.evaluate(ac.declaration("a"*64, acquisition), source, 1000000)
    mean = ac.evaluate(ac.declaration("a"*64, acquisition, "uniform"), source, 1000000)
    ac.need(point["evaluations"][0]["alternatives"][0]["values"][2] > 9 and
            abs(mean["evaluations"][0]["alternatives"][0]["values"][2]) < 1e-12,
            "point/average semantics silently interchanged")
    # A mixed family and overlapping windows are evaluated without counting
    # duplicate boundary impulses twice within one exposure or claiming iid.
    for duration in (5000, 10000, 20000):
        value = ac.declaration("a"*64, acquisition, "uniform")
        value["responses"][0]["duration_us"] = duration
        result = ac.evaluate(value, source, 1000000)
        ac.need(abs(result["evaluations"][0]["alternatives"][0]["values"][2]) < 1e-12,
                "window split lost/doubled gravity impulse")
    bad = ac.declaration("a"*64, acquisition, "uniform")
    bad["responses"][0]["duration_us"] = 40000
    try: ac.evaluate(bad, source, 1000000)
    except ValueError: pass
    else: raise ValueError("missing acquisition history extrapolated")
    return {"kind": "finite_acquisition_source_bridge_self_test_not_admission",
            "freefall_point_vs_average_and_overlaps_checked": True,
            "missing_history_refused": True, "control_admission": False, "physical_operations": False}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    for name in ("window", "packets", "exposures", "reference", "contract", "manifest", "output-dir"):
        parser.add_argument("--"+name, type=Path)
    args = parser.parse_args()
    if args.self_test: return self_test()
    paths = [getattr(args, name) for name in ("window", "packets", "exposures", "reference", "contract")]
    ac.need(all(paths) and args.manifest and args.output_dir, "all pinned inputs and NEW output directory required")
    manifest_raw = args.manifest.read_bytes();manifest = ac.load(manifest_raw)
    raw = [p.read_bytes() for p in paths]
    sha = lambda value: hashlib.sha256(value).hexdigest()
    ac.need(all(manifest.get(str(p.resolve())) == sha(data) for p, data in zip(paths, raw)), "input checksum mismatch")
    ac.need(not args.output_dir.exists(), "refusing to overwrite evidence directory")
    scripts = [Path(__file__), Path(ac.__file__), Path(independent.__file__), Path(generator.__file__), Path(independent.w.__file__)]
    before = {str(p.resolve()): sha(p.read_bytes()) for p in scripts}
    window, packets, exposures, references = [independent.w.load(data) for data in raw[:4]]
    ac.need(all(records[0]["source_window_sha256"] == sha(raw[0]) and
                records[0]["contract_sha256"] == sha(raw[4])
                for records in (packets, exposures, references)), "crossed source/header binding")
    declarations, result = audit(window, packets, exposures, references, ac.load(raw[4]), sha(raw[1]), sha(raw[2]))
    ac.need(all(data == p.read_bytes() for p, data in zip(paths, raw)) and args.manifest.read_bytes() == manifest_raw,
            "input changed during audit")
    ac.need(before == {str(p.resolve()): sha(p.read_bytes()) for p in scripts}, "implementation changed during audit")
    result["source_and_input_sha256"] = dict(before, **{str(p.resolve()): sha(data) for p, data in zip(paths, raw)})
    result["input_manifest_sha256"] = sha(manifest_raw)
    args.output_dir.mkdir()
    outputs = {}
    for name, declaration in declarations.items():
        destination = args.output_dir/(name+"-contract.json")
        with destination.open("x") as output: output.write(json.dumps(declaration, allow_nan=False)+"\n")
        outputs[name] = {"path": str(destination.resolve()), "sha256": sha(destination.read_bytes())}
    result["output_declarations"] = outputs
    with (args.output_dir/"report.json").open("x") as output:
        output.write(json.dumps(result, allow_nan=False)+"\n")
    return result


if __name__ == "__main__":
    print(json.dumps(main(), allow_nan=False))

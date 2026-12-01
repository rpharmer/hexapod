"""Independent original-input/limit binding for offline witness checks."""
import hashlib
from fractions import Fraction as F
from pathlib import Path
import native_acquisition_contract as ac

ROOT=Path(__file__).resolve().parents[3]
sha=lambda data:hashlib.sha256(data).hexdigest()


def guards(report):
    for name,digest in report["source_and_input_sha256"].items():
        path=Path(name)
        if not path.is_absolute():
            ac.need(name.startswith("build-tests/"),"unsupported relative parent guard")
            path=ROOT/"hexapod-server"/path
        ac.need(sha(path.read_bytes())==digest,"stale original evidence/source: "+name)


def expected_configuration(paths,sequence,axis):
    objects={name:ac.load(path.read_bytes()) for name,path in paths.items()
             if name not in ("packets","trace","graph")}
    witness,parent,motion,closure,policy=(objects[name] for name in ("witness","parent","motion","closure","policy"))
    position=objects["position"]
    guards(witness);guards(parent)
    graph=[ac.load(line) for line in paths["graph"].read_bytes().splitlines()]
    header=graph[0];source_sha=sha(paths["trace"].read_bytes());packet_sha=sha(paths["packets"].read_bytes())
    ac.need(header["source_trace_sha256"]==witness["source_trace_sha256"]==motion["source_trace_sha256"]==source_sha
            and header["packets_sha256"]==witness["packets_sha256"]==packet_sha
            and header["motion_proof_sha256"]==sha(paths["motion"].read_bytes())
            and header["position_proof_sha256"]==sha(paths["position"].read_bytes())
            and witness["closure_sha256"]==sha(paths["closure"].read_bytes()),"crossed original witness context")
    ac.need(witness["kind"]=="original_history_constant_translation_witness_not_qualification"
            and closure["full_packet_motion_contract_certified"] is True
            and motion["exact_reference_coefficients_enclosed_directly"] is True
            and graph[-1]["kind"]=="E16_complete","unsupported original proof scope")
    for record in (witness,motion,closure):
        ac.need(record["control_admission"] is False and record["physical_operations"] is False,"parent authority changed")
    frames={row["sequence"]:row for row in graph[1:-1]}
    ac.need(sequence in frames and sequence-1 in frames and axis in (0,1),"unsupported original query")
    frame,previous=frames[sequence],frames[sequence-1]
    end,query,start=frame["latest_end_us"],frame["evaluated_us"],previous["nodes"][0]["time_us"]
    ac.need(end-start==40000 and query-end==2000 and previous["latest_end_us"]==frame["nodes"][0]["time_us"],
            "changed acquisition/query support")
    body_cap=max(abs(v) for edge in frame["edges"]+previous["edges"] for box in edge["body_a"] for v in box)
    ac.need(position["source_trace_sha256"]==source_sha and position["position_arithmetic_enclosure_verified"] is True
            and position["coefficient_formation_verified"] is True and position["control_admission"] is False
            and position["physical_operations"] is False,"missing original component-acceleration proof")
    ac.need(F(position["planar_evaluated_acceleration_mps2"])+F(closure["numerical_residual_norm_bounds"]["acceleration"])<=F(body_cap),
            "unchanged source acceleration not proved inside original component cap")
    ac.need(all(box==[-body_cap,body_cap] for edge in frame["edges"]+previous["edges"] for box in edge["body_a"]),
            "unsupported varying body component limit")
    rates=motion["continuous_reference_bounds"];model=parent["projection"]["lift_model"]
    limits={"point_force":policy["force_base_error_mps2"],"point_gyro":policy["gyro_base_error_radps"],
        "point_angle":policy["attitude_base_error_rad"]-closure["numerical_plus_time_residual_norm_bounds"]["attitude_angle_rad"],
        "point_range":policy["range_base_error_m"],"flow":min(policy["flow_integral_error_rad"]),
        "earlier_flow":min(closure["flow_quadrature"]["remaining_budget_after_numerics_rad"]),
        "body_acceleration":body_cap,"angular_speed":model["attitude_rate_radps"],
        "angular_acceleration":frame["angular_acceleration_bound_radps2"],"angular_jerk":rates["angular_jerk_radps3"],
        "force_rate":rates["force_rate_mps3"],"range_rate":rates["range_rate_mps"],
        "force_norm":parent["force_norm_bound_mps2"],"source_height_lo":closure["reference_height_enclosure_m"][0]}
    return {"kind":"configure","start_us":start,"end_us":end,"query_us":query,"world_axis":1-axis,
            "step_us":250,"limits":limits}


def require_same_configuration(config,expected):
    ac.need(config==expected,"search configuration differs from unchanged original limits/context")


def validate_report(report):
    ac.need(report["kind"]=="original_history_angular_translation_numerical_search_not_admission"
            and report["native_profile_admitted"] is False and report["control_admission"] is False
            and report["physical_operations"] is False and report["original_history_downsampled"] is False
            and report["original_error_or_motion_bounds_changed"] is False,"unsupported search scope/authority")
    names=("witness","graph","parent","motion","closure","policy","packets","trace","position")
    ac.need(set(report["input_paths"])==set(names),"missing/unknown original input")
    paths={name:Path(report["input_paths"][name]) for name in names}
    guards(report)
    for path in paths.values():
        ac.need(report["source_and_input_sha256"].get(str(path.resolve()))==sha(path.read_bytes()),"unpinned original input")
    expected=expected_configuration(paths,report["sequence"],report["axis"])
    require_same_configuration(report["configuration"],expected)
    return paths

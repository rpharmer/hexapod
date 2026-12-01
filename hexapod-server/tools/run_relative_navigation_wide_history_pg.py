#!/usr/bin/env python3
"""Frozen same-stream wide-PGAS checks and an opt-in long cost/mixing diagnostic."""
import argparse
import concurrent.futures
import copy
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import run_relative_navigation_full_history_pg as core
import run_relative_navigation_chronological_pg as compare
import run_relative_navigation_full_history_pg_screen as streams

NAMES = ["px", "py", "vx", "vy", "flow_bias_x", "flow_bias_y", "relative_yaw", "gyro_error_x", "gyro_error_y", "gyro_error_z", "height_error", "roll_error", "pitch_error", "gain_x", "gain_y"]
TARGET = "original_Gaussian_input_prior_and_all_original_revisable_labels_with_original_domain_indicator"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def validate_bridge_move(b,steps):
    assert type(b["begin_frame"]) is int and 1 <= b["begin_frame"] <= steps-3
    assert b["end_frame"] == b["begin_frame"]+3 and b["begin_coordinate"] == 2*b["begin_frame"]
    assert type(b["accepted"]) is bool and type(b["outside_domain"]) is bool
    for name in ("before_coefficients", "proposed_coefficients"):
        assert len(b[name]) == 4 and all(math.isfinite(v) for v in b[name])
    assert math.isfinite(b["old_log_likelihood"])
    if b["outside_domain"]:
        assert not b["accepted"] and b["proposed_log_likelihood"] is None and b["log_acceptance"] is None
    else:
        assert math.isfinite(b["proposed_log_likelihood"])
        core.close(b["log_acceptance"], min(0., b["proposed_log_likelihood"]-b["old_log_likelihood"]))
    jump = math.fsum((x-y)**2 for x,y in zip(b["proposed_coefficients"], b["before_coefficients"]))
    core.close(b["proposed_squared_jump"], jump)
    core.close(b["accepted_squared_jump"], jump if b["accepted"] else 0.)


def validate_joint_root_rows(raw):
    assert raw.get("joint_root",False) is True
    for c,chain in enumerate(raw["traces"]):
        previous=raw["chain_audit"][c]["initial_model"];evaluations=0;changes=0
        for row in chain["rows"]:
            a=row["joint_root_audit"];roots=a["proposed_root_models"]
            assert a["reference_model"]==previous and len(roots)==raw["particles"] and roots[0]==previous
            assert all(type(n) is int and 0<=n<6 for n in roots)
            assert a["selected_path_model_before_bridge_and_terminal_Gibbs"] in roots
            counts=a["future_evaluations_by_model"]
            assert len(counts)==6 and all(type(v) is int and v>=0 for v in counts)
            assert all(not counts[n] or n in roots for n in range(6))
            total=sum(counts);cross=a["cross_model_future_evaluations"];changed=a["cross_model_ancestor_changes"]
            assert type(cross) is int and 0<=cross<=total
            assert type(changed) is int and 0<=changed<=min(cross,raw["steps"]//2-1)
            evaluations+=total;changes+=changed;previous=row["model"]
        assert evaluations==raw["chain_audit"][c]["full_future_ancestor_evaluations"]
        assert changes<=raw["chain_audit"][c]["reference_ancestor_changes"]


def validate_wide(raw, context, long_context, mh_ancestor=False, innovation_bridge=False, bridge_sweep=False,joint_root=False):
    assert raw["computed"] is True and raw["case"] == "full_history_particle_gibbs_original_law" and raw["target"] == TARGET
    for flag in ("wide_history", "incremental_prefix", "chronological_likelihood"):
        assert raw[flag] is True
    for flag in ("historical_PF_normalizers_reused", "reference_qualified", "mixing_qualified", "confidence_qualified", "control_qualified", "deadline_qualified", "held_out_opened", "production_connected"):
        assert raw[flag] is False
    steps = context["frames"] if long_context else context["steps"]
    assert raw["steps"] == steps and raw["seed"] == context["truth_seed" if long_context else "seed"]
    assert raw["context_fingerprint_basis"] == ("1469598103934665603" if long_context else "14695981039346656037")
    canonical = raw["canonical_stimulus_fnv1a64"]
    assert type(canonical) is str and str(int(canonical)) == canonical and 0 <= int(canonical) < 1 << 64
    if not long_context:
        assert canonical == raw["stimulus_fnv1a64"]
    missing = context["profile"] in ("missing", "stochastic_drift_gaps")
    assert raw["profile"] == ("missing" if missing else "drift")
    expected_ids = [i for i in range(1, steps+1) if not (missing and 7 <= i <= 12)]
    assert raw["packet_ids"] == expected_ids
    assert raw["input_innovation_blocks"] == [dict(frame=i, begin=2*i, end=2*i+2) for i in range(steps+1)]
    assert raw["label_encoding"] == ("complete_boolean_array" if len(expected_ids) > 64 else "decimal_uint64_with_complete_array")
    if long_context:
        assert steps == 512 and context["case"] == "rbpf_long_history_computational_repeats_v1"
        assert context["held_out_opened"] is False and context["production_connected"] is False
        assert int(raw["stimulus_fnv1a64"]) == context["fixture_fnv64"]
        assert raw["input_context_kind"] == "previous_open_RBPF_history_not_reference_target"
        for key in ("maximum_mean_difference_over_frozen_reference_SD", "maximum_truth_CDF_difference", "unchanged_short_point_screen_pass"):
            assert raw[key] is None, "long context is not a qualified posterior reference"
        truths = context["checkpoints"][-1]["truth"]
    else:
        assert raw["input_context_kind"] == "original_frozen_cold_trace"
        truths = [a["truth"] for a in context["coverage_diagnostic"]["axes"]]
    assert raw["chains"] == len(raw["traces"]) == 4
    assert raw.get("mh_ancestor", False) is mh_ancestor
    assert raw.get("innovation_bridge", False) is innovation_bridge
    assert raw.get("bridge_sweep", False) is bridge_sweep and (not bridge_sweep or innovation_bridge)
    assert raw.get("joint_root",False) is joint_root
    if joint_root:validate_joint_root_rows(raw)
    strategy = "random_offset_full_tiling_original_prior_refresh_full_likelihood_MH" if bridge_sweep else ("uniform_sliding_four_frame_original_prior_refresh_full_likelihood_MH" if innovation_bridge else "disabled")
    assert raw.get("bridge_strategy",strategy) == strategy
    draws, warmup = raw["draws_per_chain"], raw["warmup_per_chain"]
    assert 64 <= draws <= 8192 and 0 <= warmup <= 8192
    retained = []
    if mh_ancestor:
        assert raw["ancestor_sampling"] is True and raw["ancestor_strategy"] == "full_future_uniform_forced_MH1"
        assert len(raw["chain_audit"]) == 4
        for c, audit in enumerate(raw["chain_audit"]):
            proposals = (draws+warmup)*(steps//2-1)
            assert audit["chain"] == c and audit["mh_proposals"] == proposals
            assert 0 <= audit["mh_accepts"] == audit["reference_ancestor_changes"] <= proposals
            assert 0 <= audit["mh_zero_weight_proposals"] <= proposals
            assert 0 <= audit["mh_outside_domain_proposals"] <= proposals-audit["mh_zero_weight_proposals"]
            assert audit["full_future_ancestor_evaluations"] == 2*proposals-audit["mh_zero_weight_proposals"]
    for c, chain in enumerate(raw["traces"]):
        assert chain["chain"] == c and len(chain["rows"]) == warmup+draws
        bridge_accepts = bridge_domains = bridge_proposals = 0
        for i, row in enumerate(chain["rows"]):
            assert row["iteration"] == i and row["retained"] is (i >= warmup)
            assert type(row["model"]) is int and 0 <= row["model"] < 6
            assert len(row["input_innovations"]) == 2*(steps+1) and all(type(v) in (int, float) and math.isfinite(v) for v in row["input_innovations"])
            values = row["all_raw_fault_labels"]
            assert len(values) == len(expected_ids) and all(type(v) is bool for v in values)
            if len(expected_ids) > 64:
                assert row["labels"] == values and all(type(v) is bool for v in row["labels"])
            else:
                assert isinstance(row["labels"], str) and str(int(row["labels"])) == row["labels"]
                bits = int(row["labels"])
                assert 0 <= bits < 1 << len(values) and all(bool(bits >> j & 1) == v for j, v in enumerate(values))
            assert len(row["mean"]) == 15 and all(math.isfinite(v) for v in row["mean"]) and math.isfinite(row["log_likelihood"])
            assert len(row["model_probability"]) == 6 and all(0 <= p <= 1+1e-12 for p in row["model_probability"])
            core.close(math.fsum(row["model_probability"]), 1)
            cov = row["motion_covariance"]
            assert len(cov) == 6 and all(len(r) == 6 for r in cov)
            for j in range(6):
                assert cov[j][j] >= 0
                for k in range(6):
                    assert math.isfinite(cov[j][k]);core.close(cov[j][k], cov[k][j])
            if innovation_bridge:
                moves = row["innovation_bridge_sweep_moves"] if bridge_sweep else [row["innovation_bridge_move"]]
                if bridge_sweep:
                    offset = row["innovation_bridge_sweep_offset"]
                    assert type(offset) is int and 0 <= offset < min(4,steps-3)
                    assert [b["begin_frame"] for b in moves] == list(range(1+offset,steps-2,4))
                    assert row["bridge_prefix_frames"] == moves[-1]["begin_frame"]-1
                    assert row["bridge_future_frames"] == sum(steps-b["begin_frame"]+1 for b in moves)
                for j,b in enumerate(moves):
                    validate_bridge_move(b,steps)
                    if j:
                        previous = moves[j-1]
                        core.close(b["old_log_likelihood"],previous["proposed_log_likelihood"] if previous["accepted"] else previous["old_log_likelihood"])
                    bridge_proposals += 1;bridge_accepts += b["accepted"];bridge_domains += b["outside_domain"]
            if i >= warmup:
                retained.append(row)
        if innovation_bridge:
            audit = raw["chain_audit"][c]
            assert audit["bridge_proposals"] == audit["bridge_likelihood_calls"] == bridge_proposals
            assert bridge_sweep or bridge_proposals == warmup+draws
            assert audit["bridge_accepts"] == bridge_accepts and audit["bridge_domain_zeros"] == bridge_domains
    total = 4*draws
    assert len(retained) == total and len(raw["mean"]) == len(raw["covariance"]) == 15
    means = [math.fsum(r["mean"][i] for r in retained)/total for i in range(15)]
    covariance = [[math.fsum((r["mean"][i]-means[i])*(r["mean"][j]-means[j]) +
                             (r["motion_covariance"][i][j] if i < 6 and j < 6 else 0.) for r in retained)/total for j in range(15)] for i in range(15)]
    for i in range(15):
        core.close(raw["mean"][i], means[i]);assert len(raw["covariance"][i]) == 15
        for j in range(15):
            core.close(raw["covariance"][i][j], covariance[i][j])
    assert len(raw["node_probability"]) == 6 and len(raw["label_probability"]) == len(expected_ids)
    for n in range(6):
        core.close(raw["node_probability"][n], sum(r["model"] == n for r in retained)/total)
    for j in range(len(expected_ids)):
        core.close(raw["label_probability"][j], sum(r["all_raw_fault_labels"][j] for r in retained)/total)
    assert len(raw["axes"]) == 15
    for i, axis in enumerate(raw["axes"]):
        assert axis["axis"] == NAMES[i] and axis["truth"] == truths[i]
        core.close(axis["mean"], means[i]);core.close(axis["variance"], covariance[i][i])
        for inclusive, key in ((False, "cdf_left_at_truth"), (True, "cdf_at_truth")):
            def probability(row):
                mean = row["mean"][i];variance = row["motion_covariance"][i][i] if i < 6 else 0.
                return .5*math.erfc((mean-truths[i])/math.sqrt(2*variance)) if variance > 0 else float(mean <= truths[i] if inclusive else mean < truths[i])
            core.close(axis[key], math.fsum(probability(row) for row in retained)/total)
    extra = core.validate_result(raw, context, ancestor_sampling=True) if not long_context else {}
    return dict(retained_rows_reconstructed=total, complete_labels_per_row=len(expected_ids), full_covariance_checked=True,
                both_CDF_limits_checked=True, long_reference_qualified=False, **{k: v for k, v in extra.items() if k != "retained_rows_reconstructed" and k not in ("full_covariance_checked", "both_CDF_limits_checked")})


def self_test():
    context = dict(frames=512, truth_seed=1, profile="stochastic_drift", case="rbpf_long_history_computational_repeats_v1", fixture_fnv64=0,
                   held_out_opened=False, production_connected=False, checkpoints=[dict(truth=[0.]*15)])
    raw = dict(computed=True, case="full_history_particle_gibbs_original_law", target=TARGET, steps=512, seed=1, profile="drift", stimulus_fnv1a64="0",
               context_fingerprint_basis="1469598103934665603",canonical_stimulus_fnv1a64="1",
               packet_ids=list(range(1, 513)), input_innovation_blocks=[dict(frame=i, begin=2*i, end=2*i+2) for i in range(513)],
               label_encoding="complete_boolean_array", input_context_kind="previous_open_RBPF_history_not_reference_target",
               maximum_mean_difference_over_frozen_reference_SD=None, maximum_truth_CDF_difference=None, unchanged_short_point_screen_pass=None,
               chains=4, draws_per_chain=64, warmup_per_chain=1, mean=[0.]*15, covariance=[[0.]*15 for _ in range(15)],
               node_probability=[.25, 0., .25, .25, 0., .25], label_probability=[0.]*511+[.5], traces=[],
               axes=[dict(axis=name, truth=0., mean=0., variance=0., cdf_left_at_truth=0., cdf_at_truth=1.) for name in NAMES])
    for flag in ("wide_history", "incremental_prefix", "chronological_likelihood"):
        raw[flag] = True
    for flag in ("historical_PF_normalizers_reused", "reference_qualified", "mixing_qualified", "confidence_qualified", "control_qualified", "deadline_qualified", "held_out_opened", "production_connected"):
        raw[flag] = False
    for c, n in enumerate((0, 2, 3, 5)):
        rows = []
        for i in range(65):
            values = [False]*511+[bool(c % 2)]
            rows.append(dict(iteration=i, retained=i >= 1, model=n, input_innovations=[0.]*1026, labels=values,
                             all_raw_fault_labels=values, mean=[0.]*15, motion_covariance=[[0.]*6 for _ in range(6)],
                             log_likelihood=0., model_probability=[float(j == n) for j in range(6)]))
        raw["traces"].append(dict(chain=c, rows=rows))
    assert validate_wide(raw, context, True)["complete_labels_per_row"] == 512
    controls = [lambda r: r["traces"][0]["rows"][-1]["all_raw_fault_labels"].pop(),
                lambda r: r["input_innovation_blocks"].pop(), lambda r: r["label_probability"].__setitem__(511, 0.),
                lambda r: r["mean"].__setitem__(0, .1), lambda r: r.__setitem__("unchanged_short_point_screen_pass", True),
                lambda r: r.__setitem__("control_qualified", True),lambda r: r.__setitem__("context_fingerprint_basis", "14695981039346656037")]
    for corrupt in controls:
        candidate = copy.deepcopy(raw);corrupt(candidate)
        try:
            validate_wide(candidate, context, True)
        except (AssertionError, IndexError):
            continue
        raise AssertionError("corrupt wide export accepted")
    mh = copy.deepcopy(raw);mh.update(mh_ancestor=True, ancestor_sampling=True, ancestor_strategy="full_future_uniform_forced_MH1")
    mh["chain_audit"] = [dict(chain=c, mh_proposals=65*255, mh_accepts=0, reference_ancestor_changes=0, mh_zero_weight_proposals=0,
                              mh_outside_domain_proposals=0, full_future_ancestor_evaluations=2*65*255) for c in range(4)]
    assert validate_wide(mh, context, True, True)["complete_labels_per_row"] == 512
    mh["chain_audit"][0]["mh_proposals"] += 1
    try:
        validate_wide(mh, context, True, True)
    except AssertionError:
        pass
    else:
        raise AssertionError("corrupt MH work counters accepted")
    bridge = copy.deepcopy(raw);bridge["innovation_bridge"] = True
    bridge["chain_audit"] = [dict(bridge_proposals=65, bridge_accepts=65, bridge_domain_zeros=0, bridge_likelihood_calls=65) for _ in range(4)]
    for chain in bridge["traces"]:
        for row in chain["rows"]:
            row["innovation_bridge_move"] = dict(begin_frame=1, end_frame=4, begin_coordinate=2,
                before_coefficients=[0.]*4, proposed_coefficients=[1.]*4, accepted=True, outside_domain=False,
                old_log_likelihood=0., proposed_log_likelihood=-1., log_acceptance=-1., proposed_squared_jump=4., accepted_squared_jump=4.)
    assert validate_wide(bridge, context, True, False, True)["complete_labels_per_row"] == 512
    for corrupt in (lambda r:r["traces"][0]["rows"][0]["innovation_bridge_move"].__setitem__("begin_frame",0),
                    lambda r:r["chain_audit"][0].__setitem__("bridge_accepts",64),
                    lambda r:r["traces"][0]["rows"][0]["innovation_bridge_move"].__setitem__("log_acceptance",0.),
                    lambda r:r["traces"][0]["rows"][0]["innovation_bridge_move"].__setitem__("proposed_squared_jump",5.)):
        candidate = copy.deepcopy(bridge);corrupt(candidate)
        try:
            validate_wide(candidate, context, True, False, True)
        except AssertionError:
            continue
        raise AssertionError("corrupt bridge diagnostics accepted")
    seeds = {f"sample:{key}:c{c}": streams.role(mh_root(key), c) for key, _, _ in streams.keys() for c in range(4)}
    assert streams.separation(seeds)["sampler_sampler"]["gap"] > 1 << 32
    seeds = {f"sample:{key}:c{c}": streams.role(bridge_root(key), c) for key, _, _ in streams.keys() for c in range(4)}
    assert streams.separation(seeds)["sampler_sampler"]["gap"] > 1 << 32
    sweep = copy.deepcopy(bridge);sweep["bridge_sweep"] = True
    moves = []
    for j,first in enumerate(range(1,510,4)):
        m=copy.deepcopy(bridge["traces"][0]["rows"][0]["innovation_bridge_move"])
        m.update(begin_frame=first,end_frame=first+3,begin_coordinate=2*first,old_log_likelihood=-float(j),proposed_log_likelihood=-float(j+1));moves.append(m)
    for chain in sweep["traces"]:
        for row in chain["rows"]:
            del row["innovation_bridge_move"]
            row.update(innovation_bridge_sweep_moves=moves,innovation_bridge_sweep_offset=0,bridge_prefix_frames=508,
                bridge_future_frames=sum(512-m["begin_frame"]+1 for m in moves))
    for audit in sweep["chain_audit"]:
        audit.update(bridge_proposals=65*128,bridge_accepts=65*128,bridge_likelihood_calls=65*128)
    assert validate_wide(sweep,context,True,False,True,True)["complete_labels_per_row"]==512
    for corrupt in (lambda r:r["traces"][0]["rows"][0]["innovation_bridge_sweep_moves"].pop(),
                    lambda r:r["traces"][0]["rows"][0]["innovation_bridge_sweep_moves"][1].__setitem__("old_log_likelihood",0.),
                    lambda r:r["traces"][0]["rows"][0].__setitem__("bridge_prefix_frames",512),
                    lambda r:r["chain_audit"][0].__setitem__("bridge_proposals",65)):
        candidate=copy.deepcopy(sweep);corrupt(candidate)
        try:
            validate_wide(candidate,context,True,False,True,True)
        except AssertionError:
            continue
        raise AssertionError("corrupt sweep schedule/current-likelihood audit accepted")
    seeds={f"sample:{key}:c{c}":streams.role(sweep_root(key),c) for key,_,_ in streams.keys() for c in range(4)}
    assert streams.separation(seeds)["sampler_sampler"]["gap"]>1<<32
    print(json.dumps(dict(passed=True, controls=23, sampling_performed=False)))


def mh_root(key):
    return int.from_bytes(hashlib.sha256(f"hexapod-wide-mh-as-short-v1:20261021:{key}".encode()).digest()[:8], "little")


def bridge_root(key):
    return int.from_bytes(hashlib.sha256(f"hexapod-wide-innovation-bridge-short-v1:20261021:{key}".encode()).digest()[:8], "little")


def sweep_root(key):
    return int.from_bytes(hashlib.sha256(f"hexapod-wide-innovation-bridge-sweep-short-v1:20261021:{key}".encode()).digest()[:8], "little")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--build-dir", type=Path);p.add_argument("--baseline-dir", type=Path);p.add_argument("--output-dir", type=Path)
    p.add_argument("--history-context", type=Path);p.add_argument("--short-screen-dir", type=Path)
    p.add_argument("--mh-ancestor", action="store_true");p.add_argument("--default-control-dir", type=Path);p.add_argument("--pilot-dir", type=Path)
    p.add_argument("--innovation-bridge", action="store_true");p.add_argument("--ancestor-control-dir", type=Path)
    p.add_argument("--bridge-sweep", action="store_true");p.add_argument("--bridge-control-dir", type=Path)
    args = p.parse_args()
    if args.self_test:
        assert not any((args.build_dir, args.baseline_dir, args.output_dir, args.history_context, args.short_screen_dir,args.mh_ancestor,args.default_control_dir,args.pilot_dir,args.innovation_bridge,args.ancestor_control_dir,args.bridge_sweep,args.bridge_control_dir));self_test();return
    assert args.build_dir and args.output_dir and bool(args.baseline_dir) != bool(args.history_context)
    build, out = args.build_dir.resolve(), args.output_dir.resolve();record = json.loads((build/"build-record.json").read_text())
    assert record["all_passed"] and record["original_model_source_matches"]
    binary = build/"release/wide-history-pg";assert sha(binary) == next(r["binary_sha256"] for r in record["results"] if r["mode"] == "release")
    if args.bridge_sweep:
        assert args.innovation_bridge and args.bridge_control_dir
        cm = json.loads((args.bridge_control_dir/"manifest.json").read_text());cr=json.loads((args.bridge_control_dir/"report.json").read_text())
        assert cm["innovation_bridge"] and not cm.get("bridge_sweep",False) and cm["binary_sha256"]==sha(binary)
        assert cr["all_completed"] and cr["all_short_point_gates_pass"]
        previous = Path("/var/tmp/hexapod-innovation-bridge-screen-20261021-01" if cr["denominator"]==32 else "/var/tmp/hexapod-innovation-bridge-pilot-20261021-01")
        for r in cm["requests"]:
            assert compare.retention(json.loads((previous/(r["key"]+".stdout")).read_text()),json.loads((args.bridge_control_dir/(r["key"]+".stdout")).read_text()),True)["discrete_paths_exact"]
    else:
        assert not args.bridge_control_dir
    if args.innovation_bridge:
        assert args.mh_ancestor and args.ancestor_control_dir
        # Independently retain the previous MH method too; a default-only
        # comparison would not detect accidental changes in the MH branch.
        cm = json.loads((args.ancestor_control_dir/"manifest.json").read_text())
        cr = json.loads((args.ancestor_control_dir/"report.json").read_text())
        assert cm["mh_ancestor"] and not cm.get("innovation_bridge", False) and cm["binary_sha256"] == sha(binary)
        assert cr["all_completed"] and cr["all_short_point_gates_pass"]
        previous = Path("/var/tmp/hexapod-wide-mh-screen-20261021-01" if cr["denominator"] == 32 else "/var/tmp/hexapod-wide-mh-pilot-20261021-01")
        for r in cm["requests"]:
            assert compare.retention(json.loads((previous/(r["key"]+".stdout")).read_text()),
                                     json.loads((args.ancestor_control_dir/(r["key"]+".stdout")).read_text()),True)["discrete_paths_exact"]
    else:
        assert not args.ancestor_control_dir
    if args.mh_ancestor:
        assert args.default_control_dir
        control = json.loads((args.default_control_dir/"report.json").read_text());control_manifest = json.loads((args.default_control_dir/"manifest.json").read_text())
        assert control["all_completed"] and control["all_short_point_gates_pass"] and control["all_discrete_paths_exact"]
        assert control_manifest["binary_sha256"] == sha(binary) and not control_manifest.get("mh_ancestor", False)
    else:
        assert not args.default_control_dir and not args.pilot_dir
    long_context = args.history_context is not None
    if long_context:
        assert args.short_screen_dir
        screen = json.loads((args.short_screen_dir/"report.json").read_text());manifest = json.loads((args.short_screen_dir/"manifest.json").read_text())
        assert screen["denominator"] == 32 and screen["all_completed"] and screen["all_short_point_gates_pass"]
        assert manifest.get("mh_ancestor", False) is args.mh_ancestor
        assert manifest.get("innovation_bridge", False) is args.innovation_bridge
        assert manifest.get("bridge_sweep", False) is args.bridge_sweep
        assert args.mh_ancestor or screen["all_discrete_paths_exact"]
        assert manifest["binary_sha256"] == sha(binary)
        source = args.history_context.resolve();context = json.loads(source.read_text())
        assert context["profile"] in ("stochastic_drift", "stochastic_drift_gaps") and context["truth_seed"] == 771263
        domain="hexapod-wide-innovation-bridge-sweep-long-cost-pilot-v1" if args.bridge_sweep else ("hexapod-wide-innovation-bridge-long-cost-pilot-v1" if args.innovation_bridge else ("hexapod-wide-mh-as-long-cost-pilot-v1" if args.mh_ancestor else "hexapod-wide-pgas-long-cost-pilot-v1"))
        root = int.from_bytes(hashlib.sha256(f"{domain}:20261021:{context['profile']}".encode()).digest()[:8], "little")
        requests = [dict(key="long-cost-pilot", group="long_cost_diagnostic", source=str(source), source_sha256=sha(source),
                         command=[str(binary), "--history", str(source), "--particles", "4", "--draws", "64", "--warmup", "16", "--root", str(root), "--ancestor-sampling"])]
    else:
        assert not args.short_screen_dir;baseline = args.baseline_dir.resolve();prior = json.loads((baseline/"manifest.json").read_text())
        requests = ([dict(r, baseline=str(baseline/(r["key"]+".stdout"))) for r in prior["requests"]] if "requests" in prior else
                    [dict(key="pilot", group="pilot", source=prior["command"][2], source_sha256=prior["source_sha256"], command=prior["command"], baseline=str(baseline/"pilot.stdout"))])
        for r in requests:
            assert sha(Path(r["source"])) == r["source_sha256"];r["baseline_sha256"] = sha(Path(r["baseline"]))
            r["command"] = [str(binary), *r["command"][1:]]
            if args.mh_ancestor:
                r["command"][r["command"].index("--root")+1] = str((sweep_root if args.bridge_sweep else (bridge_root if args.innovation_bridge else mh_root))(r["key"]))
        if args.mh_ancestor and len(requests)==32:
            assert args.pilot_dir
            pilot=json.loads((args.pilot_dir/"report.json").read_text());pm=json.loads((args.pilot_dir/"manifest.json").read_text())
            assert pilot["denominator"]==1 and pilot["all_completed"] and pilot["all_short_point_gates_pass"] and pm["mh_ancestor"]
            assert pm.get("innovation_bridge",False) is args.innovation_bridge
            assert pm.get("bridge_sweep",False) is args.bridge_sweep
            assert pm["binary_sha256"]==sha(binary)
        elif args.mh_ancestor:
            assert len(requests)==1 and not args.pilot_dir
    reservations={};data_seeds=set()
    for request in requests:
        if args.mh_ancestor:request["command"].append("--mh-ancestor")
        if args.innovation_bridge:request["command"].append("--innovation-bridge")
        if args.bridge_sweep:request["command"].append("--bridge-sweep")
        root=int(request["command"][request["command"].index("--root")+1]);context=json.loads(Path(request["source"]).read_text())
        request["root"] = str(root)
        data_seeds.add(context["truth_seed" if long_context else "seed"])
        for c in range(4):reservations[f"sample:{request['key']}:c{c}"]=streams.role(root,c)
    for seed in data_seeds:
        for mask in (0,0x189235783A672C11,0x47A25F1951296721,0x733A02F99C1421):reservations[f"data:{seed}:{mask}"]=seed^mask
    gaps=streams.separation(reservations)
    assert all(gaps[k]["gap"]>1<<32 for k in ("sampler_sampler","sampler_data")),("stream reservation overlap; do not seed search",gaps)
    for request in requests:
        request["preflight_command"] = [str(binary), "--history" if long_context else "--source", request["source"], "--validate-context"]
    out.mkdir(exist_ok=False)
    for path in (Path(__file__), Path(core.__file__), Path(compare.__file__),Path(streams.__file__)):
        shutil.copyfile(path, out/path.name)
    write(out/"manifest.json", dict(schema_version=1, frozen_before_execution=True, denominator=len(requests), requests=requests,
          binary_sha256=sha(binary), build_record_sha256=sha(build/"build-record.json"), runner_sha256=sha(Path(__file__)),
          validator_sha256=sha(Path(core.__file__)), comparison_sha256=sha(Path(compare.__file__)), long_context=long_context,
          mh_ancestor=args.mh_ancestor,role_reservation_gap=gaps,role_audit_sha256=sha(Path(streams.__file__)),
          innovation_bridge=args.innovation_bridge,
          bridge_sweep=args.bridge_sweep,bridge_control_manifest_sha256=sha(args.bridge_control_dir/"manifest.json") if args.bridge_control_dir else None,
          ancestor_control_manifest_sha256=sha(args.ancestor_control_dir/"manifest.json") if args.ancestor_control_dir else None,
          default_control_manifest_sha256=sha(args.default_control_dir/"manifest.json") if args.default_control_dir else None,
          pilot_manifest_sha256=sha(args.pilot_dir/"manifest.json") if args.pilot_dir else None,
          retries=0, seed_search=False, production_changed=False, held_out_opened=False, deadline_qualified=False))

    def run(r):
        try:
            with (out/(r["key"]+".preflight.stdout")).open("xb") as stdout, (out/(r["key"]+".preflight.stderr")).open("xb") as stderr:
                process = subprocess.run(r["preflight_command"], stdout=stdout, stderr=stderr, timeout=60)
            assert process.returncode == 0, f"context preflight exit {process.returncode}"
            preflight = json.loads((out/(r["key"]+".preflight.stdout")).read_text())
            assert preflight["context_valid"] is True and preflight["sampling_performed"] is False
            assert preflight["production_connected"] is False and preflight["held_out_opened"] is False
            with (out/(r["key"]+".stdout")).open("xb") as stdout, (out/(r["key"]+".stderr")).open("xb") as stderr:
                process = subprocess.run(r["command"], stdout=stdout, stderr=stderr, timeout=900)
            assert process.returncode == 0, f"process exit {process.returncode}"
            assert sha(Path(r["source"])) == r["source_sha256"]
            raw = json.loads((out/(r["key"]+".stdout")).read_text());context = json.loads(Path(r["source"]).read_text())
            assert raw["root"] == r["command"][r["command"].index("--root")+1]
            for flag,key in (("--particles","particles"),("--draws","draws_per_chain"),("--warmup","warmup_per_chain")):
                assert raw[key] == int(r["command"][r["command"].index(flag)+1])
            validation = validate_wide(raw, context, long_context,args.mh_ancestor,args.innovation_bridge,args.bridge_sweep)
            retention = None
            if not long_context:
                assert sha(Path(r["baseline"])) == r["baseline_sha256"]
                if not args.mh_ancestor:retention = compare.retention(json.loads(Path(r["baseline"]).read_text()), raw, True)
            result = dict(key=r["key"], group=r["group"], completed=True, validation=validation, retention=retention,
                          point_pass=raw["unchanged_short_point_screen_pass"], elapsed_s=raw["elapsed_s"],
                          initial_input_changes=[c["initial_input_changes"] for c in raw["chain_audit"]])
        except Exception as error:
            result = dict(key=r["key"], group=r["group"], completed=False, error=str(error))
        write(out/(r["key"]+".outcome.json"), result);return result
    with concurrent.futures.ThreadPoolExecutor(max_workers=4 if not long_context else 1) as pool:
        outcomes = list(pool.map(run, requests))
    write(out/"report.json", dict(denominator=len(requests), outcomes=outcomes, all_completed=all(r["completed"] for r in outcomes),
          all_short_point_gates_pass=None if long_context else all(r.get("point_pass", False) for r in outcomes),
          all_discrete_paths_exact=None if long_context or args.mh_ancestor else all(r.get("retention", {}).get("discrete_paths_exact", False) for r in outcomes),
          long_context=long_context, mixing_qualified=False, confidence_qualified=False, deadline_qualified=False, production_changed=False))
    print(json.dumps(dict(output_dir=str(out), completed=sum(r["completed"] for r in outcomes), denominator=len(requests))))


if __name__ == "__main__":
    main()

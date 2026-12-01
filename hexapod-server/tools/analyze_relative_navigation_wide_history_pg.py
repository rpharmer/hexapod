#!/usr/bin/env python3
"""Offline old-input/model/label movement diagnostics, never a convergence gate."""
import argparse
import json
import math
from pathlib import Path
import statistics
import run_relative_navigation_wide_history_pg as runner


def movement(chains):
    assert len(chains) >= 2 and len(chains[0]) >= 64
    n = len(chains[0]);half = n//2
    assert all(len(c) == n and all(math.isfinite(x) for x in c) for c in chains)
    means = [statistics.fmean(c) for c in chains]
    splits = [c[s*half:(s+1)*half] for c in chains for s in (0, 1)]
    within = statistics.fmean(statistics.variance(c) for c in splits)
    between = half*statistics.variance(statistics.fmean(c) for c in splits)
    # A null R-hat with between-chain disagreement is a failure to estimate,
    # not a convenient zero. A globally constant value is not convergence proof.
    rhat = math.sqrt(((half-1)*within+between)/(half*within)) if within else (1. if between == 0 else None)
    return dict(chain_means=means, distinct_values_per_chain=[len(set(c)) for c in chains],
                changes_per_chain=[sum(a != b for a, b in zip(c, c[1:])) for c in chains],
                all_samples_constant=all(x == chains[0][0] for c in chains for x in c),
                classical_split_rhat=rhat, split_within_variance=within,
                split_between_variance=between, convergence_certified=False)


def analyze(raw):
    chains = [[r for r in c["rows"] if r["retained"]] for c in raw["traces"]]
    inputs = [dict(coordinate=i, **movement([[r["input_innovations"][i] for r in c] for c in chains]))
              for i in range(len(chains[0][0]["input_innovations"]))]
    nodes = [dict(model=i, **movement([[float(r["model"] == i) for r in c] for c in chains])) for i in range(6)]
    conditionals = [dict(model=i, **movement([[r["model_probability"][i] for r in c] for c in chains])) for i in range(6)]
    labels = [dict(raw_id=identifier, **movement([[float(r["all_raw_fault_labels"][i]) for r in c] for c in chains]))
              for i, identifier in enumerate(raw["packet_ids"])]
    axes = [dict(axis=a["axis"], **movement([[r["mean"][i] for r in c] for c in chains])) for i, a in enumerate(raw["axes"])]
    initial_end = raw["input_innovation_blocks"][0]["end"]
    bridge = None
    if raw.get("innovation_bridge",False):
        moves = [m for c in chains for r in c for m in (r["innovation_bridge_sweep_moves"] if raw.get("bridge_sweep",False) else [r["innovation_bridge_move"]])]
        starts = len(raw["input_innovation_blocks"])-4
        bridge = dict(retained_proposals=len(moves), retained_accepts=sum(m["accepted"] for m in moves),
            retained_domain_zeros=sum(m["outside_domain"] for m in moves),
            block_start_proposals=[sum(m["begin_frame"]==f for m in moves) for f in range(1,starts+1)],
            block_start_accepts=[sum(m["begin_frame"]==f and m["accepted"] for m in moves) for f in range(1,starts+1)],
            affected_coordinate_proposals=[sum(m["begin_coordinate"]<=i<m["begin_coordinate"]+8 for m in moves) for i in range(len(inputs))],
            affected_coordinate_accepts=[sum(m["begin_coordinate"]<=i<m["begin_coordinate"]+8 and m["accepted"] for m in moves) for i in range(len(inputs))],
            acceptance_is_not_mixing_qualification=True)
    return dict(input_diagnostics=inputs, model_diagnostics=nodes, label_diagnostics=labels, state_mean_diagnostics=axes,
                innovation_bridge_diagnostics=bridge,
                model_conditional_probability_diagnostics=conditionals,
                # Descriptive only: do not replace the frozen occupancy score
                # or treat the Gibbs conditional as another measurement.
                model_occupancy_minus_mean_conditional=[statistics.fmean(a["chain_means"])-statistics.fmean(b["chain_means"])
                                                       for a, b in zip(nodes, conditionals)],
                initial_coordinates=inputs[:initial_end],
                input_coordinates_frozen_in_every_chain=sum(all(n == 1 for n in d["distinct_values_per_chain"]) for d in inputs),
                input_coordinates_with_split_rhat_undefined=sum(d["classical_split_rhat"] is None for d in inputs),
                maximum_finite_input_split_rhat=max((d["classical_split_rhat"] for d in inputs if d["classical_split_rhat"] is not None), default=None),
                # These are computational-chain diagnostics on already-open
                # stimuli, not truth coverage or proof of missing-mode recovery.
                mixing_qualified=False, confidence_qualified=False, deadline_qualified=False,
                held_out_opened=False, production_connected=False)


def self_test():
    constant = movement([[2.]*64 for _ in range(4)])
    assert constant["all_samples_constant"] and constant["changes_per_chain"] == [0]*4
    assert constant["convergence_certified"] is False
    separated = movement([[float(i)]*64 for i in range(4)])
    assert separated["classical_split_rhat"] is None and not separated["all_samples_constant"]
    changing = movement([[float(j % 2) for j in range(64)] for _ in range(4)])
    assert changing["changes_per_chain"] == [63]*4 and changing["distinct_values_per_chain"] == [2]*4
    for bad in ([[0.]*63]*4, [[float("nan")]*64]*4):
        try:
            movement(bad)
        except AssertionError:
            continue
        raise AssertionError("invalid diagnostic input accepted")
    rows = []
    for i in range(64):
        inputs = [0.]*1026;inputs[-1] = float(i % 2)
        labels = [False]*512;labels[-1] = bool(i % 2)
        rows.append(dict(retained=True, input_innovations=inputs, all_raw_fault_labels=labels, model=0, model_probability=[1.,0.,0.,0.,0.,0.],mean=[0.]*15))
    raw = dict(traces=[dict(rows=rows) for _ in range(4)], packet_ids=list(range(1, 513)),
               axes=[dict(axis=str(i)) for i in range(15)], input_innovation_blocks=[dict(end=2)])
    report = analyze(raw)
    assert len(report["input_diagnostics"]) == 1026 and len(report["label_diagnostics"]) == 512
    assert report["input_diagnostics"][-1]["changes_per_chain"] == report["label_diagnostics"][-1]["changes_per_chain"] == [63]*4
    assert report["input_coordinates_frozen_in_every_chain"] == 1025 and len(report["initial_coordinates"]) == 2
    assert report["model_occupancy_minus_mean_conditional"] == [0.]*6
    raw.update(innovation_bridge=True,bridge_sweep=True)
    for row in rows:row["innovation_bridge_sweep_moves"]=[dict(begin_frame=509,begin_coordinate=1018,accepted=True,outside_domain=False)]
    raw["input_innovation_blocks"]=[dict(frame=i,begin=2*i,end=2*i+2) for i in range(513)]
    bridge=analyze(raw)["innovation_bridge_diagnostics"]
    assert bridge["retained_proposals"]==bridge["retained_accepts"]==256
    assert bridge["affected_coordinate_accepts"]==[0]*1018+[256]*8
    print(json.dumps(dict(passed=True, controls=8, sampling_performed=False)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--result-dir", type=Path);p.add_argument("--output", type=Path)
    args = p.parse_args()
    if args.self_test:
        assert not args.result_dir and not args.output;self_test();return
    assert args.result_dir and args.output
    directory = args.result_dir.resolve();manifest = json.loads((directory/"manifest.json").read_text())
    assert manifest["long_context"] and len(manifest["requests"]) == 1
    request = manifest["requests"][0];source = Path(request["source"])
    assert runner.sha(source) == request["source_sha256"]
    path = directory/(request["key"]+".stdout");raw = json.loads(path.read_text())
    assert raw.get("mh_ancestor",False) is manifest.get("mh_ancestor",False)
    validation = runner.validate_wide(raw, json.loads(source.read_text()), True,manifest.get("mh_ancestor",False),manifest.get("innovation_bridge",False),manifest.get("bridge_sweep",False),manifest.get("joint_root",False))
    report = dict(schema_version=1, case="wide_history_PG_computational_movement_only_v1",
                  result_sha256=runner.sha(path), manifest_sha256=runner.sha(directory/"manifest.json"),
                  source_sha256=runner.sha(source), analyzer_sha256=runner.sha(Path(__file__)),
                  validator_sha256=runner.sha(Path(runner.__file__)), validation=validation, **analyze(raw))
    runner.write(args.output, report)
    print(json.dumps(dict(output=str(args.output), initial_coordinates=report["initial_coordinates"],
                          maximum_finite_input_split_rhat=report["maximum_finite_input_split_rhat"],
                          mixing_qualified=False)))


if __name__ == "__main__":
    main()

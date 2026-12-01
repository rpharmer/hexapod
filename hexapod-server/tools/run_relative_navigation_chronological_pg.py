#!/usr/bin/env python3
"""Same-stream offline likelihood-adapter retention and unchanged point scoring."""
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


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def retention(before, after, chronological):
    """Separate exact path decisions from roundoff in Gaussian algebra."""
    assert after.get("chronological_likelihood", False) is chronological
    if not chronological:
        count = 0

        def exact(a, b, key=""):
            nonlocal count
            if key == "elapsed_s":
                return
            if isinstance(a, dict):
                assert isinstance(b, dict)
                for k, v in a.items():
                    assert k in b, k
                    exact(v, b[k], k)
            elif isinstance(a, list):
                assert isinstance(b, list) and len(a) == len(b)
                for x, y in zip(a, b):
                    exact(x, y)
            else:
                assert a == b, key
                count += 1
        exact(before, after)
        return dict(existing_values_exact=count, discrete_paths_exact=True,
                    bitwise_gaussian_output_retention=True)
    assert len(before["traces"]) == len(after["traces"])
    changed = 0
    worst = dict(log_likelihood=0., mean=0., covariance=0., model_probability=0.)
    for old, new in zip(before["traces"], after["traces"]):
        assert old["chain"] == new["chain"] and len(old["rows"]) == len(new["rows"])
        for a, b in zip(old["rows"], new["rows"]):
            assert a["iteration"] == b["iteration"] and a["retained"] is b["retained"]
            same = all(a[k] == b[k] for k in ("model", "labels", "input_innovations"))
            changed += not same
            if same:
                worst["log_likelihood"] = max(worst["log_likelihood"], abs(a["log_likelihood"]-b["log_likelihood"]))
                for key in ("mean", "model_probability"):
                    worst[key] = max(worst[key], max(abs(x-y) for x, y in zip(a[key], b[key])))
                worst["covariance"] = max(worst["covariance"], max(abs(a["motion_covariance"][i][j]-b["motion_covariance"][i][j]) for i in range(6) for j in range(6)))
    assert all(math.isfinite(v) for v in worst.values())
    return dict(discrete_paths_exact=changed == 0, changed_path_rows=changed,
                maximum_same_state_algebra_difference=worst,
                bitwise_gaussian_output_retention=False,
                independently_rescored=True)


def self_test():
    row = dict(iteration=0, retained=True, model=0, labels="0", input_innovations=[0.],
               log_likelihood=1., mean=[0.]*15, model_probability=[1., 0., 0., 0., 0., 0.],
               motion_covariance=[[0.]*6 for _ in range(6)])
    old = dict(traces=[dict(chain=0, rows=[row])], elapsed_s=1.)
    new = copy.deepcopy(old);new.update(chronological_likelihood=True, elapsed_s=2.)
    assert retention(old, new, True)["discrete_paths_exact"]
    new["traces"][0]["rows"][0]["mean"][0] = 1e-12
    assert retention(old, new, True)["maximum_same_state_algebra_difference"]["mean"] == 1e-12
    new["traces"][0]["rows"][0]["input_innovations"][0] = .1
    assert retention(old, new, True)["changed_path_rows"] == 1
    new = copy.deepcopy(old);new["chronological_likelihood"] = False
    assert retention(old, new, False)["existing_values_exact"] > 0
    new["traces"][0]["rows"][0]["model"] = 1
    try:
        retention(old, new, False)
    except AssertionError:
        pass
    else:
        raise AssertionError("default-off corruption not detected")
    print(json.dumps(dict(passed=True, controls=5, sampling_performed=False)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--build-dir", type=Path)
    p.add_argument("--baseline-dir", type=Path)
    p.add_argument("--output-dir", type=Path)
    p.add_argument("--chronological-likelihood", action="store_true")
    args = p.parse_args()
    if args.self_test:
        assert not any((args.build_dir, args.baseline_dir, args.output_dir, args.chronological_likelihood))
        self_test();return
    assert all((args.build_dir, args.baseline_dir, args.output_dir))
    build, baseline, out = args.build_dir.resolve(), args.baseline_dir.resolve(), args.output_dir.resolve()
    record = json.loads((build/"build-record.json").read_text())
    assert record["all_passed"] and record["original_model_source_matches"]
    binary = build/"release/full-history-pg"
    assert sha(binary) == next(r["binary_sha256"] for r in record["results"] if r["mode"] == "release")
    prior = json.loads((baseline/"manifest.json").read_text())
    if "requests" in prior:
        requests = [dict(r, baseline=str(baseline/(r["key"]+".stdout"))) for r in prior["requests"]]
        assert len(requests) == 32
    else:
        assert prior["ancestor_sampling"]
        requests = [dict(key="pilot", group="pilot", source=prior["command"][2], source_sha256=prior["source_sha256"],
                         command=prior["command"], baseline=str(baseline/"pilot.stdout"))]
    for r in requests:
        assert sha(Path(r["source"])) == r["source_sha256"]
        r["baseline_sha256"] = sha(Path(r["baseline"]))
        r["command"] = [str(binary), *r["command"][1:]]
        assert "--chronological-likelihood" not in r["command"]
        if args.chronological_likelihood:
            r["command"].append("--chronological-likelihood")
    out.mkdir(exist_ok=False)
    for path in (Path(__file__), Path(core.__file__)):
        shutil.copyfile(path, out/path.name)
    write(out/"manifest.json", dict(schema_version=1, frozen_before_execution=True, denominator=len(requests),
          binary_sha256=sha(binary), build_record_sha256=sha(build/"build-record.json"),
          runner_sha256=sha(Path(__file__)), validator_sha256=sha(Path(core.__file__)), requests=requests,
          chronological_likelihood=args.chronological_likelihood, retries=0, seeds_changed=False,
          production_changed=False, held_out_opened=False, timing_qualified=False))

    def run(r):
        try:
            with (out/(r["key"]+".stdout")).open("xb") as stdout, (out/(r["key"]+".stderr")).open("xb") as stderr:
                process = subprocess.run(r["command"], stdout=stdout, stderr=stderr, timeout=900)
            assert process.returncode == 0, f"process exit {process.returncode}"
            raw = json.loads((out/(r["key"]+".stdout")).read_text())
            assert sha(Path(r["source"])) == r["source_sha256"]
            assert sha(Path(r["baseline"])) == r["baseline_sha256"]
            source = json.loads(Path(r["source"]).read_text())
            validation = core.validate_result(raw, source, ancestor_sampling=True)
            comparison = retention(json.loads(Path(r["baseline"]).read_text()), raw, args.chronological_likelihood)
            result = dict(key=r["key"], group=r["group"], completed=True, validation=validation, retention=comparison,
                          point_pass=raw["unchanged_short_point_screen_pass"])
        except Exception as error:
            result = dict(key=r["key"], group=r["group"], completed=False, error=str(error))
        write(out/(r["key"]+".outcome.json"), result)
        return result

    with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
        outcomes = list(pool.map(run, requests))
    write(out/"report.json", dict(denominator=len(requests), outcomes=outcomes,
          all_completed=all(r["completed"] for r in outcomes),
          all_short_point_gates_pass=all(r.get("point_pass", False) for r in outcomes),
          all_discrete_paths_exact=all(r.get("retention", {}).get("discrete_paths_exact", False) for r in outcomes),
          production_changed=False, held_out_opened=False, deadline_qualified=False))
    print(json.dumps(dict(output_dir=str(out), completed=sum(r["completed"] for r in outcomes), denominator=len(requests))))


if __name__ == "__main__":
    main()

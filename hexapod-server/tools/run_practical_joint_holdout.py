#!/usr/bin/env python3
"""One-shot frozen SOFTWARE comparison; never opens research F or hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def preflight(manifest, root, binary):
    if manifest.get("role") != "frozen_software_holdout_not_production_admission":
        raise ValueError("unexpected evaluation role")
    for relative, expected in manifest["source_sha256"].items():
        if checksum(root / relative) != expected:
            raise ValueError(f"frozen source mismatch: {relative}")
    if checksum(binary) != manifest["binary_sha256"]:
        raise ValueError("frozen binary mismatch")
    if manifest["timeout_s"] != 120 or manifest["maximum_launches"] != 1:
        raise ValueError("unexpected frozen budget")


def complete_rows(rows):
    return (len(rows) == 4 and all(isinstance(row, dict) for row in rows)
            and [row.get("regime") for row in rows[:3]] == [0, 1, 2]
            and all(row.get("trials") == 200 for row in rows[:3])
            and all(row.get("software_admission_passed") is False
                    and row.get("control_authority", False) is False for row in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    raw = args.manifest.read_bytes()
    manifest = json.loads(raw)
    preflight(manifest, root, args.binary)
    args.output_dir.mkdir()  # Exclusive: refuse to overwrite or restart a run.
    manifest_sha = hashlib.sha256(raw).hexdigest()
    claims = root / "hexapod-server/build-tests/practical-holdout-claims"
    claims.mkdir(exist_ok=True)
    with (claims / (manifest_sha + ".json")).open("x") as claim:
        json.dump({"manifest_sha256": manifest_sha, "output_dir": str(args.output_dir.resolve())}, claim)
    (args.output_dir / "frozen-manifest.json").write_bytes(raw)
    started = time.monotonic()
    returncode = None
    timed_out = False
    try:
        result = subprocess.run([str(args.binary.resolve()), "--score-frozen"],
                                capture_output=True, text=True, timeout=120, check=False)
        stdout, stderr, returncode = result.stdout, result.stderr, result.returncode
    except subprocess.TimeoutExpired as error:
        stdout = error.stdout or b""
        stderr = error.stderr or b""
        if isinstance(stdout, bytes):
            stdout = stdout.decode(errors="replace")
        if isinstance(stderr, bytes):
            stderr = stderr.decode(errors="replace")
        timed_out = True
    except OSError as error:
        stdout, stderr = "", str(error)
    (args.output_dir / "stdout.jsonl").write_text(stdout)
    (args.output_dir / "stderr.txt").write_text(stderr)
    source_unchanged = True
    try:
        preflight(manifest, root, args.binary)
    except ValueError:
        source_unchanged = False
    rows = []
    parse_error = None
    try:
        rows = [json.loads(line) for line in stdout.splitlines() if line.strip()]
    except ValueError as error:
        parse_error = str(error)
    complete = complete_rows(rows)
    passed = bool(complete and returncode == 0 and source_unchanged and not timed_out
                  and rows[-1].get("all_metric_gates_passed") is True
                  and all(row.get("metric_gates_passed") is True for row in rows[:3]))
    report = {"role": manifest["role"], "manifest_sha256": hashlib.sha256(raw).hexdigest(),
              "source_unchanged": source_unchanged, "returncode": returncode, "timed_out": timed_out,
              "elapsed_s": time.monotonic() - started, "complete": complete, "parse_error": parse_error,
              "results": rows, "metric_gates_passed": passed, "software_admission_passed": False,
              "control_authority": False, "launches": 1, "research_F_opened": False}
    (args.output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

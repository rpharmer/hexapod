"""Join opt-in native timing traces without assuming synchronized process clocks."""

import argparse
import json
import math
import re
from pathlib import Path


SERVE_FIELDS = (
    "inbound_queue_us", "serve_work_us", "outbound_queue_us", "send_us",
    "solver_wall_us", "solver_cpu_us", "native_sensor_us", "lidar_us",
    "substeps", "solver_iterations",
)
CLIENT_FIELDS = ("step_exchange_us", "sensor_exchange_us", "dispatch_us")
SOLVER_FIELDS = (
    "proximal_total_us", "dynamics_us", "collision_us", "assembly_us",
    "delassus_us", "admm_us", "integration_us", "solver_status", "rollback_count",
)


def summarize(path: Path) -> dict:
    schemas = {
        "serve_step_timing": SERVE_FIELDS,
        "client_step_timing": CLIENT_FIELDS,
        "client_solver_timing": SOLVER_FIELDS,
    }
    tables = {key: {} for key in schemas}
    rejected = None
    dropped = 0
    with path.open(encoding="utf-8", errors="replace") as source:
        for line in source:
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "serve_step_timing_dropped":
                dropped += int(fields[1])
            if fields[0] not in tables:
                if line.startswith("phase reject"):
                    match = re.search(r"\bsequence=(\d+)", line)
                    if match:
                        rejected = int(match[1])
                continue
            table = tables[fields[0]]
            sequence = int(fields[1])
            names = schemas[fields[0]]
            values = list(map(float, fields[2:]))
            if sequence in table or len(values) != len(names) or not all(
                math.isfinite(value) and value >= 0 for value in values
            ):
                raise ValueError(f"{path}: invalid or duplicate timing row for {sequence}")
            table[sequence] = dict(zip(names, values))
    serve = tables["serve_step_timing"]
    client = tables["client_step_timing"]
    solver = tables["client_solver_timing"]
    if not client or not serve or dropped or set(client) != set(serve):
        raise ValueError(
            f"{path}: incomplete timing join, client={len(client)} "
            f"serve={len(serve)} dropped={dropped} unmatched={len(set(client) ^ set(serve))}"
        )
    if solver and set(solver) != set(client):
        raise ValueError(f"{path}: incomplete solver join")

    rows = {}
    for sequence, c in client.items():
        s = serve[sequence]
        rows[sequence] = {
            "sequence": sequence, **c, **s, **solver.get(sequence, {}),
            "solver_non_cpu_us": s["solver_wall_us"] - s["solver_cpu_us"],
            "other_serve_work_us": s["serve_work_us"] - sum(
                s[key] for key in ("solver_wall_us", "native_sensor_us", "lidar_us")
            ),
            # Signed residual: the client may receive before sendto() returns.
            "outside_serve_us": c["step_exchange_us"] - sum(
                s[key] for key in ("inbound_queue_us", "serve_work_us", "outbound_queue_us", "send_us")
            ),
        }
    metrics = {}
    for field in next(iter(rows.values())):
        if field == "sequence":
            continue
        ordered = sorted(row[field] for row in rows.values())
        metrics[field] = {
            "p50": round(ordered[math.ceil(len(ordered) * .50) - 1], 3),
            "p99": round(ordered[math.ceil(len(ordered) * .99) - 1], 3),
            "max": round(ordered[-1], 3),
        }
    return {
        "log": str(path), "paired_steps": len(rows), "metrics": metrics,
        "first_reject": rows[rejected] if rejected is not None else None,
        "slowest_exchanges": sorted(rows.values(), key=lambda row: row["step_exchange_us"], reverse=True)[:5],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+")
    args = parser.parse_args()
    try:
        print(json.dumps([summarize(log) for log in args.logs], indent=2, allow_nan=False))
    except (KeyError, ValueError, OSError, IndexError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()

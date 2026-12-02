#!/usr/bin/env python3
"""Print roadmap §2 disturbance-matrix development vs withheld screens.

Observation-only. Does not run simulations, enable flags, or promote defaults.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

from list_qualification_catalogue import (  # noqa: E402
    DISTURBANCE_DEVELOPMENT_CASES,
    DISTURBANCE_EXISTING_NEIGHBORS,
    DISTURBANCE_WITHHELD_CASES,
)


def payload() -> dict:
    return {
        "schema_version": 1,
        "doc": "docs/DISTURBANCE_MATRIX.md",
        "catalogue": "docs/QUALIFICATION_CATALOGUE.md",
        "roadmap": "docs/LOCOMOTION_ROADMAP.md#2-make-simulation-qualification-routine",
        "defaults": "off",
        "physical": "deferred",
        "harness": "test_disturbance_matrix",
        "development_cases": list(DISTURBANCE_DEVELOPMENT_CASES),
        "withheld_cases": list(DISTURBANCE_WITHHELD_CASES),
        "existing_qualify_neighbors": list(DISTURBANCE_EXISTING_NEIGHBORS),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="Emit JSON.")
    parser.add_argument(
        "--set",
        choices=("development", "withheld", "neighbors"),
        help="Print one set only.",
    )
    args = parser.parse_args()
    data = payload()
    if args.set == "development":
        rows = data["development_cases"]
    elif args.set == "withheld":
        rows = data["withheld_cases"]
    elif args.set == "neighbors":
        rows = data["existing_qualify_neighbors"]
    else:
        if args.json:
            print(json.dumps(data, indent=2, allow_nan=False))
            return 0
        print(f"doc: {data['doc']}")
        print(f"defaults: {data['defaults']}  physical: {data['physical']}")
        print(f"harness: {data['harness']}")
        print("development:")
        for name in data["development_cases"]:
            print(f"  - {name}")
        print("withheld:")
        for name in data["withheld_cases"]:
            print(f"  - {name}")
        print("existing_qualify_neighbors:")
        for name in data["existing_qualify_neighbors"]:
            print(f"  - {name}")
        return 0

    if args.json:
        print(json.dumps(rows, indent=2, allow_nan=False))
    else:
        for name in rows:
            print(name)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

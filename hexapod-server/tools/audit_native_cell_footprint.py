#!/usr/bin/env python3
"""Existing-cell shared-footprint pilot; --check replays its certificates."""
import argparse
import sys

import audit_native_shared_footprint as audit
from support import native_cell_footprint as cells


def main():
    parser=argparse.ArgumentParser(add_help=False);parser.add_argument("--check",action="store_true")
    args,rest=parser.parse_known_args();old,argv=audit.graph.append_closure,sys.argv
    try:
        audit.graph.append_closure=cells.append_closure;sys.argv=[argv[0],*rest]
        if args.check:
            import check_native_shared_footprint as checker
            checker.main()
        else:audit.main()
    finally:audit.graph.append_closure=old;sys.argv=argv


if __name__ == "__main__":main()

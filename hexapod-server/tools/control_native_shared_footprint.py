#!/usr/bin/env python3
"""Identical-input full-PSD control with NO new footprint/geometry equations.

Pass the audit's normal arguments, or --check plus the checker's arguments.
This isolates cone/certified-prior effects from the new shared relation.
"""
import argparse
import sys

import audit_native_shared_footprint as audit


def no_closure(p,context,limits,records,prior,link_point_depth=False):
    audit.old.frozen.need(not link_point_depth,"baseline control cannot enable new depth equations")
    return {"new_rows":0,"new_variables":0,"baseline_control_no_new_footprint_or_geometry_equation":True,
            "same_frozen_model_and_full_PSD_blocks":True,"control_admission":False}


def main():
    parser = argparse.ArgumentParser(add_help=False);parser.add_argument("--check",action="store_true")
    args,rest = parser.parse_known_args()
    old,argv = audit.graph.append_closure,sys.argv
    try:
        audit.graph.append_closure = no_closure;sys.argv = [argv[0],*rest]
        if args.check:
            import check_native_shared_footprint as checker
            checker.main()
        else:audit.main()
    finally:audit.graph.append_closure = old;sys.argv = argv


if __name__ == "__main__":main()

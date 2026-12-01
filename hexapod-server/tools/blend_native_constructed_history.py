#!/usr/bin/env python3
"""One explicit interior candidate proposal; no observation or gate repair.

Mix parameters of two identical restricted families, then reconstruct ONE
continuous history. The result must pass the independent scope/interval
checks anew; neither convexity nor feasibility of interpolation is assumed.
"""
import argparse
import copy
from fractions import Fraction as F
import json
from pathlib import Path

from support import native_constructed_history as h


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("anchor","candidate"):
        p.add_argument("--"+name,required=True,type=Path);p.add_argument("--"+name+"-sha256",required=True)
    p.add_argument("--fraction",required=True,type=F);p.add_argument("--output",required=True,type=Path)
    args = p.parse_args();h.need(0 < args.fraction < 1 and not args.output.exists(),"interior fraction and new output required")
    values = [];guards = {}
    for name in ("anchor","candidate"):
        path = getattr(args,name);h.need(h.sha(path) == getattr(args,name+"_sha256"),"input checksum")
        data = h.load(path);values.append(data)
        for file,digest in data["source_and_input_sha256"].items():
            h.need(file not in guards or guards[file] == digest,"incompatible parent source guards")
            guards[file] = digest
        guards[str(path.resolve())] = h.sha(path)
    a,b = values
    for key in ("kind","sequence","source_trace_sha256","attitude_error_factor","input_paths","geometry","start_us","flow_start_us","end_us","query_us","selected_flow_sequences"):
        h.need(a[key] == b[key],"different restricted construction contexts")
    h.need(len(a["parameters"]) == len(b["parameters"]) == 31 and a["control_admission"] is False and b["control_admission"] is False,"wrong construction family")
    parameters = [float((1-args.fraction)*F(x)+args.fraction*F(y)) for x,y in zip(a["parameters"],b["parameters"])]
    context = h.context(*(a["input_paths"][name] for name in ("bundle","graph","packets","force_report","parent","policy")))
    model = h.Model(context);out = copy.deepcopy(a)
    out.update(parameters=parameters,knots=model.knots(parameters),construction_search={"kind":"explicit_interior_parameter_proposal",
        "fraction_from_anchor":str(args.fraction),"feasibility_by_convexity_assumed":False,"source_errors_or_gates_changed":False})
    guards[str(Path(__file__).resolve())] = h.sha(__file__)
    for path,digest in guards.items():h.need(h.sha(path) == digest,"source/input changed")
    out["source_and_input_sha256"] = guards
    args.output.write_text(json.dumps(out,allow_nan=False)+"\n")
    return {"candidate":str(args.output.resolve()),"sha256":h.sha(args.output),"max_scaled_numerical_residual":float(abs(model.residual(parameters)).max()),
            "independent_validation_required":True,"control_admission":False}


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))

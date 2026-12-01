#!/usr/bin/env python3
"""Recheck the NAMED E36 pair, not universal startup ambiguity, after calibration.

Rigid fixed left/right reference or mount rotations preserve SO(3) distance.
Two identical attitude observations with individual changing error <= e need
their true rotations' geodesic separation <= 2e. This is a necessary test.
Rejecting this one pair never proves that another pair cannot exist.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path

import audit_native_angular_alias as original


def radius_requirement():
    values = []
    segments = original.segments()
    for k in range(9):
        time = k*original.PERIOD
        chosen = [s for s in segments if s[0] <= time <= s[0]+s[1]]
        original.require(bool(chosen),"E36 acquisition outside original gyro polynomial")
        theta = [original.orientation(s,time-s[0],1)[0] for s in chosen]
        original.require(all(x == theta[0] for x in theta),"E36 acquisition boundary discontinuity")
        values.append(theta[0])
    diameter = max(values)-min(values)
    original.require(0 < diameter < F(1,100),"unsupported SO(3) small-axis distance proof")
    return diameter/2


def compare(caps):
    required = radius_requirement()
    return [{"base_attitude_error_rad":cap,"necessary_identity_observation_radius_test_passes":F(cap) >= required,
             "this_recorded_pair_excluded_by_attitude_spread":F(cap) < required} for cap in caps]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("alias","calibrated-history"):
        p.add_argument("--"+name,required=True,type=Path)
        p.add_argument("--"+name+"-sha256",required=True)
    args = p.parse_args();guard = {}
    for name in ("alias","calibrated_history"):
        path = getattr(args,name).resolve();data = path.read_bytes()
        original.require(hashlib.sha256(data).hexdigest() == getattr(args,name+"_sha256"),name+" checksum mismatch")
        guard[path] = data
    alias = json.loads(guard[args.alias.resolve()]);history = json.loads(guard[args.calibrated_history.resolve()])
    alias_guards = alias["source_sha256"]
    original.require(alias["kind"] == "E36_two_exposure_rigid_angular_alias_not_qualification" and
                     type(alias_guards) is dict and alias_guards.get(str(Path(original.__file__).resolve())) ==
                     hashlib.sha256(Path(original.__file__).read_bytes()).hexdigest(),
                     "wrong/stale named E36 source")
    for path,digest in alias_guards.items():
        filename = Path(path);data = filename.read_bytes()
        original.require(hashlib.sha256(data).hexdigest() == digest,"named E36 source/input changed")
        guard[filename] = data
    original.require(alias["same_nominal_identity_attitude_with_original_error"] is True and
                     alias["identical_observation_recipe"]["quaternion_wxyz"] == [1,0,0,0] and
                     alias["identical_observation_recipe"]["raw_gyro_and_quaternion_sample_times_us"] == list(range(1000000,1040001,5000)),
                     "named alias observation recipe changed")
    original.require(history["kind"] == "calibrated_historical_conditioning_pilot_not_qualification" and
                     history["control_admission"] is False,"wrong calibration-history report")
    for path,digest in history["source_and_input_sha256"].items():
        filename = Path(path);data = filename.read_bytes()
        original.require(hashlib.sha256(data).hexdigest() == digest,"calibration source/input changed")
        guard[filename] = data
    for path in (Path(__file__).resolve(),Path(original.__file__).resolve(),Path(original.m.__file__).resolve(),
                 Path(original.m.p.__file__).resolve()):guard[path] = path.read_bytes()
    caps = [.004]+[row["attitude_error_rad"] for row in history["results"] if row["original_source_compatible"]]
    required = radius_requirement()
    result = {"schema_version":1,"kind":"named_E36_calibration_necessary_test_not_universal_observability",
        "required_changing_attitude_radius_exact":[str(required.numerator),str(required.denominator)],
        "required_changing_attitude_radius_display_rad":float(required),"comparisons":compare(caps),
        "fixed_rigid_reference_and_mount_rotations_cannot_remove_temporal_diameter":True,
        "another_startup_alias_excluded":False,"E36_articulated_feasibility_proved":False,
        "native_qualification":False,"control_admission":False,"physical_operations":False}
    original.require(all(path.read_bytes() == data for path,data in guard.items()),"source/input changed during recheck")
    result["source_and_input_sha256"] = {str(path):hashlib.sha256(data).hexdigest() for path,data in guard.items()}
    return result


if __name__ == "__main__":print(json.dumps(main(),allow_nan=False))

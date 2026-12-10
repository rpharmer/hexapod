#!/usr/bin/env python3
"""Run the native lockstep gait handoff suite and score its simulator traces."""

import argparse
from bisect import bisect_right
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import tempfile
import time
import tomllib

ROOT = Path(__file__).resolve().parents[1]
SERVER = ROOT / "hexapod-server"
BASE_SCENARIO = SERVER / "scenarios/05_long_walk_feasible_health.toml"
BURST_SCENARIO = SERVER / "scenarios/qualification/gait_handoff_bursts.toml"
DOUBLE_EXCHANGE_SCENARIO = SERVER / "scenarios/qualification/gait_handoff_double_exchange.toml"
DOUBLE_EXCHANGE_CASE = "double-exchange"
LOW_HEIGHT_EXCHANGE_CASE = "double-exchange-low-height"
WAVE_RAISED_SUPPORT_CASE = "wave-tripod-raised-support"
# Leg index and static platform position in the simulator's XZ plane, with height in metres.
TRIPOD_RAISED_SUPPORTS = {
    "wave-tripod-fall-raised-r2": (2, 1.3456, -.2698, .003),
    "wave-tripod-fall-raised-l1": (5, .93058, -.26135, .002),
}
TRIPOD_FALL_CASE = "wave-tripod-height-fall"
TRIPOD_FALL_EARLY_CASE = "wave-tripod-fall-5-early"
TRIPOD_FALL_112_CASE = "wave-tripod-fall-112mm"
TRIPOD_INTERRUPTION_CASES = {
    "wave-tripod-stop-in-flight": ("flight", 49_430, 50_460),
    # H4 nearby timing: ± one native control tick around the in-flight stop.
    "wave-tripod-stop-in-flight-5-early": ("flight", 49_425, 50_455),
    "wave-tripod-stop-in-flight-5-late": ("flight", 49_435, 50_465),
    "wave-tripod-stop-in-handback": ("handback", 49_700, 50_730),
    "wave-tripod-reverse-in-handback": ("reverse", 49_700, 49_700),
}
# Batch 4: each interruption case declares how many qualifying events it must
# exercise. Stop/restart cases need independent interruption and restart gates.
TRIPOD_INTERRUPTION_EXPECTATIONS = {
    "wave-tripod-stop-in-flight": {
        "require_activation": True,
        "require_interruption": True,
        "require_restart": True,
        "require_fresh_load": True,
        "require_no_competing_departure": True,
        "min_ownership_retains": 1,
        "min_landed_under_owner": 0,
    },
    "wave-tripod-stop-in-flight-5-early": {
        "require_activation": True,
        "require_interruption": True,
        "require_restart": True,
        "require_fresh_load": True,
        "require_no_competing_departure": True,
        "min_ownership_retains": 1,
        "min_landed_under_owner": 0,
    },
    "wave-tripod-stop-in-flight-5-late": {
        "require_activation": True,
        "require_interruption": True,
        "require_restart": True,
        "require_fresh_load": True,
        "require_no_competing_departure": True,
        "min_ownership_retains": 1,
        "min_landed_under_owner": 0,
    },
    "wave-tripod-stop-in-handback": {
        "require_activation": True,
        "require_interruption": True,
        "require_restart": True,
        "require_fresh_load": True,
        "require_no_competing_departure": True,
        "min_ownership_retains": 0,
        "min_landed_under_owner": 0,
    },
    "wave-tripod-reverse-in-handback": {
        "require_activation": True,
        "require_interruption": True,
        "require_restart": True,
        "require_fresh_load": False,
        "require_no_competing_departure": True,
        "min_ownership_retains": 0,
        "min_landed_under_owner": 0,
    },
}
WAVE_OWNED_STEPS_CASE = "wave-tripod-owned-steps"
WAVE_OWNED_STEP_TIMINGS = {
    WAVE_OWNED_STEPS_CASE: 39_000,
    "wave-tripod-owned-steps-5-early": 38_995,
    "wave-tripod-owned-steps-5-late": 39_005,
}
TRIPOD_MIXED_CASES = {
    "wave-tripod-repeated-diagonal": 53_500,
    "wave-tripod-repeated-diagonal-5-early": 53_495,
    "wave-tripod-repeated-diagonal-5-late": 53_505,
}
# Batch 5 focused route matrix from PLAN_WAVE_SWING_EXECUTION Further work.
# Full sim expansion stays operator-gated; units assert this catalogue is wired.
BATCH5_ROUTE_MATRIX = {
    "wave-tripod-repeated-diagonal": {"family": "diagonal", "neighbor_ms": 0},
    "wave-tripod-repeated-diagonal-5-early": {"family": "diagonal", "neighbor_ms": -5},
    "wave-tripod-repeated-diagonal-5-late": {"family": "diagonal", "neighbor_ms": 5},
    "wave-tripod-stop-in-flight": {"family": "stop", "neighbor_ms": 0},
    "wave-tripod-stop-in-flight-5-early": {"family": "stop", "neighbor_ms": -5},
    "wave-tripod-stop-in-flight-5-late": {"family": "stop", "neighbor_ms": 5},
    "wave-tripod-stop-in-handback": {"family": "stop_handback", "neighbor_ms": 0},
    "wave-tripod-reverse-in-handback": {"family": "airborne_reversal", "neighbor_ms": 0},
}
WAVE_OPENING_INTERRUPTION_CASES = {
    "wave-opening-stop-during-drain": ("drain_stop", 53_750, 54_850),
    "wave-opening-stop-during-height-hold": ("height_stop", 53_950, 55_050),
    "wave-opening-reverse-during-height-hold": ("reverse", 53_950, 53_950),
}
TRIPOD_CONTENTION_CASE = "double-exchange-height-rise-contention"
TRIPOD_YAW_CONTENTION_CASE = "double-exchange-yaw-ramp-contention"
TRIPOD_YAW_HELD_CASE = "double-exchange-yaw-held-contention"
TRIPOD_YAW_FIRST_CASE = "double-exchange-yaw-first-contention"
TRIPOD_CONTENTION_CASES = (
    TRIPOD_CONTENTION_CASE, TRIPOD_YAW_CONTENTION_CASE, TRIPOD_YAW_HELD_CASE, TRIPOD_YAW_FIRST_CASE,
)
TRIPOD_GROUP_CASES = (TRIPOD_FALL_CASE, TRIPOD_FALL_EARLY_CASE, TRIPOD_FALL_112_CASE, *TRIPOD_RAISED_SUPPORTS)
WAVE_HEIGHT_CASES = {
    "wave-tripod-height-rise": 0.155,
    "wave-tripod-height-level": 0.120,
    TRIPOD_FALL_CASE: 0.110,
    TRIPOD_FALL_EARLY_CASE: 0.110,
    TRIPOD_FALL_112_CASE: 0.112,
    WAVE_RAISED_SUPPORT_CASE: 0.155,
    **dict.fromkeys(TRIPOD_RAISED_SUPPORTS, .110),
}
# Focused §3 envelope screen: default-supported WAVE body-height ladder
# (level / rise / fall). Raised-platform and neighbor-fall variants stay in
# WAVE_HEIGHT_CASES for disturbance coverage, not this envelope set.
WAVE_HEIGHT_ENVELOPE_MATRIX = {
    "wave-tripod-height-level": {
        "body_height_m": WAVE_HEIGHT_CASES["wave-tripod-height-level"],
        "role": "height_level",
    },
    "wave-tripod-height-rise": {
        "body_height_m": WAVE_HEIGHT_CASES["wave-tripod-height-rise"],
        "role": "height_rise",
    },
    TRIPOD_FALL_CASE: {
        "body_height_m": WAVE_HEIGHT_CASES[TRIPOD_FALL_CASE],
        "role": "height_fall",
    },
}
# Named retain fields scored by assess() / height extras for the envelope matrix.
WAVE_HEIGHT_ENVELOPE_RETAINS = (
    "swing_clearance",  # middle clearance > CLEARANCE_M
    "peak_penetration_m",  # < MAX_PENETRATION_M
    "command_progress",  # >= MIN_PROGRESS
    "loaded_owned_wave_landings_verified",
    "solver_status",
)
WAVE_PREPARATION_CASE = "double-exchange-wave-preparation"
WAVE_YAW_RAMP_CASE = "double-exchange-yaw-ramp"
CONFIG = SERVER / "config.physics-sim-wsl.txt"
# The lockstep scenario sets the first acquisition clock to 1,005,000 us
# and consumes that sample at phase +2,000 us.
FIRST_CONTROL_US = 1_007_000
PERIOD_US = 5_000
CLEARANCE_M = 0.001
MIN_PROGRESS = 0.70
MAX_PENETRATION_M = 0.003
CASES = {
    "nominal": {},
    "ripple-wave-60-early": {30_000: 29_940},
    "ripple-wave-40-early": {30_000: 29_960},
    "ripple-wave-20-early": {30_000: 29_980},
    "ripple-wave-40-late": {30_000: 30_040},
    "tripod-ripple-40-late": {21_000: 21_040},
    **{f"wave-tripod-{offset:+d}": {39_000: 39_000 + offset}
       for offset in (-20, -10, 10, 20, 50, 60, 75)},
}
SCREEN_CASES = {
    "ripple-wave-70-early": {30_000: 29_930},
    "ripple-wave-50-early": {30_000: 29_950},
    "ripple-wave-50-late": {30_000: 30_050},
    "bursts": {},
}
NEIGHBORING_CASES = {
    f"ripple-wave-{distance}-early": {30_000: 30_000 - distance}
    for distance in (45, 55, 65, 75)
}
HANDOFF_SETTINGS = {
    "HEXAPOD_NATIVE_GAIT_HANDOFF_SCREEN": "1",
    "HEXAPOD_NATIVE_WAVE_INTERLEAVE_SCREEN": "1",
    "HEXAPOD_NATIVE_RIPPLE_INTERLEAVE_SCREEN": "1",
    "HEXAPOD_NATIVE_DELAYED_SWING_SCREEN": "1",
    "HEXAPOD_NATIVE_WAVE_RECEIVING_SUPPORT_SCREEN": "1",
    "HEXAPOD_NATIVE_WAVE_LIFT_PRIORITY_SCREEN": "1",
    "HEXAPOD_NATIVE_WAVE_LANDING_ANCHOR_SCREEN": "1",
    "HEXAPOD_NATIVE_WAVE_SWING_FEASIBILITY": "2",
    "HEXAPOD_NATIVE_WAVE_SUPPORT_RETENTION": "1",
    "HEXAPOD_NATIVE_WAVE_STANCE_UNLOAD": "1",
    "HEXAPOD_NATIVE_WAVE_PAIRED_HANDOFF": "1",
    "HEXAPOD_NATIVE_TRIPOD_TOUCHDOWN_ANCHOR": "1",
    "HEXAPOD_NATIVE_WAVE_INHERITED_SWING_LIMIT": "1",
    "HEXAPOD_NATIVE_WAVE_SWING_RESERVE": "1",
}
TRACE_SETTINGS = {
    "HEXAPOD_NATIVE_WAVE_EXCHANGE_PREVIEW": "1",
    "HEXAPOD_FOOT_PHYSICS_TRACE": "2",
    "HEXAPOD_FOOTHOLD_REACH_TRACE": "1",
}


def tripod_event(at_ms, mode, height, speed, heading, yaw, gait="TRIPOD"):
    return (f'[[events]]\nat_ms = {at_ms}\nmode = "{mode}"\ngait = "{gait}"\n'
            f'body_height_m = {height}\nspeed_mps = {speed}\nheading_rad = {heading}\nyaw_rad = {yaw}\n\n')


def scenario_for(name):
    if name in WAVE_OWNED_STEP_TIMINGS:
        text = scenario_for("wave-tripod-repeated-diagonal")
        # Preserve the lead-in and first WAVE-to-TRIPOD request. Stop before
        # the next gait switch, with time for the braked ownership probe.
        text, next_switch, _ = text.partition("[[events]]\nat_ms = 45530\n")
        if not next_switch:
            raise ValueError("Expected a second WAVE entry after the owned-lift probe")
        request = "[[events]]\nat_ms = 39000\n"
        if text.count(request) != 1:
            raise ValueError("Expected one WAVE-to-TRIPOD request in the owned-lift probe")
        text = text.replace(request, f"[[events]]\nat_ms = {WAVE_OWNED_STEP_TIMINGS[name]}\n")
        return (text.replace("duration_ms = 63500", "duration_ms = 45000")
                + tripod_event(44_900, "STAND", .14, 0.0, 0.0, 0.0))
    if name == TRIPOD_CONTENTION_CASE:
        return scenario_for("wave-tripod-height-rise")
    if name in WAVE_OPENING_INTERRUPTION_CASES:
        text = scenario_for("wave-tripod-repeated-diagonal")
        stage, change, restart = WAVE_OPENING_INTERRUPTION_CASES[name]
        if stage == "reverse":
            events = tripod_event(change, "WALK", .120, .05, math.pi - .65, -.25, "WAVE")
        else:
            # Keep the original motion after a stop, with the same remaining
            # distance budget as the unbroken WAVE command.
            delay = restart - change
            for at_ms in (55_315, 61_500):
                text = text.replace(f"at_ms = {at_ms}\n", f"at_ms = {at_ms + delay}\n")
            text = text.replace("duration_ms = 63500", f"duration_ms = {63_500 + delay}")
            events = (tripod_event(change, "STAND", .120, 0.0, 0.0, -.25, "WAVE") +
                      tripod_event(restart, "WALK", .120, .05, -.65, -.25, "WAVE"))
        insert_before = f"[[events]]\nat_ms = {55_315 + restart - change}\n"
        if text.count(insert_before) != 1:
            raise ValueError("Expected final TRIPOD return in the mixed route")
        return text.replace(insert_before, events + insert_before, 1)
    if name in TRIPOD_INTERRUPTION_CASES or name in TRIPOD_MIXED_CASES:
        text = scenario_for(TRIPOD_FALL_CASE)
        stand = '[[events]]\nat_ms = 53500\nmode = "STAND"'
        if text.count(stand) != 1:
            raise ValueError("Expected one final STAND in the falling-height route")
        if name in TRIPOD_MIXED_CASES:
            tripod = 'speed_mps = 0.050\nheading_rad = 0.12\nyaw_rad = 0.20'
            if text.count(tripod) != 1:
                raise ValueError("Expected one falling-height TRIPOD command")
            text = text.replace(tripod, 'speed_mps = 0.050\nheading_rad = 0.65\nyaw_rad = 0.40')
            events = (tripod_event(TRIPOD_MIXED_CASES[name], "WALK", .120, .05, -.65, -.25, "WAVE") +
                      tripod_event(55_315, "WALK", .110, .05, .78, -.40))
            return (text.replace("duration_ms = 55500", "duration_ms = 63500")
                    .replace(stand, events + stand.replace("53500", "61500")))
        stage, change, restart = TRIPOD_INTERRUPTION_CASES[name]
        if stage == "reverse":
            events = tripod_event(change, "WALK", .110, .05, math.pi + .12, .20)
        else:
            events = (tripod_event(change, "STAND", .110, 0.0, 0.0, 0.0) +
                      tripod_event(restart, "WALK", .110, .05, .12, .20))
        return text.replace(stand, events + stand)
    if name == "bursts":
        return BURST_SCENARIO.read_text()
    if name == DOUBLE_EXCHANGE_CASE:
        return DOUBLE_EXCHANGE_SCENARIO.read_text()
    if name == LOW_HEIGHT_EXCHANGE_CASE or name in WAVE_HEIGHT_CASES:
        text, count = re.subn(
            r'(^at_ms = 45500\nmode = "WALK"\ngait = "WAVE"\nbody_height_m = )0\.14$',
            r'\g<1>0.12', DOUBLE_EXCHANGE_SCENARIO.read_text(), flags=re.M)
        if count != 1:
            raise ValueError("Expected one second WAVE event at 0.14 m in the double-exchange scenario")
        if name in WAVE_HEIGHT_CASES:
            text, count = re.subn(r"^at_ms = 45500$", "at_ms = 45530", text, flags=re.M)
            if count != 1:
                raise ValueError("Expected one low-height WAVE entry")
            return_ms = 47_340 if name == TRIPOD_FALL_EARLY_CASE else 47_345
            text, count = re.subn(
                r'^at_ms = 47520\nmode = "WALK"\ngait = "TRIPOD"\nbody_height_m = 0\.14\n'
                r'speed_mps = 0\.05\nheading_rad = -1\.57\nyaw_rad = 0\.40$',
                f'at_ms = {return_ms}\nmode = "WALK"\ngait = "TRIPOD"\nbody_height_m = {WAVE_HEIGHT_CASES[name]:.3f}\n'
                'speed_mps = 0.050\nheading_rad = 0.12\nyaw_rad = 0.20', text, flags=re.M)
            if count != 1:
                raise ValueError("Expected one TRIPOD return at 0.14 m in the double-exchange scenario")
        return text
    if name in (WAVE_YAW_RAMP_CASE, TRIPOD_YAW_CONTENTION_CASE, TRIPOD_YAW_HELD_CASE, TRIPOD_YAW_FIRST_CASE):
        contention = name != WAVE_YAW_RAMP_CASE
        held_yaw = name == TRIPOD_YAW_HELD_CASE
        yaw_first = name == TRIPOD_YAW_FIRST_CASE
        extra_settle_ms = 500 if yaw_first else 0
        ramp_ms = 340 if contention else 200
        pattern = (
            r'\[\[events\]\]\nat_ms = 45500\nmode = "WALK"\ngait = "WAVE"\n'
            r'body_height_m = 0\.14\nspeed_mps = 0\.05\nheading_rad = [^\n]+\nyaw_rad = -0\.30\n\n'
        )

        def yaw_ramp(match):
            template = match[0]
            events = []
            for elapsed_ms in range(0, ramp_ms + 1, 20):
                event = template.replace("at_ms = 45500", f"at_ms = {45_500 + elapsed_ms}")
                yaw = 0.20 if held_yaw else 0.20 - 0.50 * elapsed_ms / ramp_ms
                event = event.replace("yaw_rad = -0.30", f"yaw_rad = {yaw:.9f}")
                if yaw_first or (contention and elapsed_ms >= 200):
                    event = event.replace("speed_mps = 0.05", "speed_mps = 0.0")
                events.append(event)
            if contention:
                # Restore translation after the paused part of the ramp and
                # keep walking in WAVE to the recorded receiving-foot overlap.
                resume = template.replace("at_ms = 45500", f"at_ms = {45880 + extra_settle_ms}")
                events.append(resume.replace("yaw_rad = -0.30", "yaw_rad = 0.20") if held_yaw else resume)
            return "".join(events)

        text, count = re.subn(pattern, yaw_ramp, DOUBLE_EXCHANGE_SCENARIO.read_text())
        if count != 1:
            raise ValueError("Expected one second WAVE event with the recorded yaw step")
        if contention:
            text, count = re.subn(r"^at_ms = 47520$", f"at_ms = {48920 + extra_settle_ms}", text, flags=re.M)
            if count != 1:
                raise ValueError("Expected one TRIPOD return after the yaw ramp")
            if yaw_first:
                # Keep the full post-ramp translation and TRIPOD windows.
                text, stand_count = re.subn(r"^at_ms = 53500$", f"at_ms = {53500 + extra_settle_ms}", text, flags=re.M)
                text, duration_count = re.subn(r"^duration_ms = 55500$",
                    f"duration_ms = {55500 + extra_settle_ms}", text, flags=re.M)
                if stand_count != 1 or duration_count != 1:
                    raise ValueError("Expected one final STAND and duration in the yaw-first route")
        return text
    if name == WAVE_PREPARATION_CASE:
        # Preserve the ordinary route until the second WAVE bout. Retain its
        # pose and heading, pause translation, then give the booked foot time
        # to land before requesting TRIPOD.
        pattern = (
            r'(\[\[events\]\]\nat_ms = 45500\nmode = "WALK"\ngait = "WAVE"\n'
            r'body_height_m = 0\.14\nspeed_mps = 0\.05\nheading_rad = [^\n]+\nyaw_rad = [^\n]+\n\n)'
            r'\[\[events\]\]\nat_ms = 47520\n(?=mode = "WALK"\ngait = "TRIPOD"\n)'
        )

        def pause_wave_translation(match):
            wave_event = match[1]
            pause = wave_event.replace("at_ms = 45500", "at_ms = 45700").replace("speed_mps = 0.05", "speed_mps = 0.0")
            resume = wave_event.replace("at_ms = 45500", "at_ms = 45880")
            return wave_event + pause + resume + "[[events]]\nat_ms = 48920\n"

        text, count = re.subn(pattern, pause_wave_translation, DOUBLE_EXCHANGE_SCENARIO.read_text())
        if count != 1:
            raise ValueError("Expected the second WAVE-to-TRIPOD exchange at normal height")
        return text
    changes = (CASES | SCREEN_CASES | NEIGHBORING_CASES)[name]
    text = BASE_SCENARIO.read_text()
    for original, shifted in changes.items():
        text, count = re.subn(rf"^at_ms = {original}$", f"at_ms = {shifted}", text, flags=re.M)
        if count != 1:
            raise ValueError(f"Expected one event at {original} ms in {BASE_SCENARIO}")
    return text


@contextmanager
def process(command, log, env, cwd):
    with subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=env, cwd=cwd) as child:
        try:
            yield child
        finally:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()


def wait_for_simulator_bind(simulator, log, port):
    deadline = time.monotonic() + 5.0
    # Read without moving the shared file offset the simulator uses to write.
    banner = f"[hexapod-physics-sim] serve mode UDP *:{port} ".encode()
    while simulator.poll() is None and time.monotonic() < deadline:
        if banner in os.pread(log.fileno(), 8192, 0):
            return True
        time.sleep(0.02)
    return False


def traces(log, kind):
    log.seek(0)
    prefix = f'{{"kind":"{kind}"'.encode()
    decoder = json.JSONDecoder()
    for line in log:
        start = line.find(prefix)
        if start != -1:
            # The asynchronous logger can share a line with a trace.
            record, _ = decoder.raw_decode(line[start:].decode())
            if record["schema_version"] != 1:
                raise ValueError(f"Unsupported {kind} schema")
            yield record


def read_physics(log):
    frames = {}
    statuses = Counter()
    digest = hashlib.sha256()
    worst_penetration = 0.0
    for frame in traces(log, "foot_physics_trace"):
        seq = frame["sequence_id"]
        if seq != len(frames) + 1 or not math.isclose(frame["dt_s"], PERIOD_US / 1e6, rel_tol=1e-6):
            raise ValueError(f"Missing or invalid physics sample {seq}")
        speed = math.hypot(*(frame["chassis_velocity_sim_mps"][i] for i in (0, 2)))
        feet = tuple((f["plane_clearance_m"], f["normal_impulse_ns"], f["manifold_contact"])
                     for f in frame["legs"])
        if ([f["leg"] for f in frame["legs"]] != list(range(6)) or not math.isfinite(speed) or
                any(not all(math.isfinite(v) for v in f) for f in feet)):
            raise ValueError(f"Invalid physics data at sample {seq}")
        statuses[frame["solver_status"]] += 1
        worst_penetration = max(worst_penetration, -min(f[0] for f in feet))
        frames[seq] = speed, feet
        digest.update(json.dumps(frame, sort_keys=True, allow_nan=False).encode())
    return frames, dict(statuses), worst_penetration, digest.hexdigest()


def foot_target_change(row):
    emitted = row.get("emitted_body_m")
    issued = row.get("previous_issued_foot_body_m")
    measured = row.get("measured_foot_body_m")
    if not all(point is not None and len(point) == 3 and all(map(math.isfinite, point))
               for point in (emitted, issued, measured)):
        return {}
    return {
        "issued_xy_error_m": math.dist(emitted[:2], issued[:2]),
        "measured_xy_error_m": math.dist(emitted[:2], measured[:2]),
        "issued_body_dz_m": emitted[2] - issued[2],
        "measured_body_dz_m": emitted[2] - measured[2],
    }


def score_swings(log, frames, events, stopped_before_consuming=False):
    # Compare each planned tick with the physical state that the controller read.
    # A completed swing must have a contiguous planned-stance sample on each side.
    active = {}
    previous = {}
    score = []
    issued_stance = {}
    for row in traces(log, "foothold_reach_trace"):
        leg, seq = row["leg"], row["sample_id"]
        ms = (row["time_us"] - FIRST_CONTROL_US) / 1000
        if ((seq, leg) in issued_stance or seq not in frames or leg not in range(6) or
                row["time_us"] != FIRST_CONTROL_US + (seq - 1) * PERIOD_US):
            raise ValueError(f"Invalid control/physics trace join for leg {leg}, sample {seq}")
        issued_stance[seq, leg] = row["stance_kinematics"]
        if leg in previous and seq != previous[leg] + 1:
            active.pop(leg, None)
            previous.pop(leg)
        previous[leg] = seq
        if row["planned_stance"]:
            if leg in active:
                start, samples, release = active.pop(leg)
                middle = [f for phase, f, _ in samples if 0.25 <= phase <= 0.75]
                # A gait handoff can skip the middle phase with complete traces.
                # Keep the swing in the denominator and record a clearance miss.
                peak = max((height for height, _, _ in middle), default=None)
                loaded_ms = sum(impulse > 1e-5 for _, impulse, _ in middle) * PERIOD_US / 1000
                first_clear = next((i for i, (_, (height, _, _), _) in enumerate(samples)
                                    if height > CLEARANCE_M), None)
                stance_ms = sum(stance for _, _, stance in samples) * PERIOD_US / 1000
                # The new stance target can move away from the fitted landing
                # even while the raw sample already shows loaded contact.
                plant = None
                if row["stance_kinematics"] and (change := foot_target_change(row)):
                    _, impulse, contact = frames[seq][1][leg]
                    plant = {
                        **change,
                        "normal_load_n": impulse / (PERIOD_US / 1e6),
                        "manifold_contact": contact,
                    }
                score.append({
                    "leg": leg, "start_ms": start, "end_ms": ms, "peak_middle_m": peak,
                    "middle_contact_ms": loaded_ms, "middle_samples": len(middle),
                    "first_clearance_ms": None if first_clear is None else first_clear * PERIOD_US / 1000,
                    "stance_kinematics_ms": stance_ms,
                    "first_swing_command": release,
                    "first_stance_command": plant,
                })
        elif leg in active or (seq - 1, leg) in issued_stance:
            span = 1 - row["duty"]
            if not (0 < span < 1):
                raise ValueError(f"Invalid swing duty at {ms:g} ms")
            phase = (row["phase"] - row["duty"]) / span
            start, samples, release = active.setdefault(leg, (ms, [], None))
            foot = frames[seq][1][leg]
            stance = row["stance_kinematics"]
            samples.append((phase, foot, stance))
            if release is None and not stance:
                release = {
                    "elapsed_ms": ms - start,
                    "safe_to_lift": row["liftoff_safe"],
                    "support_margin_m": row["liftoff_clearance_m"],
                    "scheduled_phase": phase,
                    "gait_time_left_estimate_ms": (1 - phase) * row["nominal_swing_duration_s"] * 1000,
                    "normal_load_n": foot[1] / (PERIOD_US / 1e6),
                    "manifold_contact": foot[2],
                    **foot_target_change(row),
                }
                active[leg] = start, samples, release

    # Check that all six planned legs are recorded for every commanded WALK tick.
    ends = [e["at_ms"] for e in events[1:]]
    last_sample = len(frames)
    for seq in frames:
        if stopped_before_consuming and seq == last_sample and not any((seq, leg) in issued_stance for leg in range(6)):
            # The solver produced the last raw sample. The server stopped before
            # passing it to the controller, so there is no matching command.
            continue
        ms = (seq - 1) * PERIOD_US // 1000
        if events[bisect_right(ends, ms)]["mode"] == "WALK":
            for leg in range(6):
                if (seq, leg) not in issued_stance:
                    raise ValueError(f"Missing WALK trace for leg {leg}, sample {seq}")

    # Join after reading all legs of the release tick. A departing foot or
    # an outgoing swing that has yet to issue stance cannot count as support.
    step_s = PERIOD_US / 1e6
    for swing in score:
        command = swing["first_swing_command"]
        if command is None:
            continue
        seq = round((swing["start_ms"] + command["elapsed_ms"]) * 1000 / PERIOD_US) + 1
        command["loaded_stance_support"] = [
            {"leg": leg, "normal_load_n": impulse / step_s}
            for leg, (_, impulse, contact) in enumerate(frames[seq][1])
            if issued_stance.get((seq, leg), False) and contact and impulse > step_s
        ]
        if seq - 1 in frames:
            preceding_feet = frames[seq - 1][1]
            donor = swing["leg"]
            command["prior_normal_load_n"] = preceding_feet[donor][1] / step_s
            command["unloaded_on_both_samples"] = (
                0.0 <= command["prior_normal_load_n"] <= 1.0 and 0.0 <= command["normal_load_n"] <= 1.0)
            command["loaded_stance_on_both_samples"] = [
                row["leg"] for row in command["loaded_stance_support"]
                if issued_stance.get((seq - 1, row["leg"]), False) and
                preceding_feet[row["leg"]][2] and preceding_feet[row["leg"]][1] > step_s
            ]
    return score


def unapproved_tripod_to_wave_departures(swings, events):
    # The coordinated WAVE executor admits this entry from TRIPOD. Earlier
    # RIPPLE-to-WAVE releases use the separate blended release clock.
    windows = [(event["at_ms"], following["at_ms"]) for previous, event, following in
               zip(events, events[1:], events[2:]) if previous["mode"] == event["mode"] == "WALK" and
               previous["gait"] == "TRIPOD" and event["gait"] == "WAVE"]
    denied = []
    for swing in swings:
        command = swing["first_swing_command"]
        if command is None or command["safe_to_lift"]:
            continue
        at_ms = swing["start_ms"] + command["elapsed_ms"]
        if any(start <= at_ms < end for start, end in windows):
            denied.append({"leg": swing["leg"], "at_ms": at_ms,
                           "normal_load_n": command["normal_load_n"],
                           "support_margin_m": command["support_margin_m"]})
    return denied


def audit_wave_handoff_contacts(log, frames, events):
    """Join the issued stance commands to raw load at each incoming WAVE boundary."""
    boundaries = [(before, after, following) for before, after, following in zip(events, events[1:], events[2:])
                  if before["mode"] == after["mode"] == "WALK" and
                  before["gait"] in ("TRIPOD", "RIPPLE") and after["gait"] == "WAVE"]
    if not boundaries:
        return []

    def first_sample(event):
        return (event["at_ms"] * 1000 + PERIOD_US - 1) // PERIOD_US + 1

    windows = [(first_sample(start), first_sample(end)) for _, start, end in boundaries]
    stance = {(row["sample_id"], row["leg"]): row["stance_kinematics"]
              for row in traces(log, "foothold_reach_trace")
              if any(first - 1 <= row["sample_id"] < end for first, end in windows)}
    minimum_impulse_ns = PERIOD_US / 1e6  # Existing 1 N loaded-touchdown threshold.
    report = []
    for (before, start, _), (first, last) in zip(boundaries, windows):
        outgoing = [leg for leg in range(6) if stance.get((first - 1, leg)) is False]
        touch = {}
        recorded_end = min(last, len(frames) + 1)
        for leg in outgoing:
            loaded_stance = 0
            for seq in range(first, recorded_end):
                _, impulse, contact = frames[seq][1][leg]
                loaded = contact and impulse > minimum_impulse_ns and stance.get((seq, leg), False)
                loaded_stance = loaded_stance + 1 if loaded else 0
                if loaded_stance == 2:
                    touch[leg] = seq
                    break
        departure = next(((seq, leg)
                          for seq in range(first, recorded_end)
                          for leg in range(6)
                          if (stance.get((seq - 1, leg)) is True and stance.get((seq, leg)) is False
                              and (leg not in outgoing or touch.get(leg, last) <= seq))), None)
        overlap = [leg for leg in outgoing if touch.get(leg, last) > departure[0]] if departure else None
        report.append({
            "at_ms": start["at_ms"],
            "from_gait": before["gait"],
            "outgoing_legs": [{"leg": leg, "loaded_touchdown_ms": (touch[leg] - 1) * PERIOD_US / 1000
                               if leg in touch else None} for leg in outgoing],
            "first_new_departure": {"at_ms": (departure[0] - 1) * PERIOD_US / 1000,
                                    "leg": departure[1]} if departure else None,
            "outgoing_pending_at_first_new_departure": overlap,
        })
    return report


def audit_wave_pair_previews(log, events):
    """Summarize the two-step feasibility screen without giving it authority."""
    outcomes = ("missing_loaded_contact", "first_support", "first_travel", "following_step", "complete")
    windows = [{
        "start_ms": start["at_ms"], "end_ms": end["at_ms"], "outcomes": Counter(),
        "first_feasible": None, "reordered_feasible": 0, "longest_followup_s": 0.0,
    } for start, end in zip(events, events[1:])
       if start["mode"] == "WALK" and start["gait"] == "WAVE"]
    durations = ("first_support_s", "first_release_s", "first_swing_s", "second_support_s", "second_swing_s")
    for row in traces(log, "wave_pair_preview"):
        at_ms = (row["time_us"] - FIRST_CONTROL_US) / 1000
        if (row["time_us"] != FIRST_CONTROL_US + (row["sample_id"] - 1) * PERIOD_US or
                row["outcome"] not in range(len(outcomes)) or row["order"] not in (0, 1, 2) or
                len(row["donors"]) != 2 or len(set(row["donors"])) != 2 or
                any(leg not in range(6) for leg in row["donors"]) or
                any(not math.isfinite(row[key]) or row[key] < 0.0 for key in durations)):
            raise ValueError("Invalid WAVE pair preview")
        for window in windows:
            if window["start_ms"] <= at_ms < window["end_ms"]:
                outcome = outcomes[row["outcome"]]
                window["outcomes"][outcome] += 1
                window["longest_followup_s"] = max(window["longest_followup_s"], row["second_swing_s"])
                if outcome == "complete":
                    window["reordered_feasible"] += int(row["order"] != 0)
                    if window["first_feasible"] is None:
                        window["first_feasible"] = {
                            "at_ms": at_ms, "donors": row["donors"],
                            "first_swing_s": row["first_swing_s"], "second_swing_s": row["second_swing_s"],
                            "first_current_slot_s": row.get("first_current_slot_s"),
                            "second_release_s": row.get("second_release_s"),
                            "first_receivers": row.get("first_receivers"),
                            "second_receivers": row.get("second_receivers"),
                        }
                break
    return windows


def audit_ordinary_wave_release_actions(log, frames):
    marker = re.compile(rb"\[wave-ordinary-release\] time_us=(\d+) leg=(\d+) action=(wait|authorize|cancel)")
    actions = []
    log.seek(0)
    for line in log:
        if match := marker.search(line):
            ticks, remainder = divmod(int(match[1]) - FIRST_CONTROL_US, PERIOD_US)
            leg = int(match[2])
            if remainder or ticks + 1 not in frames or leg not in range(6):
                raise ValueError("Ordinary WAVE release action outside the lockstep trace")
            actions.append({"sample_id": ticks + 1, "at_ms": ticks * PERIOD_US / 1000,
                            "leg": leg, "action": match[3].decode()})
    if not actions:
        return actions
    by_sample = {(row["sample_id"], row["leg"]) for row in actions}
    foot_targets = {(row["sample_id"], row["leg"]): row for row in traces(log, "foothold_reach_trace")
                    if (row["sample_id"], row["leg"]) in by_sample}
    for row in actions:
        foot = foot_targets[row["sample_id"], row["leg"]]
        row["stance_kinematics"] = foot["stance_kinematics"]
        row["liftoff_safe"] = foot["liftoff_safe"]
        row["verified"] = (foot["stance_kinematics"] if row["action"] != "authorize"
                           else foot["liftoff_safe"] or foot["stance_kinematics"])
    return actions


def translation_intervals(events):
    # A pose-yaw change alone does not end a continuous body-frame
    # translation command.
    commands = []
    previous = None
    for event in events[:-1]:
        command = {key: value for key, value in event.items() if key not in ("at_ms", "yaw_rad")}
        if command != previous:
            commands.append(event)
        previous = command
    commands.extend(events[-1:])
    for event, following in zip(commands, commands[1:]):
        if event["mode"] == "WALK" and event["speed_mps"] > 0:
            yield event, following["at_ms"]


def progress_by_command(motion, events):
    result = []
    for event, end_ms in translation_intervals(events):
        start_ms = event["at_ms"]
        heading = event["heading_rad"]
        samples = [(t, v[0] * math.cos(heading) + v[1] * math.sin(heading))
                   for t, v in sorted(motion.items()) if start_ms * 1000 <= t < end_ms * 1000]
        coverage = 0.0
        ratio = None
        if len(samples) > 1:
            covered_us = samples[-1][0] - samples[0][0]
            if covered_us > 0:
                coverage = covered_us / (1000 * (end_ms - start_ms))
                displacement = sum((t1 - t0) * (v0 + v1) / 2
                                   for (t0, v0), (t1, v1) in zip(samples, samples[1:]))
                ratio = displacement / (event["speed_mps"] * covered_us)
        result.append({"start_ms": start_ms, "end_ms": end_ms, "gait": event["gait"],
                       "coverage": coverage, "progress_ratio": ratio})
    return result


def audit_contact_wave_fallback(server_log, frames, events, progress, swings, landings):
    samples = {}
    for row in traces(server_log, "contact_wave_fallback"):
        seq, remainder = divmod(row["time_us"] - FIRST_CONTROL_US, PERIOD_US)
        seq += 1
        support = row["confirmed_support"]
        if (remainder or seq != row["sample_id"] or seq not in frames or seq in samples or
                type(support) is not int or not 0 <= support < (1 << 64) or
                any(support & (1 << mask) and mask.bit_count() != 3 for mask in range(64)) or
                not isinstance(row["braking"], bool) or not isinstance(row["walking"], bool) or
                row["demand_scale"] != (0.0 if row["braking"] else .5) or
                (not row["braking"] and not support)):
            raise ValueError("Invalid contact-driven WAVE fallback sample")
        samples[seq] = row

    reports = []
    for event, end_ms in translation_intervals(events):
        start_ms = event["at_ms"]
        first = start_ms * 1000 // PERIOD_US + 1
        after = end_ms * 1000 // PERIOD_US + 1
        fallback = [row for seq, row in samples.items() if first <= seq < after]
        if not fallback:
            continue
        if event["gait"] != "TRIPOD":
            raise ValueError("WAVE fallback outside a TRIPOD request")
        continued = sum(row["walking"] and not row["braking"] for row in fallback)
        brake = sum(row["braking"] for row in fallback)
        owned_landings = [row for row in landings if row["verified"] and
                          start_ms <= row["commit_ms"] <= row["end_ms"] < end_ms]
        relevant_swings = [swing for swing in swings if start_ms <= swing["start_ms"] < end_ms]
        braking_departures = sum(
            samples.get(round(swing["start_ms"] * 1000 / PERIOD_US) + 1, {}).get("braking", False)
            for swing in relevant_swings)
        cleared = sum(swing["peak_middle_m"] is not None and swing["peak_middle_m"] > CLEARANCE_M
                      for swing in relevant_swings)
        segment = next(row for row in progress if row["start_ms"] == start_ms)
        ratio = segment["progress_ratio"]
        fallback_ratio = ratio / .5 if ratio is not None else None
        reports.append({
            "start_ms": start_ms, "end_ms": end_ms,
            "requested_gait": "TRIPOD", "effective_gait": "WAVE",
            "coverage": len(fallback) / (after - first),
            "braking_samples": brake, "continuing_samples": continued,
            "braking_departures": braking_departures,
            "verified_loaded_landings": len(owned_landings),
            "swings_cleared": cleared, "swings_scored": len(relevant_swings),
            "requested_progress_ratio": ratio, "half_speed_progress_ratio": fallback_ratio,
            "controlled_continuation": (
                len(fallback) >= .9 * (after - first) and segment["coverage"] >= .9 and
                all(row["walking"] for row in fallback) and continued > 0 and
                braking_departures == 0 and 0 < cleared == len(relevant_swings) and bool(owned_landings) and
                fallback_ratio is not None and fallback_ratio > MIN_PROGRESS),
        })
    return reports


def command_direction_world(heading, attitude):
    """Rotate the requested body-frame travel axis as the controller does."""
    roll, pitch, yaw = attitude
    x, y = math.cos(heading), math.sin(heading)
    y_rolled, z_rolled = y * math.cos(roll), y * math.sin(roll)
    x_pitched = x * math.cos(pitch) + z_rolled * math.sin(pitch)
    z_pitched = -x * math.sin(pitch) + z_rolled * math.cos(pitch)
    return (x_pitched * math.cos(yaw) - y_rolled * math.sin(yaw),
            x_pitched * math.sin(yaw) + y_rolled * math.cos(yaw),
            z_pitched)


def _travel_dot(a, b):
    return sum(x * y for x, y in zip(a, b, strict=True))


def audit_command_travel(server_log, sim_log, motion, events):
    """Compare travel on common lockstep samples, in the requested direction."""
    simulator = {}
    for row in traces(sim_log, "foot_physics_trace"):
        x, y, z = row["chassis_velocity_sim_mps"]
        simulator[row["sequence_id"]] = (-z, x, y)
    controller = {}
    for row in traces(server_log, "wave_exchange_pose"):
        seq, timestamp = row["sample_id"], row["time_us"]
        elapsed_us = timestamp - FIRST_CONTROL_US
        if elapsed_us != (seq - 1) * PERIOD_US or seq not in simulator or elapsed_us in controller:
            raise ValueError(f"Invalid travel audit sample {seq} at {timestamp}")
        controller[elapsed_us] = row

    audit = []
    for event, end_ms in translation_intervals(events):
        start_ms = event["at_ms"]
        start_us, end_us = start_ms * 1000, end_ms * 1000
        head = event["heading_rad"]
        body_axis = (math.cos(head), math.sin(head), 0.0)
        samples = {}
        telemetry_errors = []
        for t, row in sorted(controller.items()):
            if not start_us <= t <= end_us:
                continue
            axis = command_direction_world(head, row["attitude_rpy_rad"])
            estimated = _travel_dot(axis, row["velocity_world_mps"])
            samples[t] = (
                _travel_dot(axis, row["commanded_velocity_world_mps"]),
                estimated,
                _travel_dot(axis, simulator[row["sample_id"]]),
            )
            if t < end_us and t in motion:
                telemetry_errors.append(abs(_travel_dot(body_axis, motion[t]) - estimated))
        displacement = [0.0, 0.0, 0.0]
        covered_us = 0
        for t, values in samples.items():
            if (following := samples.get(t + PERIOD_US)) is None:
                continue
            for i, (first, second) in enumerate(zip(values, following)):
                displacement[i] += (first + second) * (PERIOD_US / 2e6)
            covered_us += PERIOD_US
        if covered_us:
            requested = event["speed_mps"] * (covered_us / 1e6)
            issued, estimated, simulated = displacement
            audit.append({
                "start_ms": start_ms, "end_ms": end_ms, "gait": event["gait"],
                "coverage": covered_us / (end_us - start_us),
                "requested_m": requested, "issued_m": issued,
                "estimated_m": estimated, "simulated_m": simulated,
                "simulated_progress_ratio": simulated / requested,
                "telemetry_samples_compared": len(telemetry_errors),
                "telemetry_max_projection_error_mps": max(telemetry_errors, default=None),
            })
    return audit


def score_extended_returns(log, frames, swings, events):
    ends = {after["at_ms"]: following["at_ms"]
            for before, after, following in zip(events, events[1:], events[2:])
            if before["mode"] == after["mode"] == "WALK" and
            before["gait"] == "WAVE" and after["gait"] == "TRIPOD"}
    wave_returns = {
        at_ms: {"at_ms": at_ms, "anchor_leg": None, "receiver_leg": None,
                "receiver_selected_ms": None, "support_holds": 0,
                "extended_reservations": 0, "confirmed": []}
        for at_ms in ends
    }
    departures = {}
    for swing in swings:
        if (command := swing["first_swing_command"]) is not None:
            at_ms = swing["start_ms"] + command["elapsed_ms"]
            departures.setdefault(at_ms, []).append(swing)
    event_pattern = re.compile(rb"\[tripod-exchange\] (\w+)_us=(\d+)((?: [^\s=]+=[^\s]+)*)")
    transition = None
    pending = {}
    log.seek(0)
    for line in log:
        match = event_pattern.search(line)
        if match is None:
            continue
        event, stamp, fields = match.groups()
        elapsed = int(stamp) - FIRST_CONTROL_US
        if elapsed < 0 or elapsed % PERIOD_US:
            raise ValueError("Tripod exchange event outside the lockstep clock")
        sample = elapsed // PERIOD_US + 1
        at_ms = elapsed / 1000
        fields = dict(field.split(b"=", 1) for field in fields.split())
        if event == b"transition":
            transition = at_ms if at_ms in wave_returns else None
            pending.clear()
            if transition is not None:
                for field, key in ((b"anchor", "anchor_leg"), (b"receiver", "receiver_leg")):
                    if field in fields:
                        wave_returns[transition][key] = int(fields[field])
        if transition is None or at_ms >= ends[transition]:
            continue
        exchange = wave_returns[transition]
        if event == b"select":
            exchange["receiver_selected_ms"] = at_ms
        if b"leg" not in fields:
            continue
        leg = int(fields[b"leg"])
        if leg not in range(6):
            raise ValueError("Invalid tripod return leg")
        if event == b"hold":
            exchange["support_holds"] += 1
        elif event == b"reserve":
            raw, fitted = float(fields[b"raw_ms"]), float(fields[b"budget_ms"])
            if 0 < raw < fitted and math.isfinite(fitted):
                pending[leg] = (sample, raw, fitted, None)
                exchange["extended_reservations"] += 1
        elif event in (b"clear", b"missed_lift"):
            pending.pop(leg, None)
        elif event == b"command" and leg in pending:
            reserved, raw, fitted, _ = pending[leg]
            if sample > reserved:
                pending[leg] = (reserved, raw, fitted, sample)
        elif event == b"touch" and leg in pending:
            _, raw, fitted, released = pending.pop(leg)
            if fields.get(b"flew") != b"1" or released is None or not released < sample <= len(frames):
                continue
            flight = [seq for seq in range(released, sample)
                      if frames[seq][1][leg][0] > .002 and not frames[seq][1][leg][2]]
            loaded = [seq for seq in range(max(released, sample - 4), sample + 1)
                      if frames[seq][1][leg][1] > 1e-5 and frames[seq][1][leg][2]]
            release_ms = (released - 1) * PERIOD_US / 1000
            swing = next((s for s in swings if s["leg"] == leg and
                          s["start_ms"] <= release_ms < s["end_ms"]), None)
            if (not any(b == a + 1 for a, b in zip(flight, flight[1:])) or
                    not any(b == a + 1 for a, b in zip(loaded, loaded[1:])) or
                    swing is None or (swing["peak_middle_m"] or 0) <= CLEARANCE_M):
                continue
            next_ms = min((time for time in departures if at_ms <= time < ends[transition]),
                          default=None)
            following_release = None
            if next_ms is not None:
                departing = departures[next_ms]
                leaving = {s["leg"] for s in departing}
                next_sample = round(next_ms * 1000 / PERIOD_US) + 1
                following_release = {
                    "at_ms": next_ms,
                    "departing": [{"leg": s["leg"], "middle_clearance_m": s["peak_middle_m"],
                                   **s["first_swing_command"]} for s in departing],
                    "loaded_support": [index for index, (_, impulse, manifold) in
                                       enumerate(frames[next_sample][1])
                                       if index not in leaving and manifold and impulse > 1e-5],
                }
            exchange["confirmed"].append({
                "leg": leg, "release_ms": release_ms, "touchdown_ms": at_ms,
                "nominal_slot_ms": raw, "fitted_slot_ms": fitted,
                "clear_samples": len(flight), "loaded_touchdown_samples": len(loaded),
                "middle_clearance_m": swing["peak_middle_m"],
                "following_release": following_release,
            })
    return list(wave_returns.values())


def score_tripod_travel(log, swings, returns):
    by_release = {(s["start_ms"] + command["elapsed_ms"], s["leg"]): s
                  for s in swings if (command := s["first_swing_command"]) is not None}
    windows = {}
    for exchange in returns:
        for record in exchange["confirmed"]:
            group = record["following_release"]
            if group is None:
                continue
            start = round(group["at_ms"] * 1000 / PERIOD_US) + 1
            for entry in group["departing"]:
                leg = entry["leg"]
                swing = by_release[group["at_ms"], leg]
                end = round(swing["end_ms"] * 1000 / PERIOD_US) + 1
                windows[(start, leg)] = (end, entry)

    samples = {window: {} for window in windows}
    previews = {window: {} for window in windows}
    for row in traces(log, "foothold_reach_trace"):
        for window, (end, _) in windows.items():
            start, leg = window
            sample = row["sample_id"]
            if row["leg"] == leg and start - 1 <= sample <= end:
                samples[window][sample] = row

    for row in traces(log, "tripod_travel_preview"):
        sample = row["sample_id"]
        if row["time_us"] != FIRST_CONTROL_US + (sample - 1) * PERIOD_US:
            raise ValueError("Tripod travel preview outside the lockstep clock")
        for window in windows:
            start, leg = window
            if row["leg"] == leg and 5 <= start - sample <= 35:
                if sample in previews[window]:
                    raise ValueError("Duplicate tripod travel preview")
                previews[window][sample] = row

    report = []
    step_s = PERIOD_US / 1e6
    for window, (end, entry) in windows.items():
        start, leg = window
        rows = samples[window]
        positions = [rows.get(seq, {}).get("previous_issued_joints_rad")
                     for seq in range(start, end + 1)]
        record = {"leg": leg, "release_ms": (start - 1) * PERIOD_US / 1000,
                  "issued_window_s": (end - start) * step_s, "previews": []}
        report.append(record)
        if any(q is None or len(q) != 3 or not all(map(math.isfinite, q)) for q in positions):
            record["status"] = "missing_issued_path"
            continue
        preceding = rows.get(start - 1)
        if preceding is not None and preceding["stance_kinematics"]:
            record["release_target_jump_m"] = math.dist(preceding["emitted_body_m"],
                                                         rows[start]["emitted_body_m"])
            record["prior_stance_workspace_xy_hit"] = preceding["workspace_xy_hit"]
        release = rows[start]
        if release["previous_issued_foot_body_m"] is not None:
            record["release_step_from_issued_m"] = math.dist(
                release["previous_issued_foot_body_m"], release["emitted_body_m"])
        first_steps = min(len(positions) - 1, 100_000 // PERIOD_US)
        record["peak_target_step_first_100ms_m"] = max(
            math.dist(rows[seq - 1]["emitted_body_m"], rows[seq]["emitted_body_m"])
            for seq in range(start + 1, start + first_steps + 1))
        phase_samples = [(rows[seq]["swing_tau_raw"], rows[seq]["swing_tau_used"])
                         for seq in range(start, start + first_steps + 1)
                         if rows[seq]["swing_tau_raw"] >= 0.0]
        record["peak_contact_phase_advance_first_100ms"] = max(
            (max(0.0, applied - scheduled) for scheduled, applied in phase_samples), default=None)
        record["contact_phase_rewinds_first_100ms"] = sum(
            after[0] >= before[0] and after[1] < before[1] - 1e-6
            for before, after in zip(phase_samples, phase_samples[1:]))
        record["first_issued_step_peak_rad"] = max(
            abs(after - before) for before, after in zip(positions[0], positions[1]))
        steps = [tuple(b - a for a, b in zip(before, after))
                 for before, after in zip(positions, positions[1:])]
        record["issued_travel_rad"] = [math.fsum(map(abs, joint_steps)) for joint_steps in zip(*steps)]
        record["status"] = "no_causal_preview"
        for minimum_age_ms in (25, 75):
            eligible = [seq for seq in previews[window]
                        if minimum_age_ms <= (start - seq) * PERIOD_US / 1000 <= minimum_age_ms + 50]
            if not eligible:
                continue
            seq = max(eligible)
            forecast = previews[window][seq]
            positive, negative = forecast["positive_radps"], forecast["negative_radps"]
            if (len(positive) != 3 or len(negative) != 3 or
                    any(not math.isfinite(v) or v <= 0 for v in (*positive, *negative))):
                raise ValueError("Invalid tripod travel rate limits")
            required_steps = [max(abs(delta) / (positive[j] if delta >= 0 else negative[j])
                                  for j, delta in enumerate(deltas)) for deltas in steps]
            issued_floor_s = math.fsum(required_steps)
            sampled = forecast.get("sampled_floor_s")
            record["status"] = "scored"
            record["previews"].append({
                "age_ms": (start - seq) * PERIOD_US / 1000,
                "predicted_lead_ms": forecast["lead_s"] * 1000,
                "predicted_swing_s": forecast["swing_s"],
                "predicted_slot_s": forecast["slot_s"],
                "predicted_waypoint_floor_s": forecast["waypoint_floor_s"],
                "issued_path_floor_s": issued_floor_s,
                "waypoint_floor_error_s": forecast["waypoint_floor_s"] - issued_floor_s,
                "predicted_sampled_floor_s": sampled,
                "sampled_floor_error_s": None if sampled is None else sampled - issued_floor_s,
                "scheduled_time_at_release_s": entry["gait_time_left_estimate_ms"] / 1000,
                "ticks_at_limit": sum(duration >= step_s * (1 - 1e-6) for duration in required_steps),
                "ticks_over_limit": sum(duration > step_s * (1 + 1e-6) for duration in required_steps),
            })
    return report


def audit_wave_slots(log, frames, swings):
    proposed = re.compile(
        rb"\[wave-swing-feasibility\] time_us=(\d+) leg=(\d+) available_ms=([\d.]+)"
        rb" nominal_ms=\S+ shortest_slot_ms=\S+ candidate=1 clearance_mm=([\d.]+)")
    ended = re.compile(
        rb"\[wave-swing-slot\] time_us=(\d+) leg=(\d+) predicted_ms=\S+ actual_ms=([\d.]+)"
        rb" planned_stance=([01]) candidate=([01])")
    booked = re.compile(
        rb"\[wave-slot-book\] start_us=(\d+) leg=(\d+) duration_ms=[\d.]+ granted=([01])")
    closed = re.compile(
        rb"\[wave-slot-end\] time_us=(\d+) leg=(\d+) start_us=(\d+) reason=(\w+)")
    lifting = re.compile(
        rb"\[wave-swing-execution\] time_us=(\d+) leg=(\d+) phase=(\w+) tau=([\d.]+) "
        rb"load_n=([-\d.]+) booked_ms=([\d.]+) executed_ms=([\d.]+)")
    records = {}
    log.seek(0)
    for line in log:
        if match := proposed.search(line):
            stamp, leg = int(match[1]), int(match[2])
            ticks, remainder = divmod(stamp - FIRST_CONTROL_US, PERIOD_US)
            if remainder or ticks + 1 not in frames or leg not in range(6):
                raise ValueError("WAVE slot request outside the lockstep trace")
            _, impulse, contact = frames[ticks + 1][1][leg]
            at_ms = ticks * PERIOD_US / 1000
            swing = next((s for s in swings if s["leg"] == leg and
                          s["start_ms"] <= at_ms < s["end_ms"]), None)
            records[stamp, leg] = {
                "leg": leg, "at_ms": at_ms, "fit_slot_ms": float(match[3]),
                "predicted_clearance_mm": float(match[4]),
                "observed_contact_at_release": contact,
                "observed_load_at_release_n": impulse * 1e6 / PERIOD_US,
                "measured_swing": swing,
            }
        if match := ended.search(line):
            actual_ms = float(match[3])
            key = int(match[1]) - round(actual_ms * 1000), int(match[2])
            if key in records:
                records[key].update(
                    executed_ms=actual_ms, ended_in_planned_stance=match[4] == b"1",
                    executed_replacement=match[5] == b"1")
        if match := booked.search(line):
            key = int(match[1]), int(match[2])
            if key in records:
                records[key]["reservation_granted"] = match[3] == b"1"
        if match := closed.search(line):
            key = int(match[3]), int(match[2])
            if key in records:
                records[key]["reservation_end_ms"] = (int(match[1]) - FIRST_CONTROL_US) / 1000
                records[key]["reservation_end_reason"] = match[4].decode()
        if match := lifting.search(line):
            stamp, leg = int(match[1]), int(match[2])
            key = stamp, leg
            row = records.setdefault(key, {
                "leg": leg,
                "at_ms": (stamp - FIRST_CONTROL_US) / 1000,
            })
            row.update(execution_phase=match[3].decode(), execution_tau=float(match[4]),
                       execution_load_n=float(match[5]), booked_ms=float(match[6]),
                       executed_ms=float(match[7]))
    return list(records.values())


def read_wave_step_events(log, frames):
    pattern = re.compile(
        rb"\[wave-step-(commit|end|defer|skip|ordinary|ordinary-end)\] time_us=(\d+) leg=(\d+)"
        rb"(?: slot_ms=([\d.]+)(?: loaded_window_ms=([\d.]+))?(?: owner_deadline_us=(\d+))?"
        rb"(?: touchdown_applied=([01]))?(?: staged_cutoff_ms=([\d.]+))?|"
        rb" start_us=(\d+) outcome=(\w+))?")
    log.seek(0)
    events = []
    for line in log:
        if match := pattern.search(line):
            (kind, stamp, leg, duration, loaded_window, owner_deadline, touchdown_applied,
             staged_cutoff, start, outcome) = match.groups()
            us = int(stamp) - FIRST_CONTROL_US
            if int(leg) not in range(6) or us < 0 or us % PERIOD_US:
                raise ValueError("WAVE step event outside the lockstep trace")
            row = {"event": kind.decode(), "at_ms": us / 1000, "leg": int(leg)}
            if ((kind in (b"end", b"ordinary-end") and outcome is None) or
                    (kind == b"commit" and duration is None)):
                raise ValueError("WAVE step event is missing its outcome or slot")
            frame = frames.get(us // PERIOD_US + 1)
            if frame is not None:
                clearance, impulse, contact = frame[1][int(leg)]
                row.update(clearance_m=clearance, normal_load_n=impulse * 1e6 / PERIOD_US,
                           manifold_contact=contact)
            if duration:
                row["slot_ms"] = float(duration)
            if loaded_window and float(loaded_window) > 0:
                row["loaded_window_ms"] = float(loaded_window)
                if not 0 < row["loaded_window_ms"] <= 80.0:
                    raise ValueError("WAVE loaded touchdown window exceeds its limit")
            if owner_deadline:
                row["owner_deadline_ms"] = (int(owner_deadline) - FIRST_CONTROL_US) / 1000
            if touchdown_applied is not None:
                row["touchdown_applied"] = touchdown_applied == b"1"
            if staged_cutoff and float(staged_cutoff) > 0:
                row["staged_cutoff_ms"] = float(staged_cutoff)
                if not 0 < row["staged_cutoff_ms"] < row["slot_ms"]:
                    raise ValueError("WAVE staged clearance cutoff is outside the flight slot")
            if outcome:
                row["commit_ms"] = (int(start) - FIRST_CONTROL_US) / 1000
                row["outcome"] = outcome.decode()
            events.append(row)
    return events


def booked_transfer_outcome(booking, transfers):
    return next((event for event in transfers
                 if event["leg"] == booking["leg"] and event["action"] in ("release", "skip")
                 and booking["at_ms"] < event["at_ms"] <= booking["deadline_ms"] + PERIOD_US / 1000),
                None)


def audit_wave_opening_interruption(log, frames, swings, opening, interruption):
    """Check the old opening is retired and the plant supports a new departure."""
    stage, change_ms, restart_ms = interruption
    change = change_ms * 1000 // PERIOD_US + 1
    restart = restart_ms * 1000 // PERIOD_US + 1
    marker = re.compile(rb"\[wave-(handoff|opening-height)\] time_us=(\d+) (?:action=(\w+)|"
                        rb"requested_m=(\S+) issued_m=(\S+))")
    actions = []
    height_samples = set()
    log.seek(0)
    for line in log:
        if match := marker.search(line):
            tick, remainder = divmod(int(match[2]) - FIRST_CONTROL_US, PERIOD_US)
            sample = tick + 1
            if remainder or sample not in frames:
                raise ValueError("Invalid WAVE opening interruption trace sample")
            if match[1] == b"handoff":
                actions.append((sample, match[3].decode()))
            elif float(match[5]) > float(match[4]):
                height_samples.add(sample)

    opening_at_ms = opening["at_ms"] if opening else None
    start = opening_at_ms * 1000 // PERIOD_US + 1 if opening else change
    expected_end = "reversed" if stage == "reverse" else "mode_changed"
    began = (start, "drain") in actions
    flight_draining = not any(start <= seq < change and kind == "touchdown" for seq, kind in actions)
    height_active = change - 1 in height_samples
    active_at_change = flight_draining if stage == "drain_stop" else height_active
    waiting = [seq for seq, kind in actions if seq >= change and kind == "restart_wait"]
    renewed = [seq for seq, kind in actions if seq >= change and kind == "restart_loaded"]
    renewal = renewed[0] if len(renewed) == 1 else None
    cancelled = (change, expected_end) in actions and not any(
        seq >= change and (renewal is None or seq < renewal) for seq in height_samples)

    stance_before_restart = stage == "reverse"
    recovery_ms = None
    if stage != "reverse":
        loaded = [seq for seq in range(change, restart) if seq in frames and
                  all(contact and impulse > PERIOD_US / 1e6 for _, impulse, contact in frames[seq][1])]
        recovered = next((b for a, b in zip(loaded, loaded[1:]) if b == a + 1), None)
        if recovered is not None:
            recovery_ms = (recovered - change) * PERIOD_US / 1000
            stance_before_restart = True

    departures = {}
    for swing in swings:
        command = swing["first_swing_command"]
        if command is None:
            continue
        at_ms = swing["start_ms"] + command["elapsed_ms"]
        if at_ms >= change_ms:
            seq = round(at_ms * 1000 / PERIOD_US) + 1
            departures.setdefault(seq, {})[swing["leg"]] = command["safe_to_lift"]
    first = min(departures, default=None)
    loaded_support = []
    if first in frames:
        loaded_support = [leg for leg, (_, impulse, contact) in enumerate(frames[first][1])
                          if leg not in departures[first] and contact and impulse > PERIOD_US / 1e6]
    departure_verified = (first is not None and first >= restart and all(departures[first].values())
                          and len(loaded_support) >= 3)
    renewal_verified = (waiting == [restart] and renewal is not None
                        and first is not None and restart < renewal < first)
    if renewal_verified:
        # Each leg must register a fresh loaded pair on the same
        # stance command used by the controller for the observation.
        stance = {(row["sample_id"], row["leg"]) for row in traces(log, "foothold_reach_trace")
                  if restart - 1 <= row["sample_id"] < renewal and row["stance_kinematics"]}
        for leg in range(6):
            loaded = []
            for seq in range(restart, renewal + 1):
                if seq not in frames:
                    continue
                _, impulse, contact = frames[seq][1][leg]
                if (seq - 1, leg) in stance and contact and impulse > PERIOD_US / 1e6:
                    loaded.append(seq)
            renewal_verified &= any(b == a + 1 for a, b in zip(loaded, loaded[1:]))
    return {
        "stage": stage,
        "change_ms": change_ms,
        "restart_ms": restart_ms,
        "drain_started": began,
        "active_at_change": active_at_change,
        "opening_cancelled": cancelled,
        "six_loaded_feet_ms": recovery_ms,
        "restart_loaded_ms": (renewal - 1) * PERIOD_US / 1000 if renewal is not None else None,
        "restart_loaded_verified": renewal_verified,
        "first_departure_ms": (first - 1) * PERIOD_US / 1000 if first is not None else None,
        "first_departure_loaded_support": loaded_support,
        "verified": (began and active_at_change and cancelled and stance_before_restart
                     and renewal_verified and departure_verified),
    }


def classify_clearance_misses(misses, bookings, transfers, events):
    """Explain each scored miss using the issued command and reservation evidence."""
    boundaries = [event["at_ms"] for event in events]
    results = []
    for miss in misses:
        leg = miss["leg"]
        start_ms, end_ms = miss["start_ms"], miss["end_ms"]
        command = miss["first_swing_command"]
        issue_ms = start_ms + command["elapsed_ms"] if command else None
        gait = events[bisect_right(boundaries, start_ms) - 1]["gait"]
        issue_gait = events[bisect_right(boundaries, issue_ms) - 1]["gait"] if command else None
        related = [booking for booking in bookings
                   if booking["leg"] == leg and booking["release_ms"] < end_ms
                   and booking["deadline_ms"] >= start_ms]
        unresolved = []
        for booking in related:
            outcome = booked_transfer_outcome(booking, transfers)
            if outcome is None or outcome["action"] == "skip":
                unresolved.append(booking["at_ms"])
        if command:
            category = "issued_swing_clearance"
        elif unresolved:
            category = "reservation_without_release"
        else:
            category = "no_swing_command"
        results.append({"leg": leg, "start_ms": start_ms, "end_ms": end_ms,
                        "category": category, "scheduled_gait": gait, "issued_gait": issue_gait,
                        "issued_ms": issue_ms, "unreleased_bookings_ms": unresolved})
    return results


def audit_deferred_wave_steps(step_events):
    """Associate scheduler markers by leg and executor completion by commit time."""
    pending = {}
    committed = {}
    records = []
    for event in step_events:
        leg, at_ms, kind = event["leg"], event["at_ms"], event["event"]
        if kind == "defer":
            if leg in pending:
                pending[leg]["superseded_at_ms"] = at_ms
            record = {"leg": leg, "deferred_at_ms": at_ms}
            pending[leg] = record
            records.append(record)
        elif kind == "skip" and leg in pending:
            pending.pop(leg)["skipped_at_ms"] = at_ms
        elif kind in ("commit", "ordinary") and leg in pending:
            record = pending.pop(leg)
            field = "commit_at_ms" if kind == "commit" else "ordinary_command_at_ms"
            record[field] = at_ms
            record["wait_ms"] = at_ms - record["deferred_at_ms"]
            committed[kind, leg, at_ms] = record
        elif kind in ("end", "ordinary-end"):
            start_kind = "commit" if kind == "end" else "ordinary"
            record = committed.pop((start_kind, leg, event["commit_ms"]), None)
            if record is not None:
                record.update(finished_at_ms=at_ms, outcome=event["outcome"])
    return records


def audit_skipped_wave_fit_budgets(log, events):
    """Find the last nearby preparation attempt preceding each scheduler skip."""
    report = []
    previous = {}
    for event in events:
        leg, at_ms = event["leg"], event["at_ms"]
        if event["event"] == "skip":
            report.append({"leg": leg, "skipped_at_ms": at_ms,
                           "since_ms": max(at_ms - 1000, previous.get(leg, 0))})
        previous[leg] = at_ms
    if not report:
        return report
    pattern = re.compile(
        rb"\[wave-exchange-fit\] time_us=(\d+) leg=(\d+) donor_n=\S+"
        rb" left_s=(\S+) support_s=(\S+) support_limit=(\d+) support_leg=(-?\d+)"
        rb" budget_s=(\S+) shortest_s=(\S+) fit=([01]) stage=prepare ")
    limit_names = ("none", "missing_geometry", "reach_inset", "joint_reach", "margin")
    log.seek(0)
    for line in log:
        match = pattern.search(line)
        if not match:
            continue
        stamp, leg = int(match[1]), int(match[2])
        at_ms = (stamp - FIRST_CONTROL_US) / 1000
        for step in report:
            if step["leg"] != leg or not step["since_ms"] <= at_ms <= step["skipped_at_ms"]:
                continue
            left, support, budget, shortest = map(float, (match[3], match[4], match[7], match[8]))
            limit, limit_leg = int(match[5]), int(match[6])
            if not all(map(math.isfinite, (left, support, budget, shortest))) or limit >= len(limit_names):
                continue
            step["last_preparation_fit"] = {
                "at_ms": at_ms, "scheduled_time_left_s": left, "support_horizon_s": support,
                "limiting_constraint": limit_names[limit],
                "limiting_leg": limit_leg if limit_leg >= 0 else None,
                "available_swing_s": budget, "shortest_candidate_s": shortest if shortest >= 0 else None,
                "trajectory_fit": match[9] == b"1",
            }
    for step in report:
        del step["since_ms"]
    return report


def ordinary_wave_step_proof(events, deferred, swings, frames):
    """Require an issued swing and independent two-sample physics proof."""
    starts = Counter((row["leg"], row["at_ms"]) for row in events if row["event"] == "ordinary")
    ends = [row for row in events if row["event"] == "ordinary-end"]
    if starts != Counter((row["leg"], row["commit_ms"]) for row in ends):
        return False
    if not ends:
        return True
    claimed = {(row["leg"], row["ordinary_command_at_ms"]) for row in deferred
               if "ordinary_command_at_ms" in row}
    commands = {(s["leg"], s["start_ms"] + s["first_swing_command"]["elapsed_ms"])
                for s in swings if s["first_swing_command"] and s["first_swing_command"]["safe_to_lift"]}
    if set(starts) - (claimed & commands) or any(count != 1 for count in starts.values()):
        return False
    return all(physical_wave_landing(end, frames) for end in ends)


def wave_landing_evidence(leg, start_ms, end_ms, frames):
    # The departure tick is the state read before commanding swing.
    first = round(start_ms * 1000 / PERIOD_US) + 2
    last = round(end_ms * 1000 / PERIOD_US) + 1
    evidence = {"peak_clearance_m": None, "clearance_confirmed_ms": None,
                "first_contact_after_clearance_ms": None,
                "loaded_contact_confirmed_ms": None, "loaded_at_end": False,
                "complete_clearance_observation": False}
    if first > last or first not in frames or last not in frames:
        return evidence
    evidence["complete_clearance_observation"] = True
    clearance_ticks = loaded_ticks = 0
    for sequence in range(first, last + 1):
        if sequence not in frames:
            evidence["complete_clearance_observation"] = False
            clearance_ticks = loaded_ticks = 0
            continue
        height, impulse, contact = frames[sequence][1][leg]
        peak = evidence["peak_clearance_m"]
        evidence["peak_clearance_m"] = height if peak is None else max(peak, height)
        at_ms = (sequence - 1) * PERIOD_US / 1000
        clearance_ticks = clearance_ticks + 1 if not contact and height >= .002 else 0
        if clearance_ticks == 2 and evidence["clearance_confirmed_ms"] is None:
            evidence["clearance_confirmed_ms"] = at_ms
        if evidence["clearance_confirmed_ms"] is not None and contact:
            if evidence["first_contact_after_clearance_ms"] is None:
                evidence["first_contact_after_clearance_ms"] = at_ms
            loaded = impulse > PERIOD_US / 1e6
        else:
            loaded = False
        loaded_ticks = loaded_ticks + 1 if loaded else 0
        if loaded_ticks == 2 and evidence["loaded_contact_confirmed_ms"] is None:
            evidence["loaded_contact_confirmed_ms"] = at_ms
    evidence["loaded_at_end"] = loaded_ticks >= 2
    return evidence


def staged_departure_evidence(commit, end_ms, frames):
    cutoff_ms = commit["at_ms"] + commit["staged_cutoff_ms"]
    report = {"cutoff_ms": cutoff_ms, "clear_at_cutoff": None, "confirmed_elapsed_ms": None}
    first = round(commit["at_ms"] * 1000 / PERIOD_US) + 2
    cutoff = math.ceil((cutoff_ms * 1000 - 1e-6) / PERIOD_US) + 1
    sample_ms = (cutoff - 1) * PERIOD_US / 1000
    if end_ms < sample_ms or cutoff - 1 < first or not all(k in frames for k in (cutoff - 1, cutoff)):
        return report
    def is_clear(sequence):
        height, _, contact = frames[sequence][1][commit["leg"]]
        return not contact and height >= .002
    report["clear_at_cutoff"] = is_clear(cutoff - 1) and is_clear(cutoff)
    if report["clear_at_cutoff"]:
        start = cutoff - 1
        while start > first and start - 1 in frames and is_clear(start - 1):
            start -= 1
        report["confirmed_elapsed_ms"] = start * PERIOD_US / 1000 - commit["at_ms"]
    return report


def physical_wave_landing(end, frames):
    if end["outcome"] != "landed" or end["at_ms"] <= end["commit_ms"]:
        return False
    return wave_landing_evidence(end["leg"], end["commit_ms"], end["at_ms"], frames)["loaded_at_end"]


def audit_serial_wave_lifts(log, frames, *, require_reacquired_support=False, allow_receiver_dwell=False):
    def indexed(kind):
        rows = {}
        for row in traces(log, kind):
            seq = row["sample_id"]
            if (seq in rows or seq not in frames or row["leg"] not in range(6)
                    or row["time_us"] != FIRST_CONTROL_US + (seq - 1) * PERIOD_US):
                raise ValueError("Invalid owned WAVE lift trace")
            rows[seq] = row
        return rows

    starts = indexed("contact_wave_owned_start")
    ends = indexed("contact_wave_owned_end")
    wire_clearance = {}
    for row in traces(log, "contact_wave_owned_clearance"):
        seq, leg = row["sample_id"], row["leg"]
        key = seq, leg
        if key in wire_clearance or seq not in frames or leg not in range(6) or not math.isfinite(row["clearance_m"]):
            raise ValueError("Invalid simulator clearance sample for owned WAVE lift")
        wire_clearance[key] = row["clearance_m"]
    certificates = {}
    if require_reacquired_support or any(row.get("backup_mask") for row in starts.values()):
        for row in traces(log, "pending_wave_capture"):
            seq = row["sample_id"]
            if seq in certificates or seq not in frames or row["time_us"] != FIRST_CONTROL_US + (seq - 1) * PERIOD_US:
                raise ValueError("Invalid reacquired support trace")
            certificates[seq] = row
    started = sorted(starts)
    finished = sorted(ends)
    final_sample = max(frames, default=0)
    dwell = 80_000 // PERIOD_US
    phases = {}
    issued_stance = {}
    if started:
        for row in traces(log, "foothold_reach_trace"):
            seq, foot = row["sample_id"], row["leg"]
            if started[0] - dwell - 1 <= seq <= (finished[-1] if finished else final_sample):
                phases[seq, foot] = row["planned_stance"]
                issued_stance[seq, foot] = row.get("stance_kinematics")
    steps = []
    for start, end, next_start in zip(started, finished, started[1:] + [final_sample + 1]):
        leg = starts[start]["leg"]
        support = starts[start]["support_mask"]
        backup = starts[start].get("backup_mask", 0)
        receiver_dwell = starts[start].get("receiver_dwell", False)
        if (type(receiver_dwell) is not bool or (receiver_dwell and
                (not allow_receiver_dwell or not require_reacquired_support or backup or len(steps) != 1 or
                 not steps[0]["verified"] or steps[0]["backup_support_verified"] is not True))):
            raise ValueError("Invalid receiver dwell for owned WAVE lift")
        if not 0 < support < 64 or support.bit_count() != 3 or support & (1 << leg):
            raise ValueError("Invalid support mask for owned WAVE lift")
        if (type(backup) is not int or not 0 <= backup < 64 or
                (backup and (backup.bit_count() != 3 or backup & (1 << leg) or
                             (backup | support).bit_count() != 5))):
            raise ValueError("Invalid prepared backup mask for owned WAVE lift")
        if not start < end < next_start or ends[end]["leg"] != leg:
            break
        first_ms, last_ms = ((seq - 1) * PERIOD_US / 1000 for seq in (start, end))
        evidence = wave_landing_evidence(leg, first_ms, last_ms, frames)
        load_limit = PERIOD_US / 1e6
        release_verified = all(
            seq in frames
            and frames[seq][1][leg][2] and 0 <= frames[seq][1][leg][1] <= load_limit
            and all(contact and impulse > load_limit
                    for foot, (_, impulse, contact) in enumerate(frames[seq][1]) if support & (1 << foot))
            for seq in (start - 1, start))
        def support_dwell_verified(mask):
            certificate = certificates.get(start, {})
            if certificate.get("stage") != "brake" or not certificate["sustained_triangles"] & (1 << mask):
                return False
            if receiver_dwell and not all(contact for _, _, contact in frames[start][1]):
                return False
            for seq in range(start - dwell, start + 1):
                if seq not in frames or certificates.get(seq, {}).get("stage") != "brake":
                    return False
                if receiver_dwell and not all(issued_stance.get((seq - 1, foot)) is True for foot in range(6)):
                    return False
                for foot, (gap, impulse, contact) in enumerate(frames[seq][1]):
                    if mask & (1 << foot):
                        if not contact or not impulse > load_limit:
                            return False
                    elif receiver_dwell:
                        if not abs(gap) <= .001:
                            return False
                    elif not contact:
                        return False
            return True
        reacquired_support_verified = support_dwell_verified(support) if require_reacquired_support or backup else None
        backup_verified = support_dwell_verified(backup) if backup else None
        exclusive = all(
            phases.get((seq, foot)) is True
            for seq in range(start, end) for foot in range(6) if foot != leg)
        clearance_errors = [abs(wire_clearance[seq, leg] - frames[seq][1][leg][0])
                            for seq in range(start + 1, end + 1) if (seq, leg) in wire_clearance]
        peak_error_m = max(clearance_errors, default=None)
        clearance_agrees = len(clearance_errors) == end - start and peak_error_m <= 1e-7
        steps.append({
            "leg": leg, "start_ms": first_ms, "end_ms": last_ms, "support_mask": support,
            "peak_planar_speed_mps": max(frames[seq][0] for seq in range(start, end + 1)),
            "release_verified": release_verified, "exclusive_ownership": exclusive,
            "reacquired_support_verified": reacquired_support_verified,
            "backup_mask": backup or None, "backup_support_verified": backup_verified,
            "receiver_dwell": receiver_dwell,
            "plane_clearance_agrees": clearance_agrees, "peak_wire_clearance_error_m": peak_error_m,
            "outcome": ends[end]["outcome"], **evidence,
            "verified": (release_verified and reacquired_support_verified is not False and backup_verified is not False
                         and exclusive and clearance_agrees and ends[end]["landed"] is True
                         and evidence["complete_clearance_observation"] and evidence["loaded_at_end"]
                         and last_ms - first_ms <= 580),
        })
    return {"starts": len(starts), "ends": len(ends), "steps": steps,
            "two_verified_lifts": len(starts) == len(ends) == len(steps) == 2
            and steps[0]["leg"] != steps[1]["leg"] and all(step["verified"] for step in steps)}


def audit_withheld_approach_slots(log, frames, misses):
    """Find scheduled slots that stayed loaded with no issued departure."""
    candidates = [m for m in misses if m["first_swing_command"] is None and
                  m["stance_kinematics_ms"] == m["end_ms"] - m["start_ms"]]
    if not candidates:
        return []
    approach = {r["sample_id"]: r for r in traces(log, "pending_wave_capture")}
    commands = {(r["sample_id"], r["leg"]): r for r in traces(log, "foothold_reach_trace")}
    blocked = []
    for miss in candidates:
        leg = miss["leg"]
        first, last = (round(miss[k] * 1000 / PERIOD_US) + 1 for k in ("start_ms", "end_ms"))
        if first <= 1 or last <= first:
            continue
        supported = True
        missing_endpoints = 0
        previous_contact = True
        for seq in range(first - 1, last + 1):
            r = commands.get((seq, leg), {})
            if (seq not in frames or r.get("time_us") != FIRST_CONTROL_US + (seq - 1) * PERIOD_US or
                    r.get("stance_kinematics") is not True):
                supported = False
                break
            gap, impulse, contact = frames[seq][1][leg]
            if not abs(gap) <= .001 or not impulse > PERIOD_US / 1e6:
                supported = False
                break
            if not contact:
                if not previous_contact or seq in (first - 1, last):
                    supported = False
                    break
                missing_endpoints += 1
            previous_contact = contact
            if first <= seq < last:
                phase = approach.get(seq, {})
                if (phase.get("time_us") != r["time_us"] or phase.get("stage") != "approach" or
                        phase.get("approach_scale") != 0.0 or r.get("planned_stance") is not False or
                        r.get("liftoff_safe") is not False):
                    supported = False
                    break
            elif r.get("planned_stance") is not True:
                supported = False
                break
        if supported:
            blocked.append({"leg": leg, "start_ms": miss["start_ms"], "end_ms": miss["end_ms"],
                            "intervals_without_endpoint": missing_endpoints})
    return blocked


def loaded_owned_wave_landings(events, frames):
    ends = {(e["leg"], e["commit_ms"]): e for e in events if e["event"] == "end"}
    proofs = []
    for commit in (e for e in events if e["event"] == "commit" and "loaded_window_ms" in e):
        leg, start_ms = commit["leg"], commit["at_ms"]
        end = ends.get((leg, start_ms))
        # Prefer the original owner return deadline when logged. The executor may
        # publish a longer loaded_window_ms for confirmation, but landings must
        # still close inside the same owner budget the controller committed to.
        if "owner_deadline_ms" in commit:
            deadline_ms = commit["owner_deadline_ms"]
        else:
            deadline_ms = start_ms + commit["slot_ms"] + commit["loaded_window_ms"]
        end_ms = end["at_ms"] if end else None
        evidence = wave_landing_evidence(leg, start_ms, end_ms if end else deadline_ms, frames)
        outcome = end["outcome"] if end else None
        rise_observation = None
        if end and evidence["complete_clearance_observation"]:
            confirmed_ms = evidence["clearance_confirmed_ms"]
            if confirmed_ms is not None:
                rise_observation = {"kind": "observed_clearance", "elapsed_ms": confirmed_ms - start_ms}
            elif outcome == "missed_lift":
                rise_observation = {"kind": "clearance_unconfirmed_through", "elapsed_ms": end_ms - start_ms}
        if "staged_cutoff_ms" in commit:
            staged = staged_departure_evidence(commit, end_ms if end else deadline_ms, frames)
            evidence["staged_departure"] = staged
            if staged["clear_at_cutoff"]:
                rise_observation = {"kind": "observed_clearance", "elapsed_ms": staged["confirmed_elapsed_ms"]}
            elif staged["clear_at_cutoff"] is False:
                rise_observation = {"kind": "no_clearance_at_departure", "elapsed_ms": commit["staged_cutoff_ms"]}
            else:
                rise_observation = None
        else:
            staged = None
        proofs.append({"leg": leg, "commit_ms": start_ms, "deadline_ms": deadline_ms,
                       "end_ms": end_ms, "outcome": outcome, "rise_observation": rise_observation, **evidence,
                       "verified": bool(end and outcome == "landed" and
                                        start_ms < end_ms <= deadline_ms + .001 and evidence["loaded_at_end"] and
                                        (staged is None or staged["clear_at_cutoff"]))})
    return proofs


def couple_live_alternate_loaded(commits, landings):
    """Pair touchdown_applied commits with verified loaded landings on the same step."""
    applied = [event for event in commits
               if event.get("event", "commit") == "commit" and event.get("touchdown_applied")]
    coupled = []
    for commit in applied:
        match = next(
            (landing for landing in landings
             if landing.get("leg") == commit.get("leg")
             and abs(landing.get("commit_ms", -1) - commit.get("at_ms", -2)) < 1e-6
             and landing.get("verified")),
            None)
        if match is not None:
            coupled.append({"leg": commit["leg"], "commit_ms": commit["at_ms"],
                            "deadline_ms": match.get("deadline_ms"),
                            "end_ms": match.get("end_ms")})
    return applied, coupled


def audit_support_ownership(log, frames, wave_landings, tripod_returns):
    """Find phase-wrap target resets and ordinary departures after the lift veto."""
    owned_starts = {(round(row["commit_ms"] * 1000 / PERIOD_US) + 1, row["leg"]) for row in wave_landings}
    owned_starts.update((row["launch_sample"], row["leg"]) for row in tripod_returns if "launch_sample" in row)
    previous = {}
    loaded_wraps = []
    denied_departures = []
    active_loaded_swing = {}
    loaded_swing_runs = []
    return_groups = {}
    for row in tripod_returns:
        return_groups.setdefault(row["book_sample"], []).append(row)
    finished_groups = [
        group for group in return_groups.values()
        if len(group) == 3 and all("launch_sample" in row and "end_sample" in row for row in group)
        and len({row["launch_sample"] for row in group}) == 1
    ]
    stance_masks = {}
    departures = {}
    for row in traces(log, "foothold_reach_trace"):
        seq, leg = row["sample_id"], row["leg"]
        preceding = previous.get(leg)
        previous[leg] = row
        contiguous = preceding and preceding["sample_id"] + 1 == seq
        if not contiguous or seq not in frames:
            active_loaded_swing.pop(leg, None)
        if seq not in frames:
            continue
        height, impulse, contact = frames[seq][1][leg]
        at_ms = (seq - 1) * PERIOD_US / 1000
        load_n = impulse / (PERIOD_US / 1e6)
        if finished_groups:
            stance_masks.setdefault(seq, 0)
            if row["stance_kinematics"]:
                stance_masks[seq] |= 1 << leg
            elif contiguous and preceding["stance_kinematics"]:
                departures.setdefault(seq, []).append({
                    "leg": leg, "clearance_m": height, "normal_load_n": load_n, "manifold_contact": contact,
                    "liftoff_safe": row["liftoff_safe"],
                    "nominal_swing_s": row["nominal_swing_duration_s"],
                    **foot_target_change(row),
                })
        if contact and load_n > 1.0 and not row["stance_kinematics"]:
            run = active_loaded_swing.get(leg)
            if run is None:
                run = {"leg": leg, "start_ms": at_ms, "end_ms": at_ms, "samples": 0, "peak_load_n": 0.0}
                active_loaded_swing[leg] = run
                loaded_swing_runs.append(run)
            run["end_ms"] = at_ms
            run["samples"] += 1
            run["peak_load_n"] = max(run["peak_load_n"], load_n)
        else:
            active_loaded_swing.pop(leg, None)
        if not contiguous or not preceding["stance_kinematics"]:
            continue
        observation = {"leg": leg, "at_ms": at_ms, "clearance_m": height,
                       "normal_load_n": load_n, "manifold_contact": contact}
        if row["stance_kinematics"]:
            if not preceding["planned_stance"] and row["planned_stance"] and contact and impulse > PERIOD_US / 1e6:
                change = foot_target_change(row)
                if change:
                    loaded_wraps.append({**observation, **change})
        elif not row["liftoff_safe"] and (seq, leg) not in owned_starts:
            denied_departures.append({**observation, "previous_contact_phase": preceding["contact_phase"],
                                      "contact_phase": row["contact_phase"]})
    handbacks = []
    for group in finished_groups:
        end = max(row["end_sample"] for row in group)
        following = min((seq for seq in departures if seq > end), default=None)
        period_ms = PERIOD_US / 1000
        event = {"completed_ms": (end - 1) * period_ms, "legs": [row["leg"] for row in group],
                 "verified_loaded": all(row["verified"] for row in group), "next_departure": None}
        if following is not None and all(seq in stance_masks for seq in range(end, following + 1)):
            feet = frames[following][1]
            loaded_stance = [foot for foot, (_, impulse, contact) in enumerate(feet)
                             if stance_masks.get(following, 0) & (1 << foot) and
                             contact and impulse > PERIOD_US / 1e6]
            legs = departures[following]
            swing_s = max(row["nominal_swing_s"] for row in legs)
            horizon = following + (round(swing_s * 1e6 / PERIOD_US)
                                   if math.isfinite(swing_s) and swing_s > 0.0 else 0)
            event["next_departure"] = {
                "at_ms": (following - 1) * period_ms, "legs": legs, "loaded_stance": loaded_stance,
                "planar_speed_mps": frames[following][0],
                "peak_planar_speed_through_nominal_swing_mps": max(
                    frames[seq][0] for seq in range(following, min(horizon, len(frames)) + 1)),
            }
        handbacks.append(event)
    return {"loaded_wraps": loaded_wraps, "denied_ordinary_departures": denied_departures,
            "consecutive_loaded_swing_runs": [run for run in loaded_swing_runs if run["samples"] >= 2],
            "measured_group_handbacks": handbacks}


def audit_support_exchange_timing(log, frames, wave_landings, tripod_returns, wave_bookings=(), wave_transfers=()):
    """Join the release-time forecast to raw outcomes without giving it authority."""
    period_ms = PERIOD_US / 1000
    outcomes = {("WAVE", row["leg"], row["commit_ms"]): row for row in wave_landings}
    for row in tripod_returns:
        if "launch_sample" not in row or "end_sample" not in row:
            continue
        start = (row["launch_sample"] - 1) * period_ms
        end = (row["end_sample"] - 1) * period_ms
        outcomes["TRIPOD", row["leg"], start] = {
            "commit_ms": start, "end_ms": end, "outcome": row["outcome"], "verified": row["verified"],
            **wave_landing_evidence(row["leg"], start, end, frames),
        }

    outcomes_by_booking = {}
    for booking in wave_bookings:
        leg = booking["leg"]
        transfer = booked_transfer_outcome(booking, wave_transfers)
        outcome = (outcomes.get(("WAVE", leg, transfer["at_ms"]))
                   if transfer and transfer["action"] == "release" else None)
        outcomes_by_booking[leg, booking["at_ms"]] = outcome, transfer
    timings = []
    seen = set()
    for row in traces(log, "support_exchange_timing_preview"):
        offset = row["time_us"] - FIRST_CONTROL_US
        seq, remainder = divmod(offset, PERIOD_US)
        tick = seq + 1
        start = seq * period_ms
        gait, leg = row["gait"], row["leg"]
        key = gait, leg, start
        preparation_s = row.get("preparation_s", 0.0)
        if (remainder or tick != row["sample_id"] or tick not in frames or leg not in range(6) or
                not math.isfinite(preparation_s) or preparation_s < 0 or
                gait not in ("WAVE", "TRIPOD") or key in seen or
                not 0 < row["receiving_mask"] < 1 << 6 or
                row["receiving_mask"].bit_count() != 3 or row["receiving_mask"] & (1 << leg) or
                not all(math.isfinite(row[k]) for k in (
                    "support_s", "braked_support_s", "following_support_s", "slot_s", "landing_window_s",
                    "predicted_peak_clearance_m", "predicted_clearance_s", "predicted_plane_band_s"))):
            raise ValueError("Invalid support exchange timing preview")
        seen.add(key)
        if preparation_s:
            outcome, transfer = outcomes_by_booking.get((leg, start), (None, None))
        else:
            outcome, transfer = outcomes.get(key), None
        # A concurrent TRIPOD landing cannot supply evidence for this release.
        prior_delays = [
            observed["loaded_contact_confirmed_ms"] - observed["first_contact_after_clearance_ms"]
            for (observed_gait, _, _), observed in outcomes.items()
            if observed_gait == gait and observed["verified"] and observed["end_ms"] < start
        ]
        tail_ms = max(prior_delays, default=None)
        return_s = row["predicted_plane_band_s"]
        load_eta_s = return_s + tail_ms / 1000 if return_s >= 0 and tail_ms is not None else None
        deadline_s = min(row["slot_s"] + row["landing_window_s"], row["support_s"] - preparation_s)
        if not row["valid_forecast"]:
            assessment = "missing_forecast"
        elif row["predicted_clearance_s"] < 0:
            assessment = "predicted_no_clearance"
        elif return_s < 0:
            assessment = "predicted_late_descent"
        elif tail_ms is None:
            assessment = "load_response_unobserved"
        elif load_eta_s > deadline_s + 1e-9:
            assessment = "predicted_late_load"
        else:
            assessment = "timing_candidate"
        _, feet = frames[tick]
        clearance_m, impulse, contact = feet[leg]
        receiver_loads = {foot: feet[foot][1] / (PERIOD_US / 1e6) for foot in range(6)
                          if row["receiving_mask"] & (1 << foot)}
        timings.append({**row, "at_ms": start, "stage": "booking" if preparation_s else "release",
                        "initial_clearance_m": clearance_m, "initial_contact": contact,
                        "initial_normal_load_n": impulse / (PERIOD_US / 1e6),
                        "receiver_normal_loads_n": receiver_loads,
                        "prior_loaded_samples": len(prior_delays),
                        "observed_load_delay_bound_ms": tail_ms, "predicted_load_eta_s": load_eta_s,
                        "available_s": deadline_s, "assessment": assessment, "observed": outcome,
                        "observed_transfer": transfer})
    return timings


def assess(server_log, sim_log, exit_code, duration_ms, events, motion, timings, invalid_velocity,
           require_double_exchange=False, audit_tripod_travel=False, issued_start_at_us=0,
           wave_slot_audit=False, wave_step_executor=False, wave_load_transfer=False,
           audit_measured_tripod=False, require_measured_tripod=False, require_tripod_group=False,
           interruption=None, require_wave_release_authorization=False, wave_opening_interruption=None,
           support_exchange_shadow=False, interruption_expectations=None, contact_wave_fallback=False):
    frames, statuses, penetration, digest = read_physics(sim_log)
    failures = []
    step_evidence = {}
    if wave_step_executor:
        step_events = read_wave_step_events(server_log, frames)
        step_evidence["wave_step_events"] = step_events
        step_evidence["deferred_wave_steps"] = audit_deferred_wave_steps(step_events)
        step_evidence["skipped_wave_fit_budgets"] = audit_skipped_wave_fit_budgets(server_log, step_events)
        committed = {(e["leg"], e["at_ms"]) for e in step_events if e["event"] == "commit"}
        finished = {(e["leg"], e["commit_ms"]) for e in step_events if e["event"] == "end"}
        if require_double_exchange and not committed:
            failures.append("wave_step_not_exercised")
        if any(e.get("outcome") in ("missed_lift", "landing_timeout", "interrupted", "support_lost")
               or e["event"] == "skip" for e in step_events) or committed != finished:
            failures.append("wave_step_incomplete")
    server_log.seek(0)
    runtime_errors = []
    transfers = []
    bookings = []
    following_support = []
    following_marker = re.compile(
        rb"\[wave-following-support\] time_us=(\d+) leg=(\d+) next=(\d+)"
        rb" first_s=(\S+) selected_s=(\S+) shift_m=(\S+) stage=(prepare|release)(?: receivers=(\d+))?")
    book_marker = re.compile(
        rb"\[wave-exchange-book\] time_us=(\d+) leg=(\d+) release_us=(\d+) deadline_us=(\d+)")
    transfer_marker = re.compile(
        rb"\[wave-load-transfer\] time_us=(\d+) leg=(\d+) action=(wait|release|skip)"
        rb" donor_n=(\S+) margin_m=(\S+) left_s=(\S+) scheduled_safe=([01])"
        rb"(?: support_mask=(\d+))?(?: coordinated=([01]))?")
    for line in server_log:
        if b"Native fusion stopped" in line or b"Native fusion dispatch/result unavailable" in line:
            runtime_errors.append(line.decode(errors="replace").strip())
        if wave_load_transfer and (match := following_marker.search(line)):
            stamp, foot, donor, first, selected, shift, stage, receivers = match.groups()
            ticks, remainder = divmod(int(stamp) - FIRST_CONTROL_US, PERIOD_US)
            leg, next_donor = int(foot), int(donor)
            first_s, selected_s, shift_m = float(first), float(selected), float(shift)
            if (remainder or ticks + 1 not in frames or leg not in range(6) or next_donor not in range(6)
                    or leg == next_donor or not all(map(math.isfinite, (first_s, selected_s, shift_m)))
                    or not (0.0 <= first_s <= selected_s and shift_m >= 0.0)):
                raise ValueError("Invalid WAVE following support forecast")
            following_support.append({"at_ms": ticks * PERIOD_US / 1000, "leg": leg, "next_donor": next_donor,
                                      "first_s": first_s, "selected_s": selected_s, "shift_m": shift_m,
                                      "stage": stage.decode(),
                                      "conditional_receivers": [i for i in range(6)
                                                                if int(receivers or 0) & (1 << i)]})
        if wave_load_transfer and (match := book_marker.search(line)):
            stamp, leg, release, deadline = map(int, match.groups())
            ticks, remainder = divmod(stamp - FIRST_CONTROL_US, PERIOD_US)
            if remainder or ticks + 1 not in frames or leg not in range(6) or not stamp <= release < deadline:
                raise ValueError("Invalid WAVE exchange reservation")
            bookings.append({"leg": leg, "at_ms": (stamp - FIRST_CONTROL_US) / 1000,
                             "release_ms": (release - FIRST_CONTROL_US) / 1000,
                             "deadline_ms": (deadline - FIRST_CONTROL_US) / 1000})
        if wave_load_transfer and (match := transfer_marker.search(line)):
            stamp, leg, action, load, margin, left, safe, mask, coordinated = match.groups()
            ticks, remainder = divmod(int(stamp) - FIRST_CONTROL_US, PERIOD_US)
            if remainder or ticks + 1 not in frames or int(leg) not in range(6):
                raise ValueError("WAVE load transfer event outside the lockstep trace")
            transfers.append({"at_ms": ticks * PERIOD_US / 1000, "leg": int(leg),
                              "action": action.decode(), "donor_n": float(load),
                              "margin_m": float(margin), "time_left_s": float(left),
                              "scheduled_safe": safe == b"1",
                              "coordinated": coordinated == b"1",
                              "support_group": [i for i in range(6) if int(mask or 0) & (1 << i)]})
    if wave_load_transfer:
        step_evidence["wave_load_transfer_events"] = transfers
        if following_support:
            step_evidence["wave_following_support"] = following_support
        if bookings:
            step_evidence["wave_exchange_bookings"] = bookings
            if any(not any(
                    b["leg"] == step["leg"] and b["release_ms"] <= step["at_ms"] and
                    step.get("owner_deadline_ms",
                             step["at_ms"] + step["slot_ms"] +
                             step.get("loaded_window_ms", 80.0))
                    <= b["deadline_ms"] + 0.001
                    for b in bookings) for step in step_evidence.get("wave_step_events", [])
                    if step["event"] == "commit"):
                failures.append("wave_step_outside_support_window")
        grouped = [event for event in transfers if event["coordinated"] or event["support_group"]]
        if (any(event["action"] == "skip" for event in grouped) or
                any(booked_transfer_outcome(booking, grouped) is None for booking in bookings)):
            failures.append("wave_support_exchange_incomplete")
        if any(event["action"] == "release" and
               (not event["scheduled_safe"] or event["donor_n"] > 1.0
                or event["margin_m"] < 0.0 or not any(
                    step["event"] == "commit" and (step["leg"], step["at_ms"]) ==
                    (event["leg"], event["at_ms"]) for step in step_evidence.get("wave_step_events", [])))
               for event in grouped):
            failures.append("wave_support_exchange_unverified_release")
    if exit_code != 0 or len(frames) != duration_ms * 1000 // PERIOD_US or runtime_errors:
        failures.append("scenario_incomplete")
    if timings != {("lockstep", False, 2000)}:
        failures.append("native_simulation_authority_or_clock")
    if set(statuses) - {0, 1}:
        failures.append("solver_status")
    if penetration >= MAX_PENETRATION_M:
        failures.append("penetration")
    if wave_step_executor:
        # This proof uses raw physics and step events. Preserve it even when
        # a later missing WALK trace prevents scoring the full swing stream.
        loaded_proofs = loaded_owned_wave_landings(step_events, frames)
        if loaded_proofs:
            verified_count = sum(proof["verified"] for proof in loaded_proofs)
            step_evidence["loaded_owned_wave_landings"] = loaded_proofs
            step_evidence["loaded_owned_wave_landings_verified"] = verified_count
            if verified_count != len(loaded_proofs):
                failures.append("wave_loaded_touchdown_unverified")
    try:
        swings = score_swings(server_log, frames, events, exit_code != 0 and bool(runtime_errors))
    except ValueError as exc:
        if support_exchange_shadow:
            step_evidence["support_exchange_timing_shadow"] = audit_support_exchange_timing(
                server_log, frames, step_evidence.get("loaded_owned_wave_landings", ()), (), bookings, transfers)
        return {"pass": False, "failures": [*failures, "trace_integrity"], "error": str(exc),
                "server_exit": exit_code, "physics_sha256": digest, **step_evidence}
    if wave_step_executor:
        verified = ordinary_wave_step_proof(step_events, step_evidence["deferred_wave_steps"], swings, frames)
        step_evidence["ordinary_wave_step_proof_ok"] = verified
        if not verified and "wave_step_incomplete" not in failures:
            failures.append("wave_step_incomplete")
    if require_wave_release_authorization:
        denied = unapproved_tripod_to_wave_departures(swings, events)
        step_evidence["unapproved_wave_departures"] = denied
        actions = audit_ordinary_wave_release_actions(server_log, frames)
        step_evidence["ordinary_wave_release_actions"] = actions
        step_evidence["wave_handoff_contacts"] = audit_wave_handoff_contacts(server_log, frames, events)
        if denied or any(not row["verified"] for row in actions):
            failures.append("unapproved_wave_departure")
    if wave_opening_interruption:
        opening = next((row for row in reversed(step_evidence["wave_handoff_contacts"])
                        if row["at_ms"] < wave_opening_interruption[1]), None)
        evidence = audit_wave_opening_interruption(server_log, frames, swings, opening, wave_opening_interruption)
        step_evidence["wave_opening_interruption"] = evidence
        if not evidence["verified"]:
            failures.append("wave_opening_interruption_unverified")
    misses = [s for s in swings if s["peak_middle_m"] is None or s["peak_middle_m"] <= CLEARANCE_M]
    if not swings or misses:
        failures.append("swing_clearance")
    progress = progress_by_command(motion, events)
    if invalid_velocity or any(
            r["progress_ratio"] is None or r["coverage"] < 0.9 or
            (r["progress_ratio"] <= MIN_PROGRESS and
             all(event is None or r["end_ms"] != event[1] for event in (interruption, wave_opening_interruption)))
            for r in progress):
        failures.append("command_progress")
    exchanges = []
    for before, after in zip(events, events[1:]):
        if before["mode"] != "WALK" or after["mode"] != "WALK" or before["gait"] == after["gait"]:
            continue
        start = after["at_ms"]
        velocities = [speed for seq, (speed, _) in frames.items()
                      if start <= (seq - 1) * PERIOD_US / 1000 < start + 600]
        exchanges.append({"at_ms": start, "from_gait": before["gait"], "to_gait": after["gait"],
                          "peak_planar_speed_mps": max(velocities, default=None)})
    return_evidence = {}
    if audit_measured_tripod:
        measured = audit_measured_tripod_returns(server_log, frames, swings)
        return_evidence["tripod_measured_returns"] = measured
        interrupted = []
        if interruption:
            evidence = audit_tripod_interruption(server_log, frames, swings, measured, interruption)
            if interruption_expectations:
                evidence = apply_interruption_expectations(evidence, interruption_expectations)
            return_evidence["tripod_interruption"] = evidence
            # Independent gates: completed stop remains positive interruption
            # evidence even when restart fails; stop/restart needs both.
            if not evidence.get("interruption_verified"):
                failures.append("tripod_interruption_unverified")
            if evidence.get("restart_required") and not evidence.get("restart_verified"):
                failures.append("tripod_restart_unverified")
            if evidence.get("expectation_failures"):
                failures.extend(evidence["expectation_failures"])
            if evidence.get("interruption_verified"):
                interrupted = list(evidence["interrupted_bookings"])
                # Stop-owned landings finish with outcome=1 rather than
                # "interrupted". Exempt those bookings once ownership_complete.
                if evidence.get("ownership_complete"):
                    interrupted.extend(evidence.get("landed_under_owner") or [])
        if (require_measured_tripod and not measured) or any(
                not entry["verified"] and i not in interrupted for i, entry in enumerate(measured)):
            failures.append("tripod_measured_return_unverified")
        if require_tripod_group:
            batches = {}
            for entry in measured:
                batches.setdefault(entry["book_sample"], []).append(entry)
            group = next((batch for batch in batches.values() if len(batch) == 3), None)
            if (not group or not all(row["verified"] for row in group) or
                    len({row["launch_sample"] for row in group}) != 1 or
                    len({tuple(row["receivers"]) for row in group}) != 1):
                failures.append("tripod_group_return_unverified")
    if support_exchange_shadow:
        wave_landings = step_evidence.get("loaded_owned_wave_landings", ())
        tripod_returns = return_evidence.get("tripod_measured_returns", ())
        return_evidence["support_exchange_timing_shadow"] = audit_support_exchange_timing(
            server_log, frames, wave_landings, tripod_returns, bookings, transfers)
        return_evidence["support_ownership_shadow"] = audit_support_ownership(
            server_log, frames, wave_landings, tripod_returns)
    if wave_slot_audit:
        return_evidence["wave_slot_audit"] = audit_wave_slots(server_log, frames, swings)
    if require_double_exchange or audit_tripod_travel:
        returns = score_extended_returns(server_log, frames, swings, events)
        return_evidence["extended_returns"] = returns
        if require_double_exchange and (len(returns) != 2 or any(len(e["confirmed"]) != 1 for e in returns)):
            failures.append("double_extended_return")
        if audit_tripod_travel:
            return_evidence["tripod_travel_audit"] = score_tripod_travel(server_log, swings, returns)
    if issued_start_at_us:
        server_log.seek(0)
        markers = re.compile(rb"\[tripod-issued-start\] time_us=(\d+) leg=(\d+) offset_mm=([0-9.]+)")
        starts = []
        for line in server_log:
            if match := markers.search(line):
                stamp, leg, offset = int(match[1]), int(match[2]), float(match[3])
                if (stamp - FIRST_CONTROL_US) % PERIOD_US or stamp < FIRST_CONTROL_US or leg not in range(6):
                    raise ValueError("Invalid issued-start marker")
                starts.append({"time_us": stamp, "leg": leg, "offset_mm": offset})
        return_evidence["tripod_issued_starts"] = starts
        if not starts or (issued_start_at_us != 1 and any(row["time_us"] != issued_start_at_us for row in starts)):
            failures.append("tripod_issued_start_not_exercised")
    if contact_wave_fallback:
        reports = audit_contact_wave_fallback(
            server_log, frames, events, progress, swings, step_evidence.get("loaded_owned_wave_landings", ()))
        return_evidence["contact_wave_fallback"] = reports
        if not reports:
            failures.append("contact_wave_fallback_not_exercised")
        else:
            failures.append("requested_tripod_kept_wave")
    return {"pass": not failures, "failures": failures, "server_exit": exit_code,
            "runtime_errors": runtime_errors, "physics_samples": len(frames),
            "physics_sha256": digest, "solver_status_counts": statuses,
            "peak_penetration_m": penetration,
            "peak_planar_speed_mps": max((speed for speed, _ in frames.values()), default=None),
            "exchanges": exchanges, "swings_cleared": len(swings) - len(misses),
            "swings_scored": len(swings), "middle_contact_ms": sum(s["middle_contact_ms"] for s in swings),
            "clearance_misses": misses, "swings": swings, "command_progress": progress,
            "clearance_miss_categories": classify_clearance_misses(misses, bookings, transfers, events),
            **return_evidence, **step_evidence}



def audit_measured_tripod_returns(server_log, frames, swings):
    """Require observed unloading, flight and loaded landing for each booking."""
    marker = re.compile(rb"\[tripod-measured-(book|group|launch|end|cancel|interrupt)\] time_us=(\d+) donor=(\d+)"
                        rb"(?: group=(\d),(\d),(\d)| outcome=(\d+))?")
    support_marker = re.compile(
        rb"\[tripod-return-support\] time_us=(\d+) sample=(\d+) donor=(\d+) "
        rb"receiving=(\d+) loaded=(\d+) triangles=(\d+)"
        rb"(?: interval_loaded=(\d+) interval_triangles=(\d+))?")
    server_log.seek(0)
    active = {}
    bookings = []
    for line in server_log:
        if support := support_marker.search(line):
            stamp, sample_id, leg, receiving, loaded, triangles = map(int, support.groups()[:6])
            seq, remainder = divmod(stamp - FIRST_CONTROL_US, PERIOD_US)
            seq += 1
            entry = active.get(leg)
            if (remainder or seq not in frames or not sample_id or entry is None or
                    seq <= entry.get("launch_sample", seq)):
                raise ValueError("Invalid measured TRIPOD support sample")
            expected_receiving = sum(1 << foot for foot in entry["receivers"])
            masks = {mask for mask in range(64) if triangles & (1 << mask)}
            if (receiving != expected_receiving or loaded >= 64 or loaded & (1 << leg) or
                    triangles >> 64 or any(mask.bit_count() != 3 or mask & ~loaded for mask in masks)):
                raise ValueError("Invalid measured TRIPOD support masks")
            observations = entry.setdefault("_support_observations", {})
            if seq in observations:
                raise ValueError("Duplicate measured TRIPOD support sample")
            interval = None
            if support[7] is not None:
                interval_loaded, interval = int(support[7]), int(support[8])
                if (interval_loaded >= 64 or interval_loaded & (1 << leg) or
                        loaded & ~interval_loaded or interval >> 64 or triangles & ~interval or
                        any(interval & (1 << mask) and (mask.bit_count() != 3 or mask & ~interval_loaded)
                            for mask in range(64))):
                    raise ValueError("Invalid measured TRIPOD interval support masks")
            observations[seq] = (masks, interval)
            continue
        match = marker.search(line)
        if not match:
            continue
        action, timestamp, leg, a, b, c, outcome = match.groups()
        seq, remainder = divmod(int(timestamp) - FIRST_CONTROL_US, PERIOD_US)
        seq, leg = seq + 1, int(leg)
        if remainder or seq not in frames or leg not in range(6):
            raise ValueError("Invalid measured TRIPOD reservation sample")
        if action == b"book":
            active[leg] = {"leg": leg, "book_sample": seq}
            bookings.append(active[leg])
        elif leg not in active:
            raise ValueError("Measured TRIPOD event without a booking")
        elif action == b"group":
            active[leg]["receivers"] = [int(a), int(b), int(c)]
        elif action == b"launch":
            active[leg]["launch_sample"] = seq
        else:
            entry = active.pop(leg)
            entry["end_sample"] = seq
            entry["outcome"] = (int(outcome) if outcome is not None else
                                "interrupted" if action == b"interrupt" else "cancelled")

    min_impulse = PERIOD_US / 1e6
    for entry in bookings:
        leg = entry["leg"]
        launch = entry.get("launch_sample")
        end = entry.get("end_sample")
        support_observations = entry.pop("_support_observations", {})
        if launch is None or end is None:
            entry["verified"] = False
            continue
        receiver_legs = entry["receivers"]
        if len(set(receiver_legs)) != 3 or leg in receiver_legs or not entry["book_sample"] < launch < end:
            raise ValueError("Invalid measured TRIPOD transfer order or receiving feet")
        entry["peak_clearance_m"] = max(frames[seq][1][leg][0] for seq in range(launch, end + 1))
        entry["peak_planar_speed_after_landing_mps"] = max(
            frames[seq][0] for seq in range(end, min(end + 100_000 // PERIOD_US, max(frames)) + 1))

        def transferred(seq):
            _, feet = frames[seq]
            return (0.0 <= feet[leg][1] <= min_impulse and
                    all(feet[foot][2] and feet[foot][1] > min_impulse for foot in receiver_legs))

        # Entry and touchdown proofs alone do not show whether the booked
        # receiving triangle kept load during flight. Keep this observational.
        missing_by_receiver = Counter()
        first_missing = None
        longest_gap = gap = missing_samples = 0
        for seq in range(launch, end + 1):
            feet = frames[seq][1]
            missing = [foot for foot in receiver_legs
                       if not feet[foot][2] or feet[foot][1] <= min_impulse]
            if missing:
                missing_by_receiver.update(missing)
                missing_samples += 1
                first_missing = seq if first_missing is None else first_missing
                gap += 1
                longest_gap = max(longest_gap, gap)
            else:
                gap = 0
        entry["receiver_load_continuity"] = {
            "missing_samples": missing_samples,
            "first_missing_sample": first_missing,
            "longest_gap_ms": longest_gap * PERIOD_US / 1000,
            "missing_samples_by_leg": {foot: missing_by_receiver[foot] for foot in receiver_legs},
        }

        if support_observations:
            receiving = sum(1 << foot for foot in receiver_legs)
            alternate_masks = set()
            counts = Counter()
            gap = longest_gap = 0
            previous_masks = set()
            first_overlap = None
            for seq in range(launch + 1, end + 1):
                masks, interval = support_observations.get(seq, (None, None))
                if masks is None:
                    counts["unobserved"] += 1
                elif receiving in masks:
                    counts["booked_available"] += 1
                elif masks:
                    counts["alternate_only"] += 1
                    alternate_masks.update(masks)
                else:
                    counts["no_triangle"] += 1
                gap = gap + 1 if masks is not None and not masks else 0
                longest_gap = max(longest_gap, gap)
                if masks is not None:
                    overlap = masks & previous_masks
                    if receiving in overlap and len(overlap) > 1:
                        counts["two_sample_alternate_overlap"] += 1
                        if first_overlap is None:
                            first_overlap = seq
                previous_masks = masks or set()
                if interval is not None:
                    counts["interval_observed"] += 1
                    counts["interval_only"] += bool(interval and not masks)
                    counts["no_interval_triangle"] += not interval
            entry["receiver_geometry_continuity"] = {
                "observed_samples": len(support_observations),
                "unobserved_samples": counts["unobserved"],
                "booked_available_samples": counts["booked_available"],
                "alternate_only_samples": counts["alternate_only"],
                "no_triangle_samples": counts["no_triangle"],
                "longest_no_triangle_gap_ms": longest_gap * PERIOD_US / 1000,
                "alternate_receiver_masks": sorted(alternate_masks),
                "two_sample_alternate_overlap_samples": counts["two_sample_alternate_overlap"],
                "first_alternate_overlap_sample": first_overlap,
            }
            if counts["interval_observed"]:
                entry["receiver_geometry_continuity"].update(
                    interval_observed_samples=counts["interval_observed"],
                    interval_only_samples=counts["interval_only"],
                    no_interval_triangle_samples=counts["no_interval_triangle"],
                )

        at_ms = (launch - 1) * PERIOD_US / 1000
        touchdown = wave_landing_evidence(leg, at_ms, (end - 1) * PERIOD_US / 1000, frames)
        entry["clearance_confirmed_ms"] = touchdown["clearance_confirmed_ms"]
        entry["loaded_contact_confirmed_ms"] = touchdown["loaded_contact_confirmed_ms"]
        entry["ending_normal_load_n"] = frames[end][1][leg][1] / min_impulse
        entry["verified"] = (
            launch - 1 in frames and transferred(launch - 1) and transferred(launch) and
            entry["outcome"] == 1 and touchdown["loaded_at_end"] and
            any(swing["leg"] == leg and swing["start_ms"] == at_ms and
                swing["peak_middle_m"] is not None and swing["peak_middle_m"] > CLEARANCE_M
                for swing in swings))
    return bookings


def audit_tripod_interruption(log, frames, swings, reservations, interruption):
    stage, change_ms, restart_ms = interruption
    change = change_ms * 1000 // PERIOD_US + 1
    restart = restart_ms * 1000 // PERIOD_US + 1
    log.seek(0)
    stops, phase_adoptions, handback_ends = [], [], []
    retain_events = []
    marker = re.compile(rb"\[(tripod-handoff-stop|tripod-touchdown-phase|tripod-handoff-end)\] "
                        rb"time_us=(\d+)(?: loaded=([01]))?")
    retain_marker = re.compile(
        rb"\[tripod-measured-(stop-retain|command-retain|event-retain)\] time_us=(\d+) donor=(\d+)")
    for line in log:
        if match := marker.search(line):
            ticks, remainder = divmod(int(match[2]) - FIRST_CONTROL_US, PERIOD_US)
            seq = ticks + 1
            if remainder or seq not in frames:
                raise ValueError("Invalid TRIPOD handback sample")
            if match[1] == b"tripod-handoff-end":
                handback_ends.append((seq, match[3] == b"1"))
            elif match[1] == b"tripod-handoff-stop":
                stops.append(seq)
            else:
                phase_adoptions.append(seq)
        if retain := retain_marker.search(line):
            ticks, remainder = divmod(int(retain[2]) - FIRST_CONTROL_US, PERIOD_US)
            seq = ticks + 1
            if remainder or seq not in frames:
                raise ValueError("Invalid measured return ownership sample")
            retain_events.append((retain[1].decode(), seq, int(retain[3])))

    groups = {}
    for index, entry in enumerate(reservations):
        groups.setdefault(entry["book_sample"], []).append(index)
    group = next((ids for ids in reversed(groups.values()) if len(ids) == 3 and
                  len({reservations[i].get("launch_sample") for i in ids}) == 1 and
                  len({tuple(reservations[i].get("receivers", [])) for i in ids}) == 1 and
                  all(0 < reservations[i].get("launch_sample", 0) < change for i in ids)), [])
    interrupted = []
    airborne = []
    regained_ms = None
    expected_event = False
    completed_sample = None
    adopted = False
    owned_retain = [event for event in retain_events if event[1] == change]
    if group:
        launch = reservations[group[0]]["launch_sample"]
        group_phases = [seq for seq in phase_adoptions if seq >= launch]
        group_ends = [(seq, loaded) for seq, loaded in handback_ends if seq >= launch]
        if stage == "flight":
            interrupted = [i for i in group if reservations[i].get("outcome") == "interrupted" and
                           reservations[i].get("end_sample") == change]
            for leg in (reservations[i]["leg"] for i in group):
                clear = [seq for seq in range(launch + 1, change) if
                         not frames[seq][1][leg][2] and frames[seq][1][leg][0] >= .002]
                if any(b == a + 1 for a, b in zip(clear, clear[1:])):
                    airborne.append(leg)
            # H3 ownership retains airborne returns on STAND instead of wiping
            # them. Accept stop-retain with the group still active or landed
            # after the change sample.
            still_active = [i for i in group if reservations[i].get("end_sample") is None or
                            reservations[i].get("end_sample", 0) > change]
            landed_under_owner = [i for i in group if reservations[i].get("outcome") == 1 and
                                  reservations[i].get("end_sample", 0) > change]
            owned_stop = (bool(airborne) and not group_phases and not group_ends and not stops and
                          any(kind == "stop-retain" for kind, _, _ in owned_retain) and
                          (len(still_active) == 3 or len(landed_under_owner) == 3))
            expected_event = ((len(interrupted) == 3 and bool(airborne) and
                               not group_phases and not group_ends and not stops) or owned_stop)
        elif all(reservations[i]["verified"] and reservations[i]["end_sample"] < change for i in group):
            if stage == "handback":
                expected_event = stops == [change] and not group_phases and not group_ends
            elif not stops and len(group_ends) == 1:
                completed_sample, loaded = group_ends[0]
                adopted = group_phases == [completed_sample]
                # If contact evidence precludes resynchronizing the scheduler,
                # the subsequent ordinary departure must still be authorized.
                departures = {}
                for swing in swings:
                    command = swing["first_swing_command"]
                    if swing["start_ms"] >= restart_ms and command is not None:
                        sample = round((swing["start_ms"] + command["elapsed_ms"]) * 1000 / PERIOD_US) + 1
                        departures.setdefault(sample, {})[swing["leg"]] = command["safe_to_lift"]
                ordinary = False
                if not group_phases and departures:
                    release = min(departures)
                    outgoing = departures[release]
                    ordinary = (release > completed_sample and release in frames and all(outgoing.values()) and
                                sum(contact and impulse > PERIOD_US / 1e6
                                    for leg, (_, impulse, contact) in enumerate(frames[release][1])
                                    if leg not in outgoing) >= 3)
                physical_load = all(frames[completed_sample][1][reservations[i]["leg"]][2] and
                                    frames[completed_sample][1][reservations[i]["leg"]][1] > PERIOD_US / 1e6
                                    for i in group)
                expected_event = completed_sample > change and ((adopted and loaded and physical_load) or ordinary)

    if stage != "reverse":
        loaded = [seq for seq in range(change, restart) if seq in frames and
                  all(contact and impulse > PERIOD_US / 1e6 for _, impulse, contact in frames[seq][1])]
        consecutive = next((b for a, b in zip(loaded, loaded[1:]) if b == a + 1), None)
        if consecutive is not None:
            regained_ms = (consecutive - change) * PERIOD_US // 1000
    resumed = any(swing["start_ms"] >= restart_ms and swing["peak_middle_m"] is not None and
                  swing["peak_middle_m"] > CLEARANCE_M for swing in swings)
    landed_under_owner = []
    if group and stage == "flight":
        landed_under_owner = [i for i in group if reservations[i].get("outcome") == 1 and
                              reservations[i].get("end_sample", 0) > change]
    # Ownership that finishes the bounded landings and recovers six loaded
    # feet counts even when a later freshness abort prevents a resumed swing.
    ownership_complete = (stage == "flight" and bool(owned_retain) and
                          len(landed_under_owner) == 3 and regained_ms is not None)
    # Competing departures while ownership is still settling (before six-loaded
    # recovery, else before the scheduled restart). Restart swings at/after the
    # window end are allowed.
    window_end_ms = (change_ms + regained_ms) if regained_ms is not None else restart_ms
    competing_departures = [
        {"leg": swing["leg"], "start_ms": swing["start_ms"]}
        for swing in swings
        if change_ms < swing["start_ms"] < window_end_ms
    ]
    no_competing_departure = not competing_departures
    fresh_load_at_handback = regained_ms is not None
    activation = bool(group) and (
        stage != "flight" or bool(airborne) or bool(owned_retain) or bool(interrupted))
    interruption_verified = bool(expected_event or ownership_complete)
    # Reverse keeps restart_ms == change_ms but still requires a resumed swing.
    restart_required = stage == "reverse" or restart_ms > change_ms
    if stage == "reverse":
        restart_verified = bool(resumed)
    else:
        restart_verified = bool(resumed and regained_ms is not None)
    # Combined pass: stop/restart needs both independent gates plus the
    # explicit competing-departure and fresh-load checks where required.
    if stage == "reverse":
        verified = interruption_verified and restart_verified and no_competing_departure
    elif restart_required:
        verified = (interruption_verified and restart_verified and
                    no_competing_departure and fresh_load_at_handback)
    else:
        verified = interruption_verified
    verdicts = {
        "activation": activation,
        "admissible_release": bool(expected_event),
        # WAVE replan accept/refuse markers are not yet on the TRIPOD retain path.
        "replan_accepted": None,
        "replan_refused": None,
        "terminal_result": bool(ownership_complete or interrupted),
        "loaded_handback": fresh_load_at_handback,
        "support_continuity": fresh_load_at_handback,
        "resumed_gait": resumed,
        "no_competing_departure": no_competing_departure,
        # Case-level command progress stays in assess(); leave the slot explicit.
        "command_progress": None,
    }
    return {"stage": stage, "change_ms": change_ms, "restart_ms": restart_ms,
            "interrupted_bookings": interrupted, "airborne_legs": airborne,
            "ownership_retains": [
                {"kind": kind, "sample": seq, "donor": donor} for kind, seq, donor in owned_retain],
            "landed_under_owner": landed_under_owner,
            "six_loaded_feet_ms": regained_ms, "resumed_swing": resumed,
            "handback_completed_sample": completed_sample, "scheduler_adopted": adopted,
            "ownership_complete": ownership_complete,
            "activation": activation,
            "interruption_verified": interruption_verified,
            "restart_required": restart_required,
            "restart_verified": restart_verified,
            "fresh_load_at_handback": fresh_load_at_handback,
            "no_competing_departure": no_competing_departure,
            "competing_departures": competing_departures,
            "verdicts": verdicts,
            "verified": verified}


def apply_interruption_expectations(evidence, expectations):
    """Fail a case that never enters its expected path or under-exercises it."""
    failures = []
    if expectations.get("require_activation") and not evidence.get("activation"):
        failures.append("tripod_interruption_path_not_entered")
    if expectations.get("require_interruption") and not evidence.get("interruption_verified"):
        failures.append("tripod_interruption_expectation_unmet")
    if expectations.get("require_restart") and not evidence.get("restart_verified"):
        failures.append("tripod_restart_expectation_unmet")
    if expectations.get("require_fresh_load") and not evidence.get("fresh_load_at_handback"):
        failures.append("tripod_fresh_load_expectation_unmet")
    if (expectations.get("require_no_competing_departure") and
            not evidence.get("no_competing_departure")):
        failures.append("tripod_competing_departure")
    retains = len(evidence.get("ownership_retains") or [])
    landed = len(evidence.get("landed_under_owner") or [])
    if retains < expectations.get("min_ownership_retains", 0):
        failures.append("tripod_ownership_retain_expectation_unmet")
    if landed < expectations.get("min_landed_under_owner", 0):
        failures.append("tripod_owned_landing_expectation_unmet")
    evidence = dict(evidence)
    evidence["expectations"] = expectations
    evidence["expectation_failures"] = failures
    if failures:
        evidence["verified"] = False
    return evidence


def raised_group_samples(sim_log, reservations, platform):
    leg, x, z, height = platform
    group = [entry for entry in reservations if entry["verified"] and leg in entry["receivers"]]
    group = [entry for entry in group if sum(row["launch_sample"] == entry["launch_sample"] for row in group) == 3]
    if not group:
        return []
    start = group[0]["launch_sample"]
    end = min(entry["end_sample"] for entry in group)
    loaded = []
    for frame in traces(sim_log, "foot_physics_trace"):
        seq = frame["sequence_id"]
        if not start <= seq <= end:
            continue
        foot = frame["legs"][leg]
        px, _, pz = foot["sphere_center_sim_m"]
        if (abs(px - x) <= .014 and abs(pz - z) <= .014 and foot["plane_clearance_m"] > height / 2 and
                foot["manifold_contact"] and foot["normal_impulse_ns"] > PERIOD_US / 1e6):
            loaded.append(seq)
    return loaded


def run_case(name, directory, binaries, keep_traces, env, settings):
    directory.mkdir()
    text = scenario_for(name)
    scenario = directory / "scenario.toml"
    scenario.write_text(text)
    data = tomllib.loads(text)
    # Volatile logs prevent WSL host-disk pauses from changing the simulation.
    ram = Path("/dev/shm")
    log_dir = ram if ram.is_dir() and shutil.disk_usage(ram).free >= 250 * 1024**2 else None
    with (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as monitor,
          tempfile.TemporaryFile(dir=log_dir) as server_log,
          tempfile.TemporaryFile(dir=log_dir) as sim_log):
        monitor.bind(("127.0.0.1", 0))
        monitor.settimeout(0.25)
        telemetry_port = monitor.getsockname()[1]
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as slot:
            slot.bind(("127.0.0.1", 0))
            physics_port = slot.getsockname()[1]
        config = directory / "server.toml"
        config_text = CONFIG.read_text()
        config_values = {
            "Runtime.PhysicsSim.Port": physics_port,
            "Runtime.Telemetry.Port": telemetry_port,
            "Runtime.Log.EnableFile": "false",
        }
        if name in WAVE_OPENING_INTERRUPTION_CASES:
            # At 30 Hz, the telemetry samples on either side of a command
            # boundary can consume over 10% of the 250 ms interrupted bout.
            config_values["Runtime.Telemetry.PublishRateHz"] = 100.0
        for key, value in config_values.items():
            config_text, count = re.subn(rf"^{re.escape(key)} = .+$", f"{key} = {value}", config_text, flags=re.M)
            if count != 1:
                raise ValueError(f"Expected one {key} in {CONFIG}")
        config.write_text(config_text)
        server, sim = binaries
        sim_cmd = ["bash", "-c", 'source "$1"; shift; exec "$@"', "pinocchio",
                   ROOT / "scripts/lib/pinocchio_env.sh", "stdbuf", "-oL", sim,
                   "--serve", "--serve-port", str(physics_port)]
        platform = TRIPOD_RAISED_SUPPORTS.get(name)
        if name == WAVE_RAISED_SUPPORT_CASE or platform:
            fixture = directory / "scene.json"
            if platform:
                _, x, z, height = platform
                half_depth = .014
            else:
                x, z, height, half_depth = 1.334, -.283, .003, .012
            fixture.write_text(json.dumps({
                "schema_version": 1,
                "bodies": [{"shape": "box", "static": True, "position": [x, height / 2, z],
                            "half_extents": [half_depth, height / 2, half_depth], "orientation": [1, 0, 0, 0],
                            "static_friction": .9, "dynamic_friction": .9, "restitution": 0.0}],
            }, indent=2) + "\n")
            sim_cmd.extend(("--scene-file", fixture))
        server_cmd = [server, "--config", config, "--console-only", "--telemetry-enable",
                      "--native-fusion", "lockstep", "--scenario", scenario]
        motion = {}
        invalid_velocity = False
        timings = set()
        with process(sim_cmd, sim_log, env, directory) as simulator:
            simulator_ready = wait_for_simulator_bind(simulator, sim_log, physics_port)
            if not simulator_ready:
                exit_code = -1
            else:
                with process(server_cmd, server_log, env, directory) as child:
                    deadline = time.monotonic() + data["duration_ms"] / 1000 * 3 + 20
                    while child.poll() is None and time.monotonic() < deadline:
                        try:
                            packet = json.loads(monitor.recv(65_535))
                        except (socket.timeout, json.JSONDecodeError, UnicodeDecodeError):
                            continue
                        aid = packet.get("probabilistic_control_experiment", {})
                        if aid.get("applied"):
                            timings.add((aid["timing_policy"], aid["physical_control_authority"],
                                         aid["mapped_at_us"] - aid["estimate_us"]))
                            velocity = packet.get("body_velocity_mps")
                            if packet.get("mode") == 3 and velocity is not None:
                                if len(velocity) != 3 or not all(math.isfinite(value) for value in velocity):
                                    invalid_velocity = True
                                else:
                                    motion[aid["mapped_at_us"] - FIRST_CONTROL_US] = velocity
                    exit_code = child.poll()
        if not simulator_ready:
            result = {"pass": False, "failures": ["simulator_bind"], "server_exit": exit_code}
        else:
            try:
                audit_measured = settings.get("HEXAPOD_NATIVE_TRIPOD_MEASURED_RETURN") == "1"
                require_double = (name in (DOUBLE_EXCHANGE_CASE, LOW_HEIGHT_EXCHANGE_CASE, WAVE_YAW_RAMP_CASE,
                                           *TRIPOD_CONTENTION_CASES) and
                                  settings.get("HEXAPOD_NATIVE_TRIPOD_BOUNDED_RETURN") == "1")
                result = assess(server_log, sim_log, exit_code, data["duration_ms"], data["events"],
                                motion, timings, invalid_velocity, require_double_exchange=require_double,
                                audit_tripod_travel=settings.get("HEXAPOD_TRIPOD_TRAVEL_AUDIT") == "1",
                                issued_start_at_us=int(settings.get("HEXAPOD_NATIVE_TRIPOD_ISSUED_START", 0)),
                                wave_slot_audit=settings.get("HEXAPOD_NATIVE_WAVE_SLOT_RESERVATION") == "1"
                                or settings.get("WAVE_SLOT_AUDIT") == "1",
                                wave_step_executor=any(settings.get(flag) == "1" for flag in
                                    ("HEXAPOD_NATIVE_WAVE_STEP_EXECUTOR", "HEXAPOD_NATIVE_WAVE_SUPPORT_EXCHANGE")),
                                wave_load_transfer=any(settings.get(flag) == "1" for flag in
                                    ("HEXAPOD_NATIVE_WAVE_LOAD_TRANSFER", "HEXAPOD_NATIVE_WAVE_SUPPORT_EXCHANGE")),
                                audit_measured_tripod=audit_measured,
                                require_measured_tripod=(name == "wave-tripod-height-level" or name in TRIPOD_GROUP_CASES),
                                require_tripod_group=(name in TRIPOD_GROUP_CASES and
                                    settings.get("HEXAPOD_NATIVE_TRIPOD_GROUP_RETURN") == "1"),
                                interruption=TRIPOD_INTERRUPTION_CASES.get(name),
                                interruption_expectations=TRIPOD_INTERRUPTION_EXPECTATIONS.get(name),
                                require_wave_release_authorization=name in TRIPOD_MIXED_CASES or name in WAVE_OPENING_INTERRUPTION_CASES,
                                wave_opening_interruption=WAVE_OPENING_INTERRUPTION_CASES.get(name),
                                support_exchange_shadow=settings.get("HEXAPOD_NATIVE_WAVE_MOTION_SHADOW") == "1",
                                contact_wave_fallback=settings.get("HEXAPOD_NATIVE_CONTACT_WAVE_FALLBACK") == "1"
                                    and settings.get("HEXAPOD_NATIVE_PENDING_WAVE_BRAKE_ONLY") != "1"
                                    and settings.get("HEXAPOD_NATIVE_WAVE_REACQUIRED_LIFTS") != "1")
                if settings.get("HEXAPOD_NATIVE_BODY_FOOTHOLD_SHADOW") == "1":
                    bookings = list(traces(server_log, "wave_booking_shadow"))
                    responses = {(row["leg"], row["commit_ms"]): row["rise_observation"]
                                 for row in result.get("loaded_owned_wave_landings", [])}
                    for booking in bookings:
                        if booking["stage"] == "commit":
                            at_ms = (booking["time_us"] - FIRST_CONTROL_US) / 1000
                            booking["rise_observation"] = responses.get((booking["donor"], at_ms))
                    result["wave_booking_shadow"] = bookings
                    result["wave_path_candidates"] = list(traces(server_log, "wave_path_candidate"))
                if settings.get("HEXAPOD_NATIVE_WAVE_SAMPLED_FLIGHT_AUDIT") == "1":
                    result["sampled_wave_flight_audit"] = list(traces(server_log, "sampled_wave_flight_audit"))
                if settings.get("HEXAPOD_NATIVE_WAVE_MOTION_SHADOW") == "1":
                    result["wave_pair_previews"] = audit_wave_pair_previews(server_log, data["events"])
                    result["command_travel_audit"] = audit_command_travel(
                        server_log, sim_log, motion, data["events"])
            except (KeyError, TypeError, ValueError) as exc:
                result = {"pass": False, "failures": ["trace_integrity"], "error": str(exc), "server_exit": exit_code}
        if name in (*WAVE_HEIGHT_CASES, *TRIPOD_INTERRUPTION_CASES, *TRIPOD_MIXED_CASES, *WAVE_OPENING_INTERRUPTION_CASES,
                    *TRIPOD_CONTENTION_CASES) and not result.get(
                "loaded_owned_wave_landings_verified"):
            result["failures"].append("wave_loaded_touchdown_not_exercised")
            result["pass"] = False
        # Positive live-apply replay: the same alternate commit must also produce
        # a verified loaded touchdown. Counting commits and landings separately
        # allowed a touchdown_applied commit with an unverified/timeout end to
        # look like a score.
        if settings.get("HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_APPLY") == "1":
            commits = [e for e in result.get("wave_step_events", [])
                       if e.get("event") == "commit"]
            applied, coupled = couple_live_alternate_loaded(
                commits, result.get("loaded_owned_wave_landings") or [])
            result["live_alternate_commits"] = len(applied)
            result["live_alternate_loaded_verified"] = len(coupled)
            result["live_alternate_loaded_landings"] = coupled
            if not applied:
                result.setdefault("failures", []).append("live_alternate_commit_missing")
                result["pass"] = False
            elif not coupled:
                result.setdefault("failures", []).append("live_alternate_loaded_unverified")
                result["pass"] = False
        if settings.get("HEXAPOD_NATIVE_CONTACT_WAVE_OWNED_STEPS") == "1" and simulator_ready:
            try:
                frames, _, _, _ = read_physics(sim_log)
                result["serial_wave_lifts"] = audit_serial_wave_lifts(server_log, frames,
                    require_reacquired_support=settings.get("HEXAPOD_NATIVE_WAVE_REACQUIRED_LIFTS") == "1",
                    allow_receiver_dwell=settings.get("HEXAPOD_NATIVE_WAVE_RECEIVER_DWELL") == "1")
                if (name in WAVE_OWNED_STEP_TIMINGS and result.get("clearance_misses") and
                        settings.get("HEXAPOD_NATIVE_WAVE_APPROACH_BRAKE") == "1"):
                    result["withheld_approach_departures"] = audit_withheld_approach_slots(
                        server_log, frames, result["clearance_misses"])
            except (KeyError, ValueError) as error:
                result["serial_wave_lifts"] = {"two_verified_lifts": False, "error": str(error)}
            if not result["serial_wave_lifts"]["two_verified_lifts"]:
                result["failures"].append("serial_wave_lifts_unverified")
                result["pass"] = False
        if name == WAVE_RAISED_SUPPORT_CASE:
            # R2 lands on the 3 mm platform. The plane gap and normal load
            # independently establish raised support at the receiver handoff.
            loaded = []
            for frame in traces(sim_log, "foot_physics_trace"):
                at_ms = (frame["sequence_id"] - 1) * PERIOD_US / 1000
                if not 47_635 <= at_ms <= 47_755:
                    continue
                foot = frame["legs"][2]
                if (foot["plane_clearance_m"] > .002 and foot["manifold_contact"] and
                        foot["normal_impulse_ns"] > PERIOD_US / 1e6):
                    loaded.append(frame["sequence_id"])
            result["raised_support_loaded_samples"] = len(loaded)
            if not any(b == a + 1 for a, b in zip(loaded, loaded[1:])):
                result["failures"].append("raised_support_not_observed")
                result["pass"] = False
        if platform:
            loaded = raised_group_samples(sim_log, result.get("tripod_measured_returns", []), platform)
            result["raised_group_support_loaded_samples"] = len(loaded)
            if not any(b == a + 1 for a, b in zip(loaded, loaded[1:])):
                result["failures"].append("raised_group_support_not_observed")
                result["pass"] = False
        if name in WAVE_OWNED_STEP_TIMINGS:
            # This scenario deliberately holds body progress and bypasses
            # the ordinary exchange schedule. Keep those route results in
            # the report and score the two-lift probe on its own evidence.
            route_only = {"wave_step_incomplete", "wave_support_exchange_incomplete",
                          "command_progress", "tripod_issued_start_not_exercised",
                          "requested_tripod_kept_wave"}
            # The route retains the scheduled-phase score. The owned-lift
            # screen only excludes independently proven withheld departures.
            withheld = result.get("withheld_approach_departures", [])
            if (withheld and len(withheld) == len(result["clearance_misses"]) and
                    result.get("swings_cleared", 0) > 0):
                route_only.add("swing_clearance")
            probe_failures = [reason for reason in result["failures"] if reason not in route_only]
            if invalid_velocity:
                probe_failures.append("invalid_velocity")
            result["focused_failures"] = probe_failures
            result["focused_pass"] = (not probe_failures and
                                      result.get("serial_wave_lifts", {}).get("two_verified_lifts") is True)
        if keep_traces or not result["pass"]:
            for filename, log in (("server.log.gz", server_log), ("sim.log.gz", sim_log)):
                log.seek(0)
                with gzip.open(directory / filename, "wb", compresslevel=1) as output:
                    shutil.copyfileobj(log, output)
        result.update(case=name, settings=settings)
        (directory / "result.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", action="append",
                        choices=(*CASES, *SCREEN_CASES, *NEIGHBORING_CASES, DOUBLE_EXCHANGE_CASE,
                                 LOW_HEIGHT_EXCHANGE_CASE, *WAVE_HEIGHT_CASES, WAVE_PREPARATION_CASE, WAVE_YAW_RAMP_CASE,
                                 *TRIPOD_INTERRUPTION_CASES, *TRIPOD_MIXED_CASES, *WAVE_OPENING_INTERRUPTION_CASES,
                                 *TRIPOD_CONTENTION_CASES, *WAVE_OWNED_STEP_TIMINGS),
                        help="Select a case, repeatable. Defaults to the recorded timing suite.")
    parser.add_argument("--extended", action="store_true", help="Also run neighboring timings and short bursts.")
    parser.add_argument("--reference", action="store_true", help="Disable the handoff transfer corrections.")
    parser.add_argument("--release-clock", action="store_true",
                        help="Test the experimental WAVE clock for late support releases.")
    parser.add_argument("--shared-landing", action="store_true",
                        help="Test continuous swing-to-stance transfer with the experimental WAVE clock.")
    parser.add_argument("--tripod-bounded-return", action="store_true",
                        help="Use the simulation-only WAVE-to-TRIPOD support exchange.")
    parser.add_argument("--tripod-travel-audit", action="store_true",
                        help="Score shadow travel forecasts after confirmed extended returns.")
    parser.add_argument("--tripod-issued-start", action="store_true",
                        help="Screen ordinary TRIPOD swing entry from its last issued joints.")
    parser.add_argument("--tripod-issued-start-at-ms", type=int,
                        help="Apply the issued-start screen at one scenario control tick only.")
    parser.add_argument("--tripod-lift-first", action="store_true",
                        help="Fade below-nominal lift offset before horizontal entry offset.")
    parser.add_argument("--tripod-entry-phase-hold", action="store_true",
                        help="Keep scheduled ascent phase during the seeded lift-first entry.")
    parser.add_argument("--tripod-rebase-loaded-release", action="store_true",
                        help="Start a discontinuous loaded TRIPOD swing at its last issued horizontal foot position.")
    parser.add_argument("--tripod-flight-gated-touchdown", action="store_true",
                        help="Require flight evidence and descending contact before touchdown owns phase.")
    parser.add_argument("--wave-slot-reservation", action="store_true",
                        help="Test bounded scheduler slots for fitted swings after TRIPOD-to-WAVE.")
    parser.add_argument("--wave-step-executor", action="store_true",
                        help="Test sole execution ownership of one fitted WAVE step through contact.")
    parser.add_argument("--wave-load-transfer", action="store_true",
                        help="Screen held WAVE releases using measured support and donor unloading.")
    parser.add_argument("--wave-support-exchange", action="store_true",
                        help="Test a WAVE receiving group, measured load transfer, and owned rate-feasible swing.")
    parser.add_argument("--measured-handoff", action="store_true",
                        help="Opt-in live MeasuredHandoffCoordinator release gate on WAVE support exchange.")
    parser.add_argument("--measured-handoff-shadow", action="store_true",
                        help="Log MeasuredHandoffCoordinator decisions without gating WAVE release.")
    parser.add_argument("--body-foothold-shadow", action="store_true",
                        help="Log BodyFootholdPlanner shadow evaluations without changing release.")
    parser.add_argument("--body-foothold-live", action="store_true",
                        help="Publish BodyFootholdPlanner proposals into the measured-handoff book (default off).")
    parser.add_argument("--body-foothold-clamp-apply", action="store_true",
                        help="At release, walk booked XY back to ≤20 mm so a screened alternate can still apply.")
    parser.add_argument("--body-foothold-force-refuse", action="store_true",
                        help="Deliberately overshoot the live apply cap so release refuses the booked alternate.")
    parser.add_argument("--wave-stance-reservation", action="store_true",
                        help="Reserve world stance points and verify a measured receiving triangle through touchdown.")
    parser.add_argument("--wave-support-backup", action="store_true",
                        help="Prepare eligible late-swing feet and verify reserve triangles from raw contact.")
    parser.add_argument("--wave-vertical-departure", action="store_true",
                        help="Require world-anchored lift proof before the horizontal part of a fitted WAVE swing.")
    parser.add_argument("--wave-stance-handback", action="store_true",
                        help="Smooth the return to stance height after a deferred vertical WAVE departure.")
    parser.add_argument("--wave-support-interval-continuation", action="store_true",
                        help="Use a loaded, near-ground interval to bridge one endpoint contact dropout in flight.")
    parser.add_argument("--wave-apex-search", action="store_true",
                        help="Raise a marginal fitted apex within the already-reserved unloaded ascent time.")
    parser.add_argument("--wave-exchange-reach-shift", action="store_true",
                        help="Screen a bounded stance shift and earlier descent for a deferred WAVE swing.")
    parser.add_argument("--wave-receiver-dwell", action="store_true",
                        help="Test receiver load dwell with the other commanded feet near the plane after touchdown.")
    parser.add_argument("--wave-prepare-lift-support", action="store_true",
                        help="Prepare a measured alternate triangle when first lift release stalls.")
    parser.add_argument("--wave-grounded-reach", action="store_true",
                        help="Test a small measured body adjustment to recover grounded reach before a second lift.")
    parser.add_argument("--wave-restore-lift-stance", action="store_true",
                        help="Recover the first lift's pre-departure stance under measured support before rearming.")
    parser.add_argument("--wave-reacquired-lifts", action="store_true",
                        help="Test two lifts enabled by a fresh certificate after the grounded hold.")
    parser.add_argument("--wave-quiet-hold", action="store_true",
                        help="Hold issued stance after the supervised WAVE approach instead of applying a brake path.")
    parser.add_argument("--wave-prepare-entry-alternate", action="store_true",
                        help="Prepare a measured alternate before the first WAVE release after TRIPOD.")
    parser.add_argument("--wave-stance-load-feedback", action="store_true",
                        help="Hold receiving normal wrench during prepared WAVE takeoff.")
    parser.add_argument("--wave-following-receivers", action="store_true",
                        help="Prepare measured receiving feet for the next booked WAVE departure.")
    parser.add_argument("--wave-alternate-support", choices=("audit", "require"),
                        help="Audit or require a measured alternate receiving triangle.")
    parser.add_argument("--wave-plant-timing", choices=("audit", "gate"),
                        help="Screen response and contact-confirmation time for world-frame WAVE trajectories.")
    parser.add_argument("--wave-owned-approach-return", action="store_true",
                        help="Test an inherited swing return with an issued fixed-stance brake path.")
    parser.add_argument("--wave-approach-plan-shadow", action="store_true",
                        help="Compare fixed-stance braking and a fitted departure without changing commands.")
    parser.add_argument("--wave-approach-brake", action="store_true",
                        help="Slow down under ordinary WAVE support before the brake-only capture.")
    parser.add_argument("--pending-wave-brake-only", action="store_true",
                        help="Exercise measured stance feedback during braking with owned lifts disabled.")
    parser.add_argument("--pending-wave-capture", action="store_true",
                        help="Drain the outgoing WAVE step and fit braking before owned lifts.")
    parser.add_argument("--contact-wave-owned-steps", action="store_true",
                        help="Probe two serial measured WAVE lifts with braked body demand")
    parser.add_argument("--contact-wave-fallback", action="store_true",
                        help="Use measured-support braking and WAVE continuation for a TRIPOD request after WAVE.")
    parser.add_argument("--tripod-return-traction", action="store_true",
                        help="Screen excess stance drive and preserve the receiver request after the deferred WAVE swing.")
    parser.add_argument("--tripod-measured-return", action="store_true",
                        help="Test the measured support reservation on competing TRIPOD releases.")
    parser.add_argument("--tripod-group-return", action="store_true",
                        help="Screen an atomic measured transfer for the next synchronized TRIPOD release.")
    parser.add_argument("--wave-sampled-flight-audit", action="store_true",
                        help="Report sampled swing forecasts alongside existing release decisions.")
    parser.add_argument("--wave-slot-audit", action="store_true",
                        help="Compare fitted WAVE slots and predicted clearance against live load and swing outcomes.")
    parser.add_argument("--wave-motion-shadow", action="store_true",
                        help="Record WAVE motion and WAVE/TRIPOD support-exchange timing previews.")
    parser.add_argument("--wave-ascent-wait", action="store_true",
                        help="Test bounded apex dwell and hand back spare time on loaded touchdown.")
    parser.add_argument("--wave-swing-execution", action="store_true",
                        help="Hold WAVE swing progress until support and load allow the lift, then limit tau to the actuator budget.")
    parser.add_argument("--wave-slot-protect-departures", action="store_true",
                        help="Test deferring competing newly scheduled lifts during a reserved WAVE swing.")
    parser.add_argument("--without-swing-reserve", action="store_true",
                        help="Use the preceding handoff settings for a same-binary comparison.")
    parser.add_argument("--server", type=Path, default=SERVER / "build-tests/hexapod-server")
    parser.add_argument("--sim", type=Path, default=ROOT / "hexapod-physics-sim/build/hexapod-physics-sim")
    parser.add_argument("--output", type=Path, required=True, help="New directory for replay scores and failure logs.")
    parser.add_argument("--jobs", type=int, choices=range(1, 5), default=1)
    parser.add_argument("--keep-traces", action="store_true", help="Keep compressed logs for passing runs too.")
    parser.add_argument("--unpaced", action="store_true",
                        help="Screen lockstep cases without wall-clock pacing. The simulated step remains 5 ms.")
    args = parser.parse_args()
    binaries = args.server.resolve(), args.sim.resolve()
    for binary in binaries:
        if not os.access(binary, os.X_OK):
            parser.error(f"Build the physics simulator and server first. Missing executable {binary}")
    if args.case and args.extended:
        parser.error("Choose either --case or --extended")
    if args.tripod_travel_audit and not args.tripod_bounded_return:
        parser.error("--tripod-travel-audit requires --tripod-bounded-return")
    if args.tripod_issued_start_at_ms is not None and (not args.tripod_issued_start or
            args.tripod_issued_start_at_ms < 0 or args.tripod_issued_start_at_ms * 1000 % PERIOD_US):
        parser.error("--tripod-issued-start-at-ms needs --tripod-issued-start and a nonnegative lockstep tick")
    if args.tripod_lift_first and not args.tripod_issued_start:
        parser.error("--tripod-lift-first requires --tripod-issued-start")
    if args.tripod_entry_phase_hold and not args.tripod_lift_first:
        parser.error("--tripod-entry-phase-hold requires --tripod-lift-first")
    if args.tripod_flight_gated_touchdown and (not args.tripod_lift_first or args.tripod_entry_phase_hold):
        parser.error("--tripod-flight-gated-touchdown requires lift-first without the fixed ascent guard")
    if args.wave_slot_protect_departures and not args.wave_slot_reservation:
        parser.error("--wave-slot-protect-departures requires --wave-slot-reservation")
    if args.wave_step_executor and (args.wave_slot_reservation or args.wave_swing_execution):
        parser.error("--wave-step-executor must be compared without legacy WAVE timing experiments")
    if args.wave_support_exchange and (args.wave_step_executor or args.wave_load_transfer
            or args.wave_slot_reservation or args.wave_swing_execution):
        parser.error("--wave-support-exchange is a separate WAVE experiment")
    if args.measured_handoff and args.measured_handoff_shadow:
        parser.error("Choose either --measured-handoff or --measured-handoff-shadow")
    if (args.measured_handoff or args.measured_handoff_shadow) and not args.wave_support_exchange:
        parser.error("--measured-handoff requires --wave-support-exchange")
    if args.wave_prepare_entry_alternate and args.wave_alternate_support != "require":
        parser.error("--wave-prepare-entry-alternate requires --wave-alternate-support require")
    if args.wave_stance_load_feedback and not (args.wave_prepare_entry_alternate and args.wave_vertical_departure):
        parser.error("--wave-stance-load-feedback requires prepared alternate support and vertical departure")
    if args.wave_following_receivers and not args.wave_stance_load_feedback:
        parser.error("--wave-following-receivers requires --wave-stance-load-feedback")
    if args.wave_alternate_support and not args.wave_support_backup:
        parser.error("--wave-alternate-support requires --wave-support-backup")
    if args.wave_plant_timing and not args.wave_support_exchange:
        parser.error("--wave-plant-timing requires --wave-support-exchange")
    if args.wave_owned_approach_return and not args.wave_reacquired_lifts:
        parser.error("--wave-owned-approach-return requires --wave-reacquired-lifts")
    if args.wave_approach_plan_shadow and not args.wave_approach_brake:
        parser.error("--wave-approach-plan-shadow requires --wave-approach-brake")
    if args.wave_quiet_hold and not args.wave_approach_brake:
        parser.error("--wave-quiet-hold requires --wave-approach-brake")
    if args.wave_receiver_dwell and not args.wave_prepare_lift_support:
        parser.error("--wave-receiver-dwell requires --wave-prepare-lift-support")
    if args.wave_prepare_lift_support and not args.wave_grounded_reach:
        parser.error("--wave-prepare-lift-support requires --wave-grounded-reach")
    if args.wave_grounded_reach and not args.wave_restore_lift_stance:
        parser.error("--wave-grounded-reach requires --wave-restore-lift-stance")
    if args.wave_restore_lift_stance and not args.wave_reacquired_lifts:
        parser.error("--wave-restore-lift-stance requires --wave-reacquired-lifts")
    if args.wave_reacquired_lifts and (not args.wave_quiet_hold or args.pending_wave_brake_only):
        parser.error("--wave-reacquired-lifts requires --wave-quiet-hold and is incompatible with --pending-wave-brake-only")
    if args.wave_approach_brake and not (args.pending_wave_capture and
            (args.pending_wave_brake_only or args.wave_reacquired_lifts)):
        parser.error("--wave-approach-brake requires --pending-wave-capture and a brake or reacquired-lift probe")
    if args.pending_wave_brake_only and not args.pending_wave_capture:
        parser.error("--pending-wave-brake-only requires --pending-wave-capture")
    if args.pending_wave_capture and not args.contact_wave_owned_steps:
        parser.error("--pending-wave-capture requires --contact-wave-owned-steps")
    if args.contact_wave_owned_steps and not args.contact_wave_fallback:
        parser.error("--contact-wave-owned-steps requires --contact-wave-fallback")
    if args.contact_wave_fallback and not args.wave_support_exchange:
        parser.error("--contact-wave-fallback requires --wave-support-exchange")
    if args.body_foothold_shadow and not args.wave_support_exchange:
        parser.error("--body-foothold-shadow requires --wave-support-exchange")
    if args.body_foothold_live and not args.measured_handoff:
        parser.error("--body-foothold-live requires --measured-handoff")
    if args.body_foothold_clamp_apply and not args.body_foothold_live:
        parser.error("--body-foothold-clamp-apply requires --body-foothold-live")
    if args.body_foothold_force_refuse and not args.body_foothold_live:
        parser.error("--body-foothold-force-refuse requires --body-foothold-live")
    if args.body_foothold_clamp_apply and args.body_foothold_force_refuse:
        parser.error("Choose either --body-foothold-clamp-apply or --body-foothold-force-refuse")
    if args.wave_exchange_reach_shift and not args.wave_support_exchange:
        parser.error("--wave-exchange-reach-shift requires --wave-support-exchange")
    if args.wave_vertical_departure and not (args.wave_support_backup and
            args.measured_handoff and args.wave_ascent_wait):
        parser.error("--wave-vertical-departure requires --wave-support-backup, --measured-handoff and --wave-ascent-wait")
    if args.wave_stance_handback and not args.wave_vertical_departure:
        parser.error("--wave-stance-handback requires --wave-vertical-departure")
    if args.wave_apex_search and not args.wave_support_backup:
        parser.error("--wave-apex-search requires --wave-support-backup")
    if args.wave_support_interval_continuation and not args.wave_support_backup:
        parser.error("--wave-support-interval-continuation requires --wave-support-backup")
    if args.tripod_rebase_loaded_release and not args.wave_support_backup:
        parser.error("--tripod-rebase-loaded-release requires --wave-support-backup")
    if args.wave_support_backup and not args.wave_stance_reservation:
        parser.error("--wave-support-backup requires --wave-stance-reservation")
    if args.wave_stance_reservation and not args.wave_support_exchange:
        parser.error("--wave-stance-reservation requires --wave-support-exchange")
    if args.wave_sampled_flight_audit and not args.wave_ascent_wait:
        parser.error("--wave-sampled-flight-audit requires --wave-ascent-wait")
    if args.wave_ascent_wait and not args.wave_support_exchange:
        parser.error("--wave-ascent-wait requires --wave-support-exchange")
    if args.tripod_return_traction and not (args.wave_exchange_reach_shift and args.tripod_bounded_return):
        parser.error("--tripod-return-traction requires --wave-exchange-reach-shift and --tripod-bounded-return")
    if args.tripod_measured_return and not args.tripod_return_traction:
        parser.error("--tripod-measured-return requires --tripod-return-traction")
    if args.tripod_group_return and not args.tripod_measured_return:
        parser.error("--tripod-group-return requires --tripod-measured-return")
    cases = list(dict.fromkeys(args.case)) if args.case else list(CASES) + (list(SCREEN_CASES) if args.extended else [])
    if WAVE_OWNED_STEP_TIMINGS.keys() & set(cases) and not args.contact_wave_owned_steps:
        parser.error("The owned-steps case requires --contact-wave-owned-steps")
    if set(TRIPOD_CONTENTION_CASES).intersection(cases) and not (
            args.tripod_bounded_return and args.wave_support_exchange):
        parser.error("The contention cases require --tripod-bounded-return and --wave-support-exchange")
    require_group = (TRIPOD_RAISED_SUPPORTS.keys() | TRIPOD_INTERRUPTION_CASES.keys() |
                     TRIPOD_MIXED_CASES.keys() | WAVE_OPENING_INTERRUPTION_CASES.keys())
    if require_group.intersection(cases) and not args.tripod_group_return:
        parser.error("Raised-support, interruption and mixed-motion group cases require --tripod-group-return")
    directory = args.output.resolve()
    if directory.exists():
        parser.error(f"Choose a new output directory. Already exists {directory}")
    directory.mkdir(parents=True)
    settings = HANDOFF_SETTINGS | TRACE_SETTINGS
    if args.unpaced:
        settings["HEXAPOD_NATIVE_UNPACED_LOCKSTEP"] = "1"
    if args.wave_motion_shadow:
        settings["HEXAPOD_NATIVE_WAVE_MOTION_SHADOW"] = "1"
    if args.wave_ascent_wait:
        settings["HEXAPOD_NATIVE_WAVE_ASCENT_WAIT"] = "1"
    if args.reference:
        for key in ("HEXAPOD_NATIVE_WAVE_STANCE_UNLOAD", "HEXAPOD_NATIVE_WAVE_PAIRED_HANDOFF",
                    "HEXAPOD_NATIVE_TRIPOD_TOUCHDOWN_ANCHOR", "HEXAPOD_NATIVE_WAVE_INHERITED_SWING_LIMIT",
                    "HEXAPOD_NATIVE_WAVE_SWING_RESERVE"):
            settings[key] = "0"
    if args.release_clock or args.shared_landing:
        settings["HEXAPOD_NATIVE_WAVE_RELEASE_CLOCK"] = "1"
    if args.shared_landing:
        settings["HEXAPOD_NATIVE_WAVE_SHARED_LANDING"] = "1"
    if args.without_swing_reserve:
        settings["HEXAPOD_NATIVE_WAVE_SWING_RESERVE"] = "0"
    if args.tripod_bounded_return:
        settings["HEXAPOD_NATIVE_TRIPOD_BOUNDED_RETURN"] = "1"
    if args.tripod_travel_audit:
        settings["HEXAPOD_TRIPOD_TRAVEL_AUDIT"] = "1"
    if args.tripod_issued_start:
        settings["HEXAPOD_NATIVE_TRIPOD_ISSUED_START"] = (
            "1" if args.tripod_issued_start_at_ms is None
            else str(FIRST_CONTROL_US + args.tripod_issued_start_at_ms * 1000))
    if args.tripod_lift_first:
        settings["HEXAPOD_NATIVE_TRIPOD_ISSUED_LIFT_FIRST"] = "1"
    if args.tripod_entry_phase_hold:
        settings["HEXAPOD_NATIVE_TRIPOD_ENTRY_PHASE_HOLD"] = "1"
    if args.tripod_rebase_loaded_release:
        settings["HEXAPOD_NATIVE_TRIPOD_REBASE_LOADED_RELEASE"] = "1"
    if args.tripod_flight_gated_touchdown:
        settings["HEXAPOD_NATIVE_TRIPOD_FLIGHT_TOUCHDOWN"] = "1"
    if args.wave_slot_reservation:
        settings["HEXAPOD_NATIVE_WAVE_SLOT_RESERVATION"] = "1"
    if args.wave_step_executor:
        settings["HEXAPOD_NATIVE_WAVE_STEP_EXECUTOR"] = "1"
    if args.wave_load_transfer:
        settings["HEXAPOD_NATIVE_WAVE_LOAD_TRANSFER"] = "1"
    if args.wave_support_exchange:
        settings["HEXAPOD_NATIVE_WAVE_SUPPORT_EXCHANGE"] = "1"
    if args.contact_wave_fallback:
        settings["HEXAPOD_NATIVE_CONTACT_WAVE_FALLBACK"] = "1"
    if args.contact_wave_owned_steps:
        settings["HEXAPOD_NATIVE_CONTACT_WAVE_OWNED_STEPS"] = "1"
    if args.pending_wave_capture:
        settings["HEXAPOD_NATIVE_PENDING_WAVE_CAPTURE"] = "1"
    if args.pending_wave_brake_only:
        settings["HEXAPOD_NATIVE_PENDING_WAVE_BRAKE_ONLY"] = "1"
    if args.wave_approach_brake:
        settings["HEXAPOD_NATIVE_WAVE_APPROACH_BRAKE"] = "1"
    if args.wave_prepare_entry_alternate:
        settings["HEXAPOD_NATIVE_WAVE_PREPARE_ENTRY_ALTERNATE"] = "1"
    if args.wave_following_receivers:
        settings["HEXAPOD_NATIVE_WAVE_FOLLOWING_RECEIVERS"] = "1"
    if args.wave_stance_load_feedback:
        settings["HEXAPOD_NATIVE_WAVE_STANCE_LOAD_FEEDBACK"] = "1"
    if args.wave_alternate_support:
        settings["HEXAPOD_NATIVE_WAVE_ALTERNATE_SUPPORT"] = "1" if args.wave_alternate_support == "audit" else "2"
    if args.wave_plant_timing:
        settings["HEXAPOD_NATIVE_WAVE_PLANT_TIMING"] = "1" if args.wave_plant_timing == "audit" else "2"
    if args.wave_owned_approach_return:
        settings["HEXAPOD_NATIVE_WAVE_OWNED_APPROACH_RETURN"] = "1"
    if args.wave_approach_plan_shadow:
        settings["HEXAPOD_NATIVE_WAVE_APPROACH_PLAN_SHADOW"] = "1"
    if args.wave_quiet_hold:
        settings["HEXAPOD_NATIVE_WAVE_QUIET_HOLD"] = "1"
    if args.wave_reacquired_lifts:
        settings["HEXAPOD_NATIVE_WAVE_REACQUIRED_LIFTS"] = "1"
    if args.wave_restore_lift_stance:
        settings["HEXAPOD_NATIVE_WAVE_RESTORE_LIFT_STANCE"] = "1"
    if args.wave_grounded_reach:
        settings["HEXAPOD_NATIVE_WAVE_GROUNDED_REACH"] = "1"
    if args.wave_prepare_lift_support:
        settings["HEXAPOD_NATIVE_WAVE_PREPARE_LIFT_SUPPORT"] = "1"
    if args.wave_receiver_dwell:
        settings["HEXAPOD_NATIVE_WAVE_RECEIVER_DWELL"] = "1"
    if args.measured_handoff:
        settings["HEXAPOD_NATIVE_MEASURED_HANDOFF"] = "1"
    if args.measured_handoff_shadow:
        settings["HEXAPOD_NATIVE_MEASURED_HANDOFF_SHADOW"] = "1"
    if args.body_foothold_shadow:
        settings["HEXAPOD_NATIVE_BODY_FOOTHOLD_SHADOW"] = "1"
    if args.body_foothold_live:
        settings["HEXAPOD_NATIVE_BODY_FOOTHOLD_LIVE"] = "1"
    if args.body_foothold_clamp_apply:
        settings["HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_APPLY"] = "1"
        # Optional clamp alternate knobs (stripped by the HEXAPOD_* env filter below).
        for key in ("HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_SHIFT_M",
                    "HEXAPOD_NATIVE_BODY_FOOTHOLD_CLAMP_Y_BIAS"):
            if key in os.environ and os.environ[key]:
                settings[key] = os.environ[key]
    if args.body_foothold_force_refuse:
        settings["HEXAPOD_NATIVE_BODY_FOOTHOLD_FORCE_REFUSE"] = "1"
    if args.wave_apex_search:
        settings["HEXAPOD_NATIVE_WAVE_APEX_SEARCH"] = "1"
    if args.wave_support_interval_continuation:
        settings["HEXAPOD_NATIVE_WAVE_SUPPORT_INTERVAL_CONTINUATION"] = "1"
    if args.wave_vertical_departure:
        settings["HEXAPOD_NATIVE_WAVE_VERTICAL_DEPARTURE"] = "1"
    if args.wave_stance_handback:
        settings["HEXAPOD_NATIVE_WAVE_STANCE_HANDBACK"] = "1"
    if args.wave_support_backup:
        settings["HEXAPOD_NATIVE_WAVE_SUPPORT_BACKUP"] = "1"
    if args.wave_stance_reservation:
        settings["HEXAPOD_NATIVE_WAVE_STANCE_RESERVATION"] = "1"
    if args.wave_exchange_reach_shift:
        settings["HEXAPOD_NATIVE_WAVE_EXCHANGE_REACH_SHIFT"] = "1"
    if args.tripod_return_traction:
        settings["HEXAPOD_NATIVE_TRIPOD_RETURN_TRACTION_SCREEN"] = "1"
    if args.tripod_measured_return:
        settings["HEXAPOD_NATIVE_TRIPOD_MEASURED_RETURN"] = "1"
    if args.tripod_group_return:
        settings["HEXAPOD_NATIVE_TRIPOD_GROUP_RETURN"] = "1"
    if args.wave_slot_audit:
        settings["WAVE_SLOT_AUDIT"] = "1"
    if args.wave_sampled_flight_audit:
        settings["HEXAPOD_NATIVE_WAVE_SAMPLED_FLIGHT_AUDIT"] = "1"
    if args.wave_swing_execution:
        settings["HEXAPOD_WAVE_SWING_EXECUTION"] = "1"
        settings["WAVE_SLOT_AUDIT"] = "1"
    if args.wave_slot_protect_departures:
        settings["HEXAPOD_NATIVE_WAVE_SLOT_PROTECT_DEPARTURES"] = "1"
    # Isolate the replay from local experimental flags and test injection switches.
    env = {key: value for key, value in os.environ.items() if not key.startswith("HEXAPOD_")} | settings

    def run(name):
        print(f"Running {name}", flush=True)
        result = run_case(name, directory / name, binaries, args.keep_traces, env, settings)
        if name in WAVE_OWNED_STEP_TIMINGS:
            proof = result.get("serial_wave_lifts", {}).get("steps", ())
            print(f"{name} {'PASS' if result['focused_pass'] else 'FAIL'} "
                  f"{sum(lift['verified'] for lift in proof)}/2 verified owned lifts "
                  f"{', '.join(result['focused_failures'])}", flush=True)
        else:
            print(f"{name} {'PASS' if result['pass'] else 'FAIL'} "
                  f"{result.get('swings_cleared', '?')}/{result.get('swings_scored', '?')} swings "
                  f"{', '.join(result['failures'])}", flush=True)
        return result

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(run, cases))
    binary_hashes = {}
    for binary in binaries:
        with binary.open("rb") as program:
            binary_hashes[str(binary)] = hashlib.file_digest(program, "sha256").hexdigest()
    (directory / "summary.json").write_text(json.dumps({
        "schema_version": 1,
        "wall_pacing": "unpaced" if args.unpaced else "paced",
        "limits": {"minimum_middle_clearance_m": CLEARANCE_M,
                   "minimum_command_progress": MIN_PROGRESS,
                   "maximum_penetration_m": MAX_PENETRATION_M},
        "binaries_sha256": binary_hashes,
        "cases": results,
    }, indent=2, allow_nan=False) + "\n")
    return 0 if all(r.get("focused_pass", r["pass"]) for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())

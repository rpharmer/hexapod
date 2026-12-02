"""Production server/physics comparison; no hardware, credentials or live services."""
import collections
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(("127.0.0.1", 0))
        return peer.getsockname()[1]

def stop(child):
    if child.poll() is not None: return
    child.terminate()
    try: child.wait(timeout=3)
    except subprocess.TimeoutExpired:
        child.kill(); child.wait(timeout=3)

def trial(sim_exe, server_exe, config_file, profile, aided, kind="height"):
    assert kind in ("height", "velocity", "combined")
    velocity = kind in ("velocity", "combined")
    port = free_port()
    gait = "WAVE" if profile == "wave" else "TRIPOD"
    turning=profile=="turn"
    # Match command magnitudes of the existing named live-test cases.
    speed = 0 if turning else .20 if profile == "reverse" else .06
    yaw_rate=.3 if turning else 0
    heading = math.pi if profile == "reverse" else 0
    manifest = Path(__file__).resolve().parents[2] / "docs/testing-baselines/gates/default-v1.json"
    case = "turn_in_place" if turning else "reverse_walk" if profile == "reverse" else "slow_forward_walk"
    gates = json.loads(manifest.read_text())["suites"]["physics_sim_walk_distance"][case]
    with tempfile.TemporaryDirectory(prefix="sonar-walk-") as directory:
        root = Path(directory)
        config = root / "config.txt"
        text = Path(config_file).read_text().replace("Runtime.PhysicsSim.Port = 9871",
                                                    f"Runtime.PhysicsSim.Port = {port}")
        config.write_text(text)
        scenario = root / "walking.toml"
        scenario.write_text(f'name = "sonar_{profile}"\nduration_ms = 11000\ntick_ms = 20\nrefresh_motion_intent = true\n'
            f'[[events]]\nat_ms = 0\nmode = "SAFE_IDLE"\ngait = "{gait}"\nbody_height_m = 0.14\n'
            f'[[events]]\nat_ms = 500\nmode = "STAND"\ngait = "{gait}"\nbody_height_m = 0.14\n'
            f'[[events]]\nat_ms = 3000\nmode = "WALK"\ngait = "{gait}"\nbody_height_m = 0.14\n'
            f'speed_mps = {speed}\nheading_rad = {heading}\nyaw_rate_radps = {yaw_rate}\n'
            f'[[events]]\nat_ms = 9000\nmode = "STAND"\ngait = "{gait}"\nbody_height_m = 0.14\n')
        sim = subprocess.Popen([sim_exe, "--serve", "--sink", "dummy", "--serve-port", str(port)],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        server = None
        try:
            time.sleep(.3)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
                udp.bind(("127.0.0.1", 0)); udp.settimeout(.2)
                args = [server_exe, "--config", str(config), "--console-only", "--command-disable",
                    "--telemetry-enable", "--telemetry-port", str(udp.getsockname()[1]),
                    "--sonar-source", "physics-sim", "--sonar-port", str(port),
                    "--sonar-position-m", "0", "0", ".1", "--sonar-axis", "0", "0", "-1",
                    "--scenario", str(scenario)]
                if velocity:
                    source_start=args.index("--sonar-source")
                    scenario_args=args[args.index("--scenario"):]
                    base=args[:source_start] if kind=="velocity" else args[:args.index("--scenario")]
                    args=base+["--flow-source","physics-sim","--flow-port",str(port),
                        "--flow-position-m",(".1" if turning else "0"),"0",".1","--flow-axis-x","1","0","0","--flow-axis-y","0","-1","0"]+scenario_args
                    if aided:args.extend(["--flow-velocity-aid","--confirm-flow-calibration",
                        "--flow-ground-z-m","0","--flow-rotation-model","uncorrected"])
                    if aided and kind=="combined":args.extend(["--sonar-height-aid","--sonar-walk-height-aid",
                        "--sonar-ground-z-m","0","--confirm-sonar-ground-return"])
                elif aided: args.extend(["--sonar-height-aid", "--sonar-walk-height-aid",
                                      "--sonar-ground-z-m", "0", "--confirm-sonar-ground-return"])
                with (root / "server.err").open("w+") as errors:
                    server = subprocess.Popen(args, cwd=root, stdout=errors, stderr=errors)
                    started = None; walk_packets = []; reasons = collections.Counter()
                    accepted = 0; sonar_accepted = 0; peak_correction = 0; saw_return = False; startup_fault_samples = 0
                    deadline = time.monotonic()+15
                    while time.monotonic() < deadline:
                        try: packet = json.loads(udp.recv(65535))
                        except socket.timeout:
                            if server.poll() is not None: break
                            continue
                        if packet.get("type") != "joints": continue
                        started = packet["timestamp_ms"] if started is None else started
                        elapsed = packet["timestamp_ms"]-started
                        if packet["active_fault"] != "NONE":
                            # Explicit SAFE_IDLE initialization, not the walking
                            # envelope. Require recovery before entering STAND.
                            if elapsed < 400:
                                startup_fault_samples += 1
                                continue
                            errors.flush(); errors.seek(0)
                            raise AssertionError((profile, aided, "fault", packet["active_fault"], elapsed,
                                                  dict(reasons), errors.read()[-3500:]))
                        if packet["active_mode"] != "WALK":
                            if walk_packets and elapsed > 8500: saw_return = True; break
                            continue
                        assert packet["bus_ok"] and packet["estimator_valid"], "unhealthy walking sample"
                        position = packet["body_position"]; orientation = packet["body_orientation_rad"]
                        assert all(math.isfinite(x) for x in position+orientation)
                        walk_packets.append(packet)
                        aid = packet.get("flow_velocity_aid" if velocity else "sonar_height_aid")
                        if kind=="combined":
                            sonar=packet.get("sonar_height_aid")
                            if aided:
                                assert sonar and sonar["walking_enabled"]
                                assert abs(sonar["correction_m"])<=.02000001
                                # As with the height-only screen, the active mode
                                # can lead the sonar estimate at WALK entry.
                                if not sonar["walking"]:
                                    assert packet["timestamp_ms"]-walk_packets[0]["timestamp_ms"] <= 100, sonar
                                elif sonar["accepted"]:
                                    assert sonar["support_count"]>=3 and sonar["consistent_samples"]==3
                                    assert sonar["temporal_uncertainty_m"]<=.01000001
                                    assert packet["sonar_observation"]["age_upper_us"]<=150000
                                    sonar_accepted+=1
                            else:assert sonar is None
                        if aided:
                            assert aid
                            if kind=="height":assert aid["walking_enabled"]
                            if kind=="height" and not aid["walking"]:
                                # Control status can advance one estimator epoch
                                # ahead of the published estimate at mode entry.
                                assert packet["timestamp_ms"]-walk_packets[0]["timestamp_ms"] <= 100, aid
                                reasons["mode_transition_snapshot"] += 1
                                continue
                            reasons[aid["reason"]] += 1
                            correction=math.hypot(*aid["correction_world_mps"]) if velocity else abs(aid["correction_m"])
                            peak_correction = max(peak_correction, correction)
                            assert correction <= (.20000001 if velocity else .02000001)
                            if aid["accepted"]:
                                assert aid["support_count"] >= 3
                                if velocity:
                                    assert aid["distinct_consistent_samples"]==3 and aid["independent_gyro"]
                                    assert not aid["shadow"] and aid["temporal_span_mps"]<=.04000001
                                    assert packet["optical_flow_observation"]["flow_age_upper_us"]<=100000
                                    assert packet["optical_flow_observation"]["range_age_upper_us"]<=100000
                                    assert aid["uncertainty_qualified"] is False
                                else:
                                    assert aid["consistent_samples"]==3 and aid["temporal_uncertainty_m"]<=.01000001
                                    assert packet["sonar_observation"]["age_upper_us"]<=150000
                                accepted += 1
                        else: assert aid is None, "default acquired aiding authority"
                    if len(walk_packets) < 30:
                        errors.seek(0)
                        raise AssertionError((profile, aided, "insufficient WALK samples", len(walk_packets),
                                              server.poll(), errors.read()[-2000:]))
                    first, last = walk_packets[0], walk_packets[-1]
                    dx = last["body_position"][0]-first["body_position"][0]
                    dy = last["body_position"][1]-first["body_position"][1]
                    path = sum(math.hypot(b["body_position"][0]-a["body_position"][0],
                                         b["body_position"][1]-a["body_position"][1])
                               for a, b in zip(walk_packets, walk_packets[1:]))
                    duration = (last["timestamp_ms"]-first["timestamp_ms"])*.001
                    requested_ratio = math.hypot(dx, dy)/max(speed*max(duration-.12, .001),.001)
                    yaw_deltas=[math.atan2(math.sin(b["body_orientation_rad"][2]-a["body_orientation_rad"][2]),
                        math.cos(b["body_orientation_rad"][2]-a["body_orientation_rad"][2])) for a,b in zip(walk_packets,walk_packets[1:])]
                    governed_integral = 0
                    transient_end = first["timestamp_ms"]+120
                    for a, b in zip(walk_packets, walk_packets[1:]):
                        dt = max(0, b["timestamp_ms"]-max(a["timestamp_ms"], transient_end))*.001
                        governed_integral += dt*.5*(a["governor"]["governed_planar_speed_mps"]+
                                                    b["governor"]["governed_planar_speed_mps"])
                    ratio = math.hypot(dx, dy)/max(governed_integral, .001)
                    metrics = {
                        "profile": profile, "aided": aided, "walk_samples": len(walk_packets),
                        "fusion_kind":kind,
                        "accepted": accepted, "sonar_accepted":sonar_accepted, "reasons": dict(reasons),
                        "min_height_m": min(p["body_position"][2] for p in walk_packets),
                        "peak_tilt_rad": max(max(abs(p["body_orientation_rad"][0]), abs(p["body_orientation_rad"][1]))
                                             for p in walk_packets),
                        "distance_m": math.hypot(dx, dy), "command_collection_ratio": None if turning else ratio,
                        "requested_collection_ratio": None if turning else requested_ratio,
                        "integrated_governed_command_m": governed_integral,
                        "path_m": path, "sampled_path_speed_ratio": None if turning else path/max(speed*duration,.001),
                        "average_speed_ratio": None if turning else sum(math.hypot(p["body_velocity_mps"][0], p["body_velocity_mps"][1])
                                                   for p in walk_packets)/len(walk_packets)/speed,
                        "peak_speed_mps": max(math.hypot(p["body_velocity_mps"][0], p["body_velocity_mps"][1])
                                             for p in walk_packets),
                        "direction_projection_m": dx*math.cos(heading)+dy*math.sin(heading),
                        "governed_70_percent_target_passed": None if turning else ratio >= .70,
                        ("peak_velocity_correction_mps" if velocity else "peak_correction_m"): peak_correction, "returned_to_stand": saw_return,
                        "startup_fault_samples_outside_walk": startup_fault_samples,
                        "yaw_delta_rad":sum(yaw_deltas),
                        "average_yaw_rate_ratio":None if not turning else sum(abs(p["body_angular_velocity_radps"][2]) for p in walk_packets)/len(walk_packets)/abs(yaw_rate),
                        "peak_yaw_rate_radps":max(abs(p["body_angular_velocity_radps"][2]) for p in walk_packets),
                    }
                    print(json.dumps(metrics), flush=True)
                    assert saw_return, metrics
                    assert metrics["min_height_m"] >= .130, metrics
                    assert metrics["peak_tilt_rad"] <= .45, metrics
                    if turning:
                        assert path<=gates["max_path_length_m"] and metrics["distance_m"]<=gates["max_net_horizontal_distance_m"],metrics
                        assert abs(metrics["yaw_delta_rad"])>=gates["min_yaw_delta_abs_rad"],metrics
                        assert metrics["yaw_delta_rad"]*yaw_rate>0,metrics
                        assert gates["min_average_yaw_rate_ratio"]<=metrics["average_yaw_rate_ratio"]<=gates["max_average_yaw_rate_ratio"],metrics
                        assert metrics["peak_yaw_rate_radps"]>=gates["min_peak_yaw_rate_radps"],metrics
                    else:
                        assert path >= gates["min_path_length_m"], metrics
                        assert math.hypot(dx, dy) >= gates["min_net_horizontal_distance_m"], metrics
                        assert metrics["direction_projection_m"] >= gates["min_command_direction_projection_m"], metrics
                        assert metrics["direction_projection_m"]/max(math.hypot(dx, dy), .001) >= gates["min_command_direction_cosine"], metrics
                        assert gates["min_average_speed_ratio"] <= metrics["average_speed_ratio"] <= gates["max_average_speed_ratio"], metrics
                        assert metrics["peak_speed_mps"] >= gates["min_peak_horizontal_speed_mps"], metrics
                    if aided: assert accepted >= 5, metrics
                    if aided and kind=="combined":assert sonar_accepted>=5,metrics
                    return metrics
        finally:
            if server: stop(server)
            stop(sim)

def main():
    sim, server, config, profile = sys.argv[1:5]
    kind=sys.argv[5] if len(sys.argv)>5 else "height"
    baseline = trial(sim, server, config, profile, False,kind)
    aided = trial(sim, server, config, profile, True,kind)
    if profile=="turn":
        assert aided["distance_m"]<=baseline["distance_m"]*1.05+.010,(baseline,aided)
        assert abs(aided["yaw_delta_rad"])>=abs(baseline["yaw_delta_rad"])*.95,(baseline,aided)
    else:assert aided["distance_m"] >= baseline["distance_m"]*.95, (baseline, aided)
    assert aided["min_height_m"] >= baseline["min_height_m"]-.003, (baseline, aided)
    print(f"walking {kind} off/on physical-envelope and collection comparison passed", flush=True)

if __name__ == "__main__": main()

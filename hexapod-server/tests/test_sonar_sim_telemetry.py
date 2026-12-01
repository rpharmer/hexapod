"""Actual physics-sim -> production sonar observer -> UDP telemetry, no hardware."""
import json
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
    child.terminate()
    try:
        child.wait(timeout=3)
    except subprocess.TimeoutExpired:
        child.kill()
        child.wait(timeout=3)

def main():
    sim_exe, server_exe, config_file = sys.argv[1:4]
    aid_mode = len(sys.argv) > 4 and sys.argv[4] == "height-aid"
    port = free_port()
    with tempfile.TemporaryDirectory(prefix="sonar-sim-") as directory:
        root = Path(directory)
        config = root / "config.txt"
        text = Path(config_file).read_text()
        text = text.replace("Runtime.PhysicsSim.Port = 9871", f"Runtime.PhysicsSim.Port = {port}")
        if aid_mode:
            text = text.replace("Runtime.PhysicsSim.SolverMode = 0", "Runtime.PhysicsSim.SolverMode = 1")
            text = text.replace("Runtime.PhysicsSim.SolverIterations = 16", "Runtime.PhysicsSim.SolverIterations = 24")
        config.write_text(text)
        scenario = root / "stand.toml"
        scenario.write_text('name = "sonar_height_stand"\nduration_ms = 7000\ntick_ms = 20\nrefresh_motion_intent = true\n'
                            '[[events]]\nat_ms = 0\nmode = "STAND"\ngait = "TRIPOD"\nbody_height_m = 0.14\n')
        sim = subprocess.Popen([sim_exe, "--serve", "--serve-port", str(port)],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        server = None
        try:
            time.sleep(.3)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
                udp.bind(("127.0.0.1", 0)); udp.settimeout(.2)
                args = [server_exe, "--config", str(config), "--console-only",
                    "--telemetry-enable", "--telemetry-port", str(udp.getsockname()[1]),
                    "--sonar-source", "physics-sim", "--sonar-port", str(port),
                    "--sonar-position-m", "0", "0", ".1", "--sonar-axis", "0", "0", "-1"]
                if aid_mode:
                    args.extend(["--sonar-height-aid", "--sonar-ground-z-m", "0", "--confirm-sonar-ground-return",
                                 "--scenario", str(scenario)])
                server = subprocess.Popen(args,
                    cwd=root, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                deadline = time.monotonic() + 5
                seen = False
                while time.monotonic() < deadline:
                    try: packet = json.loads(udp.recv(65535))
                    except socket.timeout: continue
                    observation = packet.get("sonar_observation")
                    if not observation or not observation["fresh"]: continue
                    assert observation["provenance"] == "simulated"
                    assert observation["qualified_for_control"] is False
                    assert observation["mount_position_m"] == [0, 0, .1]
                    assert observation["beam_axis_body"] == [0, 0, -1]
                    assert .02 <= observation["beam_distance_m"] <= 4
                    if aid_mode:
                        aid = packet.get("sonar_height_aid")
                        if not aid or not aid["accepted"]: continue
                        assert aid["enabled"] and aid["consistent_samples"] == 3
                        assert abs(aid["correction_m"]) <= .020
                        assert packet["bus_ok"]
                    else:
                        assert "sonar_height_aid" not in packet
                    seen = True; break
                assert seen, f"actual scene sonar telemetry missing; server={server.poll()}"
                # Stopping the scene must invalidate the range, not replay it.
                stop(sim)
                deadline = time.monotonic() + 3
                seen = False
                while time.monotonic() < deadline:
                    try: packet = json.loads(udp.recv(65535))
                    except socket.timeout: continue
                    observation = packet.get("sonar_observation")
                    if observation and not observation["fresh"]:
                        assert observation["beam_distance_m"] is None
                        if aid_mode:
                            assert not packet["sonar_height_aid"]["accepted"], "bus/source loss retained accepted aiding"
                        seen = True; break
                assert seen, "disconnected scene retained fresh sonar range"
        finally:
            if server and server.poll() is None: stop(server)
            if sim.poll() is None: stop(sim)
    print("actual physics sonar -> server telemetry/height aid and disconnect passed")

if __name__ == "__main__": main()

"""Actual read-only physics optical-flow source and server UDP observation."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
def port():
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1",0));return s.getsockname()[1]
def stop(child):
    if child and child.poll() is None:
        child.terminate()
        try:child.wait(timeout=3)
        except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)
def main():
    with tempfile.TemporaryDirectory(prefix="flow-sim-") as directory:
        root=Path(directory);p=port();config=root/"config.txt"
        config.write_text(Path(sys.argv[3]).read_text().replace("Runtime.PhysicsSim.Port = 9871",f"Runtime.PhysicsSim.Port = {p}"))
        sim=subprocess.Popen([sys.argv[1],"--serve","--sink","dummy","--serve-port",str(p)],
            stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        server=None
        try:
            time.sleep(.3)
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp:
                udp.bind(("127.0.0.1",0));udp.settimeout(.2)
                server=subprocess.Popen([sys.argv[2],"--config",str(config),"--console-only","--command-disable",
                    "--telemetry-enable","--telemetry-port",str(udp.getsockname()[1]),
                    "--flow-source","physics-sim","--flow-port",str(p),
                    "--flow-position-m","0","0",".1","--flow-axis-x","1","0","0","--flow-axis-y","0","-1","0"],
                    cwd=root,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
                fresh=0;until=time.monotonic()+5
                while time.monotonic()<until:
                    try:packet=json.loads(udp.recv(65535))
                    except socket.timeout:continue
                    flow=packet.get("optical_flow_observation")
                    if not flow:continue
                    assert flow["provenance"]=="simulated" and flow["protocol"]=="ideal-sim"
                    assert flow["qualified_for_control"] is False and flow["gyro_compensated"] is False
                    assert "sonar_height_aid" not in packet
                    if flow["flow_fresh"]:
                        assert len(flow["flow_raw"])==2 and flow["flow_age_upper_us"]<=200000
                        fresh+=1
                    if fresh>=5:break
                assert fresh>=5,(fresh,server.poll())
                stop(sim);stale=False;until=time.monotonic()+3
                while time.monotonic()<until:
                    try:packet=json.loads(udp.recv(65535))
                    except socket.timeout:continue
                    flow=packet.get("optical_flow_observation")
                    if flow and not flow["flow_fresh"] and flow["health"] in ("disconnected","stale"):
                        assert flow["flow_raw"] is None and flow["velocity_candidate_sensor_mps"] is None
                        stale=True;break
                assert stale,"sim disconnect retained fresh flow"
                print("actual simulator/server fresh and disconnected flow telemetry passed")
        finally:stop(server);stop(sim)
if __name__=="__main__":main()

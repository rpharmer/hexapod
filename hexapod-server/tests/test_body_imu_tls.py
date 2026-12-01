"""Actual C++ IMU reader/TLS/server tests on local synthetic inputs only."""
import json
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import time
from test_tls_packet_endpoint import certificate
def port():
    with socket.socket() as peer:
        peer.bind(("127.0.0.1",0));return peer.getsockname()[1]
def stop(child):
    if child and child.poll() is None:
        child.terminate()
        try:child.wait(timeout=4)
        except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)
def main():
    with tempfile.TemporaryDirectory(prefix="body-imu-tls-") as directory:
        root=Path(directory);cert,key=certificate(root,"trusted");wrong,_=certificate(root,"wrong")
        subprocess.run([sys.argv[1],str(cert),str(key),str(wrong),str(port())],check=True,timeout=8)
        producer=server=None
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp:
            udp.bind(("127.0.0.1",0));udp.settimeout(.2);p=port()
            try:
                producer=subprocess.Popen([sys.argv[1],str(cert),str(key),str(wrong),str(p),"fixture"],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
                assert producer.stdout.readline().strip()=="synthetic body IMU ready"
                context=ssl.create_default_context(cafile=str(cert));rejected=False
                try:
                    with socket.create_connection(("127.0.0.1",p),timeout=1) as raw:
                        with context.wrap_socket(raw,server_hostname="127.0.0.1") as peer:
                            peer.sendall(bytes(16));rejected=peer.recv(1)==b""
                except (ssl.SSLError,ConnectionError):rejected=True
                assert rejected,"unauthenticated client accepted"
                server=subprocess.Popen([sys.argv[2],"--config",sys.argv[3],"--console-only","--telemetry-enable",
                    "--telemetry-port",str(udp.getsockname()[1]),"--body-imu-host","127.0.0.1","--body-imu-port",str(p),
                    "--body-imu-ca-file",str(cert),"--body-imu-client-cert",str(cert),"--body-imu-client-key",str(key)],
                    cwd=root,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
                seen=set();until=time.monotonic()+5
                while time.monotonic()<until:
                    try:packet=json.loads(udp.recv(65535))
                    except socket.timeout:continue
                    obs=packet.get("body_imu_observation")
                    if not obs:continue
                    assert obs["schema_version"]==2 and not obs["qualified_for_control"] and not obs["timing_qualified"]
                    assert "body_imu_shadow" not in packet and "flow_velocity_aid" not in packet
                    seen.add(obs["health"])
                    if obs["health"]=="fresh_unqualified":
                        assert obs["peer_authenticated"] and obs["channels"][0]["fresh"]
                        assert obs["channels"][0]["age_upper_us"]<=200000
                    if obs["health"] in ("fault","disconnected"):
                        assert all(channel["values"] is None for channel in obs["channels"])
                    if {"fresh_unqualified","fault","disconnected"}<=seen:break
                assert {"fresh_unqualified","fault","disconnected"}<=seen,seen
                assert producer.wait(timeout=2)==0
                print("actual C++ server IMU observation and source fault/disconnect telemetry passed")
            finally:stop(server);stop(producer)
if __name__=="__main__":main()

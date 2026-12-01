"""Software-only TLS producer to actual server telemetry; no UART or robot."""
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
    with socket.socket() as s:
        s.bind(("127.0.0.1",0))
        return s.getsockname()[1]

def main():
    with tempfile.TemporaryDirectory(prefix="hexapod-flow-tls-") as directory:
        root=Path(directory)
        cert,key=certificate(root,"trusted");wrong,_=certificate(root,"wrong")
        subprocess.run([sys.argv[1],str(cert),str(key),str(wrong),str(port())],check=True,timeout=12)
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as udp:
            udp.bind(("127.0.0.1",0));udp.settimeout(.2)
            p=port()
            producer=subprocess.Popen([sys.argv[1],str(cert),str(key),str(wrong),str(p),"fixture"],
                stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            server=None
            try:
                assert producer.stdout.readline().strip()=="synthetic flow ready"
                context=ssl.create_default_context(cafile=str(cert))
                rejected=False
                try:
                    with socket.create_connection(("127.0.0.1",p),timeout=1) as raw:
                        with context.wrap_socket(raw,server_hostname="127.0.0.1") as peer:
                            peer.sendall(bytes(16));rejected=peer.recv(1)==b""
                except (ssl.SSLError,ConnectionError):rejected=True
                assert rejected,"unauthenticated client accepted"
                server=subprocess.Popen([sys.argv[2],"--config",sys.argv[3],"--console-only",
                    "--telemetry-enable","--telemetry-port",str(udp.getsockname()[1]),
                    "--flow-host","127.0.0.1","--flow-port",str(p),"--flow-ca-file",str(cert),
                    "--flow-client-cert",str(cert),"--flow-client-key",str(key)],
                    cwd=root,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
                seen=set();partial=False;until=time.monotonic()+8
                while time.monotonic()<until:
                    try:packet=json.loads(udp.recv(65535))
                    except socket.timeout:continue
                    flow=packet.get("optical_flow_observation")
                    if not flow:continue
                    assert not flow["qualified_for_control"] and not flow["timing_qualified"] and not flow["gyro_compensated"]
                    assert flow["provenance"]=="physical_unqualified" and flow["frame"]=="sensor_unmapped"
                    assert "sonar_height_aid" not in packet
                    seen.add(flow["health"])
                    if flow["flow_fresh"]:
                        assert flow["flow_raw"]==[40,-20] and flow["flow_quality"]==80
                        assert flow["flow_age_upper_us"]<=200000
                    else:assert flow["flow_raw"] is None and flow["velocity_candidate_sensor_mps"] is None
                    if flow["range_fresh"] and not flow["flow_fresh"]:partial=True
                    if {"fresh_unqualified","fault","disconnected"}<=seen and partial:break
                assert {"fresh_unqualified","fault","disconnected"}<=seen and partial,(seen,partial,server.poll(),producer.poll())
                assert producer.wait(timeout=2)==0
                print("actual server flow streaming: separate expiry/fault/disconnect telemetry passed")
            finally:
                for child in (server,producer):
                    if child and child.poll() is None:
                        child.terminate()
                        try:child.wait(timeout=4)
                        except subprocess.TimeoutExpired:child.kill();child.wait(timeout=2)
    return 0
if __name__=="__main__":raise SystemExit(main())

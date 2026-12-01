"""PTY-only native IMU UART/TLS decoder parity; no physical serial access."""
import os
from pathlib import Path
import pty
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import threading
import time
from test_tls_packet_endpoint import certificate
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"hexapod-pi-bridge/tools"))
from yahboom_imu import Decoder
def frame(kind,payload):
    value=bytes((0x7e,0x23,len(payload)+5,kind))+payload
    return value+bytes((sum(value)&255,))
def main():
    with tempfile.TemporaryDirectory(prefix="body-imu-uart-") as directory:
        root=Path(directory);cert,key=certificate(root,"trusted");master,slave=pty.openpty();name=os.ttyname(slave)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1",0));port=reservation.getsockname()[1]
        frames=[frame(4,struct.pack("<9h",100,-200,2048,50,-100,200,300,-400,500)),
            frame(0x16,struct.pack("<4f",1,0,0,0)),frame(0x26,struct.pack("<3f",.1,-.2,.3)),
            frame(0x32,struct.pack("<4f",.5,20,101000,101325))]
        expected=Decoder(include_wire=True).feed(b"".join(frames),0)
        child=subprocess.Popen([sys.argv[1],"--serve","--confirm-imu-reviewed","--test-pty","--serial-device",name,
            "--listen","127.0.0.1","--port",str(port),"--ca-file",str(cert),"--server-cert",str(cert),
            "--server-key",str(key),"--duration-s","2"],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        halt=threading.Event()
        def feed():
            while not halt.is_set():
                # Include garbage, split headers and coalesced frames.
                os.write(master,b"noise"+frames[0][:3]);halt.wait(.002)
                os.write(master,frames[0][3:]+b"".join(frames[1:]));halt.wait(.018)
        worker=threading.Thread(target=feed,daemon=True)
        try:
            context=ssl.create_default_context(cafile=str(cert));context.load_cert_chain(cert,key)
            until=time.monotonic()+1.5;peer=None
            while time.monotonic()<until:
                try:
                    raw=socket.create_connection(("127.0.0.1",port),timeout=.2)
                    peer=context.wrap_socket(raw,server_hostname="127.0.0.1");break
                except (OSError,ssl.SSLError):time.sleep(.02)
            assert peer is not None,"IMU producer listener missing"
            worker.start();nonce=1
            with peer:
                peer.settimeout(1)
                peer.sendall(b"HXI2"+bytes((2,0,3,0))+struct.pack("<Q",nonce))
                found=False;until=time.monotonic()+1
                while time.monotonic()<until:
                    data=b""
                    while len(data)<208:
                        chunk=peer.recv(208-len(data))
                        if not chunk:raise EOFError("IMU stream ended inside a record")
                        data+=chunk
                    assert data[:8]==b"HXI2"+bytes((2,0,4,0)) and struct.unpack_from("<Q",data,8)[0]==nonce
                    if all(struct.unpack_from("<Q",data,48+8*c)[0] for c in range(4)):
                        offset=114
                        for c,original in enumerate(frames):
                            wire=data[offset:offset+len(original)];assert wire==original
                            decoded=Decoder().feed(wire,0)
                            assert decoded[0]["values"]==expected[c]["values"]
                            offset+=len(original)
                        assert data[113]==1,"PTY source not marked recorded"
                        found=True;break
                assert found,"missing native IMU channel frames"
            output,error=child.communicate(timeout=4);assert child.returncode==0,(output,error)
            print("actual native IMU PTY/TLS: four-channel original wire and Python decoder parity passed")
        finally:
            halt.set()
            if worker.is_alive():worker.join(timeout=1)
            if child.poll() is None:child.terminate();child.communicate(timeout=3)
            os.close(slave);os.close(master)
if __name__=="__main__":main()

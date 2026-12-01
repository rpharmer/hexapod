"""Exercise the actual C++ UART reader via a PTY and mutual TLS; no hardware."""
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

def main():
    with tempfile.TemporaryDirectory(prefix="mtf-uart-test-") as directory:
        root=Path(directory);cert,key=certificate(root,"trusted")
        for protocol in ("micolink","msp-v2"):
            master,slave=pty.openpty();name=os.ttyname(slave)
            with socket.socket() as reservation:
                reservation.bind(("127.0.0.1",0));port=reservation.getsockname()[1]
            child=subprocess.Popen([sys.argv[1],"--serve","--confirm-uart-reviewed",
                "--test-pty","--serial-device",name,"--protocol",protocol,"--listen","127.0.0.1",
                "--port",str(port),"--ca-file",str(cert),"--server-cert",str(cert),"--server-key",str(key),
                "--duration-s","2"],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            halt=threading.Event()
            def feed():
                stamp=100
                while not halt.is_set():
                    if protocol=="micolink":
                        payload=struct.pack("<IIBBBBhhBBH",stamp,174,42,7,2,0,-25,50,80,3,0)
                        frame=bytes((0xef,1,0,0x51,0,len(payload)))+payload
                        frame+=bytes((sum(frame)&255,))
                        os.write(master,frame)
                    else:
                        for message,payload in ((0x1f01,struct.pack("<Bi",88,174)),
                                                (0x1f02,struct.pack("<Bii",80,-25,50))):
                            frame=b"$X<"+struct.pack("<BHH",0,message,len(payload))+payload
                            crc=0
                            for b in frame[3:]:
                                crc^=b
                                for _ in range(8):crc=((crc<<1)^(0xd5 if crc&128 else 0))&255
                            os.write(master,frame+bytes((crc,)))
                    stamp+=20
                    halt.wait(.02)
            worker=threading.Thread(target=feed,daemon=True)
            try:
                context=ssl.create_default_context(cafile=str(cert));context.load_cert_chain(cert,key)
                deadline=time.monotonic()+1.5
                peer=None
                while time.monotonic()<deadline:
                    try:
                        raw=socket.create_connection(("127.0.0.1",port),timeout=.2)
                        peer=context.wrap_socket(raw,server_hostname="127.0.0.1");break
                    except ConnectionRefusedError:time.sleep(.02)
                assert peer is not None,(protocol,child.poll())
                worker.start()
                with peer:
                    peer.settimeout(1)
                    found=False
                    for nonce in range(1,15):
                        peer.sendall(b"HXF1"+bytes((1,0,1,0))+struct.pack("<Q",nonce))
                        data=b""
                        while len(data)<128:data+=peer.recv(128-len(data))
                        assert data[:8]==b"HXF1"+bytes((1,0,2,0))
                        range_seq,flow_seq=struct.unpack_from("<QQ",data,48)
                        if range_seq and flow_seq:
                            assert abs(struct.unpack_from("<d",data,88)[0]-.174)<1e-12
                            assert struct.unpack_from("<ii",data,96)==(-25,50)
                            assert data[104]==80 and data[111]==(1 if protocol=="micolink" else 2)
                            found=True;break
                        time.sleep(.02)
                    assert found,"actual UART reader emitted no decoded channels"
                output,error=child.communicate(timeout=4)
                assert child.returncode==0,(protocol,output,error)
            finally:
                halt.set()
                if worker.is_alive():worker.join(timeout=1)
                if child.poll() is None:child.terminate();child.communicate(timeout=3)
                os.close(slave);os.close(master)
        print("actual C++ Micolink/MSP UART to TLS capture checks passed")
if __name__=="__main__":main()

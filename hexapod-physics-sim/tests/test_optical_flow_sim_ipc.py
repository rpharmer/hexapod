"""Read-only optical-flow requests against the actual world; no hardware."""
import math
import socket
import struct
import subprocess
import sys
import time

def main():
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as reserved:
        reserved.bind(("127.0.0.1",0));port=reserved.getsockname()[1]
    child=subprocess.Popen([sys.argv[1],"--serve","--sink","dummy","--serve-port",str(port)],
        stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    try:
        time.sleep(.3)
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as peer:
            peer.connect(("127.0.0.1",port));peer.settimeout(.5)
            nonce=0
            def query(pos,x=(1,0,0),y=(0,-1,0)):
                nonlocal nonce
                nonce+=1;peer.send(struct.pack("<BBHQ9f",8,1,0,nonce,*pos,*x,*y))
                reply=peer.recv(4096)
                assert len(reply)==132 and reply[:4]==bytes((9,1,0,0))
                r=reply[4:];assert r[:8]==b"HXF1"+bytes((1,0,2,0))
                assert struct.unpack_from("<Q",r,8)[0]==nonce
                assert r[111]==3 and r[112]==1
                return struct.unpack_from("<d",r,88)[0],struct.unpack_from("<ii",r,96),r[104],r[107]
            base,raw,quality,_=query((.5,.5,.1))
            assert .08<base<1 and raw==(0,0) and quality==255,(base,raw,quality)
            raised,*_=query((.5,.5,.13));assert abs(raised-base-.03)<1e-6
            tilted,*_=query((.5,.5,.1),y=(0,-math.sqrt(.5),math.sqrt(.5)))
            assert abs(tilted-base*math.sqrt(2))<1e-5
            miss,_,quality,_=query((.5,.5,.1),y=(0,1,0))
            assert miss==0 and quality==0
            for packet in (
                struct.pack("<BBHQ9f",8,2,0,90,0,0,.1,1,0,0,0,-1,0),
                struct.pack("<BBHQ9f",8,1,0,91,0,0,.1,1,0,0,1,0,0),
                struct.pack("<BBHQ9f",8,1,0,92,float("nan"),0,.1,1,0,0,0,-1,0),
                bytes((8,))):
                peer.send(packet);peer.settimeout(.05)
                try:peer.recv(4096);raise AssertionError("invalid query received response")
                except socket.timeout:pass
            peer.settimeout(.5);after,raw,quality,_=query((.5,.5,.1))
            assert abs(after-base)<1e-9 and raw==(0,0) and quality==255,"queries stepped/changed world"
        print("actual flow IPC: mount/tilt/miss/malformed/read-only preservation passed")
    finally:
        child.terminate()
        try:child.wait(timeout=3)
        except subprocess.TimeoutExpired:child.kill();child.wait(timeout=3)
if __name__=="__main__":main()

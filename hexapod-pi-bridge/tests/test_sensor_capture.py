"""Native capture/replay on PTYs and malicious files only; no real hardware."""
import hashlib
import json
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
def yam(kind,payload):
    b=bytes((0x7e,0x23,len(payload)+5,kind))+payload;return b+bytes((sum(b)&255,))
def payload(protocol,stamp):
    if protocol=="yahboom":return yam(4,struct.pack("<9h",0,0,2048,0,0,0,1,2,3))+yam(0x16,struct.pack("<4f",1,0,0,0))
    if protocol=="micolink":
        body=struct.pack("<IIBBBBhhBBH",stamp,174,42,7,2,0,-25,50,80,3,0)
        b=bytes((0xef,1,0,0x51,0,len(body)))+body;return b+bytes((sum(b)&255,))
    out=b""
    for message,body in ((0x1f01,struct.pack("<Bi",88,174)),(0x1f02,struct.pack("<Bii",80,-25,50))):
        b=b"$X<"+struct.pack("<BHH",0,message,len(body))+body;crc=0
        for c in b[3:]:
            crc^=c
            for _ in range(8):crc=((crc<<1)^(0xd5 if crc&128 else 0))&255
        out+=b+bytes((crc,))
    return out
def run(argv,ok=True):
    result=subprocess.run(argv,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=10)
    assert (result.returncode==0)==ok,(argv,result.returncode,result.stdout,result.stderr)
    return result
def main():
    imu,flow,replay=sys.argv[1:4]
    with tempfile.TemporaryDirectory(prefix="native-sensor-record-") as directory:
        root=Path(directory);baseline=None;domains=set()
        for protocol in ("yahboom","micolink","msp-v2"):
            master,slave=pty.openpty();path=root/f"{protocol}.jsonl";halt=threading.Event()
            binary=imu if protocol=="yahboom" else flow
            args=[binary,"--capture","--capture-file",str(path),"--test-pty","--serial-device",os.ttyname(slave),
                "--duration-s","1","--confirm-imu-reviewed" if protocol=="yahboom" else "--confirm-uart-reviewed"]
            if protocol!="yahboom":args.extend(["--protocol",protocol])
            child=subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            def feed():
                stamp=0
                while not halt.is_set():
                    stamp+=20;b=payload(protocol,stamp)
                    try:os.write(master,b"noise"+b[:3]);halt.wait(.001);os.write(master,b[3:])
                    except OSError:return
                    halt.wait(.019)
            worker=threading.Thread(target=feed,daemon=True);worker.start()
            try:
                stdout,stderr=child.communicate(timeout=4);assert child.returncode==0,(stdout,stderr)
                assert path.stat().st_mode&0o777==0o600
                first=run([replay,str(path)]).stdout;second=run([replay,str(path)]).stdout;assert first==second,"replay nondeterministic"
                report=json.loads(first);assert report["provenance"]=="recorded" and report["decoded_sequence"]>10
                assert not report["qualified_for_control"] and not report["timing_qualified"] and not report["opens_serial_or_network"]
                assert report["protocol"]==protocol and report["byte_count"]>50
                assert report["original_start_monotonic_us"]>0 and len(report["clock_domain"])==32
                domains.add(report["clock_domain"])
                contents=path.read_bytes();before=hashlib.sha256(contents).digest()
                run(args,False);assert hashlib.sha256(path.read_bytes()).digest()==before,"capture overwrote existing file"
                if protocol=="yahboom":baseline=contents
            finally:
                halt.set();worker.join(timeout=1)
                if child.poll() is None:child.terminate();child.communicate(timeout=3)
                os.close(master);os.close(slave)
        assert baseline
        assert len(domains)==1,"same-host capture clock domains diverged"
        lines=baseline.decode().splitlines()
        # Exercise real signal/disconnect finalization, not only footer mutations.
        for end_kind in ("interrupted", "source_fault"):
            master,slave=pty.openpty();path=root/f"{end_kind}.jsonl"
            child=subprocess.Popen([imu,"--capture","--capture-file",str(path),"--test-pty",
                "--serial-device",os.ttyname(slave),"--duration-s","3","--confirm-imu-reviewed"],
                stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            try:
                until=time.monotonic()+2
                while time.monotonic()<until:
                    os.write(master,payload("yahboom",1));time.sleep(.02)
                    if path.exists() and b'"record":"chunk"' in path.read_bytes():break
                assert path.exists() and b'"record":"chunk"' in path.read_bytes()
                if end_kind=="interrupted":child.send_signal(signal.SIGTERM)
                else:os.close(master);master=-1
                stdout,stderr=child.communicate(timeout=3)
                assert (child.returncode==0)==(end_kind=="interrupted"),(stdout,stderr)
                run([replay,str(path)],False)
                report=json.loads(run([replay,str(path),"--allow-failed"]).stdout)
                assert report["capture_status"]==end_kind and not report["qualified_for_control"]
            finally:
                if child.poll() is None:child.terminate();child.communicate(timeout=3)
                if master>=0:os.close(master)
                os.close(slave)
        # Re-sign malformed headers so validation cannot rely on checksum alone.
        for label,field,value in (
                ("zero-domain","clock_domain","0"*32),
                ("zero-stream","source_stream","0"*32),
                ("clock-overflow","start_monotonic_us",2**64-1)):
            header=json.loads(lines[0]);header[field]=value
            body=(json.dumps(header,separators=(",",":"))+"\n"+"\n".join(lines[1:-1])+"\n").encode()
            footer=json.loads(lines[-1]);footer["sha256"]=hashlib.sha256(body).hexdigest()
            file=root/f"{label}.jsonl";file.write_bytes(body+(json.dumps(footer,separators=(",",":"))+"\n").encode())
            run([replay,str(file)],False)
        variants=[baseline[:-1],baseline+b"{}\n",baseline.replace(b'"schema_version":1',b'"schema_version":2',1),
            baseline.replace(b'"qualified_for_control":false',b'"qualified_for_control":true',1),
            baseline.replace(b'"sensor":"yahboom"',b'"sensor":"mtf02p"',1),
            baseline.replace(b'"sequence":1,',b'"sequence":2,',1),
            baseline.replace(b'"record":"chunk"',b'"record":"chunk","record":"chunk"',1),
            baseline.replace(b'"hex":"',b'"hex":"g',1)]
        for n,data in enumerate(variants):
            file=root/f"bad-{n}.jsonl";file.write_bytes(data);run([replay,str(file)],False)
        truncated=root/"missing-end.jsonl";truncated.write_text("\n".join(lines[:-1])+"\n");run([replay,str(truncated)],False)
        linked=root/"linked.jsonl";linked.symlink_to(root/"yahboom.jsonl");run([replay,str(linked)],False)
        # Valid checksum cannot rescue wrong counts or unsafe incomplete status.
        footer=json.loads(lines[-1]);footer["status"]="source_fault"
        partial=root/"failed.jsonl";partial.write_text("\n".join(lines[:-1])+"\n"+json.dumps(footer,separators=(",",":"))+"\n")
        run([replay,str(partial)],False);report=json.loads(run([replay,str(partial),"--allow-failed"]).stdout)
        assert report["capture_status"]=="source_fault" and not report["qualified_for_control"]
        footer["status"]="complete";footer["byte_count"]+=1
        wrong_count=root/"count.jsonl";wrong_count.write_text("\n".join(lines[:-1])+"\n"+json.dumps(footer,separators=(",",":"))+"\n")
        run([replay,str(wrong_count)],False)
        run([imu,"--capture"],False);run([flow,"--capture"],False)
        run([imu,"--capture-file",str(root/"orphan")],False)
        run([imu,"--capture","--continuous","--capture-file",str(root/"unbounded")],False)
        assert not (root/"orphan").exists() and not (root/"unbounded").exists()
    print("native IMU/Micolink/MSP recordings, deterministic replay, SHA/schema/order/ownership/no-overwrite gates passed")
if __name__=="__main__":main()

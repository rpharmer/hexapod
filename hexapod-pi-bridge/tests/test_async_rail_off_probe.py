"""New bench probe against actual bridge and virtual USB; no physical hardware."""
import json
import errno
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import time
from test_bridge import certificate, frame
from test_async_drive_app_end_to_end import read_pico_request


def scenario(bridge, probe, openssl, case, extra=None, expected=True):
    with tempfile.TemporaryDirectory(prefix='async-probe-test-') as temp:
        folder=Path(temp)
        cert,key=certificate(folder,'trusted',openssl)
        token=folder/'rearm.token'; token.write_bytes(b'REARM_ASYNC_V1\n'); token.chmod(0o600)
        master,slave=pty.openpty(); device=os.ttyname(slave); os.close(slave)
        with socket.socket() as sock:
            sock.bind(('127.0.0.1',0)); port=sock.getsockname()[1]
        angles=struct.pack('<18f',*([.1]*18)); enabled=bytes(18); target_count=0
        log=open(folder/'pi.log','w+')
        peer=None
        pi=subprocess.Popen([bridge,'--async-drive','--allow-actuation','--rearm-file',str(token),
            '--clock-uncertainty-us','20000','--serial-device',device,'--listen','127.0.0.1',
            '--port',str(port),'--client-ca',str(cert),'--bridge-cert',str(cert),'--bridge-key',str(key)],stdout=log,stderr=log)
        try:
            deadline=time.monotonic()+3
            while True:
                log.seek(0)
                if 'mode=async-drive' in log.read(): break
                assert pi.poll() is None and time.monotonic()<deadline
                time.sleep(.01)
            time.sleep(2.25)  # Bridge intentionally quarantines the previous USB owner.
            command=[probe,'--execute','--confirm-servo-rail-off','--host','127.0.0.1',
                '--port',str(port),'--ca-file',str(cert),'--client-cert',str(cert),'--client-key',str(key),
                '--clock-bound-us','20000','--target-count','3','--case',case]
            peer=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
            deadline=time.monotonic()+4
            while peer.poll() is None and time.monotonic()<deadline:
                try:
                    request=read_pico_request(master,.02)
                except OSError as error:
                    if error.errno!=errno.EIO: raise
                    break  # Slave closed at one-use shutdown; inspect both process results.
                if request is None: continue
                seq,cmd,payload=request
                if cmd==0x10: response=bytes((4,0,1,6))
                elif cmd==0x16: response=enabled
                elif cmd==0x14:
                    response=angles+bytes(6)+struct.pack('<ff', 5.2 if extra=='powered' else .05,0)
                elif cmd==0x13:
                    assert payload==angles,'probe changed angle echo'
                    target_count+=1
                    response=b''
                elif cmd==0x15:
                    assert payload==bytes([1]*18)
                    enabled=payload; response=b''
                else: raise AssertionError('forbidden Pico command '+str(cmd))
                os.write(master,frame(seq,0x11,response))
            output,error=peer.communicate(timeout=2)
            log.seek(0); details=log.read()
            if expected:
                assert peer.returncode==0,(peer.returncode,output,error,details)
                report=json.loads(output)
                assert 'pass' in report['status'] or 'rejected' in report['status']
                if case=='echo-starve':
                    assert 3<=target_count<=5 and target_count==report['targets_applied'],(target_count,report)
                    assert report['producer_period_us']==4000
                    assert report['producer_submissions']>=target_count
                else: assert target_count==0,target_count
            else:
                assert peer.returncode!=0 and target_count==0,(output,error)
            pi.wait(timeout=2)
            assert pi.returncode==0 and not token.exists()
            log.seek(0); record=log.read()
            if expected: assert ('async-work-or-target-deadline' if case=='echo-starve' else 'invalid-or-expired-target') in record,record
        finally:
            for process in (peer,pi):
                if process and process.poll() is None:
                    process.kill(); process.wait()
            log.close(); os.close(master)


if __name__=='__main__':
    bridge,probe,openssl=map(str,sys.argv[1:])
    scenario(bridge,probe,openssl,'echo-starve')
    scenario(bridge,probe,openssl,'expired-target')
    scenario(bridge,probe,openssl,'echo-starve',extra='powered',expected=False)
    print('3 hardware-free probe integration scenarios passed')

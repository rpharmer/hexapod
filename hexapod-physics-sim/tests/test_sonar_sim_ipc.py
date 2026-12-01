"""Read-only sonar queries against the actual physics scene; no robot hardware."""
import math
import socket
import struct
import subprocess
import sys
import time

def main():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
        reserved.bind(("127.0.0.1", 0))
        port = reserved.getsockname()[1]
    child = subprocess.Popen([sys.argv[1], "--serve", "--serve-port", str(port)],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(.3)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
            peer.settimeout(.5)
            peer.connect(("127.0.0.1", port))
            nonce = 0
            def query(position, axis):
                nonlocal nonce
                nonce += 1
                packet = struct.pack("<BBHQ6f", 6, 1, 0, nonce, *position, *axis)
                peer.send(packet)
                reply = peer.recv(4096)
                assert len(reply) == 84 and reply[:4] == bytes((7, 1, 0, 0))
                record = reply[4:]
                assert record[:8] == b"HXS1\x01\x00\x02\x00"
                assert struct.unpack_from("<Q", record, 8)[0] == nonce
                return struct.unpack_from("<d", record, 56)[0], record[72]
            base, status = query((.5, .5, .1), (0, 0, -1))
            assert status == 1 and .02 < base < 1, (base, status)
            raised, status = query((.5, .5, .13), (0, 0, -1))
            assert status == 1 and abs(raised - base - .03) < 1e-6, (base, raised)
            tilted, status = query((.5, .5, .1), (0, math.sqrt(.5), -math.sqrt(.5)))
            assert status == 1 and abs(tilted - base * math.sqrt(2)) < 1e-5, (base, tilted)
            obstructed, status = query((0, 0, .1), (0, math.sqrt(.5), -math.sqrt(.5)))
            assert status == 1 and obstructed < tilted, "leg occlusion was hidden"
            for position, axis in [((0, 0, .1), (0, 0, 1)), ((0, 0, .1), (1, 0, 0)),
                                   ((0, 0, -.99), (0, 0, -1))]:
                distance, status = query(position, axis)
                assert status != 1 and distance == 0, (distance, status)
            for packet in [struct.pack("<BBHQ6f", 6, 2, 0, 90, 0, 0, .1, 0, 0, -1),
                           struct.pack("<BBHQ6f", 6, 1, 0, 91, 0, 0, .1, 0, 0, 0),
                           bytes((6,))]:
                peer.send(packet)
                peer.settimeout(.05)
                try:
                    peer.recv(4096)
                    raise AssertionError("invalid query got a reply")
                except socket.timeout:
                    pass
            peer.settimeout(.5)
            after, status = query((.5, .5, .1), (0, 0, -1))
            assert status == 1 and abs(after - base) < 1e-9, "queries advanced the dynamics"
        print("actual scene sonar: mount, tilt, misses, invalid packets and read-only pose passed")
    finally:
        child.terminate()
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait(timeout=3)

if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Optional cross-binary async diagnostic test (Pi bridge + server observer)."""
import json
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import sys
import tempfile

from test_bridge import VERSION, certificate, frame, receive
from test_async_readonly import launch


def main():
    bridge_exe, observer_exe, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="async-end-to-end-test-") as temp:
        folder = Path(temp)
        cert, key = certificate(folder, "trusted", openssl)
        master, slave = pty.openpty()
        tty = os.ttyname(slave)
        os.close(slave)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        bridge = log = observer = None
        try:
            bridge, log, _ = launch(bridge_exe, folder, port, tty, cert, key)
            observer = subprocess.Popen([
                observer_exe, "--host", "127.0.0.1", "--port", str(port),
                "--ca", str(cert), "--cert", str(cert), "--key", str(key),
                "--samples", "2"], stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, text=True)
            assert receive(master, len(frame(1, 0x10, bytes((VERSION, 0))))) == \
                   frame(1, 0x10, bytes((VERSION, 0)))
            os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 0))))
            assert receive(master, len(frame(2, 0x16))) == frame(2, 0x16)
            os.write(master, frame(2, 0x11, bytes(18)))
            state = struct.pack("<18f6Bff", *([0.0] * 18), *([0] * 6), 0.05, 0.0)
            for sequence in (3, 4):
                request = frame(sequence, 0x14)
                assert receive(master, len(request)) == request
                os.write(master, frame(sequence, 0x11, state))
            stdout, stderr = observer.communicate(timeout=5)
            assert observer.returncode == 0, stderr
            lines = [json.loads(line) for line in stdout.splitlines()]
            assert [line["sample_id"] for line in lines] == [1, 2]
            assert all(line["joint_source"] == "command_echo" for line in lines)
            assert all(line["max_sample_age_us"] < 100_000 for line in lines)
            assert bridge.poll() is None
            print("Async bridge+observer end-to-end: two Pi-initiated fresh states, no target command")
        finally:
            if observer is not None and observer.poll() is None:
                observer.terminate()
                observer.wait(timeout=2)
            if bridge is not None and bridge.poll() is None:
                bridge.terminate()
                bridge.wait(timeout=2)
            if log is not None:
                log.close()
            os.close(master)


if __name__ == "__main__":
    main()

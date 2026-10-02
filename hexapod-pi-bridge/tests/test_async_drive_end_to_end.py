#!/usr/bin/env python3
"""Actual server adapter + Pi daemon over TLS, with a pseudo-USB Pico."""
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import time

from test_bridge import VERSION, certificate, frame, receive


def main():
    bridge_exe, server_adapter_exe, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="async-drive-end-to-end-") as temp:
        folder = Path(temp)
        cert, key = certificate(folder, "trusted", openssl)
        token = folder / "rearm.token"
        token.write_bytes(b"REARM_ASYNC_V1\n")
        token.chmod(0o600)
        master, slave = pty.openpty()
        tty = os.ttyname(slave)
        os.close(slave)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        log = open(folder / "pi.log", "w+")
        pi = subprocess.Popen([
            bridge_exe, "--async-drive", "--allow-actuation", "--rearm-file", str(token),
            "--clock-uncertainty-us", "2000", "--serial-device", tty,
            "--listen", "127.0.0.1", "--port", str(port),
            "--client-ca", str(cert), "--bridge-cert", str(cert),
            "--bridge-key", str(key)], stdout=log, stderr=log)
        server = None
        try:
            deadline = time.monotonic() + 3
            while True:
                log.seek(0)
                if "mode=async-drive" in log.read():
                    break
                assert pi.poll() is None and time.monotonic() < deadline
                time.sleep(0.02)
            time.sleep(2.25)
            server = subprocess.Popen([
                server_adapter_exe, str(port), str(cert), str(cert), str(key)],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            hello = frame(1, 0x10, bytes((VERSION, 6)))
            assert receive(master, len(hello)) == hello
            os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 6))))
            enabled = frame(2, 0x16)
            assert receive(master, len(enabled)) == enabled
            os.write(master, frame(2, 0x11, bytes(18)))
            state_request = frame(3, 0x14)
            assert receive(master, len(state_request)) == state_request
            state = struct.pack("<18f6Bff", *([0.0] * 18), *([0] * 6), 0.05, 0.0)
            os.write(master, frame(3, 0x11, state))
            target_payload = struct.pack("<18f", *([0.1] * 18))
            target = frame(4, 0x13, target_payload)
            assert receive(master, len(target)) == target
            os.write(master, frame(4, 0x11))
            enable = frame(5, 0x15, bytes([1] * 18))
            assert receive(master, len(enable)) == enable
            os.write(master, frame(5, 0x11))
            readback = frame(6, 0x16)
            assert receive(master, len(readback)) == readback
            os.write(master, frame(6, 0x11, bytes([1] * 18)))
            stdout, stderr = server.communicate(timeout=2)
            assert server.returncode == 0 and "applied=1" in stdout, \
                (server.returncode, stdout, stderr)
            pi.wait(timeout=2)
            assert pi.returncode == 0 and not token.exists()
            print("Actual server/Pi binaries: fresh state, target, Pico ACK, "
                  "readback and one-shot re-arm pass")
        except Exception:
            log.flush()
            log.seek(0)
            print(log.read(), file=sys.stderr)
            if server is not None:
                try:
                    output = server.communicate(timeout=1)
                    print(server.returncode, output, file=sys.stderr)
                except subprocess.TimeoutExpired:
                    print("server still running", file=sys.stderr)
            raise
        finally:
            if server is not None and server.poll() is None:
                server.terminate()
                server.wait(timeout=2)
            if pi.poll() is None:
                pi.terminate()
                pi.wait(timeout=2)
            log.close()
            os.close(master)


if __name__ == "__main__":
    main()

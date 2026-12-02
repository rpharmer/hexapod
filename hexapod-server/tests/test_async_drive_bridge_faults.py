#!/usr/bin/env python3
"""Server async adapter must reject clock skew and missing application ACKs."""
from pathlib import Path
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import time

from test_async_state_observer import certificate, frame, receive_frame


def run_case(executable, cert, key, kind):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        port = listener.getsockname()[1]
        # Finish setting up TLS before the client starts its connection timer.
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(str(cert), str(key))
        context.load_verify_locations(cafile=str(cert))
        context.verify_mode = ssl.CERT_REQUIRED
        child = subprocess.Popen([executable, str(port), str(cert), str(cert), str(key)],
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            listener.settimeout(2)
            raw, _ = listener.accept()
            with context.wrap_socket(raw, server_side=True) as peer:
                peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                peer.settimeout(2)
                hello, payload = receive_frame(peer)
                assert hello[2] == 6 and payload == b""
                epoch = hello[5]
                if kind == "future_hello":
                    peer.sendall(frame(6, epoch, 0, b"\x06",
                                       created_us=time.time_ns() // 1000 + 50_000))
                    stdout, stderr = child.communicate(timeout=2)
                    assert child.returncode == 5 and "message-decode-or-order" in stderr, \
                        (child.returncode, stdout, stderr)
                    return
                if kind == "slow_hello":
                    time.sleep(0.008)
                    peer.sendall(frame(6, epoch, 0, b"\x06"))
                    stdout, stderr = child.communicate(timeout=2)
                    assert child.returncode == 5 and "clock-preflight rejected" in stderr, \
                        (child.returncode, stdout, stderr)
                    return
                peer.sendall(frame(6, epoch, 0, b"\x06"))
                state = struct.pack("<18f6Bff", *([0.0] * 18),
                                    *([1] * 6), 12.0, 1.0)
                peer.sendall(frame(4, epoch, 1, state, 100_000))
                target, target_payload = receive_frame(peer)
                assert target[2] == 2 and target[6] == 1 and len(target_payload) == 72
                if kind == "future_ack":
                    peer.sendall(frame(3, epoch, 1, b"\x01",
                                       created_us=time.time_ns() // 1000 + 50_000))
                    stdout, stderr = child.communicate(timeout=2)
                    assert child.returncode == 9 and "clock-ack rejected" in stderr, \
                        (child.returncode, stdout, stderr)
                    return
                peer.sendall(frame(3, epoch, 1, b"\x01"))  # Pi accepted; Pico never ACKed.
                time.sleep(0.04)
                peer.sendall(frame(4, epoch, 2, state, 100_000))
                stdout, stderr = child.communicate(timeout=2)
                assert child.returncode == 9 and "ack-timeout" in stderr, \
                    (child.returncode, stdout, stderr)
        finally:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=2)


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="async-drive-server-faults-") as temp:
        cert, key = certificate(Path(temp), openssl)
        run_case(executable, cert, key, "future_hello")
        run_case(executable, cert, key, "slow_hello")
        run_case(executable, cert, key, "future_ack")
        run_case(executable, cert, key, "missing_pico_ack")
    print("Async server adapter: clock skew and lost Pico ACK fail closed")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Off-robot async drive adapter against a fake mutually authenticated Pi."""
import pathlib
import select
import socket
import ssl
import struct
import subprocess
import sys
import tempfile

from test_async_state_observer import certificate, frame, receive_frame


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="async-drive-bridge-test-") as temporary:
        cert, key = certificate(pathlib.Path(temporary), openssl)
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
                    assert hello[2] == 6 and payload == b"" and hello[6] == 0
                    epoch = hello[5]
                    peer.sendall(frame(6, epoch, 0, b"\x06"))
                    assert not select.select([peer], [], [], 0.03)[0], \
                        "target sent before first state sample"
                    state = struct.pack("<18f6Bff", *([0.0] * 18),
                                        *([0] * 6), 0.05, 0.0)
                    peer.sendall(frame(4, epoch, 1, state, 100_000))
                    target, target_payload = receive_frame(peer)
                    assert target[2] == 2 and target[5] == epoch and target[6] == 1
                    assert 98_000 <= target[8] < 100_000 and len(target_payload) == 72, \
                        "measured clock bound must shorten the wire target lease"
                    assert struct.unpack("<18f", target_payload) == \
                        tuple([struct.unpack("<f", struct.pack("<f", 0.1))[0]] * 18)
                    peer.sendall(frame(3, epoch, 1, b"\x01"))
                    peer.sendall(frame(3, epoch, 1, b"\x02"))
                    stdout, stderr = child.communicate(timeout=2)
                    assert child.returncode == 0 and "applied=1" in stdout, \
                        (child.returncode, stdout, stderr)
            except Exception:
                if child.poll() is None:
                    child.terminate()
                _, stderr = child.communicate(timeout=2)
                print(stderr, file=sys.stderr)
                raise
            finally:
                if child.poll() is None:
                    child.terminate()
                    child.wait(timeout=2)
    print("Async server adapter: no pre-state target, fresh state, ACK provenance pass")


if __name__ == "__main__":
    main()

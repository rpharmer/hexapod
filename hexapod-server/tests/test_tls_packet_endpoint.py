#!/usr/bin/env python3
"""Loopback mutual-TLS peer for the C++ hardware packet endpoint test."""

import argparse
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import threading


def certificate(directory: Path, stem: str) -> tuple[Path, Path]:
    cert = directory / f"{stem}.pem"
    key = directory / f"{stem}.key"
    subprocess.run(
        ["openssl", "req", "-x509", "-newkey", "rsa:2048", "-noenc",
         "-keyout", str(key), "-out", str(cert), "-days", "1",
         "-subj", f"/CN={stem}", "-addext",
         "subjectAltName=IP:127.0.0.1,DNS:localhost",
         "-addext", "basicConstraints=critical,CA:TRUE",
         "-addext", "extendedKeyUsage=serverAuth,clientAuth", "-batch"],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    key.chmod(0o600)
    return cert, key


def read_frame(peer: ssl.SSLSocket) -> bytes:
    result = bytearray()
    while len(result) < 10:
        chunk = peer.recv(10 - len(result))
        if not chunk:
            raise RuntimeError("TLS peer closed before frame length")
        result.extend(chunk)
    length = result[0] | (result[1] << 8)
    if not 8 <= length <= 260:
        raise RuntimeError("invalid TLS record length")
    while len(result) < length + 10:
        chunk = peer.recv(length + 10 - len(result))
        if not chunk:
            raise RuntimeError("TLS peer closed mid-frame")
        result.extend(chunk)
    return bytes(result[10:])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("endpoint_executable")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hexapod-tls-test-") as directory:
        cert, key = certificate(Path(directory), "trusted")
        wrong_ca, _ = certificate(Path(directory), "wrong-ca")
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(str(cert), str(key))
        context.load_verify_locations(cafile=str(cert))
        context.verify_mode = ssl.CERT_REQUIRED
        context.minimum_version = ssl.TLSVersion.TLSv1_2
        listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        listener.bind(("127.0.0.1", 0))
        listener.listen(3)
        listener.settimeout(5)
        results: list[str] = []

        def serve() -> None:
            try:
                for index in range(4):
                    connection, _ = listener.accept()
                    connection.settimeout(3)
                    try:
                        with context.wrap_socket(connection, server_side=True) as peer:
                            if index == 2:
                                results.append("wrong CA unexpectedly authenticated")
                                continue
                            frame = read_frame(peer)
                            if frame[0] != 0x7E or frame[4] != 0x10:
                                results.append("unexpected framed command")
                                continue
                            peer.sendall(frame)
                            results.append("frame")
                    except ssl.SSLError:
                        if index == 2:
                            results.append("rejected")
                        else:
                            results.append("TLS handshake failed")
            except (OSError, RuntimeError) as exc:
                results.append(str(exc))

        worker = threading.Thread(target=serve)
        worker.start()
        command = [args.endpoint_executable, str(listener.getsockname()[1]),
                   str(cert), str(cert), str(key), str(wrong_ca)]
        child = subprocess.run(command, check=False, timeout=12)
        worker.join(timeout=6)
        listener.close()
        if worker.is_alive() or child.returncode != 0 or results != [
                "frame", "frame", "rejected", "frame"]:
            print(f"TLS endpoint test failed: child={child.returncode}, peer={results}",
                  file=sys.stderr)
            return 1
        return 0


if __name__ == "__main__":
    raise SystemExit(main())

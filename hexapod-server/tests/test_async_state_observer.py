#!/usr/bin/env python3
"""Off-robot async observer against a mutually authenticated fake Pi."""
import binascii
import json
from pathlib import Path
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import time


def certificate(folder, openssl):
    cert, key = folder / "trusted.pem", folder / "trusted.key"
    subprocess.run([openssl, "req", "-x509", "-newkey", "rsa:2048", "-noenc",
                    "-keyout", str(key), "-out", str(cert), "-days", "1",
                    "-subj", "/CN=async-test", "-addext", "subjectAltName=IP:127.0.0.1",
                    "-addext", "basicConstraints=critical,CA:TRUE",
                    "-addext", "extendedKeyUsage=serverAuth,clientAuth", "-batch"],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    key.chmod(0o600)
    return cert, key


def read_exact(peer, length):
    result = b""
    while len(result) < length:
        chunk = peer.recv(length - len(result))
        assert chunk, "observer disconnected before HELLO"
        result += chunk
    return result


def receive_frame(peer):
    header = read_exact(peer, 38)
    assert header[:4] == b"HXA1"
    length = struct.unpack_from("<H", header, 8)[0]
    tail = read_exact(peer, length + 2)
    assert binascii.crc_hqx(header + tail[:-2], 0xffff) == struct.unpack("<H", tail[-2:])[0]
    return struct.unpack("<4sHBBHQQQI", header), tail[:-2]


def frame(kind, epoch, sequence, payload=b"", valid_for_us=0, created_us=None):
    if created_us is None:
        created_us = time.time_ns() // 1000
    header = struct.pack("<4sHBBHQQQI", b"HXA1", 1, kind, 0, len(payload),
                         epoch, sequence, created_us, valid_for_us)
    body = header + payload
    return body + struct.pack("<H", binascii.crc_hqx(body, 0xffff))


def scenario(executable, cert, key, good):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        port = listener.getsockname()[1]
        args = [executable, "--host", "127.0.0.1", "--port", str(port),
                "--ca", str(cert), "--cert", str(cert), "--key", str(key),
                "--samples", "2" if good else "1"]
        process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                   text=True)
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.load_cert_chain(str(cert), str(key))
        context.load_verify_locations(cafile=str(cert))
        context.verify_mode = ssl.CERT_REQUIRED
        try:
            listener.settimeout(2)
            raw, _ = listener.accept()
            with context.wrap_socket(raw, server_side=True) as peer:
                peer.settimeout(2)
                hello, payload = receive_frame(peer)
                assert hello[2] == 1 and hello[6] == 0 and payload == b""
                epoch = hello[5]
                assert epoch != 0
                peer.sendall(frame(1, epoch if good else epoch + 1, 0))
                if good:
                    state = struct.pack("<18f6Bff", *([0.0] * 18), *([0] * 6),
                                        0.05, 0.0)
                    peer.sendall(frame(4, epoch, 1, state, 100_000))
                    time.sleep(0.02)
                    peer.sendall(frame(4, epoch, 2, state, 100_000))
                stdout, stderr = process.communicate(timeout=5)
                if good:
                    assert process.returncode == 0, stderr
                    lines = [json.loads(line) for line in stdout.splitlines()]
                    assert [line["sample_id"] for line in lines] == [1, 2]
                    assert all(line["joint_source"] == "command_echo" for line in lines)
                    assert all(line["age_since_receipt_us"] >= 0 for line in lines)
                    assert all(20_000 <= line["max_sample_age_us"] < 100_000
                               for line in lines)
                else:
                    assert process.returncode == 1 and "rejected" in stderr
                    assert not stdout
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=2)


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="async-state-observer-test-") as temp:
        cert, key = certificate(Path(temp), openssl)
        scenario(executable, cert, key, True)
        scenario(executable, cert, key, False)
    print("Async observer: TLS, HELLO-only output, fresh samples and wrong-epoch rejection pass")


if __name__ == "__main__":
    main()

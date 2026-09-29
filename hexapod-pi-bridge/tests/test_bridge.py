#!/usr/bin/env python3
"""Actual Linux bridge over mutual TLS and a fake USB CDC pseudo-terminal."""
import binascii
import os
from pathlib import Path
import pty
import re
import select
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import time


VERSION = int(re.search(r"PROTOCOL_VERSION\s*=\s*(0x[0-9a-fA-F]+)",
    (Path(__file__).resolve().parents[2] / "hexapod-common/include/protocol_layout.hpp")
    .read_text())[1], 16)


def frame(sequence, command, payload=b""):
    data = bytes((3 + len(payload),)) + struct.pack("<H", sequence) + bytes((command,)) + payload
    return b"\x7e" + data + struct.pack("<H", binascii.crc_hqx(data, 0xffff)) + b"\x7f"


def record(data, timestamp=None):
    return struct.pack("<HQ", len(data), timestamp if timestamp is not None else int(time.time() * 1000)) + data


def certificate(folder, name, openssl):
    cert, key = folder / (name + ".pem"), folder / (name + ".key")
    subprocess.run([openssl, "req", "-x509", "-newkey", "rsa:2048", "-noenc",
                    "-keyout", str(key), "-out", str(cert), "-days", "1",
                    "-subj", "/CN=" + name, "-addext", "subjectAltName=IP:127.0.0.1",
                    "-addext", "basicConstraints=critical,CA:TRUE",
                    "-addext", "extendedKeyUsage=serverAuth,clientAuth", "-batch"],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    key.chmod(0o600)
    return cert, key


def receive(fd, length, timeout=1):
    data = b""
    deadline = time.monotonic() + timeout
    while len(data) < length:
        remaining = deadline - time.monotonic()
        assert remaining > 0 and select.select([fd], [], [], remaining)[0], "missing USB request"
        data += os.read(fd, length - len(data))
    return data


def no_usb(fd):
    assert not select.select([fd], [], [], 0.08)[0], "bridge generated or forwarded forbidden bytes"


def eof(peer):
    peer.settimeout(1)
    try:
        assert peer.recv(256) == b"", "unexpected bridge-generated reply"
    except (ssl.SSLError, ConnectionResetError):
        pass
    peer.close()


def client(port, trusted, key=None, cert=None, tls_version=ssl.TLSVersion.TLSv1_2):
    context = ssl.create_default_context(cafile=str(trusted))
    context.minimum_version = tls_version
    context.maximum_version = tls_version
    if key is not None:
        context.load_cert_chain(str(cert or trusted), str(key))
    return context.wrap_socket(socket.create_connection(("127.0.0.1", port), 1),
                               server_hostname="127.0.0.1")


def receive_network(peer, length):
    peer.settimeout(1)
    result = b""
    while len(result) < length:
        chunk = peer.recv(length - len(result))
        assert chunk, "connection closed before complete Pico reply"
        result += chunk
    return result


def pair(peer, master, seq=1):
    hello = frame(seq, 0x10, bytes((VERSION, 0)))
    wire = record(hello)
    # Exercise the stream framing across distinct SSL records.
    peer.sendall(wire[:7])
    peer.sendall(wire[7:])
    assert receive(master, len(hello)) == hello
    wrong = frame(seq + 50, 0x11)
    os.write(master, wrong)
    ack = frame(seq, 0x11, bytes((VERSION, 0, 1, 0)))
    os.write(master, ack)
    result = receive_network(peer, len(ack))
    assert result == ack, "ACK altered or stale reply forwarded"


def launch(executable, folder, port, tty, cert, key, actuation):
    log = open(folder / ("actuation.log" if actuation else "diagnostics.log"), "w+")
    command = [executable, "--serial-device", tty, "--listen", "127.0.0.1",
               "--port", str(port), "--client-ca", str(cert), "--bridge-cert", str(cert),
               "--bridge-key", str(key)]
    if actuation:
        command += ["--allow-actuation"]
    process = subprocess.Popen(command, stdout=log, stderr=log)
    deadline = time.monotonic() + 3
    while True:
        log.seek(0)
        if "listening=" in log.read():
            break
        assert process.poll() is None and time.monotonic() < deadline, "bridge startup failed"
        time.sleep(0.02)
    time.sleep(2.25)  # Startup owner-release quarantine is intentionally real.
    return process, log


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="pi-bridge-test-") as temp:
        folder = Path(temp)
        cert, key = certificate(folder, "trusted", openssl)
        wrong, wrong_key = certificate(folder, "wrong", openssl)
        master, slave = pty.openpty()
        tty = os.ttyname(slave)
        os.close(slave)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        process = log = peer = None
        try:
            process, log = launch(executable, folder, port, tty, cert, key, False)
            base = [executable, "--serial-device", tty, "--client-ca", str(cert),
                    "--bridge-cert", str(cert), "--bridge-key", str(key)]
            duplicate = subprocess.run(base, capture_output=True, timeout=2)
            assert duplicate.returncode == 1 and b"busy" in duplicate.stderr, "USB lock failed"
            key.chmod(0o644)
            try:
                insecure = subprocess.run(base, capture_output=True, timeout=2)
                assert insecure.returncode == 1 and b"owner-only" in insecure.stderr
            finally:
                key.chmod(0o600)
            incomplete = subprocess.run([executable, "--port", "bad"],
                                          capture_output=True, timeout=2)
            assert incomplete.returncode == 1
            for bad_key, bad_cert in ((None, None), (wrong_key, wrong)):
                try:
                    rejected = client(port, cert, bad_key, bad_cert)
                    rejected.close()
                    raise AssertionError("unauthorised client authenticated")
                except ssl.SSLError:
                    pass
                no_usb(master)
            peer = client(port, cert, key)
            pair(peer, master)
            # An active client excludes a second TLS session entirely.
            try:
                second = client(port, cert, key)
                second.close()
                raise AssertionError("second owner admitted")
            except (ssl.SSLError, ConnectionResetError):
                pass
            query = frame(2, 0x16)
            peer.sendall(record(query))
            assert receive(master, len(query)) == query
            ack = frame(2, 0x11, b"\x00")
            os.write(master, ack)
            assert receive_network(peer, len(ack)) == ack
            peer.sendall(record(frame(3, 0x13, b"\x00" * 72)))
            eof(peer)
            peer = None
            no_usb(master)  # Default must not forward motion.
            time.sleep(2.25)
            peer = client(port, cert, key)
            pair(peer, master, 4)
            peer.sendall(record(query, int(time.time() * 1000) - 1000))
            eof(peer)
            peer = None
            no_usb(master)
            time.sleep(2.25)
            peer = client(port, cert, key)
            # No Pico response: close instead of inventing ACK/heartbeat.
            hello = frame(5, 0x10, bytes((VERSION, 0)))
            peer.sendall(record(hello))
            assert receive(master, len(hello)) == hello
            eof(peer)
            peer = None
            no_usb(master)
            process.terminate()
            assert process.wait(timeout=2) == 0
            log.close()
            process, log = launch(executable, folder, port, tty, cert, key, True)
            peer = client(port, cert, key, tls_version=ssl.TLSVersion.TLSv1_3)
            assert peer.version() == "TLSv1.3"
            pair(peer, master, 6)
            target = frame(7, 0x13, b"\x00" * 72)
            peer.sendall(record(target))
            assert receive(master, len(target)) == target
            ack = frame(7, 0x11)
            os.write(master, ack)
            assert receive_network(peer, len(ack)) == ack
            # A partial command is discarded on loss; nothing may replay.
            peer.sendall(record(target)[:12])
            peer.close()
            peer = None
            no_usb(master)
            time.sleep(2.25)
            peer = client(port, cert, key)
            pair(peer, master, 8)
            no_usb(master)
            os.close(master)
            master = -1
            assert process.wait(timeout=2) == 1, "USB loss must terminate the service"
            eof(peer)
            peer = None
            print("Pi bridge: mutual auth, USB frames, default no-actuation, stale/partial discard, deadlines, single owner, reconnect and USB loss pass")
        finally:
            if peer is not None:
                peer.close()
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=2)
            if log is not None:
                log.close()
            if master >= 0:
                os.close(master)


if __name__ == "__main__":
    main()

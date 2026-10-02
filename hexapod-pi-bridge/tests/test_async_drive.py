#!/usr/bin/env python3
"""Opt-in async Pi target path against a pseudo-USB Pico; no servo hardware."""
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import time

from test_async_readonly import async_frame, recv_async
from test_bridge import VERSION, certificate, client, eof, frame, receive


def launch(executable, folder, port, tty, cert, key, token):
    log = open(folder / "async-drive.log", "w+")
    args = [executable, "--async-drive", "--allow-actuation",
            "--rearm-file", str(token), "--clock-uncertainty-us", "2000",
            "--serial-device", tty, "--listen", "127.0.0.1", "--port", str(port),
            "--client-ca", str(cert), "--bridge-cert", str(cert),
            "--bridge-key", str(key)]
    process = subprocess.Popen(args, stdout=log, stderr=log)
    deadline = time.monotonic() + 3
    while True:
        log.seek(0)
        if "mode=async-drive" in log.read():
            break
        assert process.poll() is None and time.monotonic() < deadline
        time.sleep(0.02)
    time.sleep(2.25)
    return process, log, args


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="pi-async-drive-test-") as temp:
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
        process = log = peer = None
        try:
            process, log, args = launch(executable, folder, port, tty,
                                        cert, key, token)
            peer = client(port, cert, key)
            peer.sendall(async_frame(6, 3001, 0))
            hello = frame(1, 0x10, bytes((VERSION, 6)))
            assert receive(master, len(hello)) == hello
            os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 6))))
            get_enabled = frame(2, 0x16)
            assert receive(master, len(get_enabled)) == get_enabled
            os.write(master, frame(2, 0x11, bytes(18)))
            grant, payload = recv_async(peer)
            assert grant[2] == 6 and grant[5] == 3001 and payload == b"\x06"
            assert not token.exists(), "operator re-arm must be consumed once"

            state_request = frame(3, 0x14)
            assert receive(master, len(state_request)) == state_request
            state = struct.pack("<18f6Bff", *([0.0] * 18), *([0] * 6), 0.05, 0.0)
            os.write(master, frame(3, 0x11, state))
            sample, payload = recv_async(peer)
            assert sample[2] == 4 and sample[6] == 1 and payload == state

            angles = struct.pack("<18f", *([0.1] * 18))
            peer.sendall(async_frame(2, 3001, 1, angles, 100_000))
            target = frame(4, 0x13, angles)
            assert receive(master, len(target)) == target
            accepted, payload = recv_async(peer)
            assert accepted[2] == 3 and accepted[6] == 1 and payload == b"\x01"
            os.write(master, frame(4, 0x11))
            enable = frame(5, 0x15, bytes([1] * 18))
            assert receive(master, len(enable)) == enable
            os.write(master, frame(5, 0x11))
            readback = frame(6, 0x16)
            assert receive(master, len(readback)) == readback
            os.write(master, frame(6, 0x11, bytes([1] * 18)))
            applied, payload = recv_async(peer)
            assert applied[2] == 3 and applied[6] == 1 and payload == b"\x02"
            # No fresh target: the Pi must terminate this ownership epoch.
            eof(peer)
            peer = None
            process.wait(timeout=2)
            assert process.returncode == 0
            assert not token.exists(), "reconnect cannot silently re-arm"

            # A prior watchdog-only firmware must not be accepted: its USB
            # build could have enabled outputs before HELLO disabled them.
            token.write_bytes(b"REARM_ASYNC_V1\n")
            token.chmod(0o600)
            log.close()
            os.close(master)
            master, slave = pty.openpty()
            tty = os.ttyname(slave)
            os.close(slave)
            process, log, _ = launch(executable, folder, port, tty,
                                     cert, key, token)
            peer = client(port, cert, key)
            peer.sendall(async_frame(6, 3002, 0))
            hello = frame(1, 0x10, bytes((VERSION, 6)))
            actual = receive(master, len(hello))
            assert actual == hello, (actual.hex(), hello.hex())
            os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 2))))
            eof(peer)
            peer = None
            assert token.exists(), "missing safe-boot grant must not consume re-arm"
            process.terminate()
            process.wait(timeout=2)
            log.close()
            os.close(master)
            master, slave = pty.openpty()
            tty = os.ttyname(slave)
            os.close(slave)
            process, log, _ = launch(executable, folder, port, tty,
                                     cert, key, token)
            peer = client(port, cert, key)
            peer.sendall(async_frame(6, 3003, 0))
            assert receive(master, len(hello)) == hello
            os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 6))))
            get_enabled = frame(2, 0x16)
            assert receive(master, len(get_enabled)) == get_enabled
            os.write(master, frame(2, 0x11, bytes(18)))
            grant, _ = recv_async(peer)
            assert grant[2] == 6
            state_request = frame(3, 0x14)
            assert receive(master, len(state_request)) == state_request
            os.write(master, frame(3, 0x11, state))
            sample, _ = recv_async(peer)
            assert sample[2] == 4
            peer.sendall(async_frame(2, 3003, 1, angles, 100_000))
            target = frame(4, 0x13, angles)
            assert receive(master, len(target)) == target
            accepted, payload = recv_async(peer)
            assert accepted[2] == 3 and payload == b"\x01"
            # No Pico ACK: neither enable nor applied ACK may follow.
            eof(peer)
            peer = None
            process.wait(timeout=2)
            assert process.returncode == 0 and not token.exists()
            print("Async drive: watchdog grant, disabled-output gate, one-use re-arm, "
                  "Pico-applied ACK, missing-ACK expiry and old-firmware rejection pass")
        finally:
            if peer is not None:
                peer.close()
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=2)
            if log is not None:
                log.close()
            os.close(master)


if __name__ == "__main__":
    main()

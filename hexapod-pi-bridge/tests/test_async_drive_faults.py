#!/usr/bin/env python3
"""Fail-closed async-drive faults against the real daemon and a pseudo-USB Pico."""
import errno
import os
from pathlib import Path
import pty
import socket
import struct
import sys
import tempfile
import time

from test_async_drive import launch
from test_async_readonly import async_frame, recv_async
from test_bridge import VERSION, certificate, client, eof, frame, receive


def reserve_port():
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        return reservation.getsockname()[1]


def start_ready(executable, folder, port, cert, key, epoch):
    token = folder / "rearm.token"
    token.write_bytes(b"REARM_ASYNC_V1\n")
    token.chmod(0o600)
    master, slave = pty.openpty()
    tty = os.ttyname(slave)
    os.close(slave)
    process, log, _ = launch(executable, folder, port, tty, cert, key, token)
    peer = client(port, cert, key)
    peer.sendall(async_frame(6, epoch, 0))
    assert receive(master, len(frame(1, 0x10, bytes((VERSION, 6))))) == \
        frame(1, 0x10, bytes((VERSION, 6)))
    os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 6))))
    assert receive(master, len(frame(2, 0x16))) == frame(2, 0x16)
    os.write(master, frame(2, 0x11, bytes(18)))
    grant, payload = recv_async(peer)
    assert grant[2] == 6 and payload == b"\x06" and not token.exists()
    assert receive(master, len(frame(3, 0x14))) == frame(3, 0x14)
    state = struct.pack("<18f6Bff", *([0.0] * 18), *([0] * 6), 0.05, 0.0)
    os.write(master, frame(3, 0x11, state))
    sample, payload = recv_async(peer)
    assert sample[2] == 4 and payload == state
    return process, log, peer, master


def bad_timestamp_case(executable, folder, port, cert, key, epoch, offset_us):
    process = log = peer = master = None
    try:
        process, log, peer, master = start_ready(
            executable, folder, port, cert, key, epoch)
        angles = struct.pack("<18f", *([0.1] * 18))
        peer.sendall(async_frame(2, epoch, 1, angles, 100_000,
                                 time.time_ns() // 1000 + offset_us))
        process.wait(timeout=2)
        assert process.returncode == 0, "bad target must close the consumed epoch"
        os.set_blocking(master, False)
        remaining = bytearray()
        while True:
            try:
                chunk = os.read(master, 4096)
            except BlockingIOError:
                break
            except OSError as error:
                if error.errno != errno.EIO:
                    raise
                break  # PTY slave has closed with the daemon.
            if not chunk:
                break
            remaining.extend(chunk)
        assert frame(4, 0x13, angles) not in remaining, \
            "bad-time target reached the Pico"
        log.seek(0)
        assert "closed=invalid-or-expired-target" in log.read(), \
            "bad timestamp must be the reason for closing"
    finally:
        if peer is not None:
            peer.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=2)
        if log is not None:
            log.close()
        if master is not None:
            os.close(master)


def usb_loss_case(executable, folder, port, cert, key):
    process = log = peer = master = None
    try:
        process, log, peer, master = start_ready(
            executable, folder, port, cert, key, 5103)
        os.close(master)
        master = None
        process.wait(timeout=2)
        assert process.returncode != 0, "USB loss must stop the daemon"
    finally:
        if peer is not None:
            peer.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=2)
        if log is not None:
            log.close()
        if master is not None:
            os.close(master)


def network_loss_case(executable, folder, port, cert, key):
    process = log = peer = master = None
    try:
        process, log, peer, master = start_ready(
            executable, folder, port, cert, key, 5106)
        peer.close()
        peer = None
        process.wait(timeout=2)
        assert process.returncode == 0 and not (folder / "rearm.token").exists(), \
            "lost network owner must close its one-use session"
        log.seek(0)
        assert "closed=tls-read" in log.read(), \
            "lost TLS peer must close the drive epoch"
    finally:
        if peer is not None:
            peer.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=2)
        if log is not None:
            log.close()
        if master is not None:
            os.close(master)


def missing_pico_ack_case(executable, folder, port, cert, key):
    process = log = peer = master = None
    try:
        epoch = 5105
        process, log, peer, master = start_ready(
            executable, folder, port, cert, key, epoch)
        angles = struct.pack("<18f", *([0.1] * 18))
        peer.sendall(async_frame(2, epoch, 1, angles, 100_000))
        assert receive(master, len(frame(4, 0x13, angles))) == frame(4, 0x13, angles)
        accepted, payload = recv_async(peer)
        assert accepted[2] == 3 and payload == b"\x01"
        # The Pico never responds. The Pi may not infer application from its
        # own USB write, and must not attempt output enable or another target.
        process.wait(timeout=2)
        assert process.returncode == 0 and not (folder / "rearm.token").exists()
        log.seek(0)
        record = log.read()
        assert ("closed=pico-timeout" in record or
                "closed=async-work-or-target-deadline" in record), \
            "missing Pico ACK must close the epoch: " + record
    finally:
        if peer is not None:
            peer.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=2)
        if log is not None:
            log.close()
        if master is not None:
            os.close(master)


def consumed_rearm_cannot_restart(executable, folder, port, cert, key):
    token = folder / "rearm.token"
    assert not token.exists(), "previous epoch must have consumed its token"
    master, slave = pty.openpty()
    tty = os.ttyname(slave)
    os.close(slave)
    process = log = peer = None
    try:
        process, log, _ = launch(executable, folder, port, tty, cert, key, token)
        peer = client(port, cert, key)
        peer.sendall(async_frame(6, 5104, 0))
        assert receive(master, len(frame(1, 0x10, bytes((VERSION, 6))))) == \
            frame(1, 0x10, bytes((VERSION, 6)))
        os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 6))))
        assert receive(master, len(frame(2, 0x16))) == frame(2, 0x16)
        os.write(master, frame(2, 0x11, bytes(18)))
        eof(peer)
        peer = None
        log.seek(0)
        assert "closed=servo-output-or-operator-rearm-failed" in log.read(), \
            "reconnect must be rejected without a new operator token"
    finally:
        if peer is not None:
            peer.close()
        if process is not None and process.poll() is None:
            process.terminate()
            process.wait(timeout=2)
        if log is not None:
            log.close()
        os.close(master)


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="pi-async-drive-faults-") as temp:
        folder = Path(temp)
        cert, key = certificate(folder, "trusted", openssl)
        port = reserve_port()
        bad_timestamp_case(executable, folder, port, cert, key, 5101, -200_000)
        bad_timestamp_case(executable, folder, port, cert, key, 5102, 100_000)
        missing_pico_ack_case(executable, folder, port, cert, key)
        network_loss_case(executable, folder, port, cert, key)
        usb_loss_case(executable, folder, port, cert, key)
        consumed_rearm_cannot_restart(executable, folder, port, cert, key)
    print("Async drive: stale/future targets, missing Pico ACK, network/USB loss and re-arm reuse fail closed")


if __name__ == "__main__":
    main()

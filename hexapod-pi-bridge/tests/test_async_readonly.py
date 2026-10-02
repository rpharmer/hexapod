#!/usr/bin/env python3
"""Async read-only TLS/Pico integration with a pseudo-USB device, no motors."""
import binascii
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import time

from test_bridge import VERSION, certificate, client, eof, frame, no_usb, receive, receive_network, record


def async_frame(kind, epoch, sequence, payload=b"", valid_for_us=0, created_us=None):
    if created_us is None:
        created_us = time.time_ns() // 1000
    header = struct.pack("<4sHBBHQQQI", b"HXA1", 1, kind, 0, len(payload),
                         epoch, sequence, created_us, valid_for_us)
    body = header + payload
    return body + struct.pack("<H", binascii.crc_hqx(body, 0xffff))


def recv_async(peer):
    header = receive_network(peer, 38)
    assert header[:4] == b"HXA1" and struct.unpack_from("<H", header, 4)[0] == 1
    length = struct.unpack_from("<H", header, 8)[0]
    assert length <= 128
    tail = receive_network(peer, length + 2)
    assert binascii.crc_hqx(header + tail[:-2], 0xffff) == struct.unpack("<H", tail[-2:])[0]
    return struct.unpack("<4sHBBHQQQI", header), tail[:-2]


def launch(executable, folder, port, tty, cert, key):
    log = open(folder / "async-readonly.log", "w+")
    args = [executable, "--async-readonly", "--serial-device", tty,
            "--listen", "127.0.0.1", "--port", str(port), "--client-ca", str(cert),
            "--bridge-cert", str(cert), "--bridge-key", str(key)]
    process = subprocess.Popen(args, stdout=log, stderr=log)
    deadline = time.monotonic() + 3
    while True:
        log.seek(0)
        if "mode=async-readonly" in log.read():
            break
        assert process.poll() is None and time.monotonic() < deadline
        time.sleep(0.02)
    time.sleep(2.25)  # Existing Pico owner must expire before a new HELLO.
    return process, log, args


def main():
    executable, openssl = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="pi-async-readonly-test-") as temp:
        folder = Path(temp)
        cert, key = certificate(folder, "trusted", openssl)
        master, slave = pty.openpty()
        tty = os.ttyname(slave)
        os.close(slave)
        with socket.socket() as reservation:
            reservation.bind(("127.0.0.1", 0))
            port = reservation.getsockname()[1]
        process = log = peer = None
        try:
            process, log, args = launch(executable, folder, port, tty, cert, key)
            forbidden = subprocess.run(args + ["--allow-actuation"], capture_output=True,
                                       timeout=2)
            assert forbidden.returncode == 1 and b"cannot be combined" in forbidden.stderr
            peer = client(port, cert, key)
            hello = async_frame(1, 1001, 0)
            peer.sendall(hello[:9])
            peer.sendall(hello[9:])
            pico_hello = frame(1, 0x10, bytes((VERSION, 0)))
            assert receive(master, len(pico_hello)) == pico_hello
            os.write(master, frame(1, 0x11, bytes((VERSION, 0, 1, 0))))
            outputs_request = frame(2, 0x16)
            assert receive(master, len(outputs_request)) == outputs_request
            os.write(master, frame(2, 0x11, bytes(18)))
            reply, _ = recv_async(peer)
            assert reply[2] == 1 and reply[5] == 1001, "missing async HELLO"

            state_request = frame(3, 0x14)
            assert receive(master, len(state_request)) == state_request
            request_observed_unix_us = time.time_ns() // 1000
            state_payload = struct.pack("<18f6Bff", *([0.0] * 18), *([0] * 6), 0.05, 0.0)
            assert len(state_payload) == 86
            time.sleep(0.035)  # A slow USB reply must retain its original age.
            os.write(master, frame(3, 0x11, state_payload))
            state, payload = recv_async(peer)
            assert state[2] == 4 and state[5] == 1001 and state[6] == 1
            assert state[8] == 100_000 and payload == state_payload
            assert state[7] <= request_observed_unix_us + 5_000
            assert time.time_ns() // 1000 - state[7] >= 30_000, \
                "USB wait was incorrectly erased from the state age"
            state_request = frame(4, 0x14)
            assert receive(master, len(state_request)) == state_request
            os.write(master, frame(4, 0x11, state_payload))
            next_state, next_payload = recv_async(peer)
            assert next_state[2] == 4 and next_state[6] == 2
            assert next_state[7] >= state[7] and next_payload == state_payload
            # No network state request was sent: the Pi initiated both reads.
            peer.sendall(async_frame(2, 1001, 1, bytes(72), 40_000))
            eof(peer)
            peer = None
            no_usb(master)  # A target cannot reach the Pico in this mode.

            time.sleep(2.25)
            peer = client(port, cert, key)
            peer.sendall(async_frame(1, 1002, 0))
            pico_hello = frame(5, 0x10, bytes((VERSION, 0)))
            assert receive(master, len(pico_hello)) == pico_hello
            os.write(master, frame(5, 0x11, bytes((VERSION, 0, 1, 0))))
            outputs_request = frame(6, 0x16)
            assert receive(master, len(outputs_request)) == outputs_request
            os.write(master, frame(6, 0x11, bytes(18)))
            reply, _ = recv_async(peer)
            assert reply[2] == 1 and reply[5] == 1002
            state_request = frame(7, 0x14)
            assert receive(master, len(state_request)) == state_request
            time.sleep(0.11)  # Response is inside USB timeout, outside state lease.
            os.write(master, frame(7, 0x11, state_payload))
            eof(peer)
            peer = None
            no_usb(master)  # An old state cannot be published or retried as fresh.

            time.sleep(2.25)
            peer = client(port, cert, key)
            peer.sendall(async_frame(1, 1003, 0))
            pico_hello = frame(8, 0x10, bytes((VERSION, 0)))
            assert receive(master, len(pico_hello)) == pico_hello
            os.write(master, frame(8, 0x11, bytes((VERSION, 0, 1, 0))))
            outputs_request = frame(9, 0x16)
            assert receive(master, len(outputs_request)) == outputs_request
            os.write(master, frame(9, 0x11, b"\x01" + bytes(17)))
            eof(peer)
            peer = None
            no_usb(master)  # Enabled outputs must block state streaming.

            time.sleep(2.25)
            peer = client(port, cert, key)
            peer.sendall(record(frame(10, 0x10, bytes((VERSION, 0)))))
            eof(peer)
            peer = None
            no_usb(master)  # Legacy sync bytes cannot select the async mode.
            assert process.poll() is None
            print("Async read-only: aged USB state rejected, output-disabled gate, target and mixed-protocol rejection pass")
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

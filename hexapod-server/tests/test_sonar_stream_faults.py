#!/usr/bin/env python3
"""Authenticated synthetic stream; no GPIO, motor transport or hardware commands."""
import json
from pathlib import Path
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import threading
import time
from test_tls_packet_endpoint import certificate
FLOW = len(sys.argv) > 3 and sys.argv[3] == "flow"


def read_query(peer, pending):
    """A TLS read is not a message. Keep partial bytes across timeout retries."""
    while len(pending) < 16:
        chunk = peer.recv(16 - len(pending))
        if not chunk:
            return None
        pending.extend(chunk)
    query = bytes(pending)
    pending.clear()
    assert query[:8] == (b"HXF1" if FLOW else b"HXS1") + bytes((1, 0, 3, 0))
    return query


def check_query_fragmentation():
    query = (b"HXF1" if FLOW else b"HXS1") + bytes((1, 0, 3, 0)) + struct.pack("<Q", 42)

    class FragmentedPeer:
        def __init__(self):
            self.fragments = [query[:3], socket.timeout(), query[3:9], query[9:], query, b""]

        def recv(self, maximum):
            data = self.fragments.pop(0)
            if isinstance(data, Exception):
                raise data
            assert len(data) <= maximum
            return data

    peer, pending = FragmentedPeer(), bytearray()
    try:
        read_query(peer, pending)
        raise AssertionError("injected read timeout not observed")
    except socket.timeout:
        assert pending == query[:3], "partial query lost on timeout"
    assert read_query(peer, pending) == query
    assert read_query(peer, pending) == query
    assert read_query(peer, pending) is None


def record(nonce, sequence):
    if FLOW:
        return (b"HXF1" + bytes((1, 0, 4, 0)) + struct.pack("<Q", nonce)
                + bytes((7,)) + bytes(15)
                + struct.pack("<QQQQQQQdii", sequence, 0, sequence, sequence, 0, 0, 0, .174, 40, -20)
                + bytes((80, 50, 2, 3, 42, 7, 0, 1, 1)) + bytes(15))
    pulse = 1028908
    return (b"HXS1" + bytes((1, 0, 4, 0)) + struct.pack("<Q", nonce)
            + bytes((7,)) + bytes(15) + struct.pack("<QQQdd", sequence, 0, pulse,
              pulse * 343 / 2e9, 343) + bytes((1,)) + bytes(7))


def source(listener, context, case, progress):
    try:
        progress.append("accept_wait")
        with listener.accept()[0] as raw:
            progress.append("tcp_accepted")
            with context.wrap_socket(raw, server_side=True) as peer:
                progress.append("tls_authenticated")
                peer.settimeout(2)
                seq = 0
                pending = bytearray()
                while True:
                    query = read_query(peer, pending)
                    if query is None:
                        return
                    nonce = struct.unpack_from("<Q", query, 8)[0]
                    if len(progress) < 8:
                        progress.append(("fence", nonce))
                    if case == "delayed_unknown_fence":
                        time.sleep(.35)
                        peer.sendall(record(nonce, 1))
                        time.sleep(.1)
                        peer.sendall(record(nonce + 100000, 2))
                        time.sleep(.3)
                        return
                    if case == "long_delay_recovery":
                        if seq == 0:
                            time.sleep(1.2)
                            peer.sendall(record(nonce, 1))
                            seq = 1
                        else:
                            # Catch up to the newest fence already received.
                            peer.settimeout(.01)
                            while True:
                                try:
                                    more = read_query(peer, pending)
                                except socket.timeout:
                                    break
                                if more is None:
                                    return
                                nonce = struct.unpack_from("<Q", more, 8)[0]
                            peer.settimeout(2)
                            time.sleep(.1)
                            # Real new samples after the delay, not a single
                            # short fresh interval followed by duplicate decay.
                            seq += 1
                            peer.sendall(record(nonce, seq))
                        continue
                    if seq == 0:
                        # Split a record across reads, then coalesce two records.
                        data = record(nonce, 1)
                        peer.sendall(data[:13])
                        time.sleep(.02)
                        peer.sendall(data[13:] + record(nonce, 2) + record(nonce, 3))
                        seq = 3
                    else:
                        # Deliberately lie about age while keeping the sequence.
                        # New fences must not make this old sample fresh again.
                        peer.sendall(record(nonce, seq))
    except (ssl.SSLError, OSError) as error:
        print("synthetic sonar source:", case, repr(error), file=sys.stderr)
        return  # Normal client shutdown after the bounded test.


def run_case(root, cert, key, case):
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.load_cert_chain(cert, key)
    context.load_verify_locations(cert)
    context.verify_mode = ssl.CERT_REQUIRED
    context.num_tickets = 0
    with socket.socket() as listener, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        udp.bind(("127.0.0.1", 0))
        udp.settimeout(.2)
        progress = []
        worker = threading.Thread(target=source, args=(listener, context, case, progress), daemon=True)
        worker.start()
        stderr_path = root / (case + ".stderr")
        stderr_file = stderr_path.open("w")
        args = [sys.argv[1], "--config", sys.argv[2], "--console-only",
            "--telemetry-enable", "--telemetry-port", str(udp.getsockname()[1]),
            "--sonar-host", "127.0.0.1", "--sonar-port", str(listener.getsockname()[1]),
            "--sonar-ca-file", str(cert), "--sonar-client-cert", str(cert),
            "--sonar-client-key", str(key), "--sonar-mode", "stream"]
        if FLOW:
            args = [sys.argv[1], "--config", sys.argv[2], "--console-only",
                "--telemetry-enable", "--telemetry-port", str(udp.getsockname()[1]),
                "--flow-host", "127.0.0.1", "--flow-port", str(listener.getsockname()[1]),
                "--flow-ca-file", str(cert), "--flow-client-cert", str(cert), "--flow-client-key", str(key)]
        child = subprocess.Popen(args, cwd=root, stdout=subprocess.DEVNULL, stderr=stderr_file)
        try:
            seen = set()
            wanted = ({"stale", "protocol_error"} if case == "delayed_unknown_fence"
                      else {"fresh_unqualified", "stale"})
            until = time.monotonic() + 4
            while time.monotonic() < until:
                try:
                    packet = json.loads(udp.recv(65535))
                except socket.timeout:
                    continue
                observation = packet.get("optical_flow_observation" if FLOW else "sonar_observation")
                if not observation:
                    continue
                assert packet["bus_ok"], "sensor failure contaminated simulated motor bus"
                assert observation["qualified_for_control"] is False
                seen.add(observation["health"])
                if case == "long_delay_recovery":
                    assert observation["health"] != "protocol_error", "late valid frame mislabeled malformed"
                if observation["health"] != "fresh_unqualified":
                    assert observation["flow_raw" if FLOW else "beam_distance_m"] is None
                else:
                    assert case != "delayed_unknown_fence", "late packet was made fresh"
                    if case == "long_delay_recovery":
                        assert observation["sample_sequence"] >= 2
                    else:
                        assert observation["sample_sequence"] <= 3
                if wanted <= seen:
                    break
            stderr_file.flush()
            assert wanted <= seen, (case, seen, child.poll(), progress, stderr_path.read_text()[-3500:])
        finally:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=2)
            worker.join(timeout=2)
            stderr_file.close()


def main():
    check_query_fragmentation()
    with tempfile.TemporaryDirectory(prefix="sonar-stream-faults-") as directory:
        root = Path(directory)
        cert, key = certificate(root, "trusted")
        for case in ("fragment_coalesce_duplicate", "delayed_unknown_fence", "long_delay_recovery"):
            run_case(root, cert, key, case)
    print("stream fragmentation/coalescing, duplicate age, delay and unknown-fence checks passed")


if __name__ == "__main__":
    main()

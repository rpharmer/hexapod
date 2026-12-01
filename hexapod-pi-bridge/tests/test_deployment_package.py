#!/usr/bin/env python3
"""Offline credential and non-actuating unit packaging regressions."""

import json
import os
from pathlib import Path
import pty
import shutil
import socket
import ssl
import stat
import subprocess
import sys
import tempfile
import time


ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "deploy/credentials.py"
DEPLOY_TOOL = ROOT / "deploy/diagnostics_deploy.py"


def run(*args, expected=0):
    completed = subprocess.run(
        [sys.executable, str(TOOL), *map(str, args)],
        text=True, capture_output=True, timeout=30,
    )
    assert completed.returncode == expected, (
        f"unexpected credential exit {completed.returncode}: {completed.stderr}")
    return completed


def deploy(*args, expected=0, tool=DEPLOY_TOOL):
    completed = subprocess.run(
        [sys.executable, str(tool), *map(str, args)],
        text=True, capture_output=True, timeout=30,
    )
    assert completed.returncode == expected, (
        f"unexpected deployment exit {completed.returncode}: {completed.stderr}")
    return completed


def test_staged_deployment(directory, bundle, executable):
    root = directory / "stage"
    root.mkdir()
    manifest = directory / "deploy.json"
    manifest.write_text(json.dumps({
        "pi_dns": "hexapod-pi.home.arpa",
        "listen_interface": "wlan0",
        "serial_device": "/dev/serial/by-id/usb-Raspberry_Pi_Pico_REPLACE",
        "listen_port": 9872,
        "bridge_binary": str(Path(executable).resolve()),
        "pi_cert": str(bundle / "pi-server.pem"),
        "pi_key": str(bundle / "pi-server.key"),
        "pi_ca": str(bundle / "pi-ca.pem"),
        "control_ca": str(bundle / "control-ca.pem"),
    }))
    planned = json.loads(deploy("plan", "--root", root,
                                "--manifest", manifest).stdout)
    assert planned["service_start"] is False
    assert planned["actuation"] is False
    assert len(planned["changes"]) == 11
    applied = json.loads(deploy("apply", "--root", root,
                                "--manifest", manifest).stdout)
    assert applied["status"] == "applied"
    installed_tool = root / "usr/local/libexec/hexapod-bridge/diagnostics_deploy.py"
    assert installed_tool.is_file()
    assert json.loads(deploy("verify", "--root", root,
                              "--manifest", manifest,
                              tool=installed_tool).stdout)["status"] == "verified"
    installed_manifest = root / "etc/hexapod-bridge/diagnostics-manifest.json"
    installed_data = json.loads(installed_manifest.read_text())
    assert installed_data["pi_dns"] == "hexapod-pi.home.arpa"
    assert installed_data["pi_key"] == "/etc/hexapod-bridge/pi-private-key.pem"
    assert json.loads(deploy("apply", "--root", root,
                              "--manifest", manifest).stdout)["status"] == "unchanged"
    installed_key = root / "etc/hexapod-bridge/pi-private-key.pem"
    assert stat.S_IMODE(installed_key.stat().st_mode) == 0o600
    assert not (root / "etc/systemd/system/hexapod-pi-bridge.service").read_text().count(
        "--allow-actuation")
    installed_key.chmod(0o644)
    deploy("verify", "--root", root, "--manifest", manifest, expected=1)
    deploy("apply", "--root", root, "--manifest", manifest)
    deploy("verify", "--root", root, "--manifest", manifest)
    bad = json.loads(manifest.read_text())
    bad["serial_device"] = "/dev/ttyACM0"
    manifest.write_text(json.dumps(bad))
    deploy("plan", "--root", root, "--manifest", manifest, expected=1)
    bad["serial_device"] = "/dev/serial/by-id/pico\nLISTEN_PORT=1"
    manifest.write_text(json.dumps(bad))
    deploy("plan", "--root", root, "--manifest", manifest, expected=1)
    bad["serial_device"] = "/dev/serial/by-id/usb-Raspberry_Pi_Pico_REPLACE"
    manifest.write_text(json.dumps(bad))
    assert json.loads(deploy("rollback", "--root", root,
                              tool=installed_tool).stdout)["status"] == "rolled-back"
    # The last apply was a mode repair, so the earlier deployment remains.
    assert stat.S_IMODE(installed_key.stat().st_mode) == 0o644
    deploy("verify", "--root", root, "--manifest", manifest, expected=1)
    assert json.loads(deploy("rollback", "--root", root,
                              tool=installed_tool).stdout)["status"] == "rolled-back"
    assert not installed_key.exists()
    linked = root / "etc/hexapod-bridge/bridge.env"
    linked.symlink_to(manifest)
    deploy("plan", "--root", root, "--manifest", manifest, expected=1)
    linked.unlink()
    state = root / "var/lib/hexapod-bridge/deployment.json"
    (state.parent / "backup-synthetic").mkdir()
    state.write_text(json.dumps({
        "backup": "var/lib/hexapod-bridge/backup-synthetic",
        "installed": {"/etc/passwd": "invalid"},
        "previous": {"/etc/passwd": True}, "status": "active",
    }))
    deploy("rollback", "--root", root, expected=1)


def test_interface_cli(executable):
    base = [executable, "--serial-device", "/dev/null",
            "--client-ca", "/missing", "--bridge-cert", "/missing",
            "--bridge-key", "/missing"]
    for tail in (["--listen-interface", "bad/name"],
                 ["--listen-interface", "lo", "--listen", "127.0.0.1"]):
        result = subprocess.run(base + tail, capture_output=True, text=True, timeout=5)
        assert result.returncode != 0
        assert "listener interface" in result.stderr
    unconfigured_drive = subprocess.run(
        base + ["--allow-actuation", "--async-drive", "--rearm-file",
                "/nonexistent/hexapod/rearm.token", "--clock-uncertainty-us", "0"],
        capture_output=True, text=True, timeout=5)
    assert unconfigured_drive.returncode != 0
    assert "measured clock bound" in unconfigured_drive.stderr


def test_runtime_tls(folder, executable, hostname, use_interface=False):
    master, slave = pty.openpty()
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    log = open(folder / "bridge-test.log", "w+")
    listener = (["--listen-interface", "lo"] if use_interface
                else ["--listen", "127.0.0.1"])
    process = subprocess.Popen(
        [executable, "--serial-device", os.ttyname(slave),
         *listener, "--port", str(port),
         "--client-ca", str(folder / "control-ca.pem"),
         "--bridge-cert", str(folder / "pi-server.pem"),
         "--bridge-key", str(folder / "pi-server.key")],
        stdout=log, stderr=log,
    )
    os.close(slave)
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if process.poll() is not None:
                log.seek(0)
                raise AssertionError("test bridge exited before TLS: " + log.read())
            log.flush()
            log.seek(0)
            if "listening=" in log.read():
                break
            time.sleep(0.02)
        else:
            raise AssertionError("test bridge did not listen")
        time.sleep(2.25)  # A previous Pico owner must expire before admission.
        context = ssl.create_default_context(cafile=str(folder / "pi-ca.pem"))
        context.load_cert_chain(str(folder / "control-client.pem"),
                                str(folder / "control-client.key"))
        with socket.create_connection(("127.0.0.1", port), timeout=5) as raw:
            with context.wrap_socket(raw, server_hostname=hostname) as peer:
                assert peer.version() in ("TLSv1.2", "TLSv1.3")
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        os.close(master)
        log.close()


def main():
    unit = (ROOT / "deploy/hexapod-pi-bridge.service").read_text()
    env = (ROOT / "deploy/bridge.env.example").read_text()
    drive_unit = (ROOT / "deploy/hexapod-pi-bridge-drive.service").read_text()
    drive_env = (ROOT / "deploy/drive.env.example").read_text()
    firewall = (ROOT / "deploy/diagnostics-firewall.nft").read_text()
    firewall_unit = (ROOT / "deploy/hexapod-bridge-firewall.service").read_text()
    firewall_dropin = (ROOT / "deploy/diagnostics-firewall.conf").read_text()
    assert "[Install]" not in unit
    assert "--allow-actuation" not in unit
    assert "--async-drive" not in unit
    assert "ACTUATION_OPTION" not in unit + env
    assert "ExecStartPre=/usr/bin/python3 /usr/local/libexec/hexapod-bridge/credentials.py check" in unit
    assert "PI_CA=/etc/hexapod-bridge/pi-ca.pem" in env
    assert "Restart=on-failure" in unit
    assert "PI_DNS=REPLACE_WITH_ROBOT_DNS_NAME" in env
    assert "LISTEN_INTERFACE=REPLACE_WITH_PI_WIFI_INTERFACE" in env
    assert "--listen-interface ${LISTEN_INTERFACE}" in unit
    assert "--pi-dns ${PI_DNS}" in unit
    assert "LISTEN_ADDRESS=0.0.0.0" not in env
    assert "RestrictAddressFamilies=AF_INET AF_UNIX AF_NETLINK" in unit
    assert "SupplementaryGroups=dialout plugdev" in unit
    assert "flush ruleset" not in firewall
    assert "table inet hexapod_bridge" in firewall
    assert "policy accept" in firewall
    assert "tcp dport 9872 ip saddr 192.168.1.15 accept" in firewall
    assert "tcp dport 9872 drop" in firewall
    assert "ExecStart=/usr/sbin/nft -f /etc/hexapod-bridge/diagnostics-firewall.nft" in firewall_unit
    assert "BindsTo=hexapod-bridge-firewall.service" in firewall_dropin
    assert "After=hexapod-bridge-firewall.service" in firewall_dropin
    assert "[Install]" not in drive_unit
    assert "Restart=no" in drive_unit
    assert "BindsTo=hexapod-bridge-firewall.service" in drive_unit
    assert "--allow-actuation --async-drive" in drive_unit
    assert "--rearm-file /var/lib/hexapod-drive/rearm.token" in drive_unit
    assert "ExecStartPre=/usr/bin/test -f /var/lib/hexapod-drive/rearm.token" in drive_unit
    assert "--clock-uncertainty-us ${CLOCK_UNCERTAINTY_US}" in drive_unit
    assert "CLOCK_UNCERTAINTY_US=0" in drive_env
    assert "hexapod-pi-bridge-drive.service" not in DEPLOY_TOOL.read_text()
    with tempfile.TemporaryDirectory(prefix="hexapod-credentials-") as directory:
        if shutil.which("systemd-analyze"):
            (Path(directory) / "hexapod-bridge-firewall.service").write_text(
                firewall_unit.replace("/usr/sbin/nft", "/bin/true"))
            for name, contents in (("hexapod-pi-bridge.service", unit),
                                   ("hexapod-pi-bridge-drive.service", drive_unit)):
                static_unit = Path(directory) / name
                static_unit.write_text(contents.replace(
                    "/usr/local/bin/hexapod-pi-bridge", "/bin/true"))
                verified = subprocess.run(
                    ["systemd-analyze", "verify", str(static_unit)],
                    capture_output=True, text=True, timeout=10)
                assert verified.returncode == 0, verified.stderr
        folder = Path(directory) / "robot"
        created = json.loads(run("create", "--output", folder,
                                 "--pi-ip", "192.168.1.21").stdout)
        assert created["pi_ip"] == "192.168.1.21"
        assert set(created) == {"pi", "control", "pi_ca", "control_ca",
                                "pi_ip", "pi_dns", "note"}
        assert created["pi"]["peer_ca_sha256"] == \
            created["control_ca"]["certificate_sha256"]
        assert created["control"]["peer_ca_sha256"] == \
            created["pi_ca"]["certificate_sha256"]
        assert stat.S_IMODE(folder.stat().st_mode) == 0o700
        for name in ("pi-ca", "control-ca", "pi-server", "control-client"):
            key = folder / (name + ".key")
            assert stat.S_IMODE(key.stat().st_mode) == 0o600
        assert not (folder / "pi-server.csr").exists()
        assert not (folder / "control-client.csr").exists()
        assert (folder / "manifest.json").is_file()
        if len(sys.argv) > 1:
            test_runtime_tls(folder, sys.argv[1], "192.168.1.21")
        run("create", "--output", folder, "--pi-ip", "192.168.1.21", expected=1)

        pi = ("check", "--role", "pi", "--issuer-ca", folder / "pi-ca.pem",
              "--peer-ca", folder / "control-ca.pem",
              "--cert", folder / "pi-server.pem",
              "--key", folder / "pi-server.key", "--pi-ip", "192.168.1.21")
        control = ("check", "--role", "control",
                   "--issuer-ca", folder / "control-ca.pem",
                   "--peer-ca", folder / "pi-ca.pem",
                   "--cert", folder / "control-client.pem",
                   "--key", folder / "control-client.key")
        assert json.loads(run(*pi).stdout)["role"] == "pi"
        assert json.loads(run(*control).stdout)["role"] == "control"
        run(*pi[:-1], "192.168.1.22", expected=1)
        run(*pi, "--min-valid-days", "400", expected=1)
        run(*pi[:4], folder / "control-ca.pem", *pi[5:], expected=1)
        wrong_key = list(pi)
        wrong_key[wrong_key.index("--key") + 1] = folder / "control-client.key"
        run(*wrong_key, expected=1)
        key = folder / "pi-server.key"
        key.chmod(0o644)
        try:
            run(*pi, expected=1)
        finally:
            key.chmod(0o600)
        link = folder / "linked.key"
        link.symlink_to(key)
        linked = list(pi)
        linked[linked.index("--key") + 1] = link
        run(*linked, expected=1)
        run("create", "--output", ROOT / "credentials/new",
            "--pi-ip", "192.168.1.21", expected=1)
        run("create", "--output", "relative-bundle",
            "--pi-ip", "192.168.1.21", expected=1)
        run("create", "--output", Path(directory) / "bad",
            "--pi-ip", "0.0.0.0", expected=1)
        named = Path(directory) / "named"
        named_report = json.loads(run("create", "--output", named,
                                      "--pi-dns", "hexapod-pi.home.arpa").stdout)
        assert named_report["pi_ip"] is None
        assert named_report["pi_dns"] == "hexapod-pi.home.arpa"
        named_check = ("check", "--role", "pi",
                       "--issuer-ca", named / "pi-ca.pem",
                       "--peer-ca", named / "control-ca.pem",
                       "--cert", named / "pi-server.pem",
                       "--key", named / "pi-server.key",
                       "--pi-dns", "hexapod-pi.home.arpa")
        run(*named_check)
        wrong_name = list(named_check)
        wrong_name[-1] = "other-pi.home.arpa"
        run(*wrong_name, expected=1)
        if len(sys.argv) > 1:
            test_runtime_tls(named, sys.argv[1], "hexapod-pi.home.arpa",
                             use_interface=True)
            test_staged_deployment(Path(directory), named, sys.argv[1])
            test_interface_cli(sys.argv[1])
    print("diagnostics credential and service package: pass")


if __name__ == "__main__":
    main()

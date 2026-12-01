#!/usr/bin/env python3
"""Plan, stage, verify or roll back a diagnostics-only Pi bridge installation.

This tool never starts/enables a service, changes a firewall, or sends USB
commands. A live apply/rollback requires root and an explicit confirmation.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import pwd
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import time

from credentials import CredentialError, check, pi_dns_name


DEPLOY = Path(__file__).resolve().parent
STATE_PATH = Path("var/lib/hexapod-bridge/deployment.json")
INSTALLED_MANIFEST_PATH = "etc/hexapod-bridge/diagnostics-manifest.json"
REQUIRED = {
    "pi_dns", "listen_interface", "serial_device", "listen_port",
    "bridge_binary", "pi_cert", "pi_key", "pi_ca", "control_ca",
}


class DeployError(Exception):
    pass


def digest(data):
    return hashlib.sha256(data).hexdigest()


def load_manifest(path):
    data = json.loads(path.read_text())
    if not isinstance(data, dict) or set(data) != REQUIRED:
        raise DeployError("manifest fields are missing or unexpected")
    data["pi_dns"] = pi_dns_name(data["pi_dns"])
    iface = data["listen_interface"]
    if not isinstance(iface, str) or not iface or len(iface) >= 16 or \
            not all(c.isascii() and (c.isalnum() or c in "_.-") for c in iface):
        raise DeployError("invalid listener interface")
    serial = data["serial_device"]
    if not isinstance(serial, str) or \
            Path(serial).parent != Path("/dev/serial/by-id") or \
            not re.fullmatch(r"[A-Za-z0-9_.:+-]+", Path(serial).name):
        raise DeployError("serial device must be an explicit by-id path")
    port = data["listen_port"]
    if type(port) is not int or not 1 <= port <= 65535:
        raise DeployError("invalid TCP port")
    for field in ("bridge_binary", "pi_cert", "pi_key", "pi_ca", "control_ca"):
        value = Path(data[field])
        if not value.is_absolute() or not value.is_file() or value.is_symlink():
            raise DeployError("source files must be absolute, regular, non-symlink paths")
        data[field] = value
    check("pi", data["pi_ca"], data["control_ca"], data["pi_cert"],
          data["pi_key"], None, 30, data["pi_dns"], enforce_owner=False)
    unit = (DEPLOY / "hexapod-pi-bridge.service").read_text()
    if "--allow-actuation" in unit or "--async-drive" in unit or \
            "[Install]" in unit or "ACTUATION_OPTION" in unit:
        raise DeployError("service template is not diagnostics-only")
    return data


def service_identity(live, create=False):
    if not live:
        return os.geteuid(), os.getegid()
    try:
        user = pwd.getpwnam("hexapod")
    except KeyError:
        if not create:
            return None
        subprocess.run(
            ["/usr/sbin/useradd", "--system", "--no-create-home",
             "--home-dir", "/nonexistent", "--shell", "/usr/sbin/nologin",
             "--groups", "dialout", "hexapod"], check=True)
        user = pwd.getpwnam("hexapod")
    if user.pw_uid >= 1000 or not user.pw_shell.endswith("/nologin"):
        raise DeployError("existing hexapod account is not a non-login system user")
    return user.pw_uid, user.pw_gid


def files_for(data):
    installed_manifest = {
        "pi_dns": data["pi_dns"],
        "listen_interface": data["listen_interface"],
        "serial_device": data["serial_device"],
        "listen_port": data["listen_port"],
        "bridge_binary": "/usr/local/bin/hexapod-pi-bridge",
        "pi_cert": "/etc/hexapod-bridge/pi-ip-san.pem",
        "pi_key": "/etc/hexapod-bridge/pi-private-key.pem",
        "pi_ca": "/etc/hexapod-bridge/pi-ca.pem",
        "control_ca": "/etc/hexapod-bridge/linux-client-ca.pem",
    }
    env = (
        "# Diagnostics only; no private key contents or actuation options.\n"
        "SERIAL_DEVICE=" + data["serial_device"] + "\n"
        "CLIENT_CA=/etc/hexapod-bridge/linux-client-ca.pem\n"
        "PI_CA=/etc/hexapod-bridge/pi-ca.pem\n"
        "BRIDGE_CERT=/etc/hexapod-bridge/pi-ip-san.pem\n"
        "BRIDGE_KEY=/etc/hexapod-bridge/pi-private-key.pem\n"
        "PI_DNS=" + data["pi_dns"] + "\n"
        "LISTEN_INTERFACE=" + data["listen_interface"] + "\n"
        "LISTEN_PORT=" + str(data["listen_port"]) + "\n"
    ).encode()
    return {
        "usr/local/bin/hexapod-pi-bridge": (data["bridge_binary"].read_bytes(), 0o755, False),
        "usr/local/libexec/hexapod-bridge/credentials.py":
            ((DEPLOY / "credentials.py").read_bytes(), 0o755, False),
        "usr/local/libexec/hexapod-bridge/diagnostics_deploy.py":
            ((DEPLOY / "diagnostics_deploy.py").read_bytes(), 0o755, False),
        "usr/local/libexec/hexapod-bridge/hexapod-pi-bridge.service":
            ((DEPLOY / "hexapod-pi-bridge.service").read_bytes(), 0o644, False),
        "etc/hexapod-bridge/pi-ip-san.pem": (data["pi_cert"].read_bytes(), 0o644, False),
        "etc/hexapod-bridge/pi-private-key.pem": (data["pi_key"].read_bytes(), 0o600, True),
        "etc/hexapod-bridge/pi-ca.pem": (data["pi_ca"].read_bytes(), 0o644, False),
        "etc/hexapod-bridge/linux-client-ca.pem": (data["control_ca"].read_bytes(), 0o644, False),
        "etc/hexapod-bridge/bridge.env": (env, 0o644, False),
        INSTALLED_MANIFEST_PATH:
            ((json.dumps(installed_manifest, sort_keys=True) + "\n").encode(), 0o640, False),
        "etc/systemd/system/hexapod-pi-bridge.service":
            ((DEPLOY / "hexapod-pi-bridge.service").read_bytes(), 0o644, False),
    }


def ensure_inactive():
    result = subprocess.run(["systemctl", "is-active", "--quiet",
                             "hexapod-pi-bridge.service"], check=False)
    if result.returncode == 0:
        raise DeployError("stop the diagnostics unit before deployment or rollback")


def safe_target(root, name):
    relative = Path(name)
    if relative.is_absolute() or not relative.parts or ".." in relative.parts:
        raise DeployError("managed path must stay within the deployment root")
    target = root
    for part in relative.parts:
        target = target / part
        if target.is_symlink():
            raise DeployError("managed path contains a symlink")
    return target


def make_dirs(root, live, identity):
    for name, mode in (
            ("usr/local/bin", 0o755), ("usr/local/libexec/hexapod-bridge", 0o755),
            ("etc/hexapod-bridge", 0o750), ("etc/systemd/system", 0o755),
            ("var/lib/hexapod-bridge", 0o700)):
        path = safe_target(root, name)
        path.mkdir(parents=True, exist_ok=True)
        if path.is_symlink():
            raise DeployError("managed directory may not be a symlink")
        if name in ("etc/hexapod-bridge", "var/lib/hexapod-bridge"):
            path.chmod(mode)
        if live and name == "etc/hexapod-bridge":
            os.chown(path, 0, identity[1])


def write_atomic(path, contents, mode, owner):
    if path.is_symlink():
        raise DeployError("managed target may not be a symlink")
    descriptor, temporary = tempfile.mkstemp(prefix=".hexapod-", dir=path.parent)
    try:
        with os.fdopen(descriptor, "wb") as handle:
            handle.write(contents)
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(temporary, mode)
        os.chown(temporary, *owner)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def current_state(root):
    path = safe_target(root, STATE_PATH)
    return json.loads(path.read_text()) if path.exists() else None


def plan(root, data):
    desired = files_for(data)
    changes = []
    for name, (contents, mode, _) in desired.items():
        target = safe_target(root, name)
        if target.exists() and not target.is_file():
            raise DeployError("managed target is not a regular file")
        existing = target.read_bytes() if target.is_file() else None
        current_mode = stat.S_IMODE(target.stat().st_mode) if target.is_file() else None
        if existing != contents or current_mode != mode:
            changes.append(name)
    return {"root": str(root), "changes": changes, "service_start": False,
            "actuation": False, "firewall": "not managed; explicit policy gate remains"}


def apply(root, data, live):
    if live:
        ensure_inactive()
        device = Path(data["serial_device"])
        if not device.is_char_device() or not str(device.resolve()).startswith("/dev/ttyACM"):
            raise DeployError("verified Servo 2040 ttyACM by-id device is required")
    identity = service_identity(live, create=True)
    desired = files_for(data)
    report = plan(root, data)
    if not report["changes"] and current_state(root) is None:
        raise DeployError("matching files exist without a deployment record")
    make_dirs(root, live, identity)
    if not report["changes"]:
        verify(root, data, live)
        return {"status": "unchanged", **report}
    state_dir = root / "var/lib/hexapod-bridge"
    backup = state_dir / ("backup-" + str(time.time_ns()))
    backup.mkdir(mode=0o700)
    old_state = current_state(root)
    old_state_bytes = (root / STATE_PATH).read_bytes() if old_state is not None else None
    if old_state is not None:
        (backup / "previous-state.json").write_text(json.dumps(old_state))
    previous = {}
    try:
        for name in report["changes"]:
            target = safe_target(root, name)
            if target.exists():
                saved = backup / name
                saved.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(target, saved)
                previous[name] = True
            else:
                previous[name] = False
            contents, mode, private = desired[name]
            owner = identity if private else (0, 0) if live else identity
            write_atomic(target, contents, mode, owner)
        state = {"backup": str(backup.relative_to(root)), "previous": previous,
                 "installed": {name: digest(contents)
                               for name, (contents, _, _) in desired.items()},
                 "status": "active"}
        write_atomic(root / STATE_PATH, (json.dumps(state, sort_keys=True) + "\n").encode(),
                     0o600, (0, 0) if live else identity)
        if live:
            subprocess.run(["systemctl", "daemon-reload"], check=True)
    except Exception:
        restore(root, backup, previous, identity, live)
        if old_state_bytes is None:
            (root / STATE_PATH).unlink(missing_ok=True)
        else:
            write_atomic(root / STATE_PATH, old_state_bytes, 0o600,
                         (0, 0) if live else identity)
        if live:
            subprocess.run(["systemctl", "daemon-reload"], check=False)
        raise
    return {"status": "applied", **report}


def restore(root, backup, previous, identity, live):
    for name, existed in reversed(list(previous.items())):
        target = safe_target(root, name)
        if existed:
            saved = backup / name
            mode = stat.S_IMODE(saved.stat().st_mode)
            owner = (saved.stat().st_uid, saved.stat().st_gid) if live else identity
            write_atomic(target, saved.read_bytes(), mode, owner)
        elif target.exists():
            archived = backup / "removed-after-rollback" / name
            archived.parent.mkdir(parents=True, exist_ok=True)
            os.replace(target, archived)


def rollback(root, live):
    if live:
        ensure_inactive()
    state = current_state(root)
    if state is None:
        return {"status": "nothing-to-roll-back"}
    backup = root / state["backup"]
    state_dir = (root / "var/lib/hexapod-bridge").resolve()
    if backup.is_symlink() or not backup.is_dir() or \
            backup.resolve().parent != state_dir:
        raise DeployError("invalid deployment backup")
    for name, expected in state["installed"].items():
        target = safe_target(root, name)
        if not target.is_file() or digest(target.read_bytes()) != expected:
            raise DeployError("managed files changed since apply; refusing rollback")
    identity = service_identity(live)
    restore(root, backup, state["previous"], identity, live)
    old = backup / "previous-state.json"
    if old.exists():
        write_atomic(root / STATE_PATH, old.read_bytes(), 0o600,
                     (0, 0) if live else identity)
    else:
        (root / STATE_PATH).unlink()
    if live:
        subprocess.run(["systemctl", "daemon-reload"], check=True)
    return {"status": "rolled-back", "backup_retained": str(backup)}


def verify(root, data, live):
    report = plan(root, data)
    if report["changes"]:
        raise DeployError("installed diagnostics package differs from manifest")
    state = current_state(root)
    if not state or state.get("status") != "active":
        raise DeployError("no active deployment record")
    for name, expected in state["installed"].items():
        target = safe_target(root, name)
        if not target.is_file() or digest(target.read_bytes()) != expected:
            raise DeployError("installed package differs from deployment record")
    identity = service_identity(live)
    directory = root / "etc/hexapod-bridge"
    info = directory.stat()
    if stat.S_IMODE(info.st_mode) != 0o750 or \
            (live and (info.st_uid != 0 or info.st_gid != identity[1])):
        raise DeployError("credential directory ownership or mode is wrong")
    key = root / "etc/hexapod-bridge/pi-private-key.pem"
    if stat.S_IMODE(key.stat().st_mode) != 0o600 or key.stat().st_uid != identity[0]:
        raise DeployError("installed private key ownership or mode is wrong")
    check("pi", root / "etc/hexapod-bridge/pi-ca.pem",
          root / "etc/hexapod-bridge/linux-client-ca.pem",
          root / "etc/hexapod-bridge/pi-ip-san.pem", key,
          None, 30, data["pi_dns"], enforce_owner=not live)
    if live:
        ensure_inactive()
        subprocess.run(["systemd-analyze", "verify",
                        "/etc/systemd/system/hexapod-pi-bridge.service"], check=True)
    return {"status": "verified", "service_start": False, "actuation": False,
            "firewall": "not managed"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("plan", "apply", "verify", "rollback"))
    parser.add_argument("--root", type=Path, required=True)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--confirm-live-diagnostics", action="store_true")
    args = parser.parse_args()
    try:
        if args.root.is_symlink():
            raise DeployError("deployment root may not be a symlink")
        root = args.root.resolve()
        live = root == Path("/")
        if not root.is_dir() or root.is_symlink():
            raise DeployError("deployment root must already exist and not be a symlink")
        if live and args.action in ("apply", "rollback") and \
                (os.geteuid() != 0 or not args.confirm_live_diagnostics):
            raise DeployError("live changes require root and explicit diagnostics confirmation")
        if args.action == "rollback":
            result = rollback(root, live)
        else:
            if args.manifest is None:
                raise DeployError("plan/apply/verify require --manifest")
            data = load_manifest(args.manifest)
            if args.action == "plan":
                result = plan(root, data)
            elif args.action == "apply":
                result = apply(root, data, live)
            else:
                result = verify(root, data, live)
    except (DeployError, CredentialError, OSError, ValueError,
            subprocess.CalledProcessError) as exc:
        print("diagnostics deployment refused: " + str(exc), file=sys.stderr)
        return 1
    print(json.dumps(result, sort_keys=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())

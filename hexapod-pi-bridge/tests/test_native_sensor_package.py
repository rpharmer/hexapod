"""Offline packaging policy: no accounts, installation, firewall or activation."""
import configparser
from pathlib import Path
import re
import subprocess
import sys
import tempfile
root=Path(__file__).resolve().parents[1]
for name,env_name,account,port,device in (
    ("body-imu","body-imu","hexapod-imu",9876,"char-ttyUSB r"),
    ("optical-flow","optical-flow","hexapod-flow",9875,"char-ttyAMA r")):
    text=(root/f"deploy/hexapod-{name}.service").read_text()
    unit=configparser.ConfigParser(interpolation=None,strict=False);unit.read_string(text);s=unit["Service"]
    assert s["User"]==account and s["Restart"]=="no" and s["DevicePolicy"]=="closed"
    expected_devices = [device, "char-ttyACM r"] if name == "body-imu" else [device]
    assert re.findall(r"^DeviceAllow=(.+)$", text, re.M) == expected_devices
    for key,value in (("NoNewPrivileges","true"),("ProtectSystem","strict"),("ProtectHome","true"),
        ("ProtectKernelTunables","true"),("ProtectKernelModules","true"),("ProtectControlGroups","true"),
        ("PrivateTmp","true"),("UMask","0077"),("CapabilityBoundingSet","")):
        assert s[key]==value,(name,key)
    assert "WIRING_REVIEWED" in text and "credentials.py check --role pi" in text
    assert unit["Unit"]["BindsTo"]==f"hexapod-{name}-firewall.service"
    assert "--serve --continuous" in s["ExecStart"]
    assert all(flag not in s["ExecStart"] for flag in ("--execute","--arm","--target","--relay","--capture"))
    env=dict(line.split("=",1) for line in (root/f"deploy/{env_name}.env.example").read_text().splitlines() if line and not line.startswith("#"))
    assert env["WIRING_REVIEWED"]=="no" and env["LISTEN_PORT"]==str(port)
    assert all(key in env for key in re.findall(r"\$\{([A-Z_]+)\}",text))
    assert "PRIVATE KEY" not in "\n".join(env.values())
    fw=(root/f"deploy/{env_name}-firewall.nft.example").read_text()
    assert f"tcp dport {port} ip saddr 192.168.1.15 accept" in fw and f"tcp dport {port} drop" in fw
    assert "flush ruleset" not in fw and "9872" not in fw
    cmake=(root/"CMakeLists.txt").read_text()
    assert f"deploy/hexapod-{name}.service" in cmake
    assert not re.search(r"(?:systemctl|nft\s+-f)",cmake)
if len(sys.argv)>1:
    with tempfile.TemporaryDirectory(prefix="native-sensor-install-") as directory:
        staged=Path(directory)
        subprocess.run(["cmake","--install",sys.argv[1],"--prefix",directory],check=True,stdout=subprocess.PIPE)
        for binary in ("hexapod-yahboom","hexapod-yahboom-rate","hexapod-yahboom-config","hexapod-yahboom-calibration-plan","hexapod-mtf02p","hexapod-sensor-replay"):
            assert (staged/"bin"/binary).is_file()
        assert (staged/"libexec/hexapod-bridge/credentials.py").is_file()
        assert len(list((staged/"share/hexapod-sensors").iterdir()))==8
        assert not (staged/"etc").exists(), "installation must not activate/copy live configuration"
print("native IMU/flow opt-in units, credentials, staged installation, serial RX policy and fail-closed allowlists passed")

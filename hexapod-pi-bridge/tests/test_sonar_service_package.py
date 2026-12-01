"""Offline service policy; no installation, GPIO request or sensor activation."""
import configparser
from pathlib import Path
import re

root = Path(__file__).resolve().parents[1]
unit = configparser.ConfigParser(interpolation=None, strict=False)
text = (root / "deploy/hexapod-sonar.service").read_text()
unit.read_string(text)
service = unit["Service"]
assert service["User"] == "hexapod-sonar"
assert service["Restart"] == "no"
assert service["DevicePolicy"] == "closed"
assert service["DeviceAllow"] == "char-gpiochip rw"
assert service["NoNewPrivileges"] == "true"
assert service["ProtectSystem"] == "strict"
assert service["ProtectHome"] == "true"
assert "ttyACM" not in text and "ttyUSB" not in text
assert "WIRING_REVIEWED" in text and "credentials.py check --role pi" in text
assert "--serve --continuous --confirm-level-converter" in service["ExecStart"]
assert all(word not in service["ExecStart"] for word in ("--execute", "--arm", "--serial-device", "--target"))
env = dict(line.split("=", 1) for line in (root / "deploy/sonar.env.example").read_text().splitlines()
           if line and not line.startswith("#"))
assert env["WIRING_REVIEWED"] == "no"
assert env["LISTEN_PORT"] == "9874"
assert all(name in env for name in re.findall(r"\$\{([A-Z_]+)\}", text))
assert "PRIVATE KEY" not in "\n".join(env.values())
assert unit["Install"]["WantedBy"] == "multi-user.target"
assert unit["Unit"]["BindsTo"] == "hexapod-sonar-firewall.service"
firewall = (root / "deploy/sonar-firewall.nft.example").read_text()
assert "192.168.1.15 accept" in firewall and "tcp dport 9874 drop" in firewall
assert "flush ruleset" not in firewall and "9872" not in firewall
print("sonar opt-in service confinement, confirmations and credential placeholders passed")

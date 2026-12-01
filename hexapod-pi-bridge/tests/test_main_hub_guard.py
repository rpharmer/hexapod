"""Software-only AP guard tests. NetworkManager is replaced with a fixture."""
import os
from pathlib import Path
import subprocess
import tempfile

guard = Path(__file__).resolve().parents[2] / "scripts/check_main_hub.sh"
with tempfile.TemporaryDirectory(prefix="main-hub-guard-") as directory:
    fixture = Path(directory) / "nmcli"
    fixture.write_text('#!/bin/sh\ncase "$*" in *"--rescan no"*) ;; *) exit 9;; esac\nprintf "%s\\n" "$STUB_NMCLI_OUTPUT"\n', encoding="utf-8")
    fixture.chmod(0o755)
    env = dict(os.environ, PATH=directory + os.pathsep + os.environ["PATH"])
    for output, expected in [("*:DA:D8:E5:CD:3D:2A", 0), ("*:62:D8:E5:BE:EA:F1", 1),
                             ("", 1), (":DA:D8:E5:CD:3D:2A", 1),
                             ("*:DA:D8:E5:CD:3D:2A\n*:DA:D8:E5:CD:3D:2A", 1)]:
        env["STUB_NMCLI_OUTPUT"] = output
        result = subprocess.run(["bash", str(guard), "wlan0", "da:d8:e5:cd:3d:2a"], env=env, capture_output=True)
        assert result.returncode == expected, (output, result.stdout, result.stderr)
    for args in ([], ["--bad", "da:d8:e5:cd:3d:2a"], ["wlan0", "bogus"]):
        assert subprocess.run(["bash", str(guard), *args], env=env, capture_output=True).returncode == 2
print("8 main-hub guard checks passed; no network or motor action")

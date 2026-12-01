"""Offline synthetic-fixture contract; no native sensor or hardware endpoints."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile


def main():
    executable = str(Path(sys.argv[1]).resolve())
    checks = 0

    def run(*args, accepted=False):
        nonlocal checks
        result = subprocess.run([executable, *map(str, args)], capture_output=True,
                                text=True, timeout=45)
        checks += 1
        assert (result.returncode == 0) == accepted, (args, result.stdout, result.stderr)
        return json.loads(result.stdout) if accepted else None

    with tempfile.TemporaryDirectory(prefix="hexapod-managed-replay-") as directory:
        fixture = Path(directory) / "fixture.json"
        original = run("--steps", 8, "--seed", 19401, "--checkpoint-every", 7,
                       "--write-fixture", fixture, accepted=True)
        replay = run("--fixture", fixture, "--checkpoint-every", 4,
                     "--burst-frames", 1, accepted=True)
        assert original["fixture_fingerprint_fnv1a64"] == replay["fixture_fingerprint_fnv1a64"]
        for result in (original, replay):
            assert result["events_admitted"] == result["events_forwarded"] == 24
            assert result["model_and_anchor_exact"] and result["server_loopback_telemetry"]
            assert result["no_hardware_initialization"] and result["ingress_lost"] == 0
            assert not result["qualified"] and not result["deadline_qualified"]
        saved = fixture.read_bytes()
        run("--write-fixture", fixture)
        assert fixture.read_bytes() == saved
        link = Path(directory) / "existing-symlink.json"
        link.symlink_to(fixture)
        run("--write-fixture", link)
        assert fixture.read_bytes() == saved
        for args in (("--steps", "0"), ("--steps", "257"), ("--seed", "-1"),
                     ("--seed", "1.1"), ("--seed", "18446744073709551616"),
                     ("--checkpoint-every", "0"), ("--checkpoint-every", "64"),
                     ("--burst-frames", "5"), ("--steps", "8", "--steps", "8"),
                     ("--fixture", fixture, "--steps", "8"),
                     ("--fixture", fixture, "--seed", "19401"),
                     ("--device", "/dev/does-not-exist"), ("--host", "127.0.0.1"),
                     ("--serial-device", "/dev/does-not-exist"), ("--fixture",)):
            run(*args)
        data = json.loads(saved)
        invalid = Path(directory) / "invalid.json"
        mutations = []
        for key, value in (("schema_version", 2), ("source", "live"), ("steps", 0),
                           ("seed", -1), ("seed", 19401.0), ("unexpected", True)):
            changed = json.loads(saved)
            changed[key] = value
            mutations.append(json.dumps(changed))
        changed = json.loads(saved)
        del changed["frames"]
        mutations.append(json.dumps(changed))
        changed = json.loads(saved)
        changed["frames"][0]["raw_flow"][0] += 0.1
        mutations.append(json.dumps(changed))
        changed = json.loads(saved)
        changed["frames"][0]["end_us"] += 1
        mutations.append(json.dumps(changed))
        changed = json.loads(saved)
        changed["frames"][0]["sequence"] = 1.0
        mutations.append(json.dumps(changed))
        changed = json.loads(saved)
        changed["schema_version"] = 1.0
        mutations.append(json.dumps(changed))
        changed = json.loads(saved)
        changed["frames"].reverse()
        mutations.append(json.dumps(changed))
        text = saved.decode()
        mutations += [text[:-2], text + "{}", text.replace('"seed": 19401',
                      '"seed": 19401, "seed": 19401', 1),
                      text.replace('"sequence": 1', '"sequence": 1, "sequence": 1', 1),
                      json.dumps(data).replace('"roll":', '"roll": NaN, "old_roll":', 1),
                      " " * (4 * 1024 * 1024 + 1), "", "[" * 20 + "0" + "]" * 20]
        for mutation in mutations:
            invalid.write_text(mutation)
            run("--fixture", invalid)
        assert fixture.read_bytes() == saved
    print(json.dumps({"case": "managed_fusion_fixture_contract", "checks": checks,
                      "hardware_opened": False, "qualified": False}))


if __name__ == "__main__":
    main()

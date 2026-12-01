"""Shared configuration workflow on pseudo-terminals only; no physical device."""
import json
from pathlib import Path
import subprocess
import sys
import unittest
import test_yahboom_rate_trial as rate_tests

CONFIG, RATE, REPLAY = sys.argv[1:4]
del sys.argv[1:4]
sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
from yahboom_imu import encode_algorithm, encode_report_rate, VERSION_QUERY
from analyze_yahboom_rate_trial import firmware_replies


class Configuration(unittest.TestCase):
    def cli(self, args, ok=True, binary=CONFIG):
        result = subprocess.run([binary] + args, capture_output=True, text=True, timeout=3)
        self.assertEqual(result.returncode == 0, ok, (args, result.stdout, result.stderr))
        return result

    def test_previews_capabilities_and_single_operation(self):
        for args in ([], ["--capabilities"]):
            data = json.loads(self.cli(args).stdout)
            self.assertFalse(data["hardware_opened"])
            self.assertFalse(data["transmits"])
            self.assertIn("reset", data["excluded"])
        for algorithm in (6, 9):
            data = json.loads(self.cli(["--algorithm", str(algorithm)]).stdout)
            self.assertEqual(data["command_hex"], encode_algorithm(algorithm).hex())
            self.assertEqual(data["module_requirement"], "9_or_10_axis_module")
            self.assertFalse(data["acknowledgement_available"])
        for rate in range(10, 101):
            data = json.loads(self.cli(["--report-rate-hz", str(rate)]).stdout)
            self.assertEqual(data["command_hex"], encode_report_rate(rate).hex())
        data = json.loads(self.cli(["--query-firmware"]).stdout)
        self.assertEqual(data["command_hex"], VERSION_QUERY.hex())
        self.assertEqual(data["reply_kind"], 1)
        for args in (["--algorithm", "10"], ["--algorithm", "6.0"], ["--algorithm", "nan"],
                     ["--algorithm", "6", "--report-rate-hz", "100"], ["--algorithm", "6", "--algorithm", "9"],
                     ["--capabilities", "--algorithm", "6"], ["--capabilities", "--execute"],
                     ["--query-firmware", "--algorithm", "6"], ["--query-firmware", "--confirm-setting-change"],
                     ["--report-rate-hz", "100", "--confirm-heading-impact"]):
            self.cli(args, False)
        for flag in ("--reset", "--calibrate", "--clear", "--temperature", "--baud", "--range", "--scale", "--raw-command"):
            self.cli([flag, "1"], False)
        self.cli(["--algorithm", "6"], False, binary=RATE)
        self.cli(["--confirm-setting-change"], False, binary=RATE)
        self.cli(["--query-firmware"], False, binary=RATE)

    def test_confirmation_fences_precede_device_access(self):
        base = ["--execute", "--algorithm", "6", "--serial-device", "/dev/THIS_MUST_NOT_BE_OPENED",
                "--capture-file", "/MUST_NOT_BE_CREATED", "--report-file", "/MUST_NOT_BE_CREATED_EITHER"]
        for flags in ([], ["--confirm-setting-change"], ["--confirm-setting-change", "--confirm-9-or-10-axis"],
                      ["--confirm-setting-change", "--confirm-heading-impact"]):
            result = self.cli(base + flags, False)
            self.assertIn("require", result.stderr)

    def test_shared_rate_trial_and_existing_evidence_fences(self):
        trial = rate_tests.Trial()
        for mode in ("change", "fragment", "post-invalid", "missing", "corrupt"):
            trial.emulate(mode, binary=CONFIG, replay=REPLAY, configuration=True)
        trial.emulate(binary=CONFIG, replay=REPLAY, configuration=True, locked=True)

    def test_modes_remain_requested_not_inferred(self):
        trial = rate_tests.Trial()
        for algorithm in (6, 9):
            for mode in ("unchanged", "diagnostic"):
                trial.emulate(mode, binary=CONFIG, replay=REPLAY, configuration=True, algorithm=algorithm)
        trial.emulate("unchanged", binary=CONFIG, replay=REPLAY, configuration=True, algorithm=6, interrupted=True)
        trial.emulate("unchanged", binary=CONFIG, replay=REPLAY, configuration=True, algorithm=9, disconnect=True)
        trial.emulate("no-barometer", binary=CONFIG, replay=REPLAY, configuration=True, algorithm=6)

    def test_firmware_queries_and_missing_conflicting_stale_replies(self):
        trial = rate_tests.Trial()
        for mode in ("firmware-valid", "firmware-fragment", "firmware-missing", "firmware-stale", "firmware-conflict",
                     "firmware-bad-checksum", "firmware-wrong-reply", "firmware-short", "no-barometer"):
            with self.subTest(mode=mode):
                trial.emulate(mode, binary=CONFIG, replay=REPLAY, configuration=True, query=True)
        trial.emulate("firmware-valid", binary=CONFIG, replay=REPLAY, configuration=True, query=True, interrupted=True)
        trial.emulate("firmware-valid", binary=CONFIG, replay=REPLAY, configuration=True, query=True, disconnect=True)

    def test_reply_started_before_query_does_not_become_new_evidence(self):
        version = rate_tests.frame(1, b"\x01\x00\x00")
        result = firmware_replies([(10, version[:5]), (30, version[5:])], 20)
        self.assertEqual(result["count"], 0)
        self.assertIsNone(result["version"])


if __name__ == "__main__":
    unittest.main()

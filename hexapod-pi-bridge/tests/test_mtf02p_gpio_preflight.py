import contextlib
import io
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock


sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))
import check_mtf02p_gpio_uart0 as preflight
import read_mtf02p_linux as reader


def runner(argv, **_kwargs):
    if argv == ["pinctrl", "get", "14"]:
        return subprocess.CompletedProcess(argv, 0, "14: a4 pn | hi // GPIO14 = TXD0\n", "")
    if argv == ["pinctrl", "get", "15"]:
        return subprocess.CompletedProcess(argv, 0, "15: a4 pn | hi // GPIO15 = RXD0\n", "")
    if argv[:2] == ["systemctl", "is-active"] and argv[2] in (
            "serial-getty@ttyAMA0.service", "serial-getty@serial0.service",
            "getty@ttyAMA0.service"):
        return subprocess.CompletedProcess(argv, 3, "inactive\n", "")
    raise AssertionError(f"unexpected read-only command: {argv}")


class PreflightTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        root = Path(self.temporary.name)
        self.model = root / "model"
        self.cmdline = root / "cmdline"
        self.tty = root / "ttyAMA0"
        self.model.write_bytes(b"Raspberry Pi 5 Model B Rev 1.0\0")
        self.cmdline.write_text("console=tty1 root=/dev/mmcblk0p2\n")
        self.tty.symlink_to("/dev/null")

    def inspect(self, *, runner_override=runner):
        return preflight.inspect(model_path=self.model, cmdline_path=self.cmdline,
                                 tty_path=self.tty, runner=runner_override)

    def test_good_running_configuration_is_only_open_ready(self):
        report = self.inspect()
        self.assertTrue(report["ready_to_open_tty"])
        self.assertFalse(report["electrical_level_verified"])
        self.assertFalse(report["sensor_protocol_verified"])
        self.assertFalse(report["control_qualified"])
        self.assertEqual([item["name"] for item in report["checks"]],
                         ["pi5_model", "gpio14_mux", "gpio15_mux", "uart0_tty",
                          "no_uart0_kernel_console", "no_uart0_getty"])

    def test_each_misconfiguration_fails_closed(self):
        cases = [
            ("model", lambda: self.model.write_text("Raspberry Pi 4 Model B")),
            ("kernel_console", lambda: self.cmdline.write_text("console=serial0,115200 root=x")),
            ("missing_tty", lambda: self.tty.unlink()),
        ]
        for name, mutate in cases:
            with self.subTest(name=name):
                mutate()
                self.assertFalse(self.inspect()["ready_to_open_tty"])
                self.model.write_bytes(b"Raspberry Pi 5 Model B Rev 1.0\0")
                self.cmdline.write_text("console=tty1 root=/dev/mmcblk0p2\n")
                if not self.tty.exists():
                    self.tty.symlink_to("/dev/null")

        def wrong_pin(argv, **kwargs):
            if argv == ["pinctrl", "get", "15"]:
                return subprocess.CompletedProcess(argv, 0, "15: ip pn | lo // GPIO15 = INPUT\n", "")
            return runner(argv, **kwargs)

        self.assertFalse(self.inspect(runner_override=wrong_pin)["ready_to_open_tty"])

        def active_getty(argv, **kwargs):
            if argv[0] == "systemctl":
                return subprocess.CompletedProcess(argv, 0, "active\n", "")
            return runner(argv, **kwargs)

        self.assertFalse(self.inspect(runner_override=active_getty)["ready_to_open_tty"])

        def missing_pinctrl(argv, **kwargs):
            if argv[0] == "pinctrl":
                raise FileNotFoundError("pinctrl unavailable")
            return runner(argv, **kwargs)

        self.assertFalse(self.inspect(runner_override=missing_pinctrl)["ready_to_open_tty"])

    def test_gpio_mode_never_uses_generic_tty_override(self):
        options = reader.options(["--pi5-gpio-uart0", "--duration-s", "1"])
        self.assertEqual(options.serial_device, "/dev/ttyAMA0")
        self.assertTrue(options.pi5_gpio_uart0)
        for arguments in (["--pi5-gpio-uart0", "--allow-unstable-device"],
                          ["--pi5-gpio-uart0", "--serial-device", "/dev/ttyAMA0"]):
            with self.subTest(arguments=arguments), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    reader.options(arguments)

    def test_failed_preflight_never_starts_reader(self):
        with mock.patch.object(reader, "inspect_pi5_gpio_uart0",
                               return_value={"ready_to_open_tty": False}), \
             mock.patch.object(reader, "run", side_effect=AssertionError("opened reader")), \
             contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(reader.main(["--pi5-gpio-uart0"]), 2)


if __name__ == "__main__":
    unittest.main()

"""Clock-bench arithmetic/precision checks; no network or hardware access."""
import importlib.util
from pathlib import Path
import time
import unittest

spec = importlib.util.spec_from_file_location('clock_pair', Path(__file__).resolve().parents[1]/'tools'/'measure_clock_pair.py')
clock = importlib.util.module_from_spec(spec)
spec.loader.exec_module(clock)


class ClockPairTests(unittest.TestCase):
    def test_filetime_epoch(self):
        self.assertEqual(clock.filetime_to_unix_ns(116444736000000000), 0)
        self.assertEqual(clock.filetime_to_unix_ns(116444736000000001), 100)

    def test_offset_interval(self):
        self.assertEqual(clock.offset_interval(100, 112, 114, 108), (6, 12, 8))

    def test_coarse_identical_endpoints_rejected(self):
        with self.assertRaises(RuntimeError):
            clock.offset_interval(100, 112, 114, 100)

    def test_host_clock_backwards(self):
        with self.assertRaises(RuntimeError):
            clock.offset_interval(100, 112, 114, 99)

    def test_peer_clock_backwards(self):
        with self.assertRaises(RuntimeError):
            clock.offset_interval(100, 112, 111, 120)

    def test_summary_envelope_and_best(self):
        result = clock.summarize([(6_000_000, 12_000_000, 8_000_000), (7_000_000, 10_000_000, 4_000_000)])
        self.assertEqual(result['pi_minus_host_best_lower_ms'], 7)
        self.assertEqual(result['pi_minus_host_observed_envelope_lower_ms'], 6)
        self.assertEqual(result['pi_minus_host_observed_envelope_upper_ms'], 12)
        self.assertTrue(result['all_samples_consistent_with_constant_offset'])
        self.assertEqual(result['pi_minus_host_common_lower_ms'], 7)
        self.assertEqual(result['pi_minus_host_common_upper_ms'], 10)
        self.assertFalse(result['qualifies_future_clock_drift_or_control'])

    def test_changing_offset_not_hidden(self):
        result = clock.summarize([(1, 2, 1), (4, 5, 1)])
        self.assertFalse(result['all_samples_consistent_with_constant_offset'])
        self.assertIsNone(result['pi_minus_host_common_lower_ms'])
        self.assertIsNone(result['pi_minus_host_common_upper_ms'])

    def test_clock_reads_current_time(self):
        self.assertLess(abs(clock.wall_ns()-time.time_ns()), 100_000_000)

    @unittest.skipUnless(clock.sys.platform == 'win32', 'native Windows precision check')
    def test_precise_windows_clock_not_frozen_15ms(self):
        self.assertEqual(clock.WALL_CLOCK, 'GetSystemTimePreciseAsFileTime')
        self.assertGreater(len({clock.wall_ns() for _ in range(1000)}), 1)


if __name__ == '__main__':
    unittest.main()

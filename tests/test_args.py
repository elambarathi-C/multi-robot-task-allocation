import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "mrta_ros"))

from mrta_ros._args import parse_run_args  # noqa: E402


class ParseRunArgsTests(unittest.TestCase):
    def test_valid_strings_from_launch_are_converted(self):
        self.assertEqual(parse_run_args("10", "utility", "1.0", "TRUE"), (10, "utility", 1.0, "true"))
        self.assertEqual(parse_run_args(100, "nearest", 0.5), (100, "nearest", 0.5, "true"))

    def test_bad_seed_raises(self):
        for bad in ("ten", "", None, "1.5"):
            with self.assertRaisesRegex(ValueError, "seed"):
                parse_run_args(bad, "utility", "1.0")

    def test_unknown_policy_raises_and_lists_choices(self):
        with self.assertRaisesRegex(ValueError, "nearest.*priority.*utility"):
            parse_run_args("10", "random", "1.0")

    def test_tick_sec_must_be_positive_and_finite(self):
        for bad in ("0", "-1", "abc", "nan", "inf", None):
            with self.assertRaisesRegex(ValueError, "tick_sec"):
                parse_run_args("10", "utility", bad)

    def test_gui_must_be_true_or_false(self):
        with self.assertRaisesRegex(ValueError, "gui"):
            parse_run_args("10", "utility", "1.0", "maybe")


if __name__ == "__main__":
    unittest.main()

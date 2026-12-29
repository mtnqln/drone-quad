"""Contract checks for the historical-only Crash study."""

import csv
import subprocess
import unittest

import replay


class InstrumentationTests(unittest.TestCase):
    def source(self, kernel):
        return subprocess.check_output(
            ["git", "show", f"{replay.REVISION}:software/{kernel}/src/safety.rs"],
            text=True,
        )

    def test_base_sites_are_distinct_and_keep_native_order(self):
        for kernel, expected in {
            "vol": ["spin_impact", "roll_tumble", "pitch_tumble", "yaw", "flip"],
            "fixed": ["spin_impact", "roll_pitch", "flip", "yaw"],
        }.items():
            with self.subTest(kernel=kernel):
                original = self.source(kernel)
                instrumented = replay.instrument(original, kernel, braking=False)
                self.assertEqual(replay.site_hooks(instrumented), expected)
                cut = replay.CRASH_RETURN[kernel]
                self.assertEqual(instrumented.count(cut), original.count(cut))
        self.assertIn('["roll_tumble", "pitch_tumble"][i]', instrumented)

    def test_missing_and_duplicate_sites_fail_closed(self):
        for kernel, cut in replay.CRASH_RETURN.items():
            original = self.source(kernel)
            for substitute in ("return None;", f"{cut}\n{cut}"):
                with self.subTest(kernel=kernel, substitute=substitute):
                    with self.assertRaises(ValueError):
                        replay.instrument(original.replace(cut, substitute, 1), kernel, False)

    def test_unique_anchor_rejects_missing_or_ambiguous_context(self):
        self.assertEqual(replay.replace_once("prefix A suffix", "A", "B"), "prefix B suffix")
        for text in ("", "A A"):
            with self.assertRaises(ValueError):
                replay.replace_once(text, "A", "B")


class ReplayTests(unittest.TestCase):
    def test_all_archived_groups_and_controls_are_distinct(self):
        cases = replay.load_cases()
        counts = {
            group: sum(case.group == group for case in cases)
            for group in ("final_delay", "rolling_delay", "rolling_slow", "example", "air_control")
        }
        self.assertEqual(counts, dict(
            final_delay=41, rolling_delay=34, rolling_slow=102, example=1, air_control=2
        ))
        self.assertEqual(len({case.key for case in cases}), len(cases))

    def test_reference_cut_uses_only_available_native_window(self):
        frames = [
            dict(tick=50, idle=False, brake_evaluated=True, dot=2., gates=[False, True, True, False]),
            dict(tick=55, idle=False, brake_evaluated=True, dot=2., gates=[True] * 4),
        ]
        self.assertEqual(replay.braking_at_reference(frames, 55, 53), (25., "hold|peak"))
        self.assertEqual(replay.braking_at_reference(frames, 55, 55), (27.5, "all_passed"))
        self.assertEqual(replay.braking_at_reference(frames, 55, 56), (None, "already_cut"))
        self.assertEqual(replay.braking_at_reference(frames, 55, 49), (None, "outside_trace"))

    def test_csv_is_deterministic_and_keeps_empty_values(self):
        rows = [{"seed": 2, "site": None}, {"seed": 1, "site": "yaw"}]
        a = replay.stable_csv(rows)
        self.assertEqual(a, replay.stable_csv(rows))
        self.assertEqual(
            list(csv.DictReader(a.splitlines())),
            [{"seed": "2", "site": ""}, {"seed": "1", "site": "yaw"}],
        )


if __name__ == "__main__":
    unittest.main()

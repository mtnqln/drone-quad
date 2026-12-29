import math
from dataclasses import replace
from unittest import TestCase

import run


class PairsTest(TestCase):
    def setUp(self):
        self.row = run.Row(
            "grand-drone", 1000, "vol", "gust", 0, 153, "B",
            angle=2.0, samples=4000,
        )
        self.expected = {self.row.key}
        self.modes = ("B", "A", "original")
        self.records = [replace(self.row, mode=mode) for mode in self.modes]

    def pair(self, rows):
        return run.pair(rows, self.expected, self.modes)

    def test_complete_pairs_keep_failed_flight(self):
        failed = replace(self.records[1], crashed=1, fell=1, stopped=1, stop_us=400000, samples=0, angle=90)
        pairs = self.pair([self.row, failed, self.records[2]])
        self.assertEqual(pairs[self.row.key]["A"], failed)

    def test_missing_duplicate_unexpected_seed_and_modified_baseline(self):
        for bad in (
            self.records[:-1],
            self.records + [self.row],
            [*self.records[:-1], replace(self.records[-1], mode="extra")],
            [*self.records[:-1], replace(self.records[-1], seed=154)],
            [*self.records[:-1], replace(self.records[-1], max_dm=0.1)],
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.pair(bad)

    def test_invalid_values_and_no_score_sentinel(self):
        for changes in (dict(angle=math.nan), dict(angle=math.inf), dict(angle=-1),
                        dict(fell=2), dict(samples=0), dict(samples=4001),
                        dict(clicks=-1), dict(roll=61)):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.pair([self.row, replace(self.records[1], **changes), self.records[2]])

    def test_live_trim_is_disabled_throughout_real_descent(self):
        profiles = [p for p in run.PROFILES if p.startswith("live_")]
        for group in ("descent_real", "gust"):
            baseline = replace(self.row, group=group)
            calibrated = replace(baseline, mode="A", angle=1.5)
            arms = {r.mode: r for r in (baseline, calibrated)}
            for profile in profiles:
                for mode, control in ((f"T_{profile}", baseline), (f"AT_{profile}", calibrated)):
                    arms[mode] = replace(control, mode=mode)
            run.check_live_descent(arms)
            arms["AT_live_nominal"] = replace(arms["AT_live_nominal"], clicks=1)
            if group == "descent_real":
                with self.assertRaisesRegex(ValueError, "live trim changed real descent"):
                    run.check_live_descent(arms)
            else:
                run.check_live_descent(arms)


class StatisticsTest(TestCase):
    def test_signed_and_unbounded_recovery(self):
        self.assertEqual(run.effects(4, 3, 5, 4), (-100.0, 20.0))
        self.assertEqual(run.effects(4, 3, 2, 3), (200.0, -50.0))
        self.assertEqual(run.effects(4, 4, 2, 1), (None, 50.0))
        self.assertEqual(run.effects(4, 3, 0, 1), (400.0, None))
        self.assertEqual(run.effects(3, 4, 2, 1), (-100.0, 50.0))

    def test_bootstrap_ratios_are_of_paired_means(self):
        draws = ((0, 0), (0, 1), (1, 0), (1, 1))
        values = [(4, 2, 3, 2), (7, 3, 5, 4)]
        point, lo, hi = run.bootstrap(values, draws)
        self.assertEqual(point, (50.0, 25.0))
        self.assertEqual((lo[0], hi[0]), (50.0, 50.0))
        self.assertAlmostEqual(lo[1], 20.0)
        self.assertAlmostEqual(hi[1], 100 / 3)
        _, lo, hi = run.bootstrap([(4, 4, 3, 2), (7, 3, 5, 4)], draws)
        self.assertIsNone(lo[0])
        self.assertIsNone(hi[0])
        self.assertAlmostEqual(lo[1], 20.0)

    def test_seed_spread_uses_signed_paired_degree_differences(self):
        indices = [(4, 2, 5, 3), (6, 3, 5, 5), (10, 4, 6, 7)]
        expected = (-0.8, 1, 3.7, -0.9, 0, 1.8)
        for actual, expected_cut in zip(run.seed_spread(indices), expected, strict=True):
            self.assertAlmostEqual(actual, expected_cut)

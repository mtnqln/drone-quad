"""Known-answer and rejection tests for the isolated simulator study."""
import unittest

from run import (
    BASELINE, MODES, Row, correction, gain, matches_baseline, moments,
    pair, thresholds,
)


def row(mode=BASELINE, index=0, **changes):
    values = dict(
        drone="grand-drone", hz=1000, kernel="vol", group="gust", index=index,
        seed=index + 10, mode=mode, samples=2, e2=25.0, c2=25.0, cross=-25.0,
        angle=0.0, halfway=100.0, overshoot=1.0, wobble=0.1, activity=0.2,
        crashed=0, fell=0, stopped=0, impacted=0, shake=0, corrected=0,
        clipped=0, lag_us=0, quant_rad=0.0, correction_rad=0.0,
    )
    return Row(**(values | changes))


class ApproachTests(unittest.TestCase):
    def test_exact_cancellation(self):
        self.assertEqual(moments(row()), (5.0, 5.0, 0.0))
        self.assertEqual(moments(row(cross=25.0, angle=10.0)), (5.0, 5.0, 10.0))

    def test_zero_denominators(self):
        self.assertIsNone(gain(0.0, 0.0))
        self.assertIsNone(gain(0.0, 1.0))
        self.assertEqual(moments(row(samples=0, e2=0, c2=0, cross=0, angle=90)),
                         (None, None, None))

    def test_inconsistent_moments_and_score(self):
        for bad in (row(cross=-26), row(angle=1e-6), row(e2=-1), row(samples=-1)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                moments(bad)

    def test_missing_duplicate_unexpected_pairs(self):
        expected = {row().key, row(index=1).key}
        good = [row(mode, i) for mode in MODES for i in range(2)]
        self.assertEqual(len(pair(good, expected, MODES)), 2)
        for bad in (good[:-1], [*good, good[0]],
                    [*good[:-1], row(mode=MODES[-1], index=2)],
                    [*good[:-1], row(mode=MODES[-1], index=1, seed=99)]):
            with self.subTest(bad=bad[-1]), self.assertRaises(ValueError):
                pair(bad, expected, MODES)

    def test_nonfinite_cannot_pass(self):
        for bad in (row(angle=float("nan")), row(cross=float("inf")),
                    row(overshoot=float("inf")), row(quant_rad=float("nan"))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                pair([bad], {bad.key}, (BASELINE,))

    def test_inclusive_thresholds(self):
        self.assertEqual(thresholds(100, 100, 100, 2),
                         dict(primary=90, angle=102, half=101, individual=115,
                              over_points=3, over_relative=2.1, weak=70))
        self.assertEqual(gain(4.0, 3.0), 25.0)

    def test_baseline_parity_uses_full_row(self):
        original = row("original")
        self.assertTrue(matches_baseline(original, row()))
        self.assertFalse(matches_baseline(original, row(angle=1e-9)))
        self.assertFalse(matches_baseline(original, row(activity=0.21)))
        self.assertFalse(matches_baseline(original, row(stopped=1)))

    def test_oracle_injects_estimate_minus_truth(self):
        command, estimate, truth = 0.1, 0.04, -0.02
        corrected = correction(command, estimate, truth)
        self.assertAlmostEqual(corrected - estimate, command - truth)
        self.assertEqual(correction(0.6, 0.3, 0), 0.65)
        self.assertEqual(correction(-0.6, -0.3, 0), -0.65)


if __name__ == "__main__":
    unittest.main()

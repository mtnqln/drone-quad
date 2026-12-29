import unittest

from replay import powered_prefix, replace_once, strict_pairs


class ReplayTests(unittest.TestCase):
    def test_strict_cut_and_guard_boundaries(self):
        tipped = [True, False, True, True, True]
        self.assertEqual(powered_prefix(tipped, cut=2), 1)
        self.assertEqual(powered_prefix(tipped, cut=4, guard=3), 2)
        self.assertEqual(powered_prefix(tipped, end=2), 1)
        self.assertEqual(powered_prefix(tipped, cut=0), 0)

    def test_delay_cannot_improve_common_prefix(self):
        tipped = [True, False, True, True]
        for end in range(len(tipped) + 1):
            for guard in (None, 0, 2, 4):
                counts = [powered_prefix(tipped, cut=cut, guard=guard, end=end)
                          for cut in range(5)]
                self.assertEqual(counts, sorted(counts))

    def test_pairing_refuses_duplicates_and_missing_rows(self):
        row = {"seed": "1", "int": "0"}
        for left, right in (([row, row], [row]), ([row], []), ([], [row])):
            with self.assertRaises(ValueError):
                list(strict_pairs(left, right))
        self.assertEqual(list(strict_pairs([row], [row])), [(row, row)])

    def test_hooks_must_match_exactly_once(self):
        self.assertEqual(replace_once("abc", "b", "B"), "aBc")
        for text in ("ac", "abbc"):
            with self.assertRaises(ValueError):
                replace_once(text, "b", "B")


class DiagnosticTests(unittest.TestCase):
    def test_strict_holdout_keeps_tied_faults(self):
        from discriminate import evaluate, fit
        healthy = [("h", {}, (1.,)), ("h", {}, (2.,)), ("h", {}, (3.,))]
        faults = [("f", {"scenario": "inversion"}, (3.,)), ("f", {}, (4.,))]
        rule, count = fit(healthy, faults)
        self.assertEqual((rule, count), ((0, 1, 3.), 2))
        summary = evaluate(healthy, faults, rule)
        self.assertEqual(summary["fault_release"], 0)
        self.assertEqual(summary["healthy_keep_cut"], 1)
        holdout = [("f", {"scenario": "back"}, (2.,))]
        self.assertEqual(evaluate(healthy, holdout, rule)["fault_release"], 1)

    def test_test9_uses_strict_twenty_ms_and_only_ground_baseline(self):
        from summarize import audit
        common = dict(ground="0", legacy="0", wrong="0", over="-1", ms="0",
                      at_horizon_ms="0", guard="-1", stop="-1")
        exact = dict(common, ms="20")
        late = dict(common, ms="20.5")
        air = dict(common, stop="1")
        observed = audit([(common, exact), (common, late), (air, late)])
        self.assertEqual(observed["flights_over_20ms"], 1)
        self.assertEqual(observed["worst_extra_ms"], 20.5)

import unittest
from study import split


class Decomposition(unittest.TestCase):
    def test_components(self):
        # C and E can cancel completely.
        self.assertEqual(split([4, 9, 1, -6]), (2, 3, 1, -6))
        self.assertEqual(split([0, 0, 0, 0]), (0, 0, 0, 0))
        with self.assertRaises(ValueError):
            split([1, 1, 9, 0])


class Limits(unittest.TestCase):
    def test_exact_limits(self):
        from judge import passes, on_time
        self.assertTrue(passes(100, 102, 'angle'))
        self.assertFalse(passes(100, 102.001, 'angle'))
        self.assertTrue(passes(100, 101, 'half'))
        self.assertFalse(passes(100, 101.001, 'half'))
        self.assertTrue(passes(0, 1, 'over'))
        self.assertFalse(passes(10, 11.001, 'over'))
        self.assertTrue(passes(100, 85, 'load'))
        self.assertFalse(passes(100, 85.001, 'load'))
        self.assertTrue(on_time(-1, -1))
        self.assertTrue(on_time(-1, 200))
        self.assertFalse(on_time(200, -1))
        self.assertFalse(on_time(200, 201))
        self.assertTrue(on_time(200, 200))

    def test_missing_and_duplicate(self):
        from judge import pairs
        with self.assertRaises(ValueError):
            pairs([], [], 1)
        with self.assertRaises(ValueError):
            pairs([('a',1),('a',2)], [('a',2),('b',1)], 2)
        with self.assertRaises(ValueError):
            pairs([('a',1)], [('b',1)], 1)

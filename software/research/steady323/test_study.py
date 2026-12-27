import unittest
from study import split


class Decomposition(unittest.TestCase):
    def test_components(self):
        # C and E can cancel completely.
        self.assertEqual(split([4, 9, 1, -6]), (2, 3, 1, -6))
        self.assertEqual(split([0, 0, 0, 0]), (0, 0, 0, 0))
        with self.assertRaises(ValueError):
            split([1, 1, 9, 0])

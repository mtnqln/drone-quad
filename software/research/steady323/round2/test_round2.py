import unittest
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import judge


class RoundTwo(unittest.TestCase):
    def test_primary(self):
        self.assertEqual(judge.PRIMARY, ('gust', 'descent_real'))
        self.assertTrue(judge.passes(100, 90, 'primary'))
        self.assertFalse(judge.passes(100, 90.01, 'primary'))
        self.assertFalse(judge.passes(100, 90, 'load'))


if __name__ == '__main__':
    unittest.main()

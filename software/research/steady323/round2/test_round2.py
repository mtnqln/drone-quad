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

    def test_retired_final(self):
        import run
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        with TemporaryDirectory(dir=run.HERE) as tmp:
            root = Path(tmp)
            with patch.object(run, 'HERE', root), patch.object(run.study, 'OUT', root), \
                    patch.object(run.study, 'flights') as fly:
                (root / f'F-{run.FINAL}').mkdir()
                with self.assertRaises(FileExistsError):
                    run.final()
                fly.assert_not_called()


if __name__ == '__main__':
    unittest.main()

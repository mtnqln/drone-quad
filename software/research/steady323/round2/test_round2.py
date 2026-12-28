import gzip
import sys
import unittest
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


class ArchivedStops(unittest.TestCase):
    """Match both clocks by seed, including across interrupted batches."""

    def stop_times(self, name):
        folder = Path(__file__).resolve().parent
        ramps = ('0', '1500', '3000', '5000')
        faults = ('wrong_prop', 'missing_prop', 'reversed', 'snag', 'pinned', 'healthy')
        cases = [(case, ramp) for case in faults for ramp in ramps]
        cases += [(case, '0') for case in ('lost_prop', 'loss_1s', 'loss_2s', 'landing')]
        cases += [('board_180', ramp) for ramp in ramps]
        cells = [(hz, d) for d in ('grand-drone', 'petit-drone') for hz in ('1000', '2000')]
        absolute = {}
        with gzip.open(folder / f'{name}-timing.gz', 'rt') as f:
            for line in f:
                if line.startswith('peak '):
                    continue
                cell, case, seed, kernel, us = line.split()
                self.assertIn(int(case), range(14, 46))
                key = (*cells[int(cell)], *cases[int(case) - 14], kernel, seed)
                self.assertNotIn(key, absolute)
                absolute[key] = int(us)
        relative = {}
        with gzip.open(folder / f'{name}-faults.gz', 'rt') as f:
            next(f)
            for line in f:
                *fields, us = line.split()
                key = tuple(fields)
                self.assertNotIn(key, relative)
                self.assertIn(key[:2], cells)
                self.assertIn(key[2:4], cases)
                self.assertIn(key[4], ('vol', 'fixed'))
                self.assertIn(int(key[-1]), range(2053000, 2053200))
                relative[key] = int(us)
        self.assertEqual(len(relative), 51200)
        self.assertEqual(absolute.keys(), {k for k, us in relative.items() if us >= 0})
        return {k: (absolute[k], relative[k]) for k in absolute}

    def test_paired_stop_times(self):
        old, new = map(self.stop_times, ('old', 'F'))
        self.assertEqual(len(old), 21588)
        self.assertEqual(old.keys(), new.keys())
        changes = []
        for key, (cut, delay) in old.items():
            now, after = new[key]
            self.assertEqual(now - cut, after - delay)
            if cut != now:
                self.assertEqual(key[1:4], ('grand-drone', 'board_180', '1500'))
                changes.append(now - cut)
        self.assertEqual(len(changes), 52)
        self.assertEqual(sum(dt > 0 for dt in changes), 16)
        self.assertEqual(max(changes), 10000)


if __name__ == '__main__':
    unittest.main()

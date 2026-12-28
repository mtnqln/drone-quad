"""Cross-check raw stop identities independently of the aggregate verdict."""
import csv
import gzip
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import run


class Archive(unittest.TestCase):
    def test_retirement(self):
        with TemporaryDirectory(dir=run.study.OUT) as tmp:
            root = Path(tmp)
            with patch.object(run, 'HERE', root), patch.object(run.study, 'OUT', root), \
                    patch.object(run.study, 'flights') as fly:
                (root / 'I-2150000').mkdir()
                with self.assertRaises(FileExistsError):
                    run.final()
                fly.assert_not_called()

    def clocks(self, version):
        cells = list(product(('grand-drone', 'petit-drone'), ('1000', '2000')))
        kernels = ('vol', 'fixed')
        ramps = ('0', '1500', '3000', '5000')
        faults = ('wrong_prop', 'missing_prop', 'reversed', 'snag', 'pinned', 'healthy')
        cases = list(product(faults, ramps))
        cases.extend(product(('lost_prop', 'loss_1s', 'loss_2s', 'landing'), ('0',)))
        cases.extend(product(('board_180',), ramps))
        seeds = range(2153000, 2153200)
        expected = set(product(range(4), range(14, 46), kernels, seeds))
        relative = {}
        with gzip.open(run.HERE / f'{version}-faults.gz', 'rt') as f:
            next(f)
            for line in f:
                hz, drone, name, ramp, kernel, seed, us = line.split()
                key = (cells.index((drone, hz)), cases.index((name, ramp)) + 14,
                       kernel, int(seed))
                expected.remove(key)
                self.assertGreaterEqual(int(us), -1)
                if int(us) >= 0:
                    relative[key] = int(us)
        self.assertFalse(expected)
        absolute = {}
        peaks = set(product(range(4), range(46), kernels))
        with gzip.open(run.HERE / f'{version}-timing.gz', 'rt') as f:
            for line in f:
                if line.startswith('peak '):
                    _, cell, case, kernel, peak = line.split()
                    peaks.remove((int(cell), int(case), kernel))
                    self.assertTrue(0 <= float(peak) <= 0.01)
                else:
                    cell, case, seed, kernel, us = line.split()
                    key = (int(cell), int(case), kernel, int(seed))
                    self.assertNotIn(key, absolute)
                    absolute[key] = int(us)
                    self.assertGreaterEqual(absolute[key], relative[key])
        self.assertFalse(peaks)
        self.assertEqual(absolute.keys(), relative.keys())
        return {k: (absolute[k], relative[k]) for k in absolute}

    def test_trigger_times_match_for_paired_stops(self):
        old, new = map(self.clocks, run.VERSIONS)
        for key in old.keys() & new.keys():
            self.assertEqual(old[key][0] - old[key][1], new[key][0] - new[key][1], key)

    def test_tracking_pairs(self):
        def keys(version):
            with gzip.open(run.HERE / f'{version}-flights.gz', 'rt') as f:
                for row in csv.DictReader(f, delimiter='\t'):
                    yield tuple(row[k] for k in ('set', 'drone', 'kernel', 'hz', 'group', 'idx'))

        old, new = (list(keys(v)) for v in run.VERSIONS)
        self.assertEqual(old, new)
        self.assertEqual(len(old), 22408)
        self.assertEqual(len(set(old)), len(old))
        self.assertEqual(sum(k[0] == 'margin' for k in old), 8)


if __name__ == '__main__':
    run.study.OUT.mkdir(parents=True, exist_ok=True)
    unittest.main()

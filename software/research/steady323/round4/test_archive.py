"""Independently verify expected final flight identities and both stop clocks."""
import csv
import gzip
from itertools import product
import unittest

import run


def rows(version, item):
    with gzip.open(run.HERE / f'{version}-{item}.gz', 'rt') as stream:
        yield from stream


class Archive(unittest.TestCase):
    def test_scored_grid(self):
        groups = (
            'gust', 'step', 'descent_real', 'knock', 'low_bat', 'weak_motor', 'late_read',
        )
        expected_cells = {
            (drone, hz, kernel)
            for drone, hz, kernel in product(
                ('grand-drone', 'petit-drone'), ('1000', '2000'), ('vol', 'fixed'),
            )
        }
        expected_fleet = set(product(expected_cells, groups, range(200)))
        all_keys = []
        for version in ('old', 'K'):
            entries = list(csv.DictReader(rows(version, 'flights'), delimiter='\t'))
            scored = [e for e in entries if e['set'] != 'margin']
            fleet = {
                ((e['drone'], e['hz'], e['kernel']), e['group'], int(e['idx']))
                for e in scored if e['set'] == 'fleet'
            }
            self.assertEqual(fleet, expected_fleet)
            self.assertEqual(len(entries), 22_408)
            margins = [e for e in entries if e['set'] == 'margin']
            self.assertEqual(len(margins), 8)
            self.assertTrue(all(e['crashed'] == '0' for e in margins))
            keys = [tuple(e[k] for k in ('set', 'drone', 'kernel', 'hz', 'group', 'idx'))
                    for e in entries]
            self.assertEqual(len(set(keys)), len(keys))
            all_keys.append(keys)
        self.assertEqual(*all_keys)

    def cut_grid(self, version):
        cells = list(product(('grand-drone', 'petit-drone'), ('1000', '2000')))
        ramps = ('0', '1500', '3000', '5000')
        faults = ('wrong_prop', 'missing_prop', 'reversed', 'snag', 'pinned', 'healthy')
        cases = list(product(faults, ramps))
        cases.extend(product(('lost_prop', 'loss_1s', 'loss_2s', 'landing'), ('0',)))
        cases.extend(product(('board_180',), ramps))
        expected = set(product(range(4), range(14, 46), ('vol', 'fixed'),
                               range(2253000, 2253200)))
        relative = {}
        entries = rows(version, 'faults')
        next(entries)
        for line in entries:
            hz, drone, name, ramp, kernel, seed, us = line.split()
            key = (cells.index((drone, hz)), cases.index((name, ramp)) + 14, kernel, int(seed))
            expected.remove(key)
            self.assertGreaterEqual(int(us), -1)
            if int(us) >= 0:
                relative[key] = int(us)
        self.assertFalse(expected)

        absolute = {}
        peaks = set(product(range(4), range(46), ('vol', 'fixed')))
        for line in rows(version, 'timing'):
            if line.startswith('peak '):
                _, cell, case, kernel, value = line.split()
                peaks.remove((int(cell), int(case), kernel))
                self.assertGreaterEqual(float(value), 0)
            else:
                cell, case, seed, kernel, time = line.split()
                key = (int(cell), int(case), kernel, int(seed))
                self.assertNotIn(key, absolute)
                absolute[key] = int(time)
                self.assertGreaterEqual(absolute[key], relative[key])
        self.assertFalse(peaks)
        self.assertEqual(absolute.keys(), relative.keys())
        return {key: (t, relative[key]) for key, t in absolute.items()}

    def test_paired_stop_grid(self):
        old, new = map(self.cut_grid, ('old', 'K'))
        self.assertTrue(old)
        self.assertTrue(new)
        # Regression verdict, distinct from validating archive completeness.
        later = {k for k, clocks in old.items()
                 if k not in new or any(y > x for x, y in zip(clocks, new[k]))}
        print(f'{len(old)} old / {len(new)} new cuts, {len(later)} later or missing')


if __name__ == '__main__':
    unittest.main()

"""Run #313 unchanged, then enforce the tighter #323 gates on the same pairs."""
import csv
import gzip
import math
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from statistics import mean
from tempfile import TemporaryDirectory

from study import HERE, OUT

PRIMARY = ('gust', 'descent_real')
LOAD = (*PRIMARY, 'weak_motor')


def passes(old, new, kind):
    limit = dict(angle=old*1.02, half=old*1.01, over=old+1, load=old*0.85, primary=old*0.90)
    return new <= limit[kind]


def on_time(old, new):
    return old == -1 or 0 <= new <= old


def pairs(a, b, count):
    x, y = dict(a), dict(b)
    if len(a) != count or len(b) != count or len(x) != count or x.keys() != y.keys():
        raise ValueError('incomplete or duplicate flights')
    return {key: (val, y[key]) for key, val in x.items()}


def load(path):
    with path.open() as f:
        for row in csv.DictReader(f, delimiter='\t'):
            key = tuple(row[c] for c in ('drone','hz','kernel','group','idx'))
            if row['set'] != 'margin':
                for col in ('angle_err_deg','halfway_ms','overshoot_pct'):
                    if not math.isfinite(float(row[col])):
                        raise ValueError((key, col))
                yield key, row


def table(old, new, n):
    cells = defaultdict(list)
    for key, ab in pairs(list(load(old)), list(load(new)), 14*8*n).items():
        cells[key[:-1]].append(ab)
    assert len(cells) == 14*8
    for key, rows in cells.items():
        assert {int(a['idx']) for a, _ in rows} == set(range(n))
        def avg(col):
            return tuple(mean(float(p[i][col]) for p in rows) for i in (0, 1))
        yield key, avg('angle_err_deg'), avg('halfway_ms'), avg('overshoot_pct'), rows


def faults(path):
    rows = []
    with path.open() as f:
        next(f)
        for line in f:
            *key, us = line.split()
            rows.append((tuple(key), int(us)))
    return rows


def timing(path):
    peaks, stops = {}, {}
    for line in path.read_text().splitlines():
        *key, v = line.split()
        dest = peaks if key[0] == 'peak' else stops
        if tuple(key) in dest:
            raise ValueError(key)
        dest[tuple(key)] = float(v)
    assert len(peaks) == 46*8
    return max(peaks.values()), stops


def judge(a, b, n, base, *, round2=False):
    groups = PRIMARY if round2 else LOAD
    result = subprocess.run([sys.executable, '-B', HERE.parent/'integral_judge.py',
                             a/'flights', b/'flights', a/'faults', b/'faults'], check=False)
    if result.returncode not in (0, 1):
        raise RuntimeError(result)
    failures = ['#313'] if result.returncode else []
    print('drone hz kernel group angle_old angle_new half_old_ms half_new_ms over_old_pct over_new_pct stopped_old stopped_new')
    loads = defaultdict(list)
    for key, angle, half, over, rows in table(a/'flights', b/'flights', n):
        group = key[-1]
        stops = [sum(int(pair[i]['stopped']) for pair in rows) for i in (0,1)]
        print(*key, *(f'{x:.6f}' for x in (*angle,*half,*over)), *stops)
        if not passes(*angle,'angle'):
            failures.append((*key,'angle'))
        if group in groups:
            loads[key[0]].append(angle)
        if group == 'step':
            for field, metric in [('half',half),('over',over)]:
                if not passes(*metric,field):
                    failures.append((*key,field))
        if group in ('gust','step','descent_real','low_bat','late_read','knock','weak_knock') and stops[1]:
            failures.append((*key,'stop'))
    assert len(loads) == 2
    for drone, values in loads.items():
        assert len(values) == len(groups)*4
        old, new = map(mean, zip(*values))
        print('load', drone, old, new, 100*(new/old-1))
        if not passes(old,new,'primary' if round2 else 'load'):
            failures.append((drone,'load'))

    if base not in (1900000, 2000000):
        totals = defaultdict(list)
        count = 32*8*n
        ab = pairs(faults(a/'faults'), faults(b/'faults'), count)
        for key, times in ab.items():
            totals[key[:-1]].append(times)
        assert len(totals) == 32*8
        seeds = {str(base+3000+i) for i in range(n)}
        by_case = defaultdict(list)
        for key, values in totals.items():
            assert len(values) == n and all((*key,i) in ab for i in seeds)
            case = key[2]
            by_case[case].extend(values)
            if case in ('healthy','landing') and any(y >= 0 for x,y in values):
                failures.append((*key,'false stop'))
            if any(not on_time(x,y) for x,y in values):
                failures.append((*key,'miss or delay'))
        for case, values in by_case.items():
            print('stops',case,len(values),*(sum(t>=0 for t in col) for col in zip(*values)),
                  'changed',sum(x!=y for x,y in values))
        (pa, sa), (pb, sb) = (timing(d/'timing') for d in (a,b))
        assert [len(sa),len(sb)] == [sum(t>=0 for t in col) for col in zip(*ab.values())]
        late = [k for k,t in sa.items() if not on_time(t,sb.get(k,-1))]
        print('absolute times missing or later',len(late),'peak integral jumps',pa,pb)
        if late or pb > 0.01:
            failures.append('timing or jump')
    for why in failures:
        print('FAIL323',why)
    print('REFUSED' if failures else 'Passed measured gates',len(failures))
    return int(bool(failures))


if __name__ == '__main__':
    if len(sys.argv) > 1:
        name = sys.argv[1]
        base, n = (1910000,3) if name == 'smoke' else (1900000,32)
        old = OUT/f'old-{base}'
        new = OUT/f'{name}-{base}' if name != 'smoke' else old
        sys.exit(judge(old,new,n,base))
    OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT) as tmp:
        dirs = []
        for name in ('old','C'):
            dest = Path(tmp)/name
            dest.mkdir()
            for item in ('flights','faults','timing'):
                (dest/item).write_bytes(gzip.decompress((HERE/f'{name}-{item}.gz').read_bytes()))
            dirs.append(dest)
        sys.exit(judge(*dirs,200,1950000))

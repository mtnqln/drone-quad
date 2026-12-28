"""Reproduce the 2 ms rotated-board delay on tuning seed 2103023 only."""
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import study


def trace(label, work):
    study.OUT = work
    study.ROUND2 = HERE if label == 'I' else HERE.parent / 'round2'
    study.CANDIDATES = ('I', 'F')
    exe = study.build(label)
    src = work / label / 'fixed/src'
    with (src / 'lib.rs').open('a') as f:
        f.write('extern crate std;\n')
    # Read-only taps in disposable host sources. Use the same values the
    # monitor sees, including the last attitude between observer updates.
    site = 'let drive = self.pid.step(plan.rates, gyro, t, dt);'
    study.edit(src / 'lib.rs', site, '''
            std::eprintln!("sample {} {} {} {} {} {}", s.time_us, t, a[2],
                           gyro[0], gyro[1], angles[1]);
            ''' + site)
    site = 'self.previous = Some(gyro);'
    evidence = 'self.support_us as i32' if label == 'I' else '-1'
    study.edit(src / 'control.rs', site, '''
        std::eprintln!("integral {} {} {} {}", self.trim, y, next[1], EVIDENCE);
        '''.replace('EVIDENCE', evidence) + site)
    site = 'if diverging && a.runaway >= 55000 {'
    study.edit(src / 'safety.rs', site, '''
        if i == 1 { std::eprintln!("pitch {}", a.runaway); }
        ''' + site)
    site = 'a.runaway = 0;'
    study.edit(src / 'safety.rs', site, site + ' if i == 1 { std::eprintln!("pitch 0"); }')
    subprocess.run(['rustup', 'run', '1.98.1', 'cargo', 'build', '--offline',
                    '--release', '--target-dir', work / label / 'target'],
                   cwd=work / label, check=True)
    data = subprocess.run([exe, 'study', '0', '2100023', '1', '43', work / 'faults'],
                          check=True, text=True, capture_output=True)
    rows = {}
    for line in data.stderr.splitlines():
        kind, *values = line.split()
        if kind == 'sample':
            tick = int(values[0])
            rows[tick] = values
        elif kind == 'integral':
            rows[tick].extend(values)
        elif kind == 'pitch':
            rows[tick].extend(values)
    for tick in (1000000, 1022000, 1087000, 1089000, 1141000, 1143000):
        if tick in rows:
            if len(rows[tick]) == 10:
                rows[tick].append('-')  # No observer update this tick.
            print(label, *rows[tick], sep='\t')
    return next(int(s.split()[2]) for s in data.stdout.splitlines()
                if s.startswith('2103023 fixed '))


if __name__ == '__main__':
    root = study.OUT
    root.mkdir(exist_ok=True, parents=True)
    print('version\ttime_us\tthrottle_ppm\tz_counts\troll_urad_s\tpitch_urad_s'
          '\tpitch_urad\ttrim\tbefore_urad\tafter_urad\tevidence_us\tpitch_hold_us')
    with TemporaryDirectory(dir=root) as tmp:
        cuts = [trace(v, Path(tmp)) for v in ('old', 'F', 'I')]
        assert cuts == [1141000, 1143000, 1141000], cuts

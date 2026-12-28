"""Issue 323. Run under nice from software/ with the repository Rust environment."""
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import math
import gzip
import shutil
import subprocess
import sys
import runpy

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT / 'build/steady323'


def split(row):
    e, c, t, dot = row
    if not math.isclose(t, e + c + 2 * dot, abs_tol=1e-8):
        raise ValueError('inconsistent angle decomposition')
    return math.sqrt(e), math.sqrt(c), math.sqrt(t), dot


def edit(path, old, new):
    data = path.read_text()
    assert data.count(old) == 1, (path, old)
    path.write_text(data.replace(old, new))


ROUND2 = HERE / 'round2'
CANDIDATES = ('D', 'E', 'F')


def build(name):
    if name not in ('cause','old','A','B','C','slow','huge') + CANDIDATES:
        raise ValueError(name)
    work = OUT / name
    work.mkdir(parents=True, exist_ok=True)
    for part in ('vol', 'fixed', 'port', 'simu'):
        shutil.copytree(ROOT / part / 'src', work / part / 'src', dirs_exist_ok=True)
        shutil.copy(ROOT / part / 'Cargo.toml', work / part)
    shutil.copytree(ROOT / 'research/src/bin/integral', work / 'src', dirs_exist_ok=True)
    (work / 'Cargo.toml').write_text("""[workspace]
[package]
name = "steady"
version = "0.1.0"
edition = "2021"
[dependencies]
controle = { path = "vol" }
fixed = { path = "fixed" }
simu = { path = "simu" }
[profile.release]
opt-level = 2
panic = "abort"
""")
    main = work / 'src/main.rs'
    if name == 'cause':
        edit(main, 'mod fleets;', 'mod fleets;\nmod study;')
        edit(main, 'match args.get(1).map(String::as_str) {',
             'match args.get(1).map(String::as_str) {\n        Some("study") => study::run(&args[2..]),')
        shutil.copy(HERE / 'study.rs', work / 'src')
        # Read-only taps after mixing. Count actual controller updates separately from IMU holds.
        for part, file, site, scale, request, limited in [
            ('vol', 'cascade', 'if !saturated {', '1.', 'target', 'saturated'),
            ('fixed', 'control', 'if !limited {', '1e-6', 'rates', 'limited'),
        ]:
            src = work / part / 'src'
            with (src / 'lib.rs').open('a') as f:
                f.write("""
extern crate std;
std::thread_local! {
    pub static TAP: core::cell::Cell<Option<[f64;10]>> = const {core::cell::Cell::new(None)};
}
""")
            nxt = "next_i" if part == "vol" else "next"
            tap = f"""let [a,b,c] = [x,y,z].map(|v| f64::from(v).abs() * {scale});
            let t = f64::from(throttle)*{scale};
            let flag = |x| if x {{1.}} else {{0.}};
            let cap = if self.trim {{(0.2+(t-0.22)*9.375).min(0.85)}} else {{0.2}};
            let clamped = a.max(b) >= cap-1.1e-6;
            let calm_now = calm && gyro.iter().all(|v| f64::from(*v).abs()*{scale}<1.5);
            let yaw = f64::from({request}[2]) == 0. && f64::from(gyro[2]).abs()*{scale}>=0.08 && c>=0.025;
            crate::TAP.set(Some([
                flag(self.trim), flag(!calm_now), flag(self.inhibited),
                flag(calm_now && !self.trim && !yaw),
                flag(calm_now && !self.trim && a.min(b)<0.025),
                flag(!self.trim && clamped),flag(self.trim && clamped),
                flag({limited}),flag(self.trim && f64::from(({nxt}[0]-x).abs().max(({nxt}[1]-y).abs()))*{scale}>=0.024999),0.04*a.max(b)]));
            """
            edit(src / (file+'.rs'), site, tap + site)
        edit(work / 'src/sim_eval.rs', 'self.angle_err_n += 1;',
             'self.angle_err_n += 1;\n            crate::study::observe(t_us, angles, sortie.angles, radio.axes);')
    else:
        with (work / 'src/review.rs').open('a') as f:
            f.write((HERE / 'trials.rs').read_text())
        edit(main, 'match args.get(1).map(String::as_str) {',
             'match args.get(1).map(String::as_str) {\n        Some("study") => review::run(&args[2..]),')
        # Retain the round-three margin fixture alone for a separate, deterministic check.
        data = main.read_text()
        main.write_text(data[:data.index('    // 1. 1000 Hz, 7 groups')] +
                        data[data.index('    // 5. Fixed stability margins'):])
        edit(main, 'out_path: &str, bases:', 'out_path: &str, _bases:')
        variant(work, name)
        if name in ('old', 'C') + CANDIDATES:
            trace = runpy.run_path(str(HERE.parent/'integral_trace.py'))['TRACE']
            for part, file, site, values in [
                ('vol', 'cascade', 'let (result, saturated) = mix_limited(throttle, effort)?;',
                 '[g.ki*next_i[0],g.ki*next_i[1],g.yaw_ki*next_i[2]].map(f64::from)'),
                ('fixed', 'control', 'self.previous = Some(gyro);',
                 '[next[0]/25,next[1]/25,next[2]/20].map(|x|f64::from(x)*1e-6)'),
            ]:
                hook = trace.replace("VALUES", values).replace("KERNEL", part)
                edit(work/part/'src'/(file+'.rs'), site, hook+site)
    subprocess.run(['rustup', 'run', '1.98.1', 'cargo', 'build', '--offline', '--release',
                    '--target-dir', work / 'target'], cwd=work, check=True)
    return work / 'target/release/steady'


def cause(base=1900000, dest=HERE):
    exe = build('cause')
    def task(i):
        path = OUT / f'cause-{i}'
        with path.open('w') as f:
            subprocess.run([exe, 'study', str(i), str(base), '32'], stdout=f, check=True)
        return path.read_text().splitlines()

    groups = defaultdict(list)
    with ThreadPoolExecutor(8) as pool:
        for lines in pool.map(task, range(4)):
            for line in lines:
                key, raw = line.split('|')
                groups[key].append([list(map(float, s.split())) for s in raw.split(';')])
    fields = 'estimate_deg control_deg total_deg dot_deg2 trim_pct unavailable_pct inhibited_pct yaw_missing_pct rp_missing_pct normal_cap_pct boost_cap_pct mixed_limit_pct slew_pct peak_axis_effort_mean'
    def result(bins):
        n = sum(b[0] for b in bins)
        k = sum(b[1] for b in bins)
        cols = [sum(v) for v in zip(*bins)]
        return (*split([v/n for v in cols[2:6]]),
                *(100*v/k for v in cols[6:-1]), cols[-1]/k)
    def write(f, key, values):
        print(*key.split(), *(f'{x:.6f}' for x in values), sep='\t', file=f)
    with (dest/'cause.tsv').open('w') as f, (dest/'worst.tsv').open('w') as w:
        print(*('drone hz kernel group '+fields).split(), sep='\t', file=f)
        print(*('drone hz kernel group idx start_ms '+fields).split(), sep='\t', file=w)
        for key, rows in groups.items():
            assert len(rows) == 32
            data = list(map(result, rows))
            write(f, key, [sum(v)/len(v) for v in zip(*data)])
            i = max(range(len(rows)), key=lambda j: data[j][2])
            for j, b in enumerate(rows[i]):
                if b[0] and b[1]:
                    write(w, f'{key} {i} {500+250*j}', result([b]))


def variant(work, name):
    v, f = work / 'vol/src/cascade.rs', work / 'fixed/src/control.rs'
    if name == 'slow':
        edit(v, 'angle_kp: 4.5,', 'angle_kp: 3.6,')
        edit(f, '(target[i] - tilt[i]) * 9 / 2', '(target[i] - tilt[i]) * 18 / 5')
    elif name == 'huge':
        edit(v, 'ki * next_i[axis]', 'ki * next_i[axis] * if axis < 2 { 10. } else { 1. }')
        edit(f, 'next[i] / 25 - d', 'next[i] * 2 / 5 - d')
    elif name != 'old':
        (work/'contest/src').mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT/'contest/src/present.rs',work/'contest/src')
        folder = ROUND2 if name in CANDIDATES else HERE
        shutil.copy(ROOT/'contest/src/shell.rs', work/'contest/src')
        subprocess.run(['patch', '--batch', '--fuzz=0', '-p2', '-i', folder/(name+'.patch')],
                       cwd=work, check=True)


def flights(name, base, n, groups):
    exe = build(name)
    dest = OUT / f'{name}-{base}'
    dest.mkdir(exist_ok=base not in (1950000, 2050000))
    def task(pair):
        cell, group = pair
        path = dest / f'{cell}-{group}'
        with path.with_suffix('.log').open('w') as log:
            subprocess.run([exe, 'study', str(cell), str(base), str(n), str(group), path],
                           check=True, stdout=log, stderr=log)
        assert len(path.read_text().splitlines()) == 2*n
        return path
    with ThreadPoolExecutor(8) as pool, (dest/'flights').open('w') as f, (dest/'faults').open('w') as faults:
        subprocess.run([exe, 'dry', dest/'margin'], check=True, stderr=subprocess.PIPE)
        f.write((dest/'margin').read_text())
        faults.write('hz drone case ramp_ms kernel seed stop_us\n')
        jobs = [(cell,g) for g in groups for cell in range(4)]
        for (_,g), path in zip(jobs, pool.map(task,jobs)):
            target = f if g < 14 else faults
            target.write(path.read_text())
            target.flush()
    with (dest/'timing').open('w') as f:
        for cell, g in jobs:
            lines = (dest/f'{cell}-{g}.log').read_text().splitlines()
            for line in lines:
                if not line.startswith('jump '):
                    print(cell,g,line,file=f)
            for k in ('vol','fixed'):
                peak = max((float(s.split()[2]) for s in lines if s.startswith('jump '+k+' ')), default=0)
                print('peak',cell,g,k,peak,file=f)


if __name__ == '__main__':
    if len(sys.argv) == 1:
        cause()
    elif sys.argv[1] == 'tune':
        for name in sys.argv[2:]:
            flights(name, 1900000, 32, range(14))
    elif sys.argv[1] == 'smoke':
        flights('old', 1910000, 3, range(46))
    elif sys.argv[1] == 'final':
        for name in ('old', 'C'):
            flights(name, 1950000, 200, range(46))
            for item in ('flights', 'faults', 'timing'):
                data = (OUT / f'{name}-1950000' / item).read_bytes()
                (HERE / f'{name}-{item}.gz').write_bytes(gzip.compress(data, mtime=0))
    else:
        sys.exit('Usage: study.py [tune old A B C slow huge | smoke | final]')

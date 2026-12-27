"""Issue 323. Run under nice from software/ with the repository Rust environment."""
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import math
import shutil
import subprocess
import sys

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


def build(name):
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
    edit(main, 'mod fleets;', 'mod fleets;\nmod study;')
    edit(main, 'match args.get(1).map(String::as_str) {',
         'match args.get(1).map(String::as_str) {\n        Some("study") => study::run(&args[2..]),')
    shutil.copy(HERE / 'study.rs', work / 'src')
    if name == 'cause':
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
    subprocess.run(['rustup', 'run', '1.98.1', 'cargo', 'build', '--offline', '--release',
                    '--target-dir', work / 'target'], cwd=work, check=True)
    return work / 'target/release/steady'


def cause():
    exe = build('cause')
    def task(i):
        path = OUT / f'cause-{i}'
        with path.open('w') as f:
            subprocess.run([exe, 'study', str(i), '1900000', '32'], stdout=f, check=True)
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
    with (HERE/'cause.tsv').open('w') as f, (HERE/'worst.tsv').open('w') as w:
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


if __name__ == '__main__':
    cause()

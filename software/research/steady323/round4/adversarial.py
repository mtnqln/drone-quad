"""Run identical authority assertions on isolated copies of old, I or a new patch."""
import argparse
from pathlib import Path
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
SOFTWARE = HERE.parents[2]
OUT = SOFTWARE / 'build/steady323/round4/adversarial'
CRATES = ('vol', 'fixed', 'port', 'simu', 'm3', 'contest')
HOOKS = {
    'vol/src/cascade.rs': ('Cascade', """
        let _ = self.step([0.; 3], [0.025, 0.], [r.rate, 0., 0.],
                          r.throttle, dt as f32 * 1e-6).unwrap();
    """, '0.2', '0.008', 'self.reset()', '0.04'),
    'fixed/src/control.rs': ('Controller', """
        self.step([-112_500, 0, 0], [(r.rate * 1e6) as i32, 0, 0],
                  (r.throttle * 1e6) as i32, dt);
    """, '200_000', '8000', '*self = Self::default()', '4e-8'),
    'contest/src/present.rs': ('TunedCascadeLaw', """
        self.step(&crate::shell::LawInput {
            target: [0.; 3], angles: [0.025, 0., 0.],
            raw_gyro: [r.rate, 0., 0.], filt_gyro: [r.rate, 0., 0.],
            bias: [0.; 2], rpm: None, throttle: r.throttle, dt_us: dt,
            dt: dt as f32 * 1e-6, hz: 1e6 / dt as f32,
            imu_fresh: r.fresh, prev_motors: [r.throttle; 4],
            takeoff_confirmed: false,
        }).unwrap();
    """, '0.2', '0.008', 'ControlLaw::reset(self)', '0.04'),
}


def work_copy(version):
    dest = OUT / version
    dest.mkdir(parents=True, exist_ok=True)
    for ps in CRATES:
        for folder in ('src', 'tests'):
            src = SOFTWARE / ps / folder
            if src.is_dir():
                shutil.copytree(src, dest / ps / folder, dirs_exist_ok=True)
        shutil.copy(SOFTWARE / ps / 'Cargo.toml', dest / ps)
    reference = dest / 'simu/reference'
    if not reference.exists():
        # The unchanged Python generator resolves its own path to the live
        # published profiles. Rust still compares the output to the copied crate.
        reference.symlink_to(SOFTWARE / 'simu/reference', target_is_directory=True)
    (dest / 'Cargo.toml').write_text(
        '[workspace]\nresolver = "2"\nmembers = [' +
        ', '.join(f'"{p}"' for p in CRATES) + ']\n')
    if version != 'old':
        patch = HERE.parent / 'round3/I.patch' if version == 'I' else HERE / f'{version}.patch'
        subprocess.run(
            ['patch', '--batch', '--fuzz=0', '-p2', '-i', patch],
            check=True, cwd=dest,
        )
    return dest


def install_gate_tests(work, version):
    for path, (kind, tick, cap, inhibit, reset, units) in HOOKS.items():
        thrust = 'r.throttle'
        z = 'r.z'
        if kind == 'Controller':
            thrust = '(r.throttle * 1e6) as i32'
            z = '(r.z * 200.).round() as i32'
        hook = {
            'old': 'let _ = (r.fresh, r.pilot, r.z);',
            'I': f'let _ = (r.fresh, r.pilot); self.support({thrust}, {z}, dt);',
        }.get(version, f'self.support({z}, r.fresh, r.pilot);')
        # These adapters drive the controller directly. End-to-end tests exercise
        # how the real entry points supply samples and radio mode.
        with (work / path).open('a') as f:
            extra = "self.trim" if version in ("old", "I") else "self.support_us >= 60_000"
            f.write(f"""
#[cfg(test)]
mod round4 {{
    use super::*;
    type UnderTest = {kind};
    impl Gate for UnderTest {{
        fn loaded() -> Self {{
            let mut ctl = Self::default();
            ctl.integral[0] = -{cap};
            ctl
        }}
        fn tick(&mut self, r: Reading, dt: u32) -> f32 {{
            {hook}
            {tick}
            self.integral[0].abs() as f32 * {units}
        }}
        fn below_inhibit_boundary(&mut self) {{
            self.integral[0] = -{inhibit} / {2 if kind == "Controller" else "2."};
        }}
        fn has_extra(&self) -> bool {{ {extra} }}
        fn reach_lateral_load(&mut self) {{
            self.integral[0] = -{40_001 if kind == "Controller" else "0.040001"};
        }}
        fn inhibited(&self) -> bool {{ self.inhibited }}
        fn reset(&mut self) {{ {reset}; }}
    }}
""")
            f.write((HERE / 'gate.rs').read_text().replace('//!', '//', 1))
            f.write('}\n')



def install_route_tests(work):
    for controller, tail, kind, seed, factor in (
        ('vol/src/cascade.rs', 'vol/src/vol.rs', 'Cascade', '0.2', '0.04'),
        ('fixed/src/control.rs', 'fixed/src/lib.rs', 'Controller', '200_000', '4e-8'),
    ):
        with (work / controller).open('a') as f:
            f.write(f"""
#[cfg(test)]
impl {kind} {{
    fn round4_seed(&mut self) {{
        self.integral[0] = -{seed};
    }}
    fn round4_effort(&self) -> f32 {{
        self.integral[0].abs() as f32 * {factor}
    }}
}}
""".replace("    fn round4_", "    pub(crate) fn round4_"))
        path = work / tail
        with path.open('a') as f:
            part = 'vol' if kind == 'Cascade' else 'fixed'
            f.write(f'\n#[cfg(test)]\nmod round4_routes {{\n')
            f.write((HERE / f'routes_{part}.rs').read_text())
            f.write('}\n')
    with (work / 'fixed/src/split.rs').open('a') as f:
        f.write("""
#[cfg(test)]
impl Fast {
    pub(super) fn round4_seed(&mut self) { self.pid.round4_seed(); }
    pub(super) fn round4_effort(&self) -> f32 { self.pid.round4_effort() }
}
""")
    # The unmodified contest parity suite remains available via the normal cargo command.
    power = work / 'contest/tests/round4_routes.rs'
    parity = (work / 'contest/tests/unit_shell.rs').read_text().replace('//!', '//', 1)
    power.write_text(parity + (HERE / 'routes_contest.rs').read_text())


def run(version):
    work = work_copy(version)
    install_gate_tests(work, version)
    install_route_tests(work)
    cmd = ['nice', 'rustup', 'run', '1.98.1', 'cargo', 'test', '--offline',
           '--no-fail-fast']
    log = OUT / f'{version}.log'
    with log.open('w') as stream:
        units = subprocess.run(
            cmd + ['-p', 'controle', '-p', 'fixed', '-p', 'contest', '--lib',
                   'round4'],
            cwd=work, stdout=stream, stderr=subprocess.STDOUT,
        ).returncode
        parity = subprocess.run(
            cmd + ['-p', 'contest', '--test', 'round4_routes'],
            cwd=work, stdout=stream, stderr=subprocess.STDOUT,
        ).returncode
        return units or parity


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version', choices=('old', 'I', 'J', 'K'))
    sys_args = parser.parse_args()
    raise SystemExit(run(sys_args.version))

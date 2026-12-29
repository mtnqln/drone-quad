"""Run identical authority assertions on isolated copies of old, I or a new patch."""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
SOFTWARE = HERE.parents[2]
OUT = SOFTWARE / 'build/steady323/round4/adversarial'
CRATES = ('vol', 'fixed', 'port', 'simu', 'm3', 'contest')
# The copied packages have the same Cargo names as the live workspace.
TARGET = Path(os.environ.get('CARGO_TARGET_DIR', SOFTWARE / 'target')).resolve() / 'steady323-round4'
CARGO_TEST = ['nice', 'rustup', 'run', '1.98.1', 'cargo', 'test', '--offline',
              '--no-fail-fast', '--target-dir', TARGET]
LIB_TESTS = ['-p', 'controle', '-p', 'fixed', '-p', 'contest', '--lib']
MUTATIONS = {
    'skip-response': ('self.support_us >= 60_000 && self.response_us != 0',
                      'self.support_us >= 60_000', 2, 'restrained_constant_bias'),
    'skip-decay': ('self.support_us.saturating_sub(2 * us)',
                   'self.support_us', 1, 'separated_excursions_expire'),
    'skip-z-threshold': (('z_support >= 10.', 'z_support >= 2000'),
                         'true', 1, 'restrained_alternating_vibration'),
    'skip-alignment': ('if eligible && aligned {', 'if eligible {', 1,
                       'a_pivot_with_rotation_reversals_is_still_supported'),
    'always-fresh': ('} else if fresh {', '} else if true {', 1,
                     'a_held_timestamp_adds_no_evidence'),
    'drop-held-time': ('let us = (us + core::mem::take(&mut self.held_us).min(2500)).min(5000);',
                       'self.held_us = 0;', 1,
                       'held_ticks_are_credited_once_on_the_next_sample'),
    'double-count-held-time': (
        'self.held_us = self.held_us.saturating_add(us);',
        'self.held_us = self.held_us.saturating_add(us);\n'
        '                self.support_us = self.support_us.saturating_add(us).min(65_000);',
        1, 'held_ticks_are_credited_once_on_the_next_sample',
    ),
    'never-expire-hold': ('if self.held_us > 2500 {', 'if false {', 1,
                          'a_long_hold_clears_qualified_evidence'),
}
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


def work_copy(version, dest):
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
    log = OUT / f'{version}.log'
    with TemporaryDirectory(prefix=f'{version}-', dir=OUT) as directory, log.open('w') as stream:
        work = Path(directory)
        work_copy(version, work)
        install_gate_tests(work, version)
        install_route_tests(work)
        units = subprocess.run(
            CARGO_TEST + LIB_TESTS + ['round4'],
            cwd=work, stdout=stream, stderr=subprocess.STDOUT,
        ).returncode
        parity = subprocess.run(
            CARGO_TEST + ['-p', 'contest', '--test', 'round4_routes'],
            cwd=work, stdout=stream, stderr=subprocess.STDOUT,
        ).returncode
        print(log)
        return units or parity


def prove_mutations():
    for name, (original, replacement, count, test) in MUTATIONS.items():
        log = OUT / f'K-{name}.log'
        with TemporaryDirectory(prefix=f'K-{name}-', dir=OUT) as directory:
            work = Path(directory)
            work_copy('K', work)
            for path in HOOKS:
                source = work / path
                before = original
                if isinstance(original, tuple):
                    float_source, fixed_source = original
                    before = fixed_source if path.startswith('fixed/') else float_source
                contents = source.read_text()
                if contents.count(before) != count:
                    raise ValueError(f'{name}: unexpected match count in {path}')
                source.write_text(contents.replace(before, replacement))
            install_gate_tests(work, 'K')
            with log.open('w') as stream:
                proc = subprocess.run(
                    CARGO_TEST + LIB_TESTS + [f'round4::{test}'],
                    cwd=work, stdout=stream, stderr=subprocess.STDOUT,
                )
        report = log.read_text()
        failures = re.findall(rf'^test \w+::round4::{test} \.\.\. FAILED$', report, re.MULTILINE)
        if proc.returncode != 101 or len(failures) != len(HOOKS):
            raise SystemExit(f'{name}: expected {test} to fail in all three controllers. See {log}')
        print(f'{name}: {test} failed in all three controllers ({log})', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('version', choices=('old', 'I', 'J', 'K'))
    parser.add_argument('--mutations', action='store_true', help='prove the K test assertions')
    sys_args = parser.parse_args()
    if sys_args.mutations and sys_args.version != 'K':
        parser.error('--mutations requires K')
    OUT.mkdir(parents=True, exist_ok=True)
    status = run(sys_args.version)
    if status == 0 and sys_args.mutations:
        prove_mutations()
    raise SystemExit(status)

"""Count each stage of K's permission on the 24 tuning indices, with no control changes."""
import csv
from collections import defaultdict
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import run

HERE = Path(__file__).resolve().parent
FIELDS = ('ticks', 'inhibited', 'eligible', 'motion', 'force', 'duration',
          'response', 'lateral')
CELL = (('grand-drone', 1000), ('grand-drone', 2000),
        ('petit-drone', 1000), ('petit-drone', 2000))
GROUPS = {0: 'gust', 2: 'descent_real', 4: 'low_bat', 5: 'weak_motor'}
SOURCE_VARIANT = run.study.variant


def tapped_variant(work, name):
    SOURCE_VARIANT(work, name)
    for kernel, file, threshold, upper, low, high in (
        ('vol', 'cascade', '0.22', '14.', '1.0..6.5', '10.'),
        ('fixed', 'control', '220_000', '2800', '200..1300', '2000'),
    ):
        src = work / kernel / 'src'
        with (src / 'lib.rs').open('a') as f:
            f.write("""
extern crate std;
std::thread_local! {
    pub static K_EVIDENCE: core::cell::Cell<[u64; 8]> = const { core::cell::Cell::new([0; 8]) };
}
""")
        run.study.edit(src / f'{file}.rs', '        let boost = self.trim || lateral;', f"""
        let z_evidence = z_support < {upper} && if throttle >= {threshold} {{
            z_support >= {high}
        }} else {{
            ({low}).contains(&z_support)
        }};
        let flags = [true, self.inhibited, eligible, eligible && aligned,
            eligible && aligned && z_evidence, self.support_us >= 60_000,
            self.response_us != 0, lateral];
        let mut counts = crate::K_EVIDENCE.get();
        for (total, present) in counts.iter_mut().zip(flags) {{
            *total += u64::from(present);
        }}
        crate::K_EVIDENCE.set(counts);
        let boost = self.trim || lateral;""")
    run.study.edit(work / 'src/review.rs',
                   '                write_final_flight(&mut f, (set, hz),',
                   """                let taps = if k == "vol" { controle::K_EVIDENCE.take() }
                    else { fixed::K_EVIDENCE.take() };
                println!("evidence {k} {} {} {} {} {} {} {} {}",
                    taps[0], taps[1], taps[2], taps[3], taps[4], taps[5], taps[6], taps[7]);
                write_final_flight(&mut f, (set, hz),""")


def main():
    run.study.OUT /= 'evidence'
    run.study.variant = tapped_variant
    exe = run.study.build('K')
    with TemporaryDirectory(dir=run.study.OUT) as tmp:
        path = Path(tmp) / 'flights'
        totals = defaultdict(lambda: [0] * len(FIELDS))
        for cell, (drone, hz) in enumerate(CELL):
            for group, label in GROUPS.items():
                samples = subprocess.run(
                    [exe, 'study', str(cell), str(run.TUNE), '24', str(group), path],
                    capture_output=True, text=True, check=True,
                )
                lines = samples.stdout.splitlines()
                assert len(lines) == 48, (drone, hz, label)
                for line in lines:
                    prefix, kernel, *counts = line.split()
                    assert prefix == 'evidence' and len(counts) == len(FIELDS)
                    sums = totals[drone, hz, kernel, label]
                    for i, count in enumerate(map(int, counts)):
                        sums[i] += count
        with (HERE / 'evidence.tsv').open('w', newline='') as f:
            writer = csv.writer(f, delimiter='\t', lineterminator='\n')
            writer.writerow(('drone', 'hz', 'kernel', 'group', *FIELDS))
            for key, counts in sorted(totals.items()):
                writer.writerow((*key, *counts))


if __name__ == '__main__':
    main()

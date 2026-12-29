"""Run round 4 in disposable copies with the project Rust environment."""
from concurrent.futures import ThreadPoolExecutor
import fcntl
import gzip
import hashlib
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import judge
import study

TUNE = 2200000
FINAL = 2250000
ITEMS = ('flights', 'faults', 'timing')
BASELINE = 'b1dcbe4c97ff61879ac9d2fb81bd36ee882d081d'
study.OUT /= 'round4'
study.CANDIDATES = ('I', 'J', 'K')


def variant(work, name):
    with (work / 'src/review.rs').open('a') as f:
        f.write((HERE / 'restraint.rs').read_text())
    study.edit(work / 'src/main.rs',
               'Some("study") => review::run(&args[2..]),',
               'Some("study") => review::run(&args[2..]),\n'
               '    Some("restraints") => review::restraints(&args[2..]),')
    if name != 'I':
        return original_variant(work, name)
    study.ROUND2 = HERE.parent / 'round3'
    try:
        original_variant(work, name)
    finally:
        study.ROUND2 = HERE


original_variant = study.variant
study.ROUND2 = HERE
study.variant = variant


def flights(name, base, n, groups):
    dest = study.OUT / f'{name}-{base}'
    dest.mkdir(parents=True, exist_ok=True)
    jobs = [(cell, group) for group in groups for cell in range(4)]
    manifest = repr((name, base, n, jobs))
    if base == FINAL:
        manifest = repr((manifest, BASELINE, digest(HERE / 'run.py'),
                         digest(HERE / f'{name}.patch') if name != 'old' else None))
    manifest += '\n'
    if not (dest / 'manifest').exists():
        (dest / 'manifest').write_text(manifest)
    elif (dest / 'manifest').read_text() != manifest:
        raise ValueError(f'run parameters changed in {dest}')
    exe = study.build(name)

    def task(pair):
        cell, group = pair
        path = dest / f'{cell}-{group}'
        log = path.with_suffix('.log')
        done = path.with_suffix('.done')
        if not done.exists():
            with log.open('w') as stream:
                subprocess.run([exe, 'study', str(cell), str(base), str(n),
                                str(group), path], check=True, stdout=stream, stderr=stream)
            if len(path.read_text().splitlines()) != 2 * n:
                raise ValueError(path)
            done.touch(exist_ok=False)
        return path

    margin = dest / 'margin'
    if not margin.with_suffix('.done').exists():
        subprocess.run([exe, 'dry', margin], check=True, stderr=subprocess.PIPE)
        margin.with_suffix('.done').touch(exist_ok=False)
    with ThreadPoolExecutor(8) as pool, (dest/'flights').open('w') as f, \
            (dest/'faults').open('w') as faults, (dest/'timing').open('w') as timing:
        f.write(margin.read_text())
        faults.write('hz drone case ramp_ms kernel seed stop_us\n')
        for (cell, group), path in zip(jobs, pool.map(task, jobs)):
            (f if group < 14 else faults).write(path.read_text())
            lines = path.with_suffix('.log').read_text().splitlines()
            for line in lines:
                if not line.startswith('jump '):
                    print(cell, group, line, file=timing)
            for kernel in ('vol', 'fixed'):
                prefix = f'jump {kernel} '
                peak = max((float(s.split()[2]) for s in lines if s.startswith(prefix)), default=0)
                print('peak', cell, group, kernel, peak, file=timing)
    return dest


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def final(candidate):
    versions = ('old', candidate)
    study.OUT.mkdir(parents=True, exist_ok=True)
    identity = f'{candidate} patch SHA256 `{digest(HERE / f"{candidate}.patch")}`'
    registered = subprocess.check_output(
        ['git', 'show', 'HEAD:software/research/SOURCES.md'], cwd=study.ROOT,
        text=True,
    )
    if identity not in registered:
        raise ValueError('commit the final candidate and its digest in SOURCES.md first')
    subprocess.run(
        ['git', 'diff', '--exit-code', BASELINE, '--', 'software/vol', 'software/fixed',
         'software/contest', 'software/simu', 'software/port', 'software/research/src',
         'software/research/steady323/study.py', 'software/research/steady323/trials.rs',
         'software/research/steady323/judge.py', 'software/research/integral_judge.py'],
        cwd=study.ROOT.parent, check=True,
    )
    marker = study.OUT / 'final-selection'
    with marker.open('a+') as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        f.seek(0)
        previous = f.read()
        if previous and previous != identity + '\n':
            raise ValueError('final seeds already assigned to another patch')
        if not previous:
            f.write(identity + '\n')
            f.flush()
        if all((HERE / f'{name}-{item}.gz').exists() for name in versions for item in ITEMS):
            raise FileExistsError('Retired final. Use audit for the archived records.')
        for name in versions:
            dest = flights(name, FINAL, 200, range(46))
            for item in ITEMS:
                archive = HERE / f'{name}-{item}.gz'
                data = gzip.compress((dest / item).read_bytes(), mtime=0)
                if archive.exists():
                    if archive.read_bytes() != data:
                        raise ValueError(archive)
                else:
                    pending = archive.with_suffix('.part')
                    pending.write_bytes(data)
                    pending.replace(archive)


def audit(candidate):
    study.OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=study.OUT) as tmp:
        a, b = (Path(tmp) / name for name in ('old', candidate))
        for dest in (a, b):
            dest.mkdir()
            for item in ITEMS:
                (dest / item).write_bytes(gzip.decompress(
                    (HERE / f'{dest.name}-{item}.gz').read_bytes()))
        return judge.judge(a, b, 200, FINAL, round2=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'cause':
        study.cause(TUNE, HERE)
    elif mode == 'tune':
        for name in sys.argv[2:]:
            flights(name, TUNE, 24, range(46))
    elif mode == 'restraints':
        for name in sys.argv[2:]:
            exe = study.build(name)
            with (study.OUT / f'{name}-restraints.tsv').open('w') as stream:
                subprocess.run([exe, 'restraints', str(TUNE + 4000)], stdout=stream, check=True)
    elif mode == 'compare':
        old, new = (study.OUT / f'{v}-{TUNE}' for v in ('old', sys.argv[2]))
        sys.exit(judge.judge(old, new, 24, TUNE, round2=True))
    elif mode == 'final':
        final(sys.argv[2])
    elif mode == 'audit':
        sys.exit(audit(sys.argv[2]))
    else:
        sys.exit('Usage: run.py cause | tune LABEL... | restraints LABEL... | compare LABEL | final LABEL | audit LABEL')

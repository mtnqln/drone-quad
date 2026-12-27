"""Issue 323, round two. Run under nice with the project Rust environment."""
import gzip
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import judge
import study

TUNE = 2000000
CHECK = 2010000
FINAL = 2050000
VERSIONS = ('old', 'F')
ITEMS = ('flights', 'faults', 'timing')


def report(name, base, n, suffix):
    a, b = (study.OUT / f'{label}-{base}' for label in ('old', name))
    result = subprocess.run([sys.executable, '-B', __file__, 'compare', a, b, str(n), str(base)],
                            stdout=subprocess.PIPE, check=False)
    if result.returncode not in (0, 1) or b'load petit-drone ' not in result.stdout:
        raise RuntimeError(name)
    (HERE / f'{name}-{suffix}.txt.gz').write_bytes(gzip.compress(result.stdout, mtime=0))
    for line in result.stdout.decode().splitlines():
        if line.startswith(('load ', 'absolute times', 'REFUSED')):
            print(name, line, flush=True)


def final():
    for name in VERSIONS:
        if (study.OUT / f'{name}-{FINAL}').exists() or any(
                (HERE / f'{name}-{item}.gz').exists() for item in ITEMS):
            raise FileExistsError('Retired final. Use audit for the archived records.')
    for name in VERSIONS:
        study.flights(name, FINAL, 200, range(46))
        for item in ITEMS:
            data = (study.OUT / f'{name}-{FINAL}' / item).read_bytes()
            with (HERE / f'{name}-{item}.gz').open('xb') as archive:
                archive.write(gzip.compress(data, mtime=0))


def audit():
    study.OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=study.OUT) as tmp:
        a, b = (Path(tmp) / name for name in VERSIONS)
        for dest in (a, b):
            dest.mkdir()
            for item in ITEMS:
                data = gzip.decompress((HERE / f'{dest.name}-{item}.gz').read_bytes())
                (dest / item).write_bytes(data)
        return judge.judge(a, b, 200, FINAL, round2=True)


if __name__ == '__main__':
    mode = sys.argv[1]
    if mode == 'cause':
        study.cause(TUNE, HERE)
    elif mode == 'tune':
        for name in ('old', 'slow', 'huge', *study.CANDIDATES):
            study.flights(name, TUNE, 32, range(14))
            if name != 'old':
                report(name, TUNE, 32, 'tune')
    elif mode == 'check':
        for name in ('old', 'E', 'F'):
            study.flights(name, CHECK, 12, range(46))
            if name != 'old':
                report(name, CHECK, 12, 'check')
    elif mode == 'compare':
        _, _, a, b, n, base = sys.argv
        sys.exit(judge.judge(Path(a), Path(b), int(n), int(base), round2=True))
    elif mode == 'final':
        final()
    elif mode == 'audit':
        sys.exit(audit())
    else:
        sys.exit('Usage: run.py cause | tune | check | final | audit')

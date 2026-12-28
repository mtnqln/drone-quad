"""Issue 323, third round. Use nice and the project Rust environment."""
import gzip
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import study
import judge

TUNE = 2100000
FINAL = 2150000
VERSIONS = ('old', 'I')
ITEMS = ('flights', 'faults', 'timing')
study.CANDIDATES = ('G', 'H', 'I')
study.ROUND2 = HERE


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
        for name in sys.argv[2:]:
            study.flights(name, TUNE, 24, range(46))
    elif mode == 'compare':
        old, new = (study.OUT / f'{v}-{TUNE}' for v in ('old', sys.argv[2]))
        sys.exit(judge.judge(old, new, 24, TUNE, round2=True))
    elif mode == 'final':
        final()
    elif mode == 'audit':
        sys.exit(audit())
    else:
        sys.exit('Usage: run.py cause | tune LABEL... | compare LABEL | final | audit')

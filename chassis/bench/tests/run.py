#!/usr/bin/env python3
"""Run all limit-boundary bad/good tests of chassis/bench/tests/, at most 3 processes at once.
Usage: python3 -B chassis/bench/tests/run.py [--jobs 3] [limit_id ...]"""
import argparse, importlib.util, json, os, queue, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve()
TESTS = HERE.parent
BENCH = TESTS.parent
CHASSIS = BENCH.parent
ROOT = CHASSIS.parent

if __name__ == '__main__' and not os.environ.get('BENCH_PYTHON'):
    p = subprocess.run([str(CHASSIS / 'tools.sh'), '--path'], stdout=subprocess.PIPE, text=True, check=True).stdout.strip()
    py = p.split(':')[0] + '/python3'
    os.environ.update(PATH=p + ':' + os.environ['PATH'], BENCH_PYTHON=py)
    os.execv(py, [py, '-B', *sys.argv])

sys.path[:0] = [str(BENCH), str(TESTS)]
import yaml
_spec = importlib.util.spec_from_file_location('bench_run', BENCH / 'run.py')
bench_run = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bench_run)
from common import load_limits
from cases import EXISTING, GRAND_PAIRS, NEVER_FAIL, NOTES, PAIRS, PATCHED_PAIRS, VERSION_PAIRS

MAX_PROCS = 3


def patched_limits(dest, ident, value):
    doc = yaml.safe_load((BENCH / 'limits.yaml').read_text())
    for item in doc['limits']:
        if item['id'] == ident:
            item['value'] = value
            item['status'] = 'calcule'
    dest.write_text(yaml.safe_dump(doc, sort_keys=False))
    return dest


def run_one(name, params, out_dir, patch=None, drone='petit-drone'):
    """Run one design in this process via bench_run.bench(jobs=1) and write summary.json."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    mod = 'base_grand' if drone == 'grand-drone' else 'base'
    adapter = out_dir / 'adapter.py'
    adapter.write_text(
        f'import sys\nsys.path.insert(0, {str(TESTS)!r})\n'
        f'from {mod} import adapter\nglobals().update(adapter(**{params!r}))\n'
    )
    limits_file = patched_limits(out_dir / 'limits.yaml', *patch) if patch else None
    r = bench_run.bench(adapter, out=out_dir / 'out', jobs=1, limits_file=limits_file, say=lambda s: None)
    failed = sorted(l['id'] for l in r['limits'] if l['state'] == 'failed')
    not_judged = sorted(r['not_judged'])
    extra_fail = [f for f in r['failures'] if not f.get('limit')]
    summary = dict(
        name=name, accepted=r['accepted'], seconds=r['seconds'],
        failed=failed, not_judged=not_judged,
        failures=[dict(test=f['test'], name=f['name'], detail=f['detail'], limit=f.get('limit')) for f in r['failures']],
        extra_fail=extra_fail,
    )
    (out_dir / 'summary.json').write_text(json.dumps(summary, indent=1))
    return summary


def worker_cmd(name, params, out_dir, patch=None, drone='petit-drone'):
    payload = json.dumps(dict(name=name, params=params, out_dir=str(out_dir), patch=patch, drone=drone))
    return [sys.executable, '-B', str(HERE), '--worker', payload]


def check_coverage():
    all_limits_map = load_limits()
    all_limits = set(all_limits_map)
    pair_ids = {p.limit for p in PAIRS}
    existing_ids = set(EXISTING)
    never_ids = set(NEVER_FAIL)
    overlap = (existing_ids & pair_ids) | (existing_ids & never_ids) | (pair_ids & never_ids)
    missing = all_limits - (existing_ids | pair_ids | never_ids)
    unknown = (existing_ids | pair_ids | never_ids) - all_limits
    errors = []
    if overlap:
        errors.append(f'duplicate coverage: {sorted(overlap)}')
    if missing:
        errors.append(f'limits not covered: {sorted(missing)}')
    if unknown:
        errors.append(f'unknown limit ids: {sorted(unknown)}')
    grand_ids = {p.limit for p in GRAND_PAIRS} | {l for p in GRAND_PAIRS for l in p.want}
    diff_grand = {
        ident for ident, item in all_limits_map.items()
        if item['status'] != 'a_definir' and item['value']['grand-drone'] != item['value']['petit-drone']
    }
    missing_grand = diff_grand - grand_ids
    if missing_grand:
        errors.append(f'grand-drone differing limits missing GRAND_PAIRS: {sorted(missing_grand)}')
    overrides = {(ident, key) for ident, item in all_limits_map.items() for key in item.get('versions', {})}
    proven = {(p.limit, f"{p.drone}/{p.bad.get('version')}") for p in VERSION_PAIRS
              if p.bad.get('version') == p.good.get('version')}
    if overrides - proven:
        errors.append(f'motor-version overrides missing VERSION_PAIRS: {sorted(overrides - proven)}')
    return errors


def evaluate(kind, pair, summary):
    """Returns (ok, message)."""
    if kind == 'bad':
        want = set(pair.want)
        got = set(summary['failed'])
        bad_limits = {f['limit'] for f in summary['failures']}
        ok = (not summary['accepted']) and (got == want) and (bad_limits == want) and (not summary['extra_fail'])
        detail = (f"rejected {sorted(got)}" if ok else
                  f"accepted={summary['accepted']} failed={sorted(got)} want={sorted(want)} failures={summary['failures'][:2]}")
        return ok, detail
    ok = summary['accepted'] and not summary['failures']
    detail = "accepted" if ok else f"REJECTED failed={summary['failed']} failures={summary['failures'][:2]}"
    return ok, detail


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('only', nargs='*', help='optional limit ids, drone names (grand-drone/petit-drone), or group (grand/version/patched) to run')
    ap.add_argument('--jobs', type=int, default=MAX_PROCS, help=f'max parallel processes (1..{MAX_PROCS})')
    ap.add_argument('--no-patched', action='store_true', help='skip patched limits.yaml tests')
    ap.add_argument('--worker', help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.worker:
        d = json.loads(args.worker)
        run_one(d['name'], d['params'], d['out_dir'], d['patch'], d.get('drone', 'petit-drone'))
        return 0

    cov_errors = check_coverage()
    if cov_errors:
        for e in cov_errors:
            print('FAIL  coverage:', e)
        return 1

    def match(p, group):
        if not args.only:
            return True
        return any(tok in (p.limit, p.drone, group, p.label) for tok in args.only)

    jobs = max(1, min(args.jobs, MAX_PROCS))
    selected = [p for p in PAIRS if match(p, 'petit')]
    grand = [p for p in GRAND_PAIRS if match(p, 'grand')]
    versions = [p for p in VERSION_PAIRS if match(p, 'version')]
    patched = [] if args.no_patched else [p for p in PATCHED_PAIRS if match(p, 'patched')]
    if args.only and not (selected or grand or versions or patched):
        print('FAIL  no matching limit id:', args.only)
        return 1

    work = []
    seen = {}
    for p in selected + grand + versions + patched:
        prefix = 'grand__' if p.drone == 'grand-drone' else ''
        suffix = f'_{p.label}' if p.label else ''
        tag = prefix + p.limit.replace('.', '_') + suffix + ('_patched' if p.patch_limit else '')
        seen[tag] = seen.get(tag, 0) + 1
        if seen[tag] > 1: tag = f'{tag}_{seen[tag]}'   # several pairs for one limit: unique output dir
        work.append((f'{tag}__bad', 'bad', p, p.bad))
        work.append((f'{tag}__good', 'good', p, p.good))

    base_out = ROOT / 'build' / 'bench-tests'
    base_out.mkdir(parents=True, exist_ok=True)
    cpus = sorted(os.sched_getaffinity(0))
    cpu_pool = queue.Queue()
    for i in range(jobs):
        cpu_pool.put(cpus[-(1 + (i % len(cpus)))])

    start = time.time()
    print(f'Running {len(work)} designs ({len(selected)} petit + {len(grand)} grand + {len(versions)} version + {len(patched)} patched) with {jobs} process(es)...', flush=True)
    results = {}

    def launch(item):
        name, kind, pair, params = item
        cpu = cpu_pool.get()
        out_dir = base_out / name
        t0 = time.time()
        try:
            proc = subprocess.run(
                worker_cmd(name, params, out_dir, pair.patch_limit, pair.drone),
                preexec_fn=lambda c=cpu: os.sched_setaffinity(0, {c}),
                capture_output=True, text=True,
            )
            if proc.returncode != 0 or not (out_dir / 'summary.json').is_file():
                s = dict(name=name, accepted=False, seconds=round(time.time() - t0, 1),
                         failed=[], not_judged=[], extra_fail=['worker crash'],
                         failures=[dict(test='worker', name='crash', detail=(proc.stdout + proc.stderr)[-300:], limit=None)])
            else:
                s = json.loads((out_dir / 'summary.json').read_text())
        finally:
            cpu_pool.put(cpu)
        ok, msg = evaluate(kind, pair, s)
        print(f'{"OK  " if ok else "FAIL"}  {name:46s} {s["seconds"]:5.1f}s  {msg}', flush=True)
        results[name] = (ok, msg, s, kind, pair)

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        list(pool.map(launch, work))

    # Verify that every NEVER_FAIL limit is indeed not judged on a real-limits.yaml accepted run.
    never_ok = True
    real_good = [s for _, (_, _, s, k, p) in results.items() if k == 'good' and not p.patch_limit and s['accepted']]
    if real_good:
        sample = set(real_good[0]['not_judged'])
        if sample != set(NEVER_FAIL):
            print(f'FAIL  never-fail set mismatch: got {sorted(sample)}, expected {sorted(NEVER_FAIL)}')
            never_ok = False

    print('\n=== LIMITS THAT CAN NEVER FAIL TODAY (real limits.yaml) ===')
    for ident, why in NEVER_FAIL.items():
        print(f'  NEVER FAIL  {ident}: {why}')
    print('\n=== COUPLINGS AND BLIND SPOTS ===')
    for n in NOTES:
        print(f'  NOTE  {n}')

    passed = sum(1 for ok, *_ in results.values() if ok)
    total = len(results)
    all_ok = (passed == total) and never_ok
    print(f'\nSUMMARY: {passed}/{total} designs matched expected verdict in {time.time() - start:.0f} s '
          f'({len(EXISTING)} existing + {len(PAIRS)} petit + {len(GRAND_PAIRS)} grand + {len(VERSION_PAIRS)} version + {len(PATCHED_PAIRS)} patched + {len(NEVER_FAIL)} never-fail; {len(load_limits())} limits)')
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())

"""Issue 318. Run from software/. Final flights and tuning use separate seeds."""
from pathlib import Path
import gzip
import math
import os
import re
import shutil
import statistics
import subprocess
import sys


def test_gate():
    clean = [(-1, None)] * 200
    hits = [(80000, 10.)] * 200
    edge = [(80000, 10.5)] * 190 + [(-1, 10.5)] * 10
    assert not gate("lost_prop", edge, edge)
    assert "coverage" in gate("lost_prop", clean, edge[1:] + [(-1, 10.)])
    assert "time" in gate("lost_prop", hits, [(80001, 10.)] * 200)
    assert "energy" in gate("lost_prop", hits, [(80000, 10.51)] * 200)
    assert "contact" in gate("lost_prop", clean, hits)
    assert "healthy" in gate("healthy", clean, hits)
    assert "extra" in gate("weak_motor", clean, hits)
    assert "lost" in gate("wrong_prop", hits, clean)
    assert not gate("atk_damaged_prop", hits, hits)
    try:
        gate("healthy", clean, hits[:-1])
    except ValueError:
        return
    raise AssertionError("unpaired input accepted")


ROOT = Path(os.environ.get("CARGO_TARGET_DIR", "target")).resolve() / "318"
LIMITS = dict(DRIVE=300000, RATE=600000, GAIN=500000, HOLD=55000)
LOSS = {"lost_prop", "low_loss"}


def variants():
    yield "baseline", {}
    yield "nominal", {}
    for key, value in LIMITS.items():
        for percent in (70, 130):
            yield key + str(percent), {key: value * percent // 100}
    yield "nervous", dict(DRIVE=100000, RATE=50000, GAIN=10000, HOLD=7500)
    yield "slow", dict(HOLD=2000000)


def build(label, changes):
    """Apply the refused patch only to local Cargo overrides."""
    folder = ROOT / label
    for part in ("vol", "fixed"):
        dest = folder / part
        dest.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(Path(part, "Cargo.toml"), dest / "Cargo.toml")
        if part == "fixed":
            manifest = dest / "Cargo.toml"
            manifest.write_text(manifest.read_text().replace("../vol", str(Path("vol").resolve())))
        shutil.copytree(Path(part, "src"), dest / "src", dirs_exist_ok=True)
    if label != "baseline":
        patch = Path("research/rejected-318.patch").read_bytes()
        subprocess.run(["patch", "-p2", "--batch", "--forward"], input=patch, cwd=folder, check=True)
    for part in ("vol", "fixed"):
        path = folder / part / "src/safety.rs"
        text = path.read_text()
        for key, value in changes.items():
            literal = str(value) if part == "fixed" or key == "HOLD" else str(value / 1e6)
            text, count = re.subn(rf"(const LOSS_{key}: \w+ = )[^;]+", rf"\g<1>{literal}", text)
            if count != 1:
                raise ValueError("missing limit")
        path.write_text(text)
    paths = f'paths=["{folder}/vol","{folder}/fixed"]'
    subprocess.run(["rustup", "run", "1.98.1", "cargo", "build", "--release", "--offline",
                    "--locked", "-j1", "-p", "research", "--bin", "integral", "--config", paths],
                   env=dict(os.environ, CARGO_TARGET_DIR=str(folder)), check=True)


def tune(label):
    folder = ROOT / "tuning"
    folder.mkdir(exist_ok=True)
    for drone in ("grand", "petit"):
        for hz in ("1000", "2000"):
            for mode, base, n in [("short", "1640000", "40"), ("impact", "0", "40")]:
                with (folder / f"{label}.{drone}.{hz}.{mode}").open("w") as out:
                    subprocess.run([ROOT / label / "release/integral", "prop318", mode,
                                    drone, hz, base, "0", n], stdout=out, check=True)


def stops(rows):
    return [t for t, _ in rows if t >= 0]


def gate(case, old, new, *, energy=True):
    if not old or len(old) != len(new):
        raise ValueError("unpaired input")
    failures = []
    before, after = stops(old), stops(new)
    pairs = list(zip(old, new))
    if case in LOSS:
        if len(after) * 20 < len(old) * 19:
            failures.append("coverage")
        if before and (not after or statistics.mean(after) > statistics.mean(before)):
            failures.append("time")
        if any(t >= 0 and (u < 0 or u > t) for (t, _), (u, _) in pairs):
            failures.append("late")
        if energy:
            matched = [(a, b) for (_, a), (_, b) in pairs if a is not None and b is not None]
            if len(matched) < len(old):
                failures.append("contact")
            if sum(b for _, b in matched) > 1.05 * sum(a for a, _ in matched):
                failures.append("energy")
    elif case in ("missing_prop", "wrong_prop"):
        if any(t >= 0 and u < 0 for (t, _), (u, _) in pairs):
            failures.append("lost")
    elif case == "healthy":
        if after:
            failures.append("healthy")
    elif any(t < 0 <= u for (t, _), (u, _) in pairs):
        failures.append("extra")
    return failures


def lines(folder, label):
    if folder is None:
        with gzip.open(Path(__file__).with_name("prop318-flights.txt.gz"), "rt") as archive:
            for row in archive:
                version, data = row.split(" ", 1)
                if version == label:
                    yield data
    else:
        for path in folder.glob(label + ".*"):
            yield from path.read_text().splitlines()


def load(folder, label):
    cells = {}
    for line in lines(folder, label):
        hz, drone, case, ramp, kernel, seed, stop, *data = line.split()
        cell = cells.setdefault((case, ramp, drone, kernel, hz), {})
        joules = None
        if data:
            if len(data) != 8 or case not in LOSS:
                raise ValueError(line)
            if int(data[1]) > 0:
                joules = float(data[0])
                if not math.isfinite(joules) or joules < 0:
                    raise ValueError(line)
            elif float(data[0]) != -1:
                raise ValueError(line)
        if int(seed) in cell or int(stop) < -1:
            raise ValueError(line)
        cell[int(seed)] = int(stop), joules
    return cells


def paired(old, new, final):
    cases = {("lost_prop", "0"), ("impact", "0")}
    if final:
        groups = ("gust step descent_real knock low_bat weak_motor late_read atk_thrust_2x "
                  "atk_thrust_05x atk_slow_motor atk_damaged_prop atk_noisy_gyro atk_sat_lost")
        cases = {(c, "0") for c in groups.split() + ["lost_prop", "low_loss", "healthy"]}
        cases.update((c, r) for c in ("wrong_prop", "missing_prop", "healthy")
                     for r in ("1500", "3000", "5000"))
    expected = {(case, ramp, d, k, hz) for case, ramp in cases
                for d in ("grand-drone", "petit-drone")
                for k in ("vol", "fixed") for hz in ("1000", "2000")}
    if old.keys() != expected or new.keys() != expected:
        raise ValueError("incomplete cells")
    for key in sorted(old):
        a, b = old[key], new[key]
        case, ramp = key[:2]
        n = 1000 if (case, ramp) == ("healthy", "0") else 200
        base = 0
        if case in LOSS:
            base = 1700000 if case == "lost_prop" else 1701000
        elif ramp != "0":
            base = 1702000
        elif case == "healthy":
            base = 1703000
        if not final:
            n, base = 40, 1640000 if case in LOSS else 0
        if a.keys() != b.keys() or set(a) != set(range(base, base+n)):
            raise ValueError(key)
        yield key, list(a.values()), [b[i] for i in a]


def mean(values):
    return f"{statistics.mean(values):.4f}" if values else "-"


def judge(folder=None):
    header = ("case ramp_ms drone kernel hz n stops_old stops_new extra ms_old ms_new "
              "contacts_old contacts_new J_old J_new paired_J_old paired_J_new failures")
    print(header.replace(" ", "\t"))
    failed = False
    for key, a, b in paired(load(folder, "old"), load(folder, "new"), True):
        case = key[0]
        errors = gate(case, a, b)
        failed |= bool(errors)
        times = [mean([t/1000 for t in stops(rows)]) if case in LOSS or key[1] != "0"
                 else "-" for rows in (a, b)]
        energies = [[e for _, e in rows if e is not None] for rows in (a, b)]
        matched = [(x, y) for (_, x), (_, y) in zip(a, b) if None not in (x, y)]
        extra = sum(t < 0 <= u for (t, _), (u, _) in zip(a, b))
        print(*key, len(a), len(stops(a)), len(stops(b)), extra, *times,
              *[len(es) for es in energies], *[mean(es) for es in energies],
              mean([x for x, _ in matched]), mean([y for _, y in matched]),
              ",".join(errors) or "-", sep="\t")
    return int(failed)


def sensitivity():
    folder = ROOT / "tuning"
    old = load(folder, "baseline")
    for label, _ in variants():
        times, extra, errors = [], 0, set()
        for key, a, b in paired(old, load(folder, label), False):
            errors.update(gate(key[0], a, b, energy=False))
            if key[0] in LOSS:
                times.extend(t / 1000 for t in stops(b))
            else:
                extra += sum(t < 0 <= u for (t, _), (u, _) in zip(a, b))
        print(label, len(times), mean(times), extra, sorted(errors))
        if label == "nervous" and "extra" not in errors:
            raise ValueError("missed false alarms")
        if label == "slow" and "coverage" not in errors:
            raise ValueError("missed lost propellers")


if __name__ == "__main__":
    test_gate()
    if sys.argv[1:] == ["judge"]:
        sys.exit(judge())
    elif sys.argv[1:] == ["sensitivity"]:
        sensitivity()
    elif sys.argv[1:] == ["tune"]:
        for name, limits in variants():
            build(name, limits)
            tune(name)
    elif sys.argv[1:] != ["test"]:
        sys.exit("use test, tune, sensitivity or judge")

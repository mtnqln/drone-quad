"""Reproduce the host-only steady-load measurements and audit their archives."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from dataclasses import dataclass, fields, replace
import gzip
from io import StringIO
from itertools import product
import lzma
import math
from pathlib import Path
import random
import shutil
from statistics import mean
import subprocess
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = ROOT / "build/steady-approach"
BASELINE = "baseline"
MODES = (BASELINE, "gyro", "accel", "both", "torque", "oracle")
CONFIRM_MODES = (BASELINE, "both", "torque", "oracle")
START_MODES = (BASELINE, "gyro", "accel", "both", "torque", "frame_oracle")
# Seed base, indices per cell, interventions, start of the flight.
CAMPAIGNS = {
    # Smoke uses disjoint seeds and stays out of the committed archives.
    "smoke": (2299900, 1, (*MODES, "frame_oracle"), "air"),
    "smoke-ground": (2299900, 1, START_MODES, "ground"),
    "measure": (2300000, 32, MODES, "air"),
    "confirm": (2350000, 200, CONFIRM_MODES, "air"),
    "proxy-measure": (2300000, 32, (BASELINE, "frame_oracle"), "air"),
    "proxy-confirm": (2351000, 200, (BASELINE, "frame_oracle"), "air"),
    "start-air": (2360000, 200, START_MODES, "air"),
    "start-ground": (2360000, 200, START_MODES, "ground"),
}
DRONES = ("grand-drone", "petit-drone")
RATES = (1000, 2000)
KERNELS = ("vol", "fixed")
PRIMARY = ("gust", "descent_real")
GROUPS = ("gust", "step", "descent_real", "knock", "low_bat", "weak_motor", "late_read")
FLAGS = ("crashed", "fell", "stopped", "impacted", "shake")
BOOTSTRAPS = 2000
BOOTSTRAP_SEED = 323
CARGO = ["rustup", "run", "1.98.1", "cargo"]


@dataclass(frozen=True)
class Row:
    drone: str
    hz: int
    kernel: str
    group: str
    index: int
    seed: int
    mode: str
    samples: int
    e2: float
    c2: float
    cross: float
    angle: float
    halfway: float
    overshoot: float
    wobble: float
    activity: float
    crashed: int
    fell: int
    stopped: int
    impacted: int
    shake: int
    corrected: int
    clipped: int
    lag_us: int
    quant_rad: float
    correction_rad: float

    @property
    def key(self):
        return self.drone, self.hz, self.kernel, self.group, self.index


def moments(row):
    """Residual with perfect control, residual with perfect estimate, observed RMS."""
    e2, c2, cross = row.e2, row.c2, row.cross
    if row.samples < 0 or min(e2, c2) < 0:
        raise ValueError(f"negative sample count or square: {row}")
    if not row.samples:
        if (e2, c2, cross, row.angle) != (0, 0, 0, 90):
            raise ValueError(f"invalid no-score sentinel: {row}")
        return None, None, None
    if abs(cross) > math.sqrt(e2 * c2) + 1e-8:
        raise ValueError(f"invalid cross moment: {row}")
    total2 = math.fsum((e2, c2, 2 * cross))
    if not math.isclose(total2, row.angle ** 2, rel_tol=0, abs_tol=1e-8):
        raise ValueError(f"RMS identity failed: {row}")
    return math.sqrt(e2), math.sqrt(c2), math.sqrt(max(0, total2))


def gain(old, new):
    return 100 * (1 - new / old) if old > 0 else None


def thresholds(primary, angle, halfway, overshoot):
    """Inclusive thresholds, in the same units as each baseline measurement."""
    return dict(primary=primary * 0.90, angle=angle * 1.02, half=halfway * 1.01,
                individual=halfway + 15, over_points=overshoot + 1,
                over_relative=overshoot * 1.05, weak=angle * 0.70)


def matches_baseline(original, observed):
    return replace(original, mode=BASELINE) == observed


def pair(rows, expected, modes):
    pairs = {}
    for row in rows:
        if row.key not in expected or row.mode not in modes:
            raise ValueError(f"unexpected row: {row}")
        if not all(math.isfinite(getattr(row, f.name)) for f in fields(row) if f.type is float):
            raise ValueError(f"nonfinite row: {row}")
        moments(row)
        if any(getattr(row, flag) not in (0, 1) for flag in FLAGS):
            raise ValueError(f"invalid flag: {row}")
        if row.mode in ("oracle", "frame_oracle"):
            period = 1_000_000 // row.hz
            max_lag = period if row.mode == "oracle" else 20_000
            min_lag, max_lag = (period, max_lag) if row.corrected else (0, 0)
            quantum = 0.0005 if row.kernel == "fixed" else 3e-8
            if (not 0 <= row.clipped <= row.corrected * 2 or
                    not min_lag <= row.lag_us <= max_lag or
                    not 0 <= row.quant_rad <= quantum + 1e-15 or row.correction_rad < 0):
                raise ValueError(f"invalid oracle accounting: {row}")
        elif any((row.corrected, row.clipped, row.lag_us, row.quant_rad, row.correction_rad)):
            raise ValueError(f"oracle activity in another mode: {row}")
        variants = pairs.setdefault(row.key, {})
        if row.mode in variants:
            raise ValueError(f"duplicate row: {row}")
        variants[row.mode] = row
    if pairs.keys() != expected or any(set(p) != set(modes) for p in pairs.values()):
        raise ValueError("incomplete pairs")
    for variants in pairs.values():
        if len({r.seed for r in variants.values()}) != 1:
            raise ValueError(f"mispaired seeds: {variants}")
        if "original" in variants and not matches_baseline(variants["original"], variants[BASELINE]):
            raise ValueError(f"baseline mismatch: {variants}")
    for mode in ("oracle", "frame_oracle"):
        if mode in modes and not any(p[mode].corrected for p in pairs.values()):
            raise ValueError(f"{mode} did not intervene")
    return pairs


def read_rows(raw):
    names = [f.name for f in fields(Row)]
    table = csv.reader(StringIO(raw), delimiter="\t")
    if next(table, None) != names:
        raise ValueError("unexpected record header")
    for line in table:
        yield Row(*(f.type(v) for f, v in zip(fields(Row), line, strict=True)))


def header():
    return "\t".join(f.name for f in fields(Row)) + "\n"


def checked_rows(raw, count, modes):
    expected = set(product(DRONES, RATES, KERNELS, GROUPS, range(count)))
    paired = pair(read_rows(raw), expected, (*modes, "original"))
    for drone, group, index in product(DRONES, GROUPS, range(count)):
        seeds = {paired[drone, hz, kernel, group, index][BASELINE].seed
                 for hz, kernel in product(RATES, KERNELS)}
        if len(seeds) != 1:
            raise ValueError(f"unpaired rates or kernels: {drone} {group} {index}")
    for drone in DRONES:
        # The original mixer can emit the same seed across drones. Per-drone
        # estimates and bootstraps do not assume independence between drones.
        seeds = {p[BASELINE].seed for key, p in paired.items() if key[0] == drone}
        if len(seeds) != len(GROUPS) * count:
            raise ValueError(f"duplicate sampled seed within {drone}")
    return paired


def build(work, *, test):
    for part in ("vol", "fixed", "port", "simu"):
        shutil.copytree(ROOT / part / "src", work / part / "src")
        shutil.copy(ROOT / part / "Cargo.toml", work / part)
    src = work / "src"
    shutil.copytree(ROOT / "research/src/bin/integral", src)
    shutil.copy(src / "sim_eval.rs", src / "original_eval.rs")
    shutil.copy(HERE / "study.rs", src)
    (work / "Cargo.toml").write_text("""[workspace]
[package]
name = "approach"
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
    edit(src / "main.rs", "mod fleets;", "mod fleets;\nmod original_eval;\nmod study;")
    edit(src / "main.rs", "match args.get(1).map(String::as_str) {",
         'match args.get(1).map(String::as_str) {\n        Some("approach") => study::run(&args[2..]),')
    edit(src / "sim_eval.rs", "self.angle_err_n += 1;",
         "self.angle_err_n += 1;\n            crate::study::observe(angles, sortie.angles, radio.axes);")
    # The independent knock loop shares the same trait, but originally had no
    # state callback. The direct original kernel adapters both implement a no-op.
    edit(src / "sim_eval.rs", "        ctrl.tension(battery.as_ref().map(Battery::voltage_v));",
         "        ctrl.etat(t_us, &avant);\n        ctrl.tension(battery.as_ref().map(Battery::voltage_v));")
    args = ["--offline", "--release", "--target-dir", OUT / "target"]
    if test:
        subprocess.run([*CARGO, "test", *args, "study::"], cwd=work, check=True)
    subprocess.run([*CARGO, "build", *args], cwd=work, check=True)
    return OUT / "target/release/approach"


def edit(path, old, new):
    data = path.read_text()
    if data.count(old) != 1:
        raise ValueError(f"patch site must occur once: {path}: {old}")
    path.write_text(data.replace(old, new))


def collect(base, count, modes, start, *, test):
    OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT) as work:
        exe = build(Path(work), test=test)

        def cell(i):
            return subprocess.check_output(
                [exe, "approach", str(i), str(base), str(count), start, *modes], text=True,
            )

        with ThreadPoolExecutor(max_workers=4) as pool:
            return header() + "".join(pool.map(cell, range(4)))


def interval(old, new, draws):
    scores = []
    for sample in draws:
        a = sum(old[i] for i in sample)
        b = sum(new[i] for i in sample)
        if a <= 0:
            return None, None
        scores.append(gain(a, b))
    scores.sort()
    return tuple(scores[int(q * (len(scores) - 1))] for q in (0.025, 0.975))


def tsv(rows):
    out = StringIO()
    csv.writer(out, delimiter="\t", lineterminator="\n").writerows(rows)
    return out.getvalue()


def summaries(paired, count, modes):
    rng = random.Random(BOOTSTRAP_SEED)
    draws = [[rng.randrange(count) for _ in range(count)] for _ in range(BOOTSTRAPS)]
    cells = [("drone", "hz", "kernel", "group", "mode", "n", "old_deg", "new_deg",
              "gain_pct", "lo_pct", "hi_pct", "perfect_control_deg", "perfect_estimate_deg",
              "cross_deg2", "baseline_no_score", "mode_no_score", "new_crash", "new_fall",
              "new_stop", "new_impact", "new_shake", "worst_idx", "worst_seed",
              "worst_old_deg", "worst_new_deg", "half_old_ms", "half_new_ms", "max_half_delta_ms",
              "over_old_pct", "over_new_pct", "wobble_old_rad_s", "wobble_new_rad_s",
              "activity_old", "activity_new",
              "corrected_ticks", "clipped_axes", "max_lag_us", "max_quant_rad",
              "max_correction_rad")]
    primary = [("drone", "mode", "n_indices", "old_deg", "new_deg", "gain_pct", "lo_pct",
                "hi_pct", "target_pass")]
    for drone, hz, kernel, group in product(DRONES, RATES, KERNELS, GROUPS):
        variants = [paired[drone, hz, kernel, group, i] for i in range(count)]
        old = [p[BASELINE] for p in variants]
        before = [r.angle for r in old]
        for mode in modes:
            new = [p[mode] for p in variants]
            after = [r.angle for r in new]
            worst = max(range(count), key=lambda i: after[i] - before[i])
            components = [moments(r) for r in new if r.samples]
            residuals = [mean(v) for v in zip(*components)] if components else [None] * 3

            def avg(attr, rows):
                return mean(getattr(r, attr) for r in rows)

            cells.append((
                drone, hz, kernel, group, mode, count, mean(before), mean(after),
                gain(mean(before), mean(after)), *interval(before, after, draws),
                residuals[0], residuals[1],
                avg("cross", [r for r in new if r.samples]) if components else None,
                sum(not r.samples for r in old), sum(not r.samples for r in new),
                *(sum(getattr(b, attr) and not getattr(a, attr)
                      for a, b in zip(old, new)) for attr in FLAGS),
                worst, old[worst].seed, before[worst], after[worst],
                avg("halfway", old), avg("halfway", new),
                max(b.halfway - a.halfway for a, b in zip(old, new)),
                avg("overshoot", old), avg("overshoot", new),
                avg("wobble", old), avg("wobble", new), avg("activity", old), avg("activity", new),
                sum(r.corrected for r in new), sum(r.clipped for r in new),
                max(r.lag_us for r in new), max(r.quant_rad for r in new),
                max(r.correction_rad for r in new),
            ))
    for drone in DRONES:
        def seed_means(mode):
            return [mean(paired[drone, hz, k, g, i][mode].angle
                         for hz, k, g in product(RATES, KERNELS, PRIMARY)) for i in range(count)]

        before = seed_means(BASELINE)
        for mode in modes:
            after = seed_means(mode)
            a, b = mean(before), mean(after)
            primary.append((drone, mode, count, a, b, gain(a, b), *interval(before, after, draws),
                            int(b <= thresholds(a, 0, 0, 0)["primary"])))
    return tsv(cells), tsv(primary)


def archive(name):
    return HERE / f"{name}.tsv.{'xz' if name.startswith('start-') else 'gz'}"


def campaign(name):
    base, count, modes, start = CAMPAIGNS[name]
    smoke = name.startswith("smoke")
    if not smoke and archive(name).exists():
        raise FileExistsError(f"{name} already archived")
    raw = collect(base, count, modes, start, test=smoke)
    paired = checked_rows(raw, count, modes)
    print(f"{name}: {len(paired)} baseline pairs, {len(paired) * (len(modes) + 1)} records")
    if not smoke:
        cells, primary = summaries(paired, count, modes)
        data = raw.encode()
        archive(name).write_bytes(lzma.compress(data) if name.startswith("start-")
                                  else gzip.compress(data, mtime=0))
        (HERE / f"{name}-cells.tsv").write_text(cells)
        (HERE / f"{name}-primary.tsv").write_text(primary)
        print(primary, end="")


ARCHIVES = ("measure", "confirm", "proxy-measure", "proxy-confirm", "start-air",
            "start-ground")


def audit():
    seen = {}
    for name in ARCHIVES:
        base, count, modes, start = CAMPAIGNS[name]
        opener = lzma if name.startswith("start-") else gzip
        raw = opener.decompress(archive(name).read_bytes()).decode()
        paired = checked_rows(raw, count, modes)
        baseline = {k: p[BASELINE] for k, p in paired.items()}
        if (base, start) in seen:
            if baseline != seen[base, start]:
                raise ValueError("repeated diagnostic baseline differs")
        else:
            seeds = {r.seed for r in baseline.values()}
            if any(seeds & {r.seed for r in old.values()}
                   for (other, _), old in seen.items() if other != base):
                raise ValueError("diagnostic and confirmation seeds overlap")
            if any(seeds != {r.seed for r in old.values()}
                   for (other, _), old in seen.items() if other == base and count == 200):
                raise ValueError("the two starts are not paired")
            seen[base, start] = baseline
        for kind, data in zip(("cells", "primary"), summaries(paired, count, modes)):
            if (HERE / f"{name}-{kind}.tsv").read_text() != data:
                raise ValueError(f"summary mismatch: {name}-{kind}")
        print(f"{name}: verified {len(paired)} complete pairs and both summaries")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=(*CAMPAIGNS, "audit"))
    command = parser.parse_args().command
    audit() if command == "audit" else campaign(command)

"""Build the isolated trim harness, run paired simulator flights, and audit the archive."""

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
from statistics import mean, quantiles
import subprocess
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
APPROACH = HERE.parent / "approach"
OUT = ROOT / "build/steady-trim"
ARCHIVE = HERE / "paired.tsv.xz"
CARGO = ["rustup", "run", "1.98.1", "cargo"]
DRONES = ("grand-drone", "petit-drone")
RATES = (1000, 2000)
KERNELS = ("vol", "fixed")
PRIMARY = ("gust", "descent_real")
GROUP_TAGS = dict(gust=0, step=1, descent_real=7, knock=3, low_bat=4, weak_motor=5, late_read=6)
FLAGS = ("crashed", "fell", "stopped", "impacted", "shake")
PROFILES = tuple(f"{scenario}_{speed}" for scenario, speed in product(
    ("live", "frozen"), ("slow", "nominal", "fast"),
))
MODES = ("original", "B", "A", *(f"{v}_{p}" for p in PROFILES for v in ("T", "AT")))
COMPARISONS = (("B", "A"), *((base, change) for p in PROFILES for base, change in (
    ("B", f"T_{p}"), ("B", f"AT_{p}"), (f"T_{p}", f"AT_{p}"),
)))
CAMPAIGN = (2600000, 200)
SMOKE = (2601000, 2)
HOLDOUT = (2700000, 200)
MASK64 = (1 << 64) - 1
PRACTICE_DOMAIN = 0x5452_494D_5052_4143
BOOTSTRAP_SEED = 323
BOOTSTRAPS = 2000


@dataclass(frozen=True)
class Row:
    drone: str
    hz: int
    kernel: str
    group: str
    index: int
    seed: int
    mode: str
    angle: float = 0.0
    delay: float = 0.0
    halfway: float = 0.0
    overshoot: float = 0.0
    wobble: float = 0.0
    activity: float = 0.0
    max_dm: float = 0.0
    samples: int = 0
    crashed: int = 0
    fell: int = 0
    stopped: int = 0
    impacted: int = 0
    shake: int = 0
    stop_us: int = -1
    clicks: int = 0
    blocked: int = 0
    roll: int = 0
    pitch: int = 0
    saturated: int = 0
    changed_frames: int = 0
    practice_flags: int = 0
    practice_seed: int = 0
    practice_clicks: int = 0
    practice_blocked: int = 0
    practice_roll: int = 0
    practice_pitch: int = 0

    @property
    def key(self):
        return self.drone, self.hz, self.kernel, self.group, self.index


def header():
    return [f.name for f in fields(Row)]


def read_rows(raw):
    stream = csv.reader(StringIO(raw), delimiter="\t")
    if next(stream, None) != header():
        raise ValueError("unexpected record header")
    for line in stream:
        yield Row(*(f.type(v) for f, v in zip(fields(Row), line, strict=True)))


def mix(x):
    z = (x + 0x9E37_79B9_7F4A_7C15) & MASK64
    z = ((z ^ (z >> 30)) * 0xBF58_476D_1CE4_E5B9) & MASK64
    z = ((z ^ (z >> 27)) * 0x94D0_49BB_1331_11EB) & MASK64
    return z ^ (z >> 31)


def mixed_seed(base, drone, group, index):
    return mix(base ^ mix((GROUP_TAGS[group] << 32) | index) ^ mix(DRONES.index(drone) + 1))


def validate(row):
    if any(not math.isfinite(getattr(row, f.name)) or getattr(row, f.name) < 0
           for f in fields(Row) if f.type is float):
        raise ValueError(f"invalid metrics: {row}")
    if not 0 <= row.samples <= row.hz * 4 or (row.samples == 0 and row.angle != 90):
        raise ValueError(f"invalid score sample count: {row}")
    if any(getattr(row, flag) not in (0, 1) for flag in (*FLAGS, "saturated")):
        raise ValueError(f"invalid flags: {row}")
    if row.stopped != int(0 <= row.stop_us < 4_500_000) or row.stop_us < -1:
        raise ValueError(f"invalid stop time: {row}")
    if (min(row.clicks, row.blocked, row.changed_frames, row.practice_clicks,
            row.practice_blocked) < 0 or
            max(abs(row.roll), abs(row.pitch), abs(row.practice_roll), abs(row.practice_pitch)) > 60):
        raise ValueError(f"invalid trim accounting: {row}")
    has_practice = "_frozen_" in row.mode
    if not 0 <= row.practice_flags <= 31 or row.practice_seed != (
        mix(row.seed ^ PRACTICE_DOMAIN) if has_practice else 0
    ):
        raise ValueError(f"invalid practice record: {row}")
    if not has_practice and any((row.practice_flags, row.practice_clicks,
                                 row.practice_blocked, row.practice_roll, row.practice_pitch)):
        raise ValueError(f"unexpected practice record: {row}")
    if has_practice:
        expected = (0, 0) if row.practice_flags else (row.practice_roll, row.practice_pitch)
        if (row.roll, row.pitch) != expected or row.clicks or row.blocked:
            raise ValueError(f"unexpected scored trim after practice: {row}")
    if row.mode in {"original", "A", "B"} and any((
        row.roll, row.pitch, row.clicks, row.blocked, row.saturated, row.changed_frames,
    )):
        raise ValueError(f"unexpected untrimmed activity: {row}")


def pair(rows, expected, modes):
    pairs = {}
    for row in rows:
        if row.key not in expected or row.mode not in modes:
            raise ValueError(f"unexpected row: {row}")
        validate(row)
        variants = pairs.setdefault(row.key, {})
        if row.mode in variants:
            raise ValueError(f"duplicate row: {row}")
        variants[row.mode] = row
    if pairs.keys() != expected or any(set(p) != set(modes) for p in pairs.values()):
        raise ValueError("incomplete pairs")
    for variants in pairs.values():
        baseline = variants["B"]
        if any(r.seed != baseline.seed for r in variants.values()):
            raise ValueError(f"mispaired seeds: {baseline.key}")
        if replace(variants["original"], mode="B") != baseline:
            raise ValueError(f"changed baseline: {baseline.key}")
    return pairs


def checked(raw, base, count):
    expected = set(product(DRONES, RATES, KERNELS, GROUP_TAGS, range(count)))
    paired = pair(read_rows(raw), expected, MODES)
    seeds = {drone: set() for drone in DRONES}
    for (drone, hz, kernel, group, index), arms in paired.items():
        check_live_descent(arms)
        seed = mixed_seed(base, drone, group, index)
        if arms["B"].seed != seed:
            raise ValueError(f"wrong mixed seed: {drone} {hz} {kernel} {group} {index}")
        seeds[drone].add(seed)
    if any(len(s) != len(GROUP_TAGS) * count for s in seeds.values()):
        raise ValueError("repeated seeds within a drone")
    return paired, set.union(*seeds.values())


def check_live_descent(arms):
    if arms["B"].group != "descent_real":
        return
    for speed in ("slow", "nominal", "fast"):
        for control, variant in (("B", f"T_live_{speed}"), ("A", f"AT_live_{speed}")):
            if replace(arms[variant], mode=control) != arms[control]:
                raise ValueError(f"live trim changed real descent: {arms[variant]}")


def edit(path, old, new):
    contents = path.read_text()
    if contents.count(old) != 1:
        raise ValueError(f"edit site must occur once: {path.name}: {old}")
    path.write_text(contents.replace(old, new))


def build(work, *, test, negative_control=False):
    for part in ("vol", "fixed", "port", "simu", "drivers"):
        shutil.copytree(ROOT / part / "src", work / part / "src")
        shutil.copy(ROOT / part / "Cargo.toml", work / part)
    src = work / "src"
    shutil.copytree(ROOT / "research/src/bin/integral", src)
    shutil.copy(src / "sim_eval.rs", src / "original_eval.rs")
    for name in ("study.rs", "pilot.rs", "pilot_tests.rs"):
        shutil.copy(HERE / name, src)
    # Share the previous study's ground warm-up verbatim, exposing only its wrapper and constructor.
    warm = (APPROACH / "study.rs").read_text()
    warm = warm[warm.index("/// Ground time"):warm.index("#[derive(Default)]\nstruct Intervention")]
    (src / "ground.rs").write_text(
        "use super::*;\nuse core::f64::consts::TAU;\n"
        "use simu::{alea::Alea, capteurs::Capteurs};\n" + warm,
    )
    edit(src / "ground.rs", "struct Warm<C>", "pub(super) struct Warm<C>")
    edit(src / "ground.rs", "    fn new(inner:", "    pub(super) fn new(inner:")
    (work / "Cargo.toml").write_text("""[workspace]
[package]
name = "trim-study"
version = "0.1.0"
edition = "2021"
[dependencies]
controle = { path = "vol" }
drivers = { path = "drivers" }
fixed = { path = "fixed" }
simu = { path = "simu" }
[profile.release]
opt-level = 2
panic = "abort"
""")
    edit(src / "main.rs", "mod fleets;", "mod fleets;\nmod original_eval;\nmod study;")
    edit(src / "main.rs", "match args.get(1).map(String::as_str) {",
         'match args.get(1).map(String::as_str) {\n        Some("trim") => study::run(&args[2..]),')
    edit(src / "fleets.rs", "fn base_essai(", "pub(crate) fn base_essai(")
    eval_rs = src / "sim_eval.rs"
    edit(eval_rs, "        ctrl.tension(battery.as_ref().map(Battery::voltage_v));",
         "        ctrl.etat(t_us, &avant);\n        ctrl.tension(battery.as_ref().map(Battery::voltage_v));")
    edit(eval_rs, "    let mut wrapped = LateWrapper::new(ctrl, spec.late);",
         "    run_ctrl_scored(spec, hz, ctrl).0\n}\n\n"
         "pub fn run_ctrl_scored<C: Controleur>(spec: &FlightSpec, hz: u32, ctrl: C)"
         " -> (FlightResult, u64, C) {\n    let mut wrapped = LateWrapper::new(ctrl, spec.late);")
    edit(eval_rs, "    acc.finish()\n}", "    let samples = acc.angle_err_n;\n    (acc.finish(), samples, wrapped.inner)\n}")
    args = ["--offline", "--release", "--target-dir", ROOT / "target"]
    if negative_control:
        edit(src / "pilot.rs", "delay_us: 250_000,", "delay_us: 0,")
        check = subprocess.run(
            [*CARGO, "test", *args, "study::pilot::tests::delay_and_minimum_cadence"],
            cwd=work, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        print(check.stdout, end="")
        if check.returncode != 101 or "test result: FAILED. 0 passed; 1 failed" not in check.stdout:
            raise ValueError("missing reaction delay did not fail the intended test")
        return None
    if test:
        subprocess.run([*CARGO, "test", *args, "study::"], cwd=work, check=True)
    subprocess.run([*CARGO, "build", *args], cwd=work, check=True)
    return ROOT / "target/release/trim-study"


def collect(base, count, *, test):
    OUT.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=OUT) as work:
        exe = build(Path(work), test=test)

        def cell(i):
            return subprocess.check_output([exe, "trim", str(i), str(base), str(count)], text=True)

        with ThreadPoolExecutor(max_workers=4) as pool:
            return tsv([header()]) + "".join(pool.map(cell, range(4)))


def effects(baseline, calibrated, trimmed, retrimmed):
    difference = baseline - calibrated
    return (100 * (baseline - trimmed) / difference if difference else None,
            100 * (trimmed - retrimmed) / trimmed if trimmed else None)


def bootstrap(values, draws):
    point = effects(*map(mean, zip(*values)))
    estimates = [effects(*(sum(values[i][col] for i in sample) / len(sample)
                           for col in range(4))) for sample in draws]
    lo, hi = [], []
    for axis, xs in enumerate(zip(*estimates)):
        if point[axis] is None or any(x is None for x in xs):
            lo.append(None)
            hi.append(None)
        else:
            ordered = sorted(xs)
            lo.append(ordered[math.ceil(0.025 * len(xs)) - 1])
            hi.append(ordered[math.ceil(0.975 * len(xs)) - 1])
    return point, tuple(lo), tuple(hi)


def tsv(rows):
    out = StringIO()
    csv.writer(out, delimiter="\t", lineterminator="\n").writerows(rows)
    return out.getvalue()


def percent_change(old, new):
    if old:
        return 100 * (new - old) / old
    return math.inf if new else 0.0


def primary_indices(paired, count, drone, profile, groups):
    modes = ("B", "A", f"T_{profile}", f"AT_{profile}")
    for index in range(count):
        cells = [paired[drone, hz, kernel, group, index]
                 for hz, kernel, group in product(RATES, KERNELS, groups)]
        yield tuple(mean(cell[mode].angle for cell in cells) for mode in modes)


def primary(paired, count):
    rng = random.Random(BOOTSTRAP_SEED)
    draws = [[rng.randrange(count) for _ in range(count)] for _ in range(BOOTSTRAPS)]
    table = [("drone", "profile", "B_deg", "A_deg", "T_deg", "AT_deg", "untrimmed_cal_pct",
              "B_minus_T_deg", "T_minus_AT_deg", "recovery_pct", "recovery_lo", "recovery_hi",
              "remaining_pct", "remaining_lo", "remaining_hi")]
    for drone, profile in product(DRONES, PROFILES):
        indices = list(primary_indices(paired, count, drone, profile, PRIMARY))
        b, a, t, at = map(mean, zip(*indices))
        (recovery, remain), lo, hi = bootstrap(indices, draws)
        table.append((drone, profile, b, a, t, at, -percent_change(b, a), b - t, t - at,
                      recovery, lo[0], hi[0], remain, lo[1], hi[1]))
    return table


def seed_spread(indices):
    for old, new in ((0, 2), (2, 3)):
        cuts = quantiles((r[old] - r[new] for r in indices), n=20, method="inclusive")
        yield from (cuts[0], cuts[9], cuts[18])


def sensitivity(cohorts):
    yield ("seed_base", "n_indices", "drone", "profile", "scope", "B_deg", "A_deg", "T_deg",
           "AT_deg", "recovery_pct", "remaining_pct", "B_minus_T_p05_deg", "B_minus_T_p50_deg",
           "B_minus_T_p95_deg", "T_minus_AT_p05_deg", "T_minus_AT_p50_deg", "T_minus_AT_p95_deg")
    scopes = (("gust_descent", PRIMARY), ("gust", ("gust",)))
    for base, count, paired in cohorts:
        for drone, profile, (scope, groups) in product(DRONES, PROFILES, scopes):
            indices = list(primary_indices(paired, count, drone, profile, groups))
            means = tuple(map(mean, zip(*indices)))
            yield (base, count, drone, profile, scope, *means, *effects(*means),
                   *seed_spread(indices))


def cell_summaries(paired, count):
    fields = ("angle", "delay", "halfway", "overshoot", "wobble", "activity", "max_dm")
    head = ("drone", "hz", "kernel", "group", "old", "new", "n",
            *(f"{attr}_{side}" for attr in fields for side in ("old", "new")),
            "worst_idx", "worst_seed", "worst_old_deg", "worst_new_deg",
            "worst_halfway_ms", "noscore_old", "noscore_new",
            *(f"{flag}_{side}" for flag in FLAGS for side in ("old", "new", "added", "removed")),
            "later_stops", "missed_stops")
    yield head
    for drone, hz, kernel, group in product(DRONES, RATES, KERNELS, GROUP_TAGS):
        cell = [paired[drone, hz, kernel, group, i] for i in range(count)]
        for old, new in COMPARISONS:
            ab = [(p[old], p[new]) for p in cell]
            a, b = max(ab, key=lambda p: p[1].angle - p[0].angle)
            totals = tuple(mean(getattr(p[side], attr) for p in ab)
                           for attr in fields for side in (0, 1))
            safety = tuple(
                value for flag in FLAGS for value in (
                    sum(getattr(x, flag) for x, _ in ab),
                    sum(getattr(y, flag) for _, y in ab),
                    sum(not getattr(x, flag) and getattr(y, flag) for x, y in ab),
                    sum(getattr(x, flag) and not getattr(y, flag) for x, y in ab),
                )
            )
            yield (drone, hz, kernel, group, old, new, count, *totals, a.index, a.seed,
                   a.angle, b.angle, max(y.halfway - x.halfway for x, y in ab),
                   sum(x.samples == 0 for x, _ in ab), sum(y.samples == 0 for _, y in ab),
                   *safety,
                   sum(y.stop_us > x.stop_us >= 0 for x, y in ab),
                   sum(x.stop_us >= 0 > y.stop_us for x, y in ab))


def trim_summaries(paired):
    yield ("drone", "mode", "n", "mean_clicks", "blocked", "saturated", "mean_changed_frames",
           "practice_n", "mean_practice_clicks", "practice_blocked",
           "practice_crashed", "practice_fell", "practice_stopped", "practice_impacted",
           "practice_shake", "practice_saturated_at_end", "zero_trim")
    for drone, mode in product(DRONES, MODES[3:]):
        rows = [p[mode] for key, p in paired.items() if key[0] == drone]
        practice = [r for r in rows if r.practice_seed]
        yield (drone, mode, len(rows), mean(r.clicks for r in rows), sum(r.blocked for r in rows),
               sum(r.saturated for r in rows), mean(r.changed_frames for r in rows), len(practice),
               mean(r.practice_clicks for r in practice) if practice else 0,
               sum(r.practice_blocked for r in practice),
               *(sum(bool(r.practice_flags & (1 << i)) for r in practice) for i in range(5)),
               sum(max(abs(r.practice_roll), abs(r.practice_pitch)) == 60 for r in practice),
               sum((r.roll, r.pitch) == (0, 0) for r in rows))


def screening(cells):
    yield ("drone", "old", "new", "standard", "scope", "metric", "observed", "limit")
    names, *values = cells
    records = [dict(zip(names, row, strict=True)) for row in values]
    for drone, (old, new) in product(DRONES, COMPARISONS):
        rows = [r for r in records if (r["drone"], r["old"], r["new"]) == (drone, old, new)]
        prefix = (drone, old, new)

        def gate(standard, scope, label, value, limit):
            if value > limit + 1e-10:
                return [(*prefix, standard, scope, label, value, limit)]
            return []

        def change(group_rows, metric):
            return percent_change(*(mean(r[f"{metric}_{side}"] for r in group_rows)
                                    for side in ("old", "new")))

        yield from gate("#323", "primary", "angle_pct",
                        change([r for r in rows if r["group"] in PRIMARY], "angle"), -10)
        for group in GROUP_TAGS:
            yield from gate("#323", f"group:{group}", "angle_pct",
                            change([r for r in rows if r["group"] == group], "angle"), 2)
        for r in rows:
            group = r["group"]
            scope = f'{r["hz"]}/{r["kernel"]}/{group}'
            for standard, limit in (("#323", 2), ("#313", 5)):
                yield from gate(standard, scope, "angle_pct", change([r], "angle"), limit)
            for flag in FLAGS:
                yield from gate("#323", scope, f"{flag}_added", r[f"{flag}_added"], 0)
                if flag in ("crashed", "fell", "stopped"):
                    yield from gate("#313", scope, f"{flag}_added", r[f"{flag}_added"], 0)
            for metric in ("later_stops", "missed_stops"):
                yield from gate("#323", scope, metric, r[metric], 0)
            if group != "weak_motor":
                yield from gate("#323", scope, "stopped_new", r["stopped_new"], 0)
            yield from gate("#313", scope, "activity_pct", change([r], "activity"), 10)
            if group == "weak_motor":
                yield from gate("#313", scope, "weak_angle_pct", change([r], "angle"), -30)
            if group == "descent_real":
                yield from gate("#313", scope, "wobble_pct", change([r], "wobble"), 5)
            if group == "step":
                yield from gate("#323", scope, "halfway_pct", change([r], "halfway"), 1)
                yield from gate("#323", scope, "overshoot_points",
                                r["overshoot_new"] - r["overshoot_old"], 1)
                yield from gate("#313", scope, "halfway_pct", change([r], "halfway"), 5)
                yield from gate("#313", scope, "overshoot_pct", change([r], "overshoot"), 5)
                yield from gate("#313", scope, "worst_halfway_ms", r["worst_halfway_ms"], 15)


def earlier_seeds():
    old = set()
    for path in sorted(APPROACH.glob("*.tsv.*")):
        opener = {".xz": lzma.open, ".gz": gzip.open}[path.suffix]
        with opener(path, "rt") as source:
            rows = csv.DictReader(source, delimiter="\t")
            old.update(int(r["seed"]) for r in rows if r["mode"] == "baseline")
    if not old:
        raise ValueError("earlier seed archives unavailable")
    return old


def seed_report(paired, new):
    earlier = earlier_seeds()
    seen = set(earlier)
    for base, count in (SMOKE, CAMPAIGN, HOLDOUT):
        scored = {mixed_seed(base, d, g, i)
                  for d, g, i in product(DRONES, GROUP_TAGS, range(count))}
        practice_domain = {mix(seed ^ PRACTICE_DOMAIN) for seed in scored}
        if scored & practice_domain or seen & (scored | practice_domain):
            raise ValueError(f"seed domains overlap at {base}")
        seen.update(scored | practice_domain)
    practice = {r.practice_seed for modes in paired.values() for r in modes.values()
                if "_frozen_" in r.mode}
    if practice != {mix(seed ^ PRACTICE_DOMAIN) for seed in new}:
        raise ValueError("practice seeds differ from the expected domain")
    expected = len(paired) // (len(KERNELS) * len(RATES))
    return (f"{expected} drone/group/index assignments, {len(new)} distinct mixed seeds, "
            f"{expected - len(new)} cross-drone collisions, {len(practice)} distinct practice "
            f"seeds, 0 overlaps between smoke, campaign, holdout and {len(earlier)} earlier seeds")


def reports(paired, count):
    cells = list(cell_summaries(paired, count))
    return {"primary.tsv": tsv(primary(paired, count)), "cells.tsv": tsv(cells),
            "trim.tsv": tsv(trim_summaries(paired)), "screen.tsv": tsv(screening(cells))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("smoke", "campaign", "audit", "negative-control",
                                            "sensitivity"))
    command = parser.parse_args().command
    if command == "negative-control":
        OUT.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=OUT) as work:
            build(Path(work), test=False, negative_control=True)
        return
    if command == "sensitivity":
        with lzma.open(ARCHIVE, "rt") as source:
            campaign, _ = checked(source.read(), *CAMPAIGN)
        holdout, seeds = checked(collect(*HOLDOUT, test=False), *HOLDOUT)
        print(seed_report(holdout, seeds))
        path = HERE / "seed-sensitivity.tsv"
        path.write_text(tsv(sensitivity([(*CAMPAIGN, campaign), (*HOLDOUT, holdout)])))
        print(f"{command}: {len(holdout)} fresh paired flights, {len(holdout) * len(MODES)} records")
        return
    base, count = SMOKE if command == "smoke" else CAMPAIGN
    if command == "audit":
        with lzma.open(ARCHIVE, "rt") as source:
            raw = source.read()
    else:
        raw = collect(base, count, test=(command == "smoke"))
    paired, seeds = checked(raw, base, count)
    print(f"{command}: {len(paired)} paired flights, {len(paired) * len(MODES)} records")
    print(seed_report(paired, seeds))
    if command != "smoke":
        for name, result in reports(paired, count).items():
            path = HERE / name
            if command == "campaign":
                path.write_text(result)
            elif path.read_text() != result:
                raise ValueError(f"archive summary differs: {name}")
    if command == "campaign":
        ARCHIVE.write_bytes(lzma.compress(raw.encode(), preset=6))


if __name__ == "__main__":
    main()

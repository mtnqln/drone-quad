"""Issue 363: are the motors powered longer on the ground since the integral change (PR 317)?

Old (76da959^), new (76da959) and a later kernel (c211a90) fly the same seeds.
Usage, from the repository root, with cargo set up as in SOURCES.md:
    python3 -B software/research/ground363.py > software/research/ground-363.txt
Rows of each flight stay in software/build/ground363/. Simulation only.
"""
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

SOFTWARE = Path(__file__).resolve().parents[1]
OUT = SOFTWARE / "build" / "ground363"
VERSIONS = {"old": "76da959^", "new": "76da959", "later": "c211a90"}
# study: flights per cell, first seed. Both drones and both kernels share the seeds.
STUDIES = {"hard": (30000, 2800000), "backs": (5000, 2830000), "faults": (1000, 2840000)}
NUMBERS = {
    "hard": ["reason", "stop", "touching", "over", "powered", "horizon", "effort", "ended_over", "guard", "end", "recovers"],
    "backs": ["powered", "on_back", "cut", "reason", "height"],
    "faults": ["powered", "on_back", "cut", "reason", "height"],
}
# Changes to the new kernel, to find the cause and a fix.
CANDIDATES = ("notrim", "confirmed", "delay3", "delay6")
CARGO = ["nice", "rustup", "run", "1.98.1", "cargo", "build", "--offline", "--release", "-p", "research",
         "--features", "shadow", "--bin", "ground", "--manifest-path", str(SOFTWARE / "Cargo.toml")]


def build():
    target = Path(os.environ.get("CARGO_TARGET_DIR", SOFTWARE / "target")).resolve()
    for name, commit in VERSIONS.items():
        kernels = OUT / name
        shutil.rmtree(kernels, ignore_errors=True)
        kernels.mkdir(parents=True)
        tar = subprocess.check_output(["git", "-C", str(SOFTWARE.parent), "archive", commit, "software/vol/src", "software/fixed/src"])
        subprocess.run(["tar", "x", "-C", str(kernels), "--strip-components=1"], input=tar, check=True)
        compile_ground(name, target)
    for name in CANDIDATES:
        kernels = OUT / name
        shutil.rmtree(kernels, ignore_errors=True)
        shutil.copytree(OUT / "new", kernels)
        patch(kernels, name)
        compile_ground(name, target)


def compile_ground(name, target):
    subprocess.run(CARGO, env={**os.environ, "KERNELS": str(OUT / name), "CARGO_TARGET_DIR": str(target)}, check=True)
    shutil.copy2(target / "release" / "ground", OUT / f"ground-{name}")


def run(version, study, seconds=None):
    n, first = STUDIES[study]
    path = OUT / f"{study}-{version}{seconds or ''}.tsv"
    env = {**os.environ, "GROUND_S": str(seconds)} if seconds else None
    with path.open("w") as out:
        subprocess.run(["nice", str(OUT / f"ground-{version}"), study, str(n), str(first)], stdout=out, env=env, check=True)
    cells = {}
    for line in path.read_text().splitlines():
        drone, kernel, case, seed, *values = line.split("\t")
        row = {k: v if k == "reason" else float(v) for k, v in zip(NUMBERS[study], values, strict=True)}
        cells.setdefault((drone, kernel, case), {})[int(seed)] = row
    return cells


def spread(values):
    """n, mean, median, 90 %, 99 %, worst."""
    v = sorted(values)
    if not v:
        return "n 0"
    q = lambda p: v[int((len(v) - 1) * p)]
    return f"n {len(v)} mean {statistics.fmean(v):.1f} p50 {q(.5):.1f} p90 {q(.9):.1f} p99 {q(.99):.1f} max {v[-1]:.1f}"


def sign(plus, minus):
    """Exact two-sided sign test (McNemar for pairs of yes or no)."""
    n = plus + minus
    if not n:
        return 1.0
    log = lambda k: math.lgamma(n + 1) - math.lgamma(k + 1) - math.lgamma(n - k + 1) - n * math.log(2)
    return min(1.0, 2 * sum(math.exp(log(k)) for k in range(min(plus, minus) + 1)))


def yes(name, a, b, test):
    """Counts of a property, and the pairs where only one version has it."""
    old, new = sum(map(test, a)), sum(map(test, b))
    gained = sum(test(y) and not test(x) for x, y in zip(a, b))
    lost = sum(test(x) and not test(y) for x, y in zip(a, b))
    print(f"  {name}: old {old} new {new} (only new {gained}, only old {lost}, p {sign(gained, lost):.3f})")


def paired(name, a, b, field):
    d = [y[field] - x[field] for x, y in zip(a, b)]
    mean = statistics.fmean(d)
    half = 1.96 * statistics.stdev(d) / math.sqrt(len(d))
    up, down = sum(x > 0.75 for x in d), sum(x < -0.75 for x in d)
    print(f"  {name} new-old per flight: mean {mean:+.3f} ms (95 % {mean - half:+.3f} to {mean + half:+.3f}), "
          f"longer {up}, shorter {down}, p {sign(up, down):.3f}, total {sum(x[field] for x in a):.0f} -> {sum(y[field] for y in b):.0f} ms")


def hard(a, b):
    wreck = lambda r: 0 <= r["over"] < 16
    cut = lambda r: r["stop"] >= 0 or r["guard"] >= 0
    stopped_at = lambda r: min([t for t in (r["stop"], r["guard"]) if t >= 0], default=math.inf)
    yes("tipped over 60 degrees on the ground", a, b, wreck)
    yes("tipped and no cut ever", a, b, lambda r: wreck(r) and not cut(r))
    yes("powered while over, before any cut", a, b, lambda r: r["powered"] > 0)
    for limit in (50, 200, 1000):
        yes(f"powered over more than {limit} ms", a, b, lambda r: r["powered"] > limit)
    yes("still powered and over at 16 s", a, b, lambda r: r["ended_over"] == 1)
    paired("powered over", a, b, "powered")
    for name, rows in (("old", a), ("new", b)):
        print(f"  powered ms when above 0, {name}: {spread([r['powered'] for r in rows if r['powered'] > 0])}")
        delays = [1000 * (stopped_at(r) - r["over"]) for r in rows if wreck(r) and stopped_at(r) >= r["over"] and cut(r)]
        print(f"  ms from tipping to a later cut, {name}: {spread(delays)}")
        print(f"  motor-seconds over before the cut, {name}: {sum(r['effort'] for r in rows):.2f}")
    yes("any stop asked", a, b, lambda r: r["stop"] >= 0)
    yes("stop not needed (recovers without it)", a, b, lambda r: r["recovers"] == 1)
    yes("stop not shown unneeded", a, b, lambda r: r["recovers"] == 0)
    both = [(x, y) for x, y in zip(a, b) if cut(x) and cut(y)]
    later = sum(stopped_at(y) > stopped_at(x) + 0.1 for x, y in both)
    sooner = sum(stopped_at(y) < stopped_at(x) - 0.1 for x, y in both)
    print(f"  cut in both: {len(both)}, later by 0.1 s: {later}, sooner by 0.1 s: {sooner}, p {sign(later, sooner):.3f}")


def faults(a, b):
    yes("never cut", a, b, lambda r: r["cut"] < 0)
    both = [(x, y) for x, y in zip(a, b) if x["cut"] >= 0 and y["cut"] >= 0]
    later = [y["cut"] - x["cut"] for x, y in both if y["cut"] > x["cut"] + 20]
    sooner = [x["cut"] - y["cut"] for x, y in both if y["cut"] < x["cut"] - 20]
    print(f"  cut in both: {len(both)}, later by 20 ms: {len(later)} (max {max(later, default=0):.0f}), "
          f"sooner: {len(sooner)} (max {max(sooner, default=0):.0f})")
    for name, rows in (("old", a), ("new", b)):
        print(f"  ms to cut, {name}: {spread([r['cut'] for r in rows if r['cut'] >= 0])}")
        print(f"  powered ms over 60 degrees when above 0, {name}: {spread([r['powered'] for r in rows if r['powered'] > 0])}")
    paired("powered over", a, b, "powered")
    yes("powered on its back", a, b, lambda r: r["on_back"] > 0)


def patch(root, variant):
    """Candidate changes to the new kernel, in `root`/vol and `root`/fixed. They are not applied to the repository."""
    def sub(name, old, new, count=1):
        path = root / name
        text = path.read_text()
        assert text.count(old) == count, (name, old)
        path.write_text(text.replace(old, new))

    cascade, control = "vol/src/cascade.rs", "fixed/src/control.rs"
    if variant == "notrim":
        for name in (cascade, control):
            sub(name, "self.trim = calm\n", "self.trim = false && calm\n")
    elif variant == "confirmed":
        sub(cascade, "    trim: bool,\n    previous", "    trim: bool,\n    pub(crate) proven: bool,\n    previous")
        sub(cascade, "            trim: false,\n", "            trim: false,\n            proven: false,\n", 2)
        sub(cascade, "let calm = throttle >= 0.22\n", "let calm = self.proven\n            && throttle >= 0.22\n")
        sub(control, "    trim: bool,\n", "    trim: bool,\n    pub(crate) proven: bool,\n")
        sub(control, "let calm = throttle >= 220_000", "let calm = self.proven && throttle >= 220_000")
        sub("vol/src/vol.rs", "            let out = self\n                .pid\n",
            "            self.pid.proven = self.safety.takeoff_confirmed;\n            let out = self\n                .pid\n")
        sub("vol/src/safety.rs", "    takeoff_confirmed: bool,\n    accel_ready", "    pub(crate) takeoff_confirmed: bool,\n    accel_ready")
        sub("fixed/src/lib.rs", "let drive = self.pid.step(", "self.pid.proven = self.safety.confirmed;\n            let drive = self.pid.step(")
        sub("fixed/src/safety.rs", "\n    confirmed: bool,", "\n    pub(crate) confirmed: bool,")
    else:  # delayN: the extra integral only after N s of throttle above its gate
        seconds = int(variant.removeprefix("delay"))
        sub(cascade, "    trim: bool,\n    previous", "    trim: bool,\n    loaded_s: f32,\n    previous")
        sub(cascade, "            trim: false,\n", "            trim: false,\n            loaded_s: 0.,\n", 2)
        sub(cascade, "        self.trim = false;\n", "        self.trim = false;\n        self.loaded_s = 0.;\n")
        sub(cascade, "let calm = throttle >= 0.22\n",
            "if throttle < 0.08 {\n            self.loaded_s = 0.;\n        } else if throttle >= 0.22 {\n"
            f"            self.loaded_s += dt;\n        }}\n        let calm = self.loaded_s >= {seconds}.\n            && throttle >= 0.22\n")
        sub(control, "    trim: bool,\n", "    trim: bool,\n    loaded_us: u32,\n")
        sub(control, "let calm = throttle >= 220_000",
            "if throttle < 80_000 {\n            self.loaded_us = 0;\n        } else if throttle >= 220_000 {\n"
            "            self.loaded_us = self.loaded_us.saturating_add(dt);\n        }\n"
            f"        let calm = self.loaded_us >= {seconds}_000_000 && throttle >= 220_000")


def cuts(name, a, b):
    """All takeoff trials: cuts of version `a` that `b` misses or makes later."""
    pairs = [(a[key][s], b[key][s]) for key in a for s in a[key]]
    lost = [y for x, y in pairs if x["cut"] >= 0 and y["cut"] < 0]
    print(f"{name}: {len(pairs)} trials, never cut old {sum(x['cut'] < 0 for x, _ in pairs)} other "
          f"{sum(y['cut'] < 0 for _, y in pairs)}, cuts lost {len(lost)}, gained {sum(x['cut'] < 0 <= y['cut'] for x, y in pairs)}, "
          f"later by 20 ms {sum(0 <= x['cut'] < y['cut'] - 20 for x, y in pairs)}, "
          f"highest point of a lost one {max((y['height'] for y in lost), default=0):.2f} m")


def angles():
    """The benefit of PR 317: angle error (degrees) with the fleets of `integral round2`."""
    print("\n== angle error, degrees, mean of the fleets of `integral round2` ==")
    runs = {}
    for name in ("new", "notrim", "confirmed", "delay3", "delay6"):
        tree = OUT / f"tree-{name}"
        shutil.rmtree(tree, ignore_errors=True)
        tree.mkdir()
        tar = subprocess.check_output(["git", "-C", str(SOFTWARE.parent), "archive", VERSIONS["later"], "software", "partage", "outils"])
        subprocess.run(["tar", "x", "-C", str(tree)], input=tar, check=True)
        if name != "new":
            patch(tree / "software", name)
        build_args = CARGO[:CARGO.index("-p")] + ["-p", "research", "--bin", "integral"]
        subprocess.run(build_args, cwd=tree / "software", env={**os.environ, "CARGO_TARGET_DIR": str(tree / "target")}, check=True)
        runs[name] = subprocess.Popen(["nice", str(tree / "target/release/integral"), "round2", str(OUT / f"angles-{name}.tsv")],
                                      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for name, process in runs.items():
        assert process.wait() == 0, name
        head, *rows = [line.split("\t") for line in (OUT / f"angles-{name}.tsv").read_text().splitlines()]
        rows = [dict(zip(head, row)) for row in rows]
        text = []
        for drone in ("grand-drone", "petit-drone"):
            for group in ("weak_motor", "atk_damaged_prop"):
                v = [float(r["angle_err_deg"]) for r in rows if (r["drone"], r["group"]) == (drone, group) and r["set"] != "margin"]
                text.append(f"{drone} {group} {statistics.fmean(v):.2f}")
        print(f"{name}: " + ", ".join(text))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    build()
    print("Issue 363. Kernels " + ", ".join(f"{k} = {v}" for k, v in VERSIONS.items()) + ". Simulation only.")
    for study, (n, first) in STUDIES.items():
        old, new, later = (run(v, study) for v in VERSIONS)
        print(f"\n== {study}: seeds {first} to {first + n - 1} ==")
        for key in old:
            a, b, c = ([cells[key][s] for s in sorted(old[key])] for cells in (old, new, later))
            assert len(a) == len(b) == len(c) == n
            print(f"\n{' | '.join(key)} (identical rows old/new {sum(map(dict.__eq__, a, b))}, new/later {sum(map(dict.__eq__, b, c))} of {n})")
            (hard if study == "hard" else faults)(a, b)
            if b != c:
                print("  later against new:")
                (hard if study == "hard" else faults)(b, c)
        sys.stdout.flush()
    print("\n== takeoff trials, all drones, kernels and faults, against old ==")
    old = run("old", "faults")
    for name in ("new", *CANDIDATES):
        cuts(name, old, run(name, "faults"))
    cuts("new, trials of 20 s instead of 7 s", run("old", "faults", 20), run("new", "faults", 20))
    sys.stdout.flush()
    angles()


if __name__ == "__main__":
    main()

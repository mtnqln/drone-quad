"""Issue 320. Prepare an isolated host build with safety telemetry. No edits to flight crates."""
import csv
from collections import Counter, defaultdict
from itertools import product
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "build/sidepush"


def edit(file, *pairs):
    path = OUT / file
    text = path.read_text()
    for before, after in pairs:
        if text.count(before) != 1:
            raise ValueError(f"Check instrumentation site {file}: {before}")
        text = text.replace(before, after)
    path.write_text(text)


def prepare():
    for part in ("vol", "fixed", "simu", "port"):
        dest = OUT / part
        shutil.copytree(ROOT / part / "src", dest / "src", dirs_exist_ok=True)
        shutil.copyfile(ROOT / part / "Cargo.toml", dest / "Cargo.toml")
    (OUT / "Cargo.toml").write_text("""
[workspace]
[package]
name = "sidepush"
version = "0.1.0"
edition = "2021"
[[bin]]
name = "sidepush"
path = "../../research/sidepush.rs"
[dependencies]
controle = {path = "vol"}
fixed = {path = "fixed"}
simu = {path = "simu"}
""")

    # Read the gate inputs at the actual comparison, after confirmation can change.
    for file in ("vol/src/vol.rs", "fixed/src/lib.rs"):
        edit(file, ("    safety: Safety,", "    pub safety: Safety,"))
    field = ("pub(crate) struct Safety {", "pub struct Safety { pub inputs: [f64;7],")
    method = """impl Safety {
        pub fn trace(&self) -> (bool, [u32; 11]) {
            (self.CONFIRMED, [TIMERS])
        }
    """
    edit("vol/src/safety.rs", field,
         ("armed: false,", "inputs: [0.;7], armed: false,"),
         ("impl Safety {", method.replace("CONFIRMED", "takeoff_confirmed").replace("TIMERS", """
            self.blocked_us, self.diagonal_us, self.corner_us, self.inverted_us,
            self.runaway_us[0].max(self.runaway_us[1]), self.runaway_us[2],
            self.spiral_us, self.spin_us, self.tumble_us[0].max(self.tumble_us[1]),
            self.tumble_us[2], self.flip_us""")),
         ("let stuck =", """self.inputs = [throttle,dx,dy,rc0-gyro[0],rc1-gyro[1],
             gyro[0],gyro[1]].map(f64::from);
         let stuck ="""))
    edit("fixed/src/safety.rs", field,
         ("pub fn check(", "pub(crate) fn check("),
         ("impl Safety {", method.replace("CONFIRMED", "confirmed").replace("TIMERS", """
            self.blocked, self.diagonal, self.corner, self.inverted,
            self.axes[0].runaway.max(self.axes[1].runaway), self.axes[2].runaway,
            self.spiral, self.spin, self.axes[0].tumble.max(self.axes[1].tumble),
            self.axes[2].tumble, self.flip""")),
         ("let stuck =", """self.inputs = [throttle as i32,d[0],d[1],drive.error[0],
             drive.error[1],gyro[0],gyro[1]].map(|x| f64::from(x)/1e6);
         let stuck ="""))

    # Expose the simulator's contact rig. A finite, softer hold uses the existing
    # spring and damper equations with adjustable natural frequency in rad/s.
    edit("simu/src/faults.rs",
         ("struct ContactBody {", "pub struct ContactBody { pub hold: Option<f64>,"),
         ("    etat: Etat,\n    force: V3,", "    pub etat: Etat,\n    pub force: V3,"),
         ("    pin_flat: Option", "    pub pin_flat: Option"),
         ("fn new(p: ParamsPhysique, start:", "pub fn new(p: ParamsPhysique, start:"),
         ("fn step(&mut self, commands: V4,", "pub fn step(&mut self, commands: V4,"),
         ("etat: start,", "hold: None, etat: start,"),
         ("let k_p = p.masse * 160.0 * 160.0;", "let k_p = p.masse * self.hold.unwrap_or(160.).powi(2);"),
         ("let k_r = p.inertie[axis] * 140.0 * 140.0;",
          "let k_r = p.inertie[axis] * self.hold.unwrap_or(140.).powi(2);"))


def summarize(path):
    """Check coverage and retain one row per strength, including the worst joint samples."""
    groups = defaultdict(list)
    with path.open() as stream:
        for row in csv.DictReader(stream, delimiter=" "):
            groups[row["case"], row["level"]].append(row)

    flags = ["false", "true"]
    cells = list(product(["grand-drone", "petit-drone"], ["1000", "2000"], flags))
    expected = set(product(cells, flags, ["-1", "1"]))
    reasons = ["Blocked", "WildTakeoff", "Crash", "UpsideDown"]
    timers = "blocked diagonal corner inverted runaway yaw_run spiral spin tumble yaw_tumble flip".split()
    if len(groups) != 109:
        raise ValueError(f"Incomplete strength grid: {len(groups)}")
    writer = csv.writer(sys.stdout, delimiter="\t", lineterminator="\n")
    writer.writerow(["case", "level", "first_seed", "runs", *reasons, "other", "off_contact",
                     "cuts_by_cell", "max_error_rad", "max_tilt_rad", "max_blocked_us",
                     "blocked_margin_us", *timers[1:],
                     *[f"{phase}_{key}" for phase in ("pre", "post")
                       for key in ("joint", "dt", "dd", "de", "dg")]])
    for index, ((name, level), rows) in enumerate(groups.items()):
        def cell(r):
            return r["drone"], r["hz"], r["fixed"]

        first = 1_800_000 + 8 * index
        if (len(rows) != len(expected)
                or {(cell(r), r["warm"], r["sign"]) for r in rows} != expected
                or [int(r["seed"]) for r in rows] != [first + i // 4 for i in range(32)]):
            raise ValueError(f"Bad coverage for {name} {level}")
        cuts = [r for r in rows if r["stop"] != "none"]
        counts = Counter(r["stop"] for r in cuts)
        cells_hit = Counter(cell(r) for r in cuts)
        peaks = [max(int(r[key]) for r in rows) for key in timers]
        margins = []
        for phase in ("pre_", "post_"):
            worst = max(rows, key=lambda r: float(r[phase + "joint"]))
            margins.extend([worst[phase + key] for key in ("joint", "dt", "dd", "de", "dg")]
                           if float(worst[phase + "joint"]) else ["NA"] * 5)
        writer.writerow([name, level, first, len(rows), *(counts[k] for k in reasons),
                         len(cuts) - sum(counts[k] for k in reasons),
                         sum(r["at_contact"] == "false" for r in cuts),
                         ",".join(str(cells_hit[key]) for key in cells),
                         max(float(r["error"]) for r in rows), max(float(r["tilt"]) for r in rows),
                         peaks[0], 580000 - peaks[0], *peaks[1:], *margins])


if __name__ == "__main__":
    if len(sys.argv) == 1:
        prepare()
    else:
        summarize(Path(sys.argv[1]))

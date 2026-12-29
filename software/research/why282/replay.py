"""Build and run paired diagnostic replays from a pinned, disposable archive."""

import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BUILD = HERE / "build"
REVISION = "dd4931cd2e7d3e59abb7c10d84086f766563b1ff"
CRATES = ("research", "vol", "fixed", "m3", "simu", "simu/log", "port", "log")
HISTORICAL = (("grand", "hard", 2400000, 3000), ("petit", "hard", 2410000, 3000),
              ("grand", "gentle", 2420000, 2000), ("petit", "gentle", 2422000, 2000))
FRESH = (("grand", "hard", 2500000, 10000), ("petit", "hard", 2510000, 10000),
         ("grand", "gentle", 2520000, 2000), ("petit", "gentle", 2522000, 2000))
FAULTS = (("grand", "wiring", 2524000, 2000), ("petit", "wiring", 2542000, 2000),
          ("grand", "back", 2560000, 3000), ("petit", "back", 2563000, 3000),
          ("grand", "loss", 2566000, 2000), ("petit", "loss", 2568000, 2000))
VARIANTS = ("base", "rule", "base-trace", "rule-trace")


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"expected one hook {old!r}, found {text.count(old)}")
    return text.replace(old, new)


def powered_prefix(tipped_powered, *, cut=None, guard=None, end=None):
    """Count eligible ticks strictly before the first termination boundary."""
    last = min(t for t in (cut, guard, end, len(tipped_powered)) if t is not None)
    return sum(tipped_powered[:last])


def strict_pairs(left, right):
    def keyed(rows):
        result = {}
        for row in rows:
            key = row["seed"], row["int"]
            if key in result:
                raise ValueError(f"duplicate flight {key}")
            result[key] = row
        return result

    left, right = keyed(left), keyed(right)
    if not left or left.keys() != right.keys():
        raise ValueError("unmatched or empty flight block")
    return [(row, right[key]) for key, row in left.items()]


def run(args, cwd=ROOT, **kwargs):
    return subprocess.run(args, cwd=cwd, check=True, **kwargs)


def cargo(software, *args):
    env = os.environ.copy()
    env.setdefault("RUSTUP_HOME", "/home/mtnqln/projects/drone/drone-quad/build/rust/rustup")
    env["CARGO_HOME"] = str(ROOT / "software/build/cargo")
    env["CARGO_TARGET_DIR"] = str(software.parent / "target")
    env["CARGO_BUILD_JOBS"] = "4"
    env.pop("KERNELS", None)
    run(["nice", "rustup", "run", "1.98.1", "cargo", *args], cwd=software, env=env)


def rewrite(path, old, new):
    path.write_text(replace_once(path.read_text(), old, new))


def prepare(variant):
    dest = BUILD / variant
    # Stage into a new directory so a failed preparation cannot reuse a stale binary.
    if dest.exists():
        shutil.rmtree(dest)
    dest.mkdir(parents=True)
    items = ["Cargo.toml", "Cargo.lock", *[name for name in CRATES if name != "simu/log"]]
    archive = run(["git", "archive", REVISION, *[f"software/{name}" for name in items]],
                  stdout=subprocess.PIPE).stdout
    run(["tar", "-xf", "-", "-C", dest], input=archive)
    software = dest / "software"
    manifest = software / "Cargo.toml"
    original = manifest.read_text()
    members = re.search(r"^members = .+$", original, re.MULTILINE).group()
    original = replace_once(original, members, "members = " + json.dumps(CRATES))
    manifest.write_text(original.split("[profile.dev.package.virtual]")[0])
    rule = variant.startswith("rule")
    traced = variant.endswith("trace")
    research = software / "research"
    if rule:
        run(["patch", "--batch", "--forward", "-p1", "-i", HERE.parent / "rejected-rule4-282.patch"], cwd=dest)
        rewrite(software / "vol/src/safety.rs", "const WAIT_PART: f32 = 0.9;",
                "const WAIT_PART: f32 = 1.0;")
        rewrite(software / "fixed/src/safety.rs", "const WAIT_PERCENT2: i64 = 81;",
                "const WAIT_PERCENT2: i64 = 100;")
    if variant == "rule-native":
        for kernel, fixture in (("vol", "float_fixture.rs"), ("fixed", "int_fixture.rs")):
            path = software / kernel / "src/safety.rs"
            rewrite(path, "mod fourth_rule {", "mod fourth_rule {\n" + (HERE / fixture).read_text())
    if traced:
        from instrument import instrument
        for kernel in ("vol", "fixed"):
            path = software / kernel / "src/safety.rs"
            (research / f"why282-{kernel}.rs").write_text(instrument(path.read_text(), kernel, rule))
        rewrite(research / "build.rs", "let mut text: String = fs::read_to_string(&path)", """
            let input = if file == "safety.rs" {
                let staged = format!("why282-{name}.rs");
                println!("cargo:rerun-if-changed={staged}");
                std::path::PathBuf::from(staged)
            } else {
                path.clone()
            };
            let mut text: String = fs::read_to_string(&input)""".strip())
    shutil.copyfile(HERE / "trace.rs", research / "src/why282_trace.rs")
    with (research / "src/shadow.rs").open("a") as file:
        file.write("""
#[path = "why282_trace.rs"]
pub mod why282;

pub fn pending_stop() -> bool {
    LAST.get().is_some()
}
""")
    takeoff = research / "src/takeoff.rs"
    rewrite(takeoff, "    reason: Option<&'static str>,",
            "    reason: Option<&'static str>,\n"
            "    pub study_angles: Option<V3>,\n    pub study_motors: V4,")
    rewrite(takeoff, "            reason: None,",
            "            reason: None,\n            study_angles: None,\n"
            "            study_motors: [0.; 4],")
    rewrite(takeoff, "        self.confirmed |= o.confirmed && !o.off;",
            "        self.study_angles = o.angles;\n        self.study_motors = o.motors;\n"
            "        self.confirmed |= o.confirmed && !o.off;")
    healthy = research / "src/lostprop/healthy.rs"
    rewrite(healthy, "        let reading = world.sense(t_us);",
            """        #[cfg(feature = "shadow")]
        if crate::shadow::why282::loss_at(k) {
            world.body.bad = (k % 4) as usize;
            world.body.fault = super::plant::Fault::Propeller;
            world.body.since_s = 0.;
        }
        let reading = world.sense(t_us);""")
    runner = research / "src/bin/why282"
    runner.mkdir()
    shutil.copyfile(HERE / "runner.rs", runner / "mod.rs")
    bin_source = research / "src/bin/takeoff.rs"
    rewrite(bin_source, "fn main() {", "mod why282;\n\nfn main() {")
    arm = '        Some("loss")'
    rewrite(bin_source, arm, '        Some("why282") => why282::run(&args[1..]),\n' + arm)
    rewrite(bin_source, "n.div_ceil(6)", "n.div_ceil(4)")
    return software


def rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def air(row):
    stop, over = float(row["stop"]), float(row["over"])
    return (0 <= stop < 16 and row["ground"] == "0"
            and not (0 <= over < 16 and stop > over))


def wrong(row):
    return air(row) and row["wrong"] == "1"


def file_for(variant, drone, load, seed):
    suffix = f"-{seed}" if seed >= 2500000 else ""
    return BUILD / f"{variant}-{drone}-{load}{suffix}.csv"


def matches(block, variant):
    drone, load, seed, count = block
    traced = rows(file_for(variant + "-trace", drone, load, seed))
    plain = rows(file_for(variant, drone, load, seed))
    end = seed + count * (9 if load == "wiring" else 1)
    expected = {(str(s), str(i)) for s in range(seed, end) for i in range(2)}
    if {(r["seed"], r["int"]) for r in traced} != expected:
        raise ValueError(f"incomplete flight block {block}, {variant}")
    for old, new in strict_pairs(plain, traced):
        if any(value != new[key] for key, value in old.items() if not key.startswith("obs_")):
            raise ValueError(f"trace diverged in {block}, {variant}: {old} != {new}")
        if (new["reason"] != "-") != (new["obs_site"] != "-"):
            raise ValueError(f"missing or spurious first-cut attribution: {new}")
    return traced


def execute(variant, block):
    drone, load, seed, count = block
    binary = BUILD / variant / "target/release/takeoff"
    path = file_for(variant, drone, load, seed)
    temp = path.with_suffix(".partial")
    with temp.open("w") as file:
        run(["nice", binary, "why282", drone, load, str(seed), str(count)], stdout=file)
    temp.replace(path)


def campaign(blocks, skip_build):
    def run_variant(variant):
        if not skip_build:
            prepare_and_build(variant)
        for block in blocks:
            execute(variant, block)

    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(run_variant, VARIANTS))
    for block in blocks:
        matches(block, "base")
        matches(block, "rule")


def prepare_and_build(variant):
    cargo(prepare(variant), "build", "--offline", "--release", "-p", "research",
          "--features", "shadow", "--bin", "takeoff")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--historical", action="store_true")
    action.add_argument("--fresh", action="store_true")
    action.add_argument("--summarize", action="store_true")
    action.add_argument("--build", choices=VARIANTS)
    action.add_argument("--native-tests", action="store_true")
    parser.add_argument("--skip-build", action="store_true")
    args = parser.parse_args()
    if args.build:
        prepare_and_build(args.build)
        return
    if args.native_tests:
        cargo(prepare("rule-native"), "test", "--offline", "--release",
              "-p", "controle", "-p", "fixed", "--lib", "fourth_rule")
        cargo(BUILD / "rule-native/software", "test", "--offline", "--release",
              "-p", "research", "--features", "shadow", "--bin", "takeoff")
        return
    from summarize import historical, summarize
    if args.historical:
        campaign(HISTORICAL, args.skip_build)
        historical()
    elif args.fresh:
        historical()
        campaign(FRESH + FAULTS, args.skip_build)
        summarize()
    else:
        summarize()


if __name__ == "__main__":
    main()

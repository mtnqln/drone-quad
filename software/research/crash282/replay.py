"""Reproduce the issue 282 attribution table using disposable historical copies."""

import argparse
import csv
import io
import json
import os
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
import re
import shutil
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BUILD = HERE / "build"
REVISION = "1ccc066751eaaf2eaa4634c83b3b3df45a7399a0"
CRATES = ("research", "vol", "fixed", "m3", "simu", "simu/log", "port", "log")
VARIANTS = ("main", "study2", "study3")
CRASH_RETURN = {"vol": "return self.trip(CutReason::Crash);", "fixed": "return Some(Crash);"}
PROBE = "super::super::crash282"


def replace_once(text, old, new):
    count = text.count(old)
    if count != 1:
        raise ValueError(f"expected one {old!r}, found {count}")
    return text.replace(old, new)


def site_hooks(text):
    return re.findall(r'::mark\("([a-z_]+)"\)', text.replace(
        '::mark(["roll_tumble", "pitch_tumble"][i])', '::mark("roll_pitch")'
    ))


def instrument(text, kernel, braking):
    """Add observations to the input for build.rs's generated shadow, never to a crate."""
    integer = kernel == "fixed"
    cut = CRASH_RETURN[kernel]
    if integer:
        sites = [
            ("&& z >= 31380\n            {", "spin_impact"),
            (") {", "roll_pitch"),
            ("if hold(&mut self.flip, tilt >= 1_250_000 && flipping, dt, 100000) {", "flip"),
            ("if spinning(timer, &mut self.yaw_peak, r[2], dt, 80000) {", "yaw"),
        ]
        names = ("r", "gain", "d", "self.confirmed")
        timers = "[self.inverted, self.spin, self.axes[0].tumble, self.axes[1].tumble, self.axes[2].tumble, self.flip"
        start = "let [dt, throttle] = timing; // dt <= 7500 us"
        values = "dt, throttle.into(), f64::from(z), angles.map(f64::from), gyro.map(f64::from)"
        opp = "if i == 2 { 60000 } else { 80000 });\n        }"
        end = "    pub fn check("
    else:
        sites = [
            ("if self.spin_us >= SPIN_HOLD_US && accel[2] >= crate::guard::ACCEL_RAIL {", "spin_impact"),
            ("if self.tumble_us[0] >= FLIGHT_OPP_HOLD_US {", "roll_tumble"),
            ("if self.tumble_us[1] >= FLIGHT_OPP_HOLD_US {", "pitch_tumble"),
            ("FLIGHT_YAW_HOLD_US,\n                ) {", "yaw"),
            ("if self.flip_us >= FLIGHT_FLIP_HOLD_US {", "flip"),
        ]
        names = ("[or0, or1, or2]", "[og0, og1, og2]", "[dx, dy, dz]", "self.takeoff_confirmed")
        timers = "[self.inverted_us, self.spin_us, self.tumble_us[0], self.tumble_us[1], self.tumble_us[2], self.flip_us"
        start = "if !self.armed {"
        values = "dt_us, throttle.into(), f64::from(accel[2]), angles.map(f64::from), gyro.map(f64::from)"
        opp = "let max_tilt = angles[0].abs().max(angles[1].abs());"
        end = "    pub(crate) fn step("
    if braking:
        sites.insert(0, ("&& speed2 >= self.braking_peak\n            {", "braking"))
    parts = text.split(cut)
    if len(parts) != len(sites) + 1:
        raise ValueError(f"{kernel}: expected {len(sites)} Crash sites, found {len(parts) - 1}")
    for index, (context, site) in enumerate(sites):
        preceding = parts[index].rstrip()
        if not preceding.endswith(context):
            raise ValueError(f"{kernel}: unexpected context for {site}: {preceding[-150:]!r}")
        # The integer tumble return is shared by the two axes.
        if site == "roll_pitch":
            if "gain[i] >= 1_500_000" not in preceding[-250:]:
                raise ValueError("integer tumble loop changed")
            mark = f'{PROBE}::mark(["roll_tumble", "pitch_tumble"][i]);'
        else:
            mark = f'{PROBE}::mark("{site}");'
        indent = parts[index][len(preceding):]
        parts[index] += mark + indent
    text = cut.join(parts)
    rate, gain, drive, confirmed = names
    timers += ", self.braking_us]" if braking else ", 0]"
    pre = f"{PROBE}::begin({values}, {confirmed}, {timers});"
    vertical = "vertical" if integer else "self.accel_filt[2]"
    vertical_line = "let vertical = self.z.unwrap_or(0);" if integer else "let dt2 = dt_us.saturating_mul(2);"
    text = replace_once(text, vertical_line, f"{vertical_line}\n        {PROBE}::vertical(f64::from({vertical}));")
    low = "if throttle <= 50_000 {" if integer else "if throttle <= LOW_THROTTLE {"
    text = replace_once(text, low, f"{low}\n            {PROBE}::idle();")
    tracked = f"{PROBE}::tracked(({drive}).map(f64::from), ({rate}).map(f64::from), ({gain}).map(f64::from));"
    text = replace_once(text, opp, f"{opp}\n        {tracked}")
    if braking:
        gate = (
            "gyro[0].abs().max(gyro[1].abs()) >= 1_200_000 && -dot(d) >= 600_000_000_000"
            if integer else "-(dx * gyro[0] + dy * gyro[1]) >= 0.6"
        )
        dot = "-dot(d)" if integer else "-(dx * gyro[0] + dy * gyro[1])"
        prefilter = "gyro[0].abs().max(gyro[1].abs()) >= 1_200_000" if integer else "true"
        text = replace_once(text, f"if {gate} {{", f"""
        {PROBE}::brake_input(({prefilter}).then(|| ({dot}) as f64));
        if {gate} {{""".strip())
        peak = "self.braking_peak = self.braking_peak.max(speed2);"
        tilt, speed = ("tilt >= 750_000", "speed2 >= 81_000_000_000_000") if integer else ("max_tilt >= 0.75", "speed2 >= 81.")
        text = replace_once(text, peak, f"""{peak}
            {PROBE}::brake_gates(
                speed2 as f64, self.braking_peak as f64,
                [self.braking_us >= 65_000, {tilt}, {speed}, speed2 >= self.braking_peak],
            );""")
    # Keep every historical return, including earlier stops, inside the closure.
    # An observation of after-state then runs on every exit.
    prefix, method = text.split(end, 1)
    if integer:
        method = replace_once(method, start, f"{start}\n        {pre}\n        let result = (|| {{")
    else:
        method = replace_once(method, start, f"{pre}\n        let result = (|| {{\n        {start}")
    finish = f"\n        }})();\n        {PROBE}::finish({timers});\n        result\n    }}"
    if integer:
        closing = "\n    }\n}"
        # The rejected study-three patch appends its own test module later.
        method, marker, suffix = method.partition("\n#[cfg(test)]")
        at = method.rindex(closing)
        method = method[:at] + finish + method[at + len("\n    }"):] + marker + suffix
    else:
        method = replace_once(method, "\n        None\n    }\n\n    #[cold]", f"\n        None{finish}\n\n    #[cold]")
    return prefix + end + method


@dataclass(frozen=True)
class Case:
    group: str
    drone: str
    kernel: str
    load: str
    seed: int
    archived: dict

    @property
    def key(self):
        return self.drone, self.kernel, self.load, self.seed


def read_archive(name):
    with (HERE.parent / name).open(newline="") as file:
        return list(csv.DictReader(file))


def load_cases():
    cases = []
    for row in read_archive("delays-282.csv"):
        cases.append(Case("final_delay", row["drone"], row["kernel"], row["load"], int(row["seed"]), row))
    for row in read_archive("rolling-282.csv"):
        group = {"delayed": "rolling_delay", "slow": "rolling_slow", "example": "example"}[row["sample"]]
        cases.append(Case(group, row["drone"], row["kernel"], row["load"], int(row["seed"]), row))
    cases.extend(Case("air_control", "grand", kernel, "hard", 1308116, {}) for kernel in ("float", "int"))
    if len({case.key for case in cases}) != len(cases):
        raise ValueError("repeated case key")
    return cases


def stable_csv(rows):
    out = io.StringIO(newline="")
    writer = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return out.getvalue()


def run(args, cwd=ROOT, **kwargs):
    return subprocess.run(args, cwd=cwd, check=True, **kwargs)


def prepare(base, variant, traced):
    base.mkdir()
    items = ["Cargo.toml", "Cargo.lock", *[name for name in CRATES if name != "simu/log"]]
    tarfile = base / "history.tar"
    with tarfile.open("wb") as file:
        run(["git", "archive", REVISION, *[f"software/{name}" for name in items]], stdout=file)
    run(["tar", "-xf", tarfile, "-C", base])
    tarfile.unlink()
    software = base / "software"
    manifest = software / "Cargo.toml"
    original = manifest.read_text()
    members = re.search(r"^members = .+$", original, re.MULTILINE).group()
    original = replace_once(original, members, "members = " + json.dumps(CRATES))
    manifest.write_text(original.split("[profile.dev.package.virtual]")[0])
    research = software / "research"
    patches = ("rejected-282.patch", "rejected-roll-282.patch")
    for patch in patches[:VARIANTS.index(variant)]:
        run(["patch", "--batch", "--forward", "-p2", "-i", research / patch], cwd=software)
    # Both builds use the same runner. The control keeps the original build.rs and safety files.
    runner = research / "src/bin/crash282"
    runner.mkdir()
    shutil.copyfile(HERE / "runner.rs", runner / "mod.rs")
    takeoff = research / "src/bin/takeoff.rs"
    text = replace_once(takeoff.read_text(), "fn main() {", "mod crash282;\n\nfn main() {")
    arm = '        Some("loss")'
    takeoff.write_text(replace_once(
        text, arm, '        Some("crash282") if args.len() == 1 => crash282::run(),\n' + arm
    ))
    shutil.copyfile(HERE / "trace.rs", research / "src/crash282_trace.rs")
    shadow = research / "src/shadow.rs"
    with shadow.open("a") as file:
        file.write("""
#[path = "crash282_trace.rs"]
pub mod crash282;

pub fn crash282_reason() -> Option<u8> {
    LAST.get()
}
""")
    if traced:
        for kernel in CRASH_RETURN:
            source = (software / kernel / "src/safety.rs").read_text()
            observed = instrument(source, kernel, braking=variant == "study3")
            if variant == "study3":
                fixture = HERE / ("float_fixture.rs" if kernel == "vol" else "int_fixture.rs")
                observed += (
                    "\n#[cfg(test)]\nmod crash282_boundary {\n" + fixture.read_text()
                    + (HERE / "boundary.rs").read_text() + "\n}\n"
                )
            (research / f"crash282-{kernel}.rs").write_text(observed)
        build = research / "build.rs"
        text = replace_once(build.read_text(), "let mut text: String = fs::read_to_string(&path)", """
            let input = if file == "safety.rs" {
                let staged = format!("crash282-{name}.rs");
                println!("cargo:rerun-if-changed={staged}");
                std::path::PathBuf::from(staged)
            } else {
                path.clone()
            };
            let mut text: String = fs::read_to_string(&input)""".strip())
        # The integer fall-through still uses the original Blocked hook.
        text = replace_once(text, r".then_some(Blocked)\n    }", r".then_some(Blocked)\n        })();")
        text = replace_once(
            text, r".filter(|_| {})\n    }}", r".filter(|_| {})\n        }})();"
        )
        build.write_text(text)
    return software


def cargo(software, *args):
    env = os.environ.copy()
    env["CARGO_HOME"] = str(ROOT / "software/build/cargo")
    env["CARGO_TARGET_DIR"] = str(software.parent / "target")
    env["CARGO_BUILD_JOBS"] = "4"
    env.pop("KERNELS", None)  # Always take kernels from this exact archive.
    run(["nice", "rustup", "run", "1.98.1", "cargo", *args], cwd=software, env=env)


def build_replay(software):
    cargo(software, "build", "--offline", "--release", "-p", "research", "--features", "shadow", "--bin", "takeoff")
    return software.parent / "target/release/takeoff"


FLIGHT_FIELDS = (
    "drone seed kernel load contact tipped cut reason ground powered at_horizon recovered "
    "continuous legacy guard confirmed ended_over peak signature site"
).split()
WINDOW_FIELDS = (
    "tick touching body_tilt_deg body_rp_rate dt throttle az filtered_z angles gyro confirmed "
    "drive opposition gain before after idle tracked brake_evaluated dot gates speed2 peak2"
).split()


def read_replay(path, cases):
    results = {}
    with path.open() as file:
        for case in cases:
            tag, *fields = next(file).rstrip("\n").split("\t")
            flight = dict(zip(FLIGHT_FIELDS, fields, strict=True))
            assert tag == "flight"
            assert (flight["drone"], flight["kernel"], flight["load"], flight["seed"]) == (
                f"{case.drone}-drone", case.kernel, case.load, str(case.seed)
            )
            for field in ("contact", "tipped", "cut", "powered", "guard", "confirmed"):
                flight[field] = int(flight[field])
            for field in ("at_horizon", "peak"):
                flight[field] = float(flight[field])
            for field in ("ground", "recovered", "continuous", "legacy", "ended_over"):
                assert flight[field] in ("true", "false")
                flight[field] = flight[field] == "true"
            windows = []
            for line in file:
                if line == "end\n":
                    break
                tag, frame = line.split("\t", 1)
                assert tag == "window"
                windows.append(dict(zip(WINDOW_FIELDS, json.loads(frame), strict=True)))
            else:
                raise ValueError(f"{path}: unterminated replay for {case.key}")
            results[case.key] = (flight, windows)
        assert not file.readline(), f"{path}: extra replays"
    return results


def validate_archive(case, variant, flight):
    archived = case.archived
    checks = []

    def powered(value):
        checks.append(("powered", float(value) * 2))

    def seconds(field, value):
        checks.append((field, round(float(value) * 2000)))

    if case.group == "final_delay":
        if variant == "main":
            seconds("tipped", archived["main_over_s"])
            seconds("cut", archived["old_s"])
            checks.append(("reason", archived["old_cut"]))
            powered(archived["old_ms"])
        if variant == "study3":
            seconds("cut", archived["next_s"])
            checks.append(("reason", archived["next_cut"]))
            powered(archived["new_ms"])
    elif case.group == "air_control":
        if variant == "main":
            checks.append(("reason", "-"))
        if variant == "study3":
            seconds("cut", 7.382)
            checks.extend((("reason", "Crash"), ("ground", False), ("continuous", True)))
    else:
        powered(archived[{"main": "main_ms", "study2": "study2_ms", "study3": "study3_ms"}[variant]])
        if variant == "main":
            for field, column in (("tipped", "tipped_s"), ("contact", "contact_s"), ("cut", "cut_s")):
                seconds(field, archived[column])
            checks.append(("reason", archived["cut"]))
        if variant == "study3":
            checks.append(("reason", archived["study3_cut"]))
    return [
        f"{field}: archived {expected}, replay {flight[field]}"
        for field, expected in checks if flight[field] != expected
    ]


def milliseconds(tick):
    return tick / 2 if tick >= 0 else None


def braking_at_reference(windows, cut, reference_cut):
    """Use the last recorded safety window at or before the baseline cut."""
    if reference_cut < 0:
        return None, None
    if 0 <= cut < reference_cut:
        return None, "already_cut"
    window = next((w for w in reversed(windows) if w["tick"] <= reference_cut), None)
    if window is None:
        return None, "outside_trace"
    when = milliseconds(window["tick"])
    if window["idle"]:
        return when, "idle"
    if not window["brake_evaluated"]:
        return when, "preempted"
    if window["dot"] is None:
        return when, "rate_prefilter"
    if window["gates"] is None:
        return when, "braking_dot"
    failed = [gate for gate, passed in zip(
        ("hold", "tilt", "rate", "peak"), window["gates"], strict=True
    ) if not passed]
    return when, "|".join(failed) if failed else "all_passed"


def summarize(case, variant, flight, windows, reference):
    start = flight["contact"]
    after_contact = [w for w in windows if w["tick"] >= start] if start >= 0 else windows
    trigger = next((w for w in windows if w["tick"] == flight["cut"]), None)
    if flight["reason"] != "-":
        assert trigger is not None, (case.key, variant, flight)
    assert (flight["reason"] == "Crash") == (flight["site"] != "-")
    assert all(w["dt"] == 2500 for w in windows), (case.key, variant)
    braking = [w for w in after_contact if w["brake_evaluated"]]
    gated = [w for w in braking if w["gates"] is not None]
    resets = [w for w in after_contact if w["before"][-1] > 0 and w["after"][-1] == 0]
    max_timers = [
        max((w["after"][i] for w in after_contact), default=0) / 1000
        for i in range(7)
    ]
    keyed = {
        "group": case.group, "drone": case.drone, "kernel": case.kernel,
        "load": case.load, "seed": case.seed, "variant": variant,
        "contact_ms": milliseconds(start), "first_tipped_ms": milliseconds(flight["tipped"]),
        "reference_cut_ms": milliseconds(reference["cut"]), "reference_reason": reference["reason"],
        "cut_ms": milliseconds(flight["cut"]), "cut_reason": flight["reason"],
        "crash_site": None if flight["site"] == "-" else flight["site"],
        "cut_touching": flight["ground"] if trigger else None,
        "cut_delay_ms": (flight["cut"] - reference["cut"]) / 2 if flight["cut"] >= 0 and reference["cut"] >= 0 else None,
        "powered_ms": flight["powered"] / 2,
        "extra_powered_ms": (flight["powered"] - reference["powered"]) / 2,
        "powered_through_16s_ms": flight["at_horizon"], "powered_tipped_at_16s": flight["ended_over"],
        "confirmation_ms": milliseconds(flight["confirmed"]),
        "confirmed_before_cut_window": trigger["confirmed"] if trigger else None,
        "guard_ms": milliseconds(flight["guard"]),
        "controlled_sample_after_contact": flight["recovered"],
        "continuous_recovery_after_shadow_cut": flight["continuous"],
        "first_braking_ms": milliseconds(gated[0]["tick"]) if gated else None,
    }
    for i, name in enumerate(("hold", "tilt", "rate", "peak")):
        keyed[f"first_brake_{name}_gate_ms"] = next(
            (milliseconds(w["tick"]) for w in gated if w["gates"][i]), None
        )
    for name, value in zip(("inversion", "spin", "roll", "pitch", "yaw", "flip", "brake"), max_timers, strict=True):
        keyed[f"max_{name}_timer_ms"] = value if after_contact else None
    at_ref = braking_at_reference(windows, flight["cut"], reference["cut"]) if variant == "study3" else (None, None)
    keyed.update(
        brake_window_at_reference_ms=at_ref[0],
        brake_state_at_reference=at_ref[1],
        brake_resets=len(resets) if variant == "study3" else None,
        brake_idle_resets=sum(w["idle"] for w in resets) if variant == "study3" else None,
        brake_first_reset_ms=milliseconds(resets[0]["tick"]) if resets else None,
        brake_hold_windows_with_falling_rate=sum(w["gates"][0] and not w["gates"][3] for w in gated) if variant == "study3" else None,
        cut_brake_prefilter_pass=(trigger["dot"] is not None) if trigger and trigger["brake_evaluated"] else None,
        cut_braking_dot_native=trigger["dot"] if trigger else None,
        cut_braking_gates="".join(str(int(v)) for v in trigger["gates"]) if trigger and trigger["gates"] else None,
        cut_braking_speed_sq_native=trigger["speed2"] if trigger and trigger["gates"] else None,
        cut_braking_peak_sq_native=trigger["peak2"] if trigger and trigger["gates"] else None,
        archive_difference=" | ".join(validate_archive(case, variant, flight)),
    )
    return keyed


def build_campaign(base, cases):
    request = "".join(f"{c.drone} {c.seed} {c.kernel} {c.load}\n" for c in cases)
    for variant in VARIANTS:
        for traced in (False, True):
            mode = "trace" if traced else "control"
            software = prepare(base / f"{variant}-{mode}", variant, traced)
            binary = build_replay(software)
            if variant == "main" and not traced:
                cargo(software, "test", "--offline", "--release", "-p", "research",
                      "--features", "shadow", "--test", "measurement", "--bin", "takeoff")
            if traced:
                cargo(software, "test", "--offline", "--release", "-p", "research",
                      "--features", "shadow", "--lib")
            output = software.parent / "replay.tsv"
            with output.open("w") as file:
                run(["nice", binary, "crash282"], input=request, text=True, stdout=file)


def summarize_campaign(base, cases):
    all_rows = {}
    reference = {}
    for variant in VARIANTS:
        control = read_replay(base / f"{variant}-control/replay.tsv", cases)
        observed = read_replay(base / f"{variant}-trace/replay.tsv", cases)
        assert all(not windows for _, windows in control.values())
        for case in cases:
            flight, windows = observed[case.key]
            without_site = {**flight, "site": "-"}
            assert without_site == control[case.key][0], (case.key, variant, flight, control[case.key][0])
            if variant == "main":
                reference[case.key] = flight
            all_rows[case.key, variant] = summarize(case, variant, flight, windows, reference[case.key])
        print(f"{variant}: {len(cases)} paired flights match", flush=True)
    return [all_rows[case.key, variant] for case in cases for variant in VARIANTS]


def main():
    import tempfile

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="path for the case/variant CSV")
    parser.add_argument("--from-replay", type=Path, help="reuse the six replay TSVs from this run directory")
    args = parser.parse_args()
    cases = load_cases()
    base = args.from_replay
    if base is None:
        BUILD.mkdir(exist_ok=True)
        base = Path(tempfile.mkdtemp(dir=BUILD, prefix="replay-"))
        print(f"Replay artifacts: {base}", flush=True)
        build_campaign(base, cases)
    rows = summarize_campaign(base, cases)
    args.out.write_text(stable_csv(rows))
    discrepancies = Counter(row["group"] for row in rows if row["archive_difference"])
    if discrepancies:
        raise SystemExit(f"Archive discrepancies: {dict(discrepancies)}. See {args.out}.")


if __name__ == "__main__":
    main()

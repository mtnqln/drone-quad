#!/usr/bin/env python3
"""Build and measure Cortex-M4F (static longest-path) and Cortex-M3 (software/m3) cycles.

Uses exact compiler flags matching software/vol/tools/build.sh and software/m3/build.sh.
Zero external dependencies.
"""

from __future__ import annotations

import math
import os
import re
import shutil
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SW = ROOT / "software"
OUT = SW / "build" / "contest-probes"
PROBES = Path(__file__).resolve().parent

CTRLS = [
    ("present", "Present (Shell)"),
    ("predictor", "PredictorGains"),
    ("stick", "PresentTuned with stick feedforward"),
    ("classic", "Classic"),
    ("indi", "Indi"),
    ("indi_adapt", "IndiAdapt"),
]


def env_with_rust() -> dict[str, str]:
    env = os.environ.copy()
    env.setdefault("RUSTUP_HOME", "/home/mtnqln/projects/drone/drone-quad/build/rust/rustup")
    env.setdefault("CARGO_HOME", str(SW / "build" / "cargo"))
    env.setdefault("CARGO_TARGET_DIR", str(SW / "target"))
    env["CARGO_PROFILE_RELEASE_STRIP"] = "false"
    return env


def run(cmd: list[str], env: dict[str, str], check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, env=env, cwd=str(ROOT), capture_output=True, text=True, check=check)


def f32_hex(x: float) -> str:
    return f"0x{struct.unpack('<I', struct.pack('<f', x))[0]:08x}"


def generate_trace(path: Path, ticks: int = 400) -> None:
    """Deterministic 8 kHz flying trace (20 observer updates + 380 inner ticks)."""
    lines = []
    # setup words: descent_throttle, drag, notch_hz, roll, pitch, yaw
    lines.append(
        " ".join(
            [
                f32_hex(0.26),
                f32_hex(0.15 / 1.116),
                f32_hex(68.0),
                f32_hex(0.0),
                f32_hex(0.0),
                f32_hex(0.0),
            ]
        )
    )
    # 1st tick idle low throttle to arm cleanly, then airborne maneuvers
    for k in range(ticks):
        t_us = k * 125
        phase = k * 0.000125
        gx = 0.25 * math.sin(2.0 * math.pi * 3.0 * phase) + 0.12 * math.sin(2.0 * math.pi * 72.0 * phase)
        gy = -0.20 * math.cos(2.0 * math.pi * 2.5 * phase) + 0.09 * math.sin(2.0 * math.pi * 68.0 * phase)
        gz = 0.10 * math.sin(2.0 * math.pi * 1.5 * phase)
        ax = 0.8 * math.sin(2.0 * math.pi * 1.5 * phase)
        ay = -0.6 * math.cos(2.0 * math.pi * 1.2 * phase)
        az = 9.81 + 0.5 * math.sin(2.0 * math.pi * 68.0 * phase)
        thr = 0.02 if k < 4 else 0.42
        r_ax = 0.0 if k < 4 else 0.20 * math.sin(2.0 * math.pi * 0.8 * phase)
        r_ay = 0.0 if k < 4 else -0.15 * math.cos(2.0 * math.pi * 0.6 * phase)
        r_az = 0.0 if k < 4 else 0.4
        words = [
            f"0x{t_us:08x}",
            f32_hex(gx),
            f32_hex(gy),
            f32_hex(gz),
            f32_hex(ax),
            f32_hex(ay),
            f32_hex(az),
            "0x1",
            "0x1",
            f32_hex(thr),
            f32_hex(r_ax),
            f32_hex(r_ay),
            f32_hex(r_az),
        ]
        lines.append(" ".join(words))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def text_size(elf: Path, env: dict[str, str]) -> str:
    if not shutil.which("llvm-size"):
        return "n/a"
    r = run(["llvm-size", str(elf)], env, check=False)
    if r.returncode != 0:
        return "n/a"
    lines = r.stdout.strip().splitlines()
    if len(lines) >= 2:
        parts = lines[1].split()
        if parts:
            return parts[0]
    return "n/a"


def find_back_edges(code: dict, owners: dict, fn_filter) -> dict[int, int]:
    """Find back-edge branches inside functions matching `fn_filter`."""
    out = {}
    for pc, (op, args) in code.items():
        if op != "bl" and op != "b" and not re.fullmatch(r"b(?:eq|ne|hi|hs|lo|ls|ge|gt|le|lt|pl|mi|vs|vc|cc|cs)|cbn?z", op):
            continue
        if op == "bl":
            continue
        owner = owners.get(pc)
        if owner is None or not fn_filter(owner):
            continue
        try:
            tgt = int(args.split(",")[-1].strip(), 16)
        except ValueError:
            continue
        if tgt < pc and owners.get(tgt) == owner:
            out[pc] = tgt
    return out


def measure_m4f(env: dict[str, str]) -> list[tuple[str, str, str]]:
    """Compile M4F probe once per controller and measure static longest-path cycles."""
    sys.path.insert(0, str(SW / "vol" / "tools"))
    import tick as tick_mod  # type: ignore

    rows = []
    m4f_dir = OUT / "m4f"
    m4f_dir.mkdir(parents=True, exist_ok=True)
    # Compile libcontrole and libcontest for thumbv7em-none-eabihf
    run(
        [
            "rustup", "run", "1.98.1", "rustc",
            "--edition", "2021", "--target", "thumbv7em-none-eabihf",
            "-C", "opt-level=3", "-C", "codegen-units=1", "-C", "panic=abort",
            "--crate-type", "rlib", "--crate-name", "controle",
            str(SW / "vol" / "src" / "lib.rs"),
            "-o", str(m4f_dir / "libcontrole.rlib"),
        ],
        env,
    )
    run(
        [
            "rustup", "run", "1.98.1", "rustc",
            "--edition", "2021", "--target", "thumbv7em-none-eabihf",
            "-C", "opt-level=3", "-C", "codegen-units=1", "-C", "panic=abort",
            "--crate-type", "rlib", "--crate-name", "contest",
            "--extern", f"controle={m4f_dir / 'libcontrole.rlib'}",
            str(SW / "contest" / "src" / "lib.rs"),
            "-o", str(m4f_dir / "libcontest.rlib"),
        ],
        env,
    )

    m4f_src = PROBES / "probe_m4f_single.rs"
    for key, label in CTRLS:
        code_src = f"""#![no_std]
#![no_main]
use controle::{{guard::Request, Mesures, Sortie}};
#[no_mangle]
pub fn tick_entry(
    kernel: &mut contest::shell::Shell<8000, {law_type(key)}>,
    sample: &Mesures,
    pilot: Option<Request>,
) -> Sortie {{
    kernel.pas(*sample, pilot, None)
}}
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {{ loop {{ core::hint::spin_loop() }} }}
"""
        m4f_src.write_text(code_src, encoding="utf-8")
        elf = OUT / f"m4f-{key}"
        run(
            [
                "rustup", "run", "1.98.1", "rustc",
                "--edition", "2021", "--target", "thumbv7em-none-eabihf",
                "-C", "opt-level=3", "-C", "codegen-units=1", "-C", "panic=abort",
                "-C", "lto", "-C", "link-arg=--entry=tick_entry",
                "--extern", f"controle={m4f_dir / 'libcontrole.rlib'}",
                "--extern", f"contest={m4f_dir / 'libcontest.rlib'}",
                str(m4f_src),
                "-o", str(elf),
            ],
            env,
        )
        sz = text_size(elf, env)
        owners: dict[int, int] = {}
        names: dict[int, str] = {}
        try:
            sys.setrecursionlimit(10000)
            code, names, sizes = tick_mod.read(str(elf))
            owners = {pc: fn for fn, size in sizes.items() for pc in code if fn <= pc < fn + size}
            start = next(a for a, n in names.items() if n == "tick_entry")
            skip_base = {
                a for a, n in names.items()
                if re.search(
                    r"at_rest|missed_ticks|large_turn|delayed_timing|panic|unwind|::filtrer|memclr|memset",
                    n,
                )
            }
            # Also skip direct panic call-site blocks (unreachable clamp asserts).
            for pc, (op, args) in code.items():
                if op == "bl":
                    try:
                        tgt = int(args.split(",")[-1].strip(), 16)
                    except ValueError:
                        continue
                    if tgt in skip_base and "panic" in names.get(tgt, ""):
                        skip_base.add(pc)
            # Bound small known fixed-trip loops (Classic 3-axis loop, is_model_pinned 2-axis loop).
            limits: dict[int, int] = {}
            for pc in find_back_edges(
                code,
                owners,
                lambda fn: "is_model_pinned" in names.get(fn, ""),
            ):
                limits[pc] = 1
            if key == "classic":
                for pc in find_back_edges(code, owners, lambda fn: fn == start):
                    limits[pc] = 2
            full_cyc, _ = tick_mod.longest(code, start, skip_base, limits=limits)
            skip_obs = skip_base | {
                a for a, n in names.items()
                if re.search(r"Observer.*::update|Safety.*::step", n)
            }
            inner_cyc, _ = tick_mod.longest(code, start, skip_obs, limits=limits)
            if inner_cyc < 0:
                cyc_str = f"n/a / {full_cyc} (full)"
            else:
                mean_cyc = (19.0 * inner_cyc + full_cyc) / 20.0
                cyc_str = f"{inner_cyc} / {full_cyc} (mean {mean_cyc:.0f})"
        except Exception as e:
            extra = ""
            m_addr = re.search(r"0x([0-9a-f]+)", str(e))
            if m_addr:
                addr = int(m_addr[1], 16)
                owner = owners.get(addr)
                if owner is not None:
                    extra = f" in {names.get(owner, '?')}"
            cyc_str = f"not measured ({e}{extra})"
        rows.append((label, cyc_str, sz))
    if m4f_src.exists():
        m4f_src.unlink()
    return rows


def law_type(key: str) -> str:
    return {
        "present": "contest::present::PresentLaw",
        "predictor": "contest::present::TunedCascadeLaw",
        "stick": "contest::present::TunedCascadeLaw<true>",
        "classic": "contest::classic::ClassicLaw",
        "indi": "contest::indi::IndiLaw",
        "indi_adapt": "contest::indi::IndiAdaptLaw",
    }[key]


def parse_m3_output(text: str) -> tuple[str, str, str, str]:
    med = p99 = worst = stack = "n/a"
    for line in text.splitlines():
        m = re.match(r"^\s*median\s+(\d+)\s+to\s+(\d+)", line, re.I)
        if m:
            med = f"{m[1]}..{m[2]}"
        m = re.match(r"^\s*99\s*%\s+(\d+)\s+to\s+(\d+)", line, re.I)
        if m:
            p99 = f"{m[1]}..{m[2]}"
        m = re.match(r"^\s*worst\s+seen\s+(\d+)\s+to\s+(\d+)", line, re.I)
        if m:
            worst = f"{m[1]}..{m[2]}"
        m = re.search(r"stack\s+at\s+most\s+(\d+)\s+bytes", line, re.I)
        if m:
            stack = f"{m[1]} B"
    return med, p99, worst, stack


def measure_m3(env: dict[str, str]) -> list[tuple[str, str, str, str, str]]:
    m3_dir = OUT / "m3"
    m3_dir.mkdir(parents=True, exist_ok=True)
    run(
        [
            "rustup", "run", "1.98.1", "rustc",
            "--edition", "2021", "--target", "thumbv7m-none-eabi",
            "-C", "opt-level=3", "-C", "codegen-units=1", "-C", "panic=abort",
            "--crate-type", "rlib", "--crate-name", "controle",
            str(SW / "vol" / "src" / "lib.rs"),
            "-o", str(m3_dir / "libcontrole.rlib"),
        ],
        env,
    )
    run(
        [
            "rustup", "run", "1.98.1", "rustc",
            "--edition", "2021", "--target", "thumbv7m-none-eabi",
            "-C", "opt-level=3", "-C", "codegen-units=1", "-C", "panic=abort",
            "--crate-type", "rlib", "--crate-name", "contest",
            "--extern", f"controle={m3_dir / 'libcontrole.rlib'}",
            str(SW / "contest" / "src" / "lib.rs"),
            "-o", str(m3_dir / "libcontest.rlib"),
        ],
        env,
    )

    trace = OUT / "trace-8k.txt"
    generate_trace(trace, ticks=400)

    # Ensure m3 runner binary is built
    run(
        [
            "rustup", "run", "1.98.1", "cargo",
            "build", "--offline", "--release",
            "--manifest-path", str(SW / "Cargo.toml"),
            "-p", "m3",
        ],
        env,
    )
    m3_bin = SW / "target" / "release" / "m3"

    rows = []
    for key, label in CTRLS:
        elf = OUT / f"m3-{key}"
        run(
            [
                "rustup", "run", "1.98.1", "rustc",
                "--edition", "2021", "--target", "thumbv7m-none-eabi",
                "-C", "opt-level=3", "-C", "codegen-units=1", "-C", "panic=abort",
                "-C", "lto",
                "--cfg", f'ctrl="{key}"',
                "--extern", f"controle={m3_dir / 'libcontrole.rlib'}",
                "--extern", f"contest={m3_dir / 'libcontest.rlib'}",
                str(PROBES / "probe_m3.rs"),
                "-o", str(elf),
            ],
            env,
        )
        r = run([str(m3_bin), str(elf), str(trace), "--setup", "setup", "--watch", "tick"], env, check=False)
        if r.returncode != 0:
            rows.append((label, "err", "err", "err", (r.stderr or r.stdout).strip().splitlines()[0][:40] if (r.stderr or r.stdout) else "failed"))
        else:
            med, p99, worst, stack = parse_m3_output(r.stdout)
            rows.append((label, med, p99, worst, stack))
    return rows


def main() -> int:
    if not (shutil.which("rustup") and shutil.which("llvm-nm") and shutil.which("llvm-objdump")):
        print("Cortex-M4F / M3 cycles: not measured (missing rustup/llvm-nm/llvm-objdump)")
        return 0
    OUT.mkdir(parents=True, exist_ok=True)
    env = env_with_rust()

    print("### Cortex-M4F Static Estimate (8 kHz tick, budget 21,000 cycles, Arm DDI 0439)")
    print("| Controller | Inner / Full 400 Hz update (cycles) | `.text` (B) |")
    print("|---|---|---:|")
    try:
        for label, cyc, sz in measure_m4f(env):
            print(f"| {label} | {cyc} | {sz} |")
    except Exception as e:
        print(f"| all | not measured ({e}) | n/a |")

    print()
    print("### Cortex-M3 Measured Bounds (`software/m3`, 400 ticks at 8 kHz, 2 flash waits)")
    print("| Controller | Median [lo..hi] | 99% [lo..hi] | Worst seen [lo..hi] | Max stack |")
    print("|---|---:|---:|---:|---:|")
    try:
        for label, med, p99, worst, stack in measure_m3(env):
            print(f"| {label} | {med} | {p99} | {worst} | {stack} |")
    except Exception as e:
        print(f"| all | not measured ({e}) | n/a | n/a | n/a |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

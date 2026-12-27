#!/usr/bin/env python3
"""Mutation-testing campaign for the two flight kernels (issue #304).

Python standard library only.  The script works on private copies of `software/`
under `software/build/mutants/`, never on the real sources.  A fault is applied
to one file of one copy, the crate's tests are run with a time limit, the file is
restored, and one TSV line is written:

    file    line    fault    caught|MISSED|timeout    test name

With --also-simu the tests of the simulation packages (default: simu and
contest, which also exercise the kernels) run on the same copy, as a release
build in the worker's own target folder, inside one shared time budget per
fault (--simu-timeout, default 600 s).  A fault the crate tests miss is
"caught" when a simulation test fails (the test name is prefixed with the
package), "timeout" when the simulation budget is exceeded (a timeout is not
a catch), and "MISSED" when every suite passes.

Usage:
    python3 software/research/mutants.py --list
    python3 software/research/mutants.py --baseline
    python3 software/research/mutants.py --baseline --also-simu
    python3 software/research/mutants.py --faults 0,1,2
    python3 software/research/mutants.py --also-simu --faults 3,4,5
    python3 software/research/mutants.py --jobs 6 --seed 304
"""

from __future__ import annotations

import argparse
import os
import random
import re
import shutil
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from decimal import Decimal, InvalidOperation
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOFTWARE = HERE.parent
ROOT = SOFTWARE.parent
BUILD = SOFTWARE / "build" / "mutants"
RESULT_DEFAULT = HERE / "mutants-results.tsv"
TOOLCHAIN = "1.98.1"


def _find_rustup_home() -> Path:
    candidates = []
    if os.environ.get("RUSTUP_HOME"):
        candidates.append(Path(os.environ["RUSTUP_HOME"]))
    candidates.append(ROOT / "build" / "rust" / "rustup")
    try:
        common = subprocess.check_output(
            ["git", "rev-parse", "--path-format=absolute", "--git-common-dir"],
            cwd=SOFTWARE,
            text=True,
            stderr=subprocess.DEVNULL,
        ).strip()
        candidates.append(Path(common).parent / "build" / "rust" / "rustup")
    except Exception:
        pass
    for cand in candidates:
        if (cand / "toolchains").is_dir():
            return cand
    return candidates[0]


RUSTUP_HOME = _find_rustup_home()
CARGO_HOME = SOFTWARE / "build" / "cargo"
MAX_JOBS = 6
DEFAULT_SEED = 304
DEFAULT_FAULTS = 160

# Package names in software/Cargo.toml and their source folder.
CRATES = {
    "controle": "vol",
    "fixed": "fixed",
}

# Simulation packages whose tests also exercise the kernels.  The first
# campaign (issue #304) never ran them, so a "MISSED" there could be wrong.
SIMU_PACKAGES = ["simu", "contest"]
DEFAULT_SIMU_TIMEOUT = 600.0
DEFAULT_WARMUP_TIMEOUT = 1800.0

# ---------------------------------------------------------------------------
# Safe source masking: comments, strings, char literals and test code.
# ---------------------------------------------------------------------------


def _mask_rust(src: str) -> str:
    """Replace comments and literals by spaces, keeping offsets and newlines."""
    out = list(src)
    n = len(src)
    i = 0

    def blank(a: int, b: int) -> None:
        for k in range(a, min(b, n)):
            if out[k] != "\n":
                out[k] = " "

    while i < n:
        c = src[i]
        if c == "/" and i + 1 < n and src[i + 1] == "/":
            j = src.find("\n", i)
            if j < 0:
                j = n
            blank(i, j)
            i = j
        elif c == "/" and i + 1 < n and src[i + 1] == "*":
            depth = 1
            j = i + 2
            while j < n and depth:
                if src.startswith("/*", j):
                    depth += 1
                    j += 2
                elif src.startswith("*/", j):
                    depth -= 1
                    j += 2
                else:
                    j += 1
            blank(i, j)
            i = j
        elif c == '"':
            # Normal string, including byte strings if the quote follows b.
            j = i + 1
            while j < n:
                if src[j] == "\\":
                    j += 2
                elif src[j] == '"':
                    j += 1
                    break
                else:
                    j += 1
            blank(i, j)
            i = j
        elif c == "'":
            # Char literal only when it closes nearby; otherwise a lifetime.
            if i + 1 < n and src[i + 1] == "\\":
                j = i + 2
                while j < n and src[j] != "'" and j - i < 12:
                    j += 1
                if j < n and src[j] == "'":
                    j += 1
                    blank(i, j)
                    i = j
                    continue
            elif i + 2 < n and src[i + 2] == "'" and src[i + 1] != "\n":
                blank(i, i + 3)
                i += 3
                continue
            i += 1
        else:
            i += 1
    return "".join(out)


def _mask_range(chars: list[str], a: int, b: int) -> None:
    for k in range(a, min(b, len(chars))):
        if chars[k] != "\n":
            chars[k] = " "


def _skip_item(chars: list[str], start: int) -> int:
    """Mask the braced item starting at `start`; return the index after it."""
    n = len(chars)
    brace = -1
    for k in range(start, n):
        if chars[k] == "{":
            brace = k
            break
        if chars[k] == ";":
            _mask_range(chars, start, k + 1)
            return k + 1
    if brace < 0:
        return n
    depth = 0
    for k in range(brace, n):
        if chars[k] == "{":
            depth += 1
        elif chars[k] == "}":
            depth -= 1
            if depth == 0:
                _mask_range(chars, start, k + 1)
                return k + 1
    _mask_range(chars, start, n)
    return n


def executable_text(src: str) -> str:
    """Return src with comments, strings, char literals and tests blanked out."""
    masked = _mask_rust(src)
    chars = list(masked)
    pattern = re.compile(
        r"#\s*\[\s*(?:cfg\s*\(\s*test\s*\)|test)\s*\]", re.MULTILINE
    )
    pos = 0
    while True:
        m = pattern.search(masked, pos)
        if not m:
            break
        end = _skip_item(chars, m.end())
        # Rebuild the search string from chars so masked tests cannot match again.
        masked = "".join(chars)
        pos = end
    return "".join(chars)


# ---------------------------------------------------------------------------
# Fault candidate generation.
# ---------------------------------------------------------------------------


def _line_of(src: str, offset: int) -> int:
    return src.count("\n", 0, offset) + 1


def _format_decimal(dec: Decimal, was_float: bool, had_exp: bool) -> str:
    if had_exp:
        s = format(dec.normalize(), "E").replace("E+", "e").replace("E", "e")
        # Keep a decimal point in a float literal without exponent.
        if "e" in s:
            return s
    s = format(dec.normalize(), "f")
    if was_float and "." not in s and "e" not in s:
        s += ".0"
    return s


def _scale_literal(token: str, suffix: str) -> str | None:
    raw = token
    text = raw.replace("_", "")
    if text.startswith(("0x", "0X", "0b", "0B", "0o", "0O")):
        return None
    try:
        value = Decimal(text)
    except InvalidOperation:
        return None
    if value == 0:
        return None
    new = value * Decimal("1.2")
    if new == value:
        return None
    is_float = ("." in text) or suffix.startswith("f") or ("e" in text.lower())
    if not is_float:
        # Integer literal: keep an integer with a 20 % change; skip tiny
        # values where rounding would hide the change (0, 1, 2).
        rounded = int(new.to_integral_value())
        if rounded == int(value):
            rounded = int(new.to_integral_value(rounding="ROUND_CEILING"))
        if rounded == int(value):
            return None
        new = Decimal(rounded)
    else:
        # Use enough significant digits for the small constants in the kernels.
        if "e" not in text.lower():
            new = new.quantize(Decimal("1e-12")) if new < 1 else new
    s = _format_decimal(new, is_float, "e" in text.lower())
    if is_float and "." not in s and "e" not in s:
        s += ".0"
    return s + suffix


def candidates_for_file(relpath: str, src: str) -> list[dict]:
    """All one-edit faults found in executable code of one source file."""
    code = executable_text(src)
    cands: list[dict] = []
    seen: set[tuple[int, int, str]] = set()

    def add(start: int, end: int, kind: str, new: str, desc: str) -> None:
        old = src[start:end]
        if old == new:
            return
        key = (start, end, new)
        if key in seen:
            return
        seen.add(key)
        cands.append(
            {
                "file": relpath,
                "crate": "controle" if relpath.startswith("vol/") else "fixed",
                "start": start,
                "end": end,
                "line": _line_of(src, start),
                "kind": kind,
                "old": old,
                "new": new,
                "desc": desc,
            }
        )

    # 1. Comparison operators: swap < with <= and > with >= (both directions).
    # <= and >= are unambiguous; bare < and > must be surrounded by spaces so
    # generic type arguments and shifts are not touched.
    for m in re.finditer(r"<=|>=|(?<=\s)[<>](?=\s)", code):
        op = m.group(0)
        swap = {"<": "<=", "<=": "<", ">": ">=", ">=": ">"}[op]
        add(m.start(), m.end(), "comparison", swap, f"comparison {op} -> {swap}")

    # 2. Sign changes: flip binary + and -, and drop a unary minus.
    for m in re.finditer(r"(?<=\s)[+-](?=\s)", code):
        op = m.group(0)
        swap = "-" if op == "+" else "+"
        add(m.start(), m.end(), "sign", swap, f"sign {op} -> {swap}")
    for m in re.finditer(r"(?<![A-Za-z0-9_\)\]\}\.])-(?=[A-Za-z0-9_\(])", code):
        # Unary minus after a delimiter or at line start.
        before = code[: m.start()].rstrip()
        if not before or before[-1] in "=([,{;:?&|!+-*/<>":
            add(m.start(), m.end(), "sign", "", "sign unary - removed")

    # 3. Swap min and max method/helper calls.
    for m in re.finditer(r"\.(min|max)\(", code):
        old = m.group(1)
        new = "max" if old == "min" else "min"
        add(m.start() + 1, m.end() - 1, "minmax", new, f"min/max {old} -> {new}")
    for m in re.finditer(r"\b(fmin|fmax)\(", code):
        prefix = code[: m.start()].rstrip()
        if prefix.endswith("fn"):
            continue
        old = m.group(1)
        new = "fmax" if old == "fmin" else "fmin"
        add(m.start(), m.end() - 1, "minmax", new, f"min/max {old} -> {new}")

    # 4. Constants changed by 20 %.
    num_re = re.compile(
        r"(?<![A-Za-z0-9_.])"
        r"(?P<tok>\d[\d_]*(?:\.(?!\.)\d[\d_]*)?(?:[eE][+-]?\d+)?)"
        r"(?P<suf>f32|f64|u8|u16|u32|u64|usize|i8|i16|i32|i64|isize)?"
    )
    for m in num_re.finditer(code):
        token = m.group("tok")
        suffix = m.group("suf") or ""
        start = m.start("tok")
        end = m.end("tok") + len(suffix)
        # Do not change array lengths `[T; N]` or single-literal indices `x[N]`.
        before = code[:start].rstrip()
        after = code[end:].lstrip()
        if before.endswith(";"):
            continue
        if before.endswith("[") and after.startswith("]"):
            continue
        # Skip the 0 in `0..` and obvious patterns already matched as operators.
        new = _scale_literal(token, suffix)
        if new is None:
            continue
        add(start, end, "constant", new, f"constant {token}{suffix} -> {new}")

    # 5. Remove a clamp: delete `.clamp(...)` from the postfix chain.
    for m in re.finditer(r"\.clamp\(", code):
        open_paren = m.end() - 1
        depth = 0
        close = -1
        for k in range(open_paren, len(code)):
            if code[k] == "(":
                depth += 1
            elif code[k] == ")":
                depth -= 1
                if depth == 0:
                    close = k
                    break
        if close > 0:
            end = close + 1
            add(m.start(), end, "clamp", "", f"clamp removed ({src[m.start():end]})")

    # 6. Turn an if/while condition into true or false.
    for m in re.finditer(r"\b(if|while)\b", code):
        pos = m.end()
        depth = 0
        brace = -1
        skipped = False
        while pos < len(code):
            ch = code[pos]
            if ch in "([":
                depth += 1
            elif ch in ")]":
                depth -= 1
            elif ch == "{" and depth == 0:
                brace = pos
                break
            elif ch in ";}":
                skipped = True
                break
            pos += 1
        if skipped or brace < 0:
            continue
        cond = code[m.end() : brace]
        if re.search(r"\blet\b", cond):
            continue
        # Keep the exact newline count so later diagnostics still line up.
        nl = cond.count("\n")
        for target in ("true", "false"):
            new = " " + target + " " + ("\n" * nl)
            add(m.end(), brace, "condition", new, f"condition {m.group(1)} -> {target}")

    # 7. Skip a reset: drop a whole-line zero/default assignment or .reset() call.
    reset_call = re.compile(r"[A-Za-z_][A-Za-z0-9_.]*\.reset\(\)\s*;")
    for m in reset_call.finditer(code):
        add(m.start(), m.end(), "reset", "", "reset call skipped (.reset())")

    simple_assign = re.compile(
        r"(?m)^[ \t]*(?P<lhs>[A-Za-z_*][A-Za-z0-9_.*\[\] ]*?)\s*=\s*"
        r"(?P<rhs>[^;\n]+);"
    )
    reset_rhs = re.compile(
        r"^(?:0(?:\.0*)?|false|None|\[\s*(?:0|false|None|ZERO)\b.*\]|"
        r"Self::default\(\)|Default::default\(\)|Self\s*\{|[A-Za-z_][A-Za-z0-9_:]*::default\(\))"
    )
    for m in simple_assign.finditer(code):
        lhs = m.group("lhs").strip()
        rhs = m.group("rhs").strip()
        if lhs.startswith(("let ", "let\t", "const ", "static ", "fn ", "if ", "for ")):
            continue
        if "=" in lhs or "==" in lhs or "->" in lhs:
            continue
        if not reset_rhs.search(rhs):
            continue
        # Only assignments, not comparisons in conditions.
        add(m.start("lhs"), m.end(), "reset", "", f"reset skipped ({lhs} = {rhs};)")

    # An explicit `*self = Self { ... };` reset.
    for m in re.finditer(r"\*self\s*=\s*Self\s*\{", code):
        depth = 0
        start = m.start()
        for k in range(m.end() - 1, len(code)):
            if code[k] == "{":
                depth += 1
            elif code[k] == "}":
                depth -= 1
                if depth == 0:
                    j = k + 1
                    while j < len(code) and code[j] in " \t\r\n":
                        j += 1
                    if j < len(code) and code[j] == ";":
                        j += 1
                    add(start, j, "reset", "", "reset skipped (*self = Self { ... };)")
                    break

    # Number candidates deterministically.
    cands.sort(key=lambda c: (c["start"], c["end"], c["kind"], c["new"]))
    for c in cands:
        c["id"] = 0
    return cands


def all_candidates() -> dict[str, list[dict]]:
    files: dict[str, list[dict]] = {}
    for crate, folder in CRATES.items():
        for path in sorted((SOFTWARE / folder / "src").glob("*.rs")):
            rel = path.relative_to(SOFTWARE).as_posix()
            files[rel] = candidates_for_file(rel, path.read_text(encoding="utf-8"))
            for c in files[rel]:
                c["crate"] = crate
    return files


def select_faults(seed: int, target: int) -> list[dict]:
    """Deterministic, seed-based spread over every file and fault kind."""
    files = all_candidates()
    rng = random.Random(seed)
    names = sorted(files)
    picked: dict[str, list[dict]] = {name: [] for name in names}
    used: set[tuple] = set()

    def key(c: dict) -> tuple:
        return (c["file"], c["start"], c["end"], c["kind"], c["new"])

    def take(c: dict) -> bool:
        if key(c) in used or len(picked[c["file"]]) >= len(files[c["file"]]):
            return False
        used.add(key(c))
        picked[c["file"]].append(c)
        return True

    # At least 5 faults from every file where possible.
    for name in names:
        pool = list(files[name])
        rng.shuffle(pool)
        for c in pool:
            if len(picked[name]) >= min(5, len(pool)):
                break
            take(c)

    # Minimum representation of each fault kind.
    quotas = {
        "clamp": 8,
        "minmax": 10,
        "reset": 10,
        "comparison": 18,
        "sign": 18,
        "constant": 30,
        "condition": 30,
    }
    kinds = sorted({c["kind"] for pool in files.values() for c in pool})
    for kind in kinds:
        need = quotas.get(kind, 1)
        present = sum(1 for name in names for c in picked[name] if c["kind"] == kind)
        if present >= need:
            continue
        choices = [
            c for name in names for c in files[name] if c["kind"] == kind
        ]
        rng.shuffle(choices)
        for c in choices:
            if present >= need:
                break
            if take(c):
                present += 1

    # Fill to target with random candidates across all files and kinds.
    rest = [
        c for name in names for c in files[name] if key(c) not in used
    ]
    rng.shuffle(rest)
    total = sum(len(v) for v in picked.values())
    for c in rest:
        if total >= target:
            break
        if take(c):
            total += 1

    faults = [c for name in names for c in picked[name]]
    # Stable, reproducible campaign order.
    faults.sort(
        key=lambda c: (c["file"], c["line"], c["start"], c["kind"], c["new"])
    )
    for i, c in enumerate(faults):
        c["id"] = i
    return faults


# ---------------------------------------------------------------------------
# Execution in private copies.
# ---------------------------------------------------------------------------


def fresh_copy(dest: Path) -> None:
    if dest.exists():
        shutil.rmtree(dest)
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(
        SOFTWARE,
        dest,
        ignore=shutil.ignore_patterns(
            "build", "target", "__pycache__", ".git", "*.pyc"
        ),
    )
    # Some simulation tests read the shared interfaces next to software/.
    for name in ("partage", "outils", "chassis", "electronique"):
        shutil.copytree(
            ROOT / name,
            dest.parent / name,
            dirs_exist_ok=True,
            ignore=shutil.ignore_patterns("build", "*.stl", "*.gcode", "*.step"),
        )


def cargo_env(copy: Path) -> dict:
    env = os.environ.copy()
    env["RUSTUP_HOME"] = str(RUSTUP_HOME)
    env["CARGO_HOME"] = str(CARGO_HOME)
    env["CARGO_TARGET_DIR"] = str(copy / "target")
    env["CARGO_BUILD_JOBS"] = "1"
    env["RUST_BACKTRACE"] = "0"
    return env


def run_tests(
    copy: Path,
    crate: str,
    timeout: float,
    release: bool = False,
    no_run: bool = False,
) -> tuple[str, str, str]:
    """Return (status, test_name, detail). status is passed, caught, timeout."""
    cmd = [
        "nice",
        "-n",
        "10",
        "rustup",
        "run",
        TOOLCHAIN,
        "cargo",
        "test",
        "-p",
        crate,
        "--offline",
        "--jobs",
        "1",
    ]
    if release:
        cmd.append("--release")
    if no_run:
        cmd.append("--no-run")
    else:
        cmd += ["--", "--test-threads=1"]
    proc = subprocess.Popen(
        cmd,
        cwd=copy,
        env=cargo_env(copy),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        start_new_session=True,
    )
    try:
        out, _ = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            out, _ = proc.communicate(timeout=5)
        except Exception:
            out = ""
        return "timeout", "timeout", (out or "")[-500:]
    if proc.returncode == 0:
        return "passed", "", ""
    failed = re.findall(r"^test (\S+) \.\.\. FAILED$", out, re.MULTILINE)
    if failed:
        return "caught", failed[0], ""
    if "error: could not compile" in out or re.search(r"^error\[", out, re.MULTILINE):
        # A mutant that does not build is detected by the build step.
        first = next(
            (ln.strip() for ln in out.splitlines() if ln.startswith("error")),
            "build error",
        )
        return "caught", "build-error", first[:160]
    return "caught", "unknown-failure", out[-500:]


def run_simu_suite(copy: Path, packages: list[str], budget: float) -> dict:
    """Run the simulation packages on one copy inside a shared time budget.

    Returns {package, status, test, detail}; status is passed, caught or
    timeout.  The budget covers every package of one fault together: when it
    is exceeded the result is "timeout", which is not a catch.
    """
    deadline = time.monotonic() + budget
    for pkg in packages:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return {
                "package": pkg,
                "status": "timeout",
                "test": "timeout",
                "detail": f"budget exhausted before {pkg}",
            }
        status, test, detail = run_tests(copy, pkg, remaining, release=True)
        if status != "passed":
            return {"package": pkg, "status": status, "test": test, "detail": detail}
    return {"package": "", "status": "passed", "test": "", "detail": ""}


def worker_run(
    worker_id: int,
    faults: list[dict],
    timeout: float,
    baseline: bool,
    also_simu: bool = False,
    simu_timeout: float = DEFAULT_SIMU_TIMEOUT,
    simu_packages: list[str] | None = None,
    warmup_timeout: float = DEFAULT_WARMUP_TIMEOUT,
    keep_copies: bool = False,
) -> list[dict]:
    packages = simu_packages or SIMU_PACKAGES
    copy = BUILD / f"copy{worker_id}" / "software"
    if keep_copies and copy.is_dir():
        # Reuse the private copy and its target folder so a stopped run can
        # resume its build.  Restore the kernel sources first: a run killed in
        # the middle of a fault would otherwise leave a mutated file behind.
        for folder in CRATES.values():
            shutil.copytree(
                SOFTWARE / folder / "src",
                copy / folder / "src",
                dirs_exist_ok=True,
            )
    else:
        fresh_copy(copy)
    results: list[dict] = []
    if baseline:
        for crate in ("controle", "fixed"):
            status, name, detail = run_tests(copy, crate, timeout)
            if status != "passed":
                return [{"baseline": crate, "status": status, "detail": detail}]
        if also_simu:
            for pkg in packages:
                status, name, detail = run_tests(
                    copy, pkg, simu_timeout, release=True
                )
                if status != "passed":
                    return [{"baseline": pkg, "status": status, "detail": detail}]
        return [{"baseline": "all", "status": "passed", "detail": ""}]

    if also_simu:
        # A test that already fails on the clean copy would "catch" every fault.
        for pkg in packages:
            status, name, detail = run_tests(copy, pkg, warmup_timeout, release=True)
            if status != "passed":
                return [{"baseline": f"clean-{pkg}", "status": status, "detail": f"{name} {detail}"}]
        # Build the simulation tests once on the clean copy, so each fault
        # only pays an incremental rebuild inside its own time budget.
        for pkg in packages:
            status, name, detail = run_tests(
                copy, pkg, warmup_timeout, release=True, no_run=True
            )
            if status != "passed":
                return [
                    {
                        "baseline": f"warmup-{pkg}",
                        "status": status,
                        "detail": detail,
                    }
                ]

    for fault in faults:
        path = copy / fault["file"]
        original = path.read_text(encoding="utf-8")
        mutated = (
            original[: fault["start"]]
            + fault["new"]
            + original[fault["end"] :]
        )
        simu: dict = {"package": "", "status": "not-run", "test": "", "detail": ""}
        try:
            path.write_text(mutated, encoding="utf-8")
            status, test_name, detail = run_tests(copy, fault["crate"], timeout)
            if also_simu:
                simu = run_simu_suite(copy, packages, simu_timeout)
        finally:
            path.write_text(original, encoding="utf-8")
        results.append(
            {
                "id": fault["id"],
                "file": fault["file"],
                "line": fault["line"],
                "fault": fault["desc"],
                "kind": fault["kind"],
                "old": fault["old"],
                "new": fault["new"],
                "status": status,
                "test": test_name,
                "detail": detail,
                "simu": simu,
            }
        )
    return results


def distribute(faults: list[dict], jobs: int) -> list[list[dict]]:
    # Group by crate? Not required; round-robin gives both crates to each worker
    # so no worker only waits on one slow suite.
    batches: list[list[dict]] = [[] for _ in range(jobs)]
    for i, fault in enumerate(faults):
        batches[i % jobs].append(fault)
    return [b for b in batches if b]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=DEFAULT_SEED)
    ap.add_argument("--count", type=int, default=DEFAULT_FAULTS)
    ap.add_argument("--jobs", type=int, default=MAX_JOBS)
    ap.add_argument("--timeout", type=float, default=90.0)
    ap.add_argument(
        "--also-simu",
        action="store_true",
        help="also run the simulation package tests (release build) per fault",
    )
    ap.add_argument("--simu-timeout", type=float, default=DEFAULT_SIMU_TIMEOUT)
    ap.add_argument("--simu-packages", default=",".join(SIMU_PACKAGES))
    ap.add_argument("--warmup-timeout", type=float, default=DEFAULT_WARMUP_TIMEOUT)
    ap.add_argument(
        "--keep-copies",
        action="store_true",
        help="reuse existing worker copies and their target folders",
    )
    ap.add_argument("--list", action="store_true", help="print selected faults")
    ap.add_argument("--baseline", action="store_true", help="run clean tests only")
    ap.add_argument("--faults", default="", help="comma-separated fault ids")
    ap.add_argument("--out", default=str(RESULT_DEFAULT))
    ap.add_argument("--no-copy-list", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()

    jobs = max(1, min(args.jobs, MAX_JOBS))
    simu_packages = [p.strip() for p in args.simu_packages.split(",") if p.strip()]
    faults = select_faults(args.seed, args.count)

    if args.faults.strip():
        wanted = {int(x) for x in args.faults.split(",") if x.strip() != ""}
        faults = [f for f in faults if f["id"] in wanted]
    if args.list:
        for f in faults:
            print(
                f"{f['id']}\t{f['file']}\t{f['line']}\t{f['kind']}\t"
                f"{f['desc']}\t{f['old']!r} -> {f['new']!r}"
            )
        print(f"# {len(faults)} faults, seed {args.seed}", file=sys.stderr)
        return 0

    BUILD.mkdir(parents=True, exist_ok=True)
    if args.baseline:
        batch = [faults[:1]] if faults else []
        # All workers run the clean suite in parallel, one copy each.
        with ThreadPoolExecutor(max_workers=jobs) as pool:
            futures = [
                pool.submit(
                    worker_run,
                    i,
                    [],
                    args.timeout,
                    True,
                    args.also_simu,
                    args.simu_timeout,
                    simu_packages,
                    args.warmup_timeout,
                    args.keep_copies,
                )
                for i in range(jobs)
            ]
            ok = True
            for fut in as_completed(futures):
                res = fut.result()
                for r in res:
                    state = r.get("status")
                    print(
                        f"baseline copy: {r.get('baseline')} {state} {r.get('detail', '')}",
                        file=sys.stderr,
                    )
                    ok &= state == "passed"
        return 0 if ok else 1

    if not faults:
        print("no faults selected", file=sys.stderr)
        return 2

    batches = distribute(faults, jobs)
    started = time.time()
    all_results: list[dict] = []
    ok = True
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = {
            pool.submit(
                worker_run,
                i,
                batch,
                args.timeout,
                False,
                args.also_simu,
                args.simu_timeout,
                simu_packages,
                args.warmup_timeout,
                args.keep_copies,
            ): i
            for i, batch in enumerate(batches)
        }
        for fut in as_completed(futures):
            res = fut.result()
            setup_errors = [r for r in res if "baseline" in r]
            if setup_errors:
                ok = False
                for r in setup_errors:
                    print(
                        f"worker {futures[fut]} setup failed: "
                        f"{r.get('baseline')} {r.get('status')} "
                        f"{r.get('detail', '')}",
                        file=sys.stderr,
                    )
                continue
            all_results.extend(res)
            print(
                f"worker {futures[fut]} done: {len(res)} faults, "
                f"{time.time() - started:.1f}s elapsed",
                file=sys.stderr,
            )
    all_results.sort(key=lambda r: r["id"])

    def tsv_result(r: dict) -> tuple[str, str]:
        """Combine the crate suite and the simulation suite into one TSV line."""
        if r["status"] == "caught":
            return "caught", r["test"]
        if r["status"] == "timeout":
            # Legacy: a crate suite that hangs counts as a detection.
            return "caught", "timeout"
        simu = r.get("simu") or {}
        if simu.get("status") == "caught":
            return "caught", f"{simu['package']}:{simu['test']}"
        if simu.get("status") == "timeout":
            # A simulation timeout is not a catch.
            return "timeout", "timeout"
        return "MISSED", ""

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as fh:
        for r in all_results:
            result, test_name = tsv_result(r)
            fh.write(
                f"{r['file']}\t{r['line']}\t{r['fault']}\t{result}\t{test_name}\n"
            )
    with (BUILD / "faults.tsv").open("w", encoding="utf-8") as fh:
        for f in faults:
            fh.write(
                f"{f['id']}\t{f['file']}\t{f['line']}\t{f['kind']}\t"
                f"{f['desc']}\t{f['start']}\t{f['end']}\n"
            )
    with (BUILD / "details.tsv").open("w", encoding="utf-8") as fh:
        for r in all_results:
            simu = r.get("simu") or {}
            fh.write(
                f"{r['id']}\t{r['file']}\t{r['line']}\t{r['kind']}\t{r['status']}\t"
                f"{r['test']}\t{r['fault']}\t{r['detail'].replace(chr(10), ' ')}\t"
                f"{simu.get('package', '')}\t{simu.get('status', '')}\t"
                f"{simu.get('test', '')}\t"
                f"{simu.get('detail', '').replace(chr(10), ' ')}\n"
            )

    counts = {"caught": 0, "timeout": 0, "MISSED": 0}
    for r in all_results:
        counts[tsv_result(r)[0]] += 1
    print(
        f"{len(all_results)} faults: {counts['caught']} caught, "
        f"{counts['timeout']} timeout, {counts['MISSED']} missed "
        f"in {time.time() - started:.1f}s -> {out_path}",
        file=sys.stderr,
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

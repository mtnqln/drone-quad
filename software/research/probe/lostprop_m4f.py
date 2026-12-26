"""Longest path in Cortex-M4F cycles of the lost propeller code: python3 -B lostprop_m4f.py OUTPUT_FOLDER"""
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "vol" / "tools"))
import tick  # noqa: E402

out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
elf = out / "lostprop"
subprocess.run(
    ["rustup", "run", "1.98.1", "rustc", "--edition", "2021", "--target", "thumbv7em-none-eabihf",
     "-C", "opt-level=3", "-C", "lto", "-C", "codegen-units=1", "-C", "panic=abort",
     str(HERE / "lostprop_m4f.rs"), "-o", str(elf)], check=True)
sys.setrecursionlimit(10000)
code, names, sizes = tick.read(str(elf))
owners = {pc: fn for fn, size in sizes.items() for pc in code if fn <= pc < fn + size}
skip = {fn for fn, name in names.items() if re.search("panic|unwind", name)}
skip |= {pc for pc, (op, args) in code.items() if op == "bl" and int(args.split()[-1], 16) in skip}
loops = {}
for pc, (op, args) in code.items():
    if re.fullmatch(r"b(eq|ne|hi|hs|lo|ls|ge|gt|le|lt|pl|mi)?|cbn?z", op):
        to = int(args.split(",")[-1].split()[-1], 16)
        if to < pc and owners.get(to) == owners.get(pc):
            loops[pc] = 3  # All loops are over the four motors.
for name in ("watch_read", "watch_step", "descent_step"):
    start = next(fn for fn, n in names.items() if n == name)
    inside = [hex(pc) for pc in loops if owners[pc] == start]
    print(name, tick.longest(code, start, skip, limits=loops)[0], "cycles,", sizes[start], "bytes, loops", len(inside))

"""Static analysis of the linked 8 kHz tick probe. Requires llvm-nm and llvm-objdump.

Estimate from Arm Cortex-M4 TRM DDI 0439 instruction timing tables.
Assume zero wait states, pipeline refill P=2, no overlap, hazards or interrupts.
Charge all IT slots. The longest path can combine incompatible conditions.
Use a fresh sample, no RPM, motors running (no `at_rest`), including large angles. No WCET claim.
"""

import argparse
from collections import Counter
from functools import cache
import re
import subprocess
import sys


LOAD = ("ldr", "ldm", "pop", "vldr", "vldm", "vpop")
STORE = ("str", "stm", "push", "vstr", "vstm", "vpush")
BRANCH = re.compile(r"b(?:l|eq|ne|hi|hs|lo|ls|ge|gt|le|lt|pl|mi|vs|vc|cc|cs)?|cbn?z")


def weight(op, args):
    if op.startswith(LOAD + STORE):
        if "{" in args:
            registers = args.split("{")[1].split("}")[0].split(",")
            words = sum(2 if r.strip().startswith("d") else 1 for r in registers)
            return 1 + words + (2 if "pc" in registers[-1] else 0)
        return 3 if op.startswith(("ldrd", "strd")) else 2
    if op.startswith(("vdiv", "vsqrt")):
        return 14
    if op in ("udiv", "sdiv"):
        return 12
    if op.startswith(("vmla", "vmls", "vnml", "vfma", "vfms")):
        return 3
    if op.startswith(("vmrs", "mrs", "msr")):
        return 2
    return 1


def target(args):
    return int(args.split(",")[-1].strip(), 16)


def longest(code, start, skip, latch=None, limits=None):
    """Return cycles and (address, cost) pairs, including each callee per use."""
    following = dict(zip(code, list(code)[1:]))
    limits = limits or {}
    active = set()

    @cache
    def visit(pc, repeats=0):
        if pc in skip:
            return -1, ()
        if (pc, repeats) in active:
            raise ValueError(f"unmodelled loop at {pc:#x}")
        active.add((pc, repeats))
        op, args = code[pc]
        choices = []

        def edge(cost, successor, call=(0, ())):
            tail, path = successor
            if tail >= 0 and call[0] >= 0:
                choices.append((cost + call[0] + tail, ((pc, cost),) + call[1] + path))

        if op == "bl":
            edge(3, visit(following[pc], repeats), visit(target(args)))
        elif pc == latch:
            # One latch in missed_ticks, 20 iterations for a 2625 us gap.
            edge(1, visit(following[pc], repeats))
        elif BRANCH.fullmatch(op):
            if pc not in limits:
                edge(3, visit(target(args), repeats))
            elif repeats < limits[pc]:
                edge(3, visit(target(args), repeats + 1))
            if op != "b":
                edge(1, visit(following[pc], repeats))
        elif op.startswith("bx") and args == "lr":
            edge(3, (0, ()))
            if op != "bx":
                edge(1, visit(following[pc], repeats))
        elif op.startswith(("pop", "ldm")) and "pc" in args:
            edge(weight(op, args), (0, ()))
            if op not in ("pop", "ldm", "ldmia", "ldmdb"):
                edge(1, visit(following[pc], repeats))
        elif op.startswith(("blx", "bx", "tbb", "tbh", "trap", "udf", "<")):
            raise ValueError(f"unsupported control flow at {pc:#x}")
        else:
            edge(weight(op, args), visit(following[pc], repeats))
        active.remove((pc, repeats))
        return max(choices, default=(-1, ()))

    cycles, path = visit(start)
    if latch is not None:
        addresses = [pc for pc, _ in path]
        i = addresses.index(target(code[latch][1]))
        j = addresses.index(latch)
        repeated = (path[i:j] + ((latch, 3),)) * 19
        cycles += sum(cost for _, cost in repeated)
        path = path[:i] + repeated + path[i:]
    return cycles, path


def read(elf):
    sizes = {}
    names = {}
    for line in subprocess.check_output(["llvm-nm", "-SC", elf], text=True).splitlines():
        match = re.fullmatch(r"(\w+) (\w+) [tT] (.+)", line)
        if match and int(match[2], 16):
            addr = int(match[1], 16)
            sizes[addr] = int(match[2], 16)
            names[addr] = match[3]
    cmd = ["llvm-objdump", "-d", "--no-show-raw-insn", elf]
    code = {}
    for line in subprocess.check_output(cmd, text=True).splitlines():
        match = re.match(r"\s*([0-9a-f]+):\s+(\S+)(.*)", line)
        if match and ".word" not in line:
            op = match[2].split(".")[0]
            args = match[3].split(" <")[0].split("@")[0].strip()
            code[int(match[1], 16)] = op, args
    return code, names, sizes


def counts(code, path):
    ops = [code[pc][0] for pc in path]
    values = [len(ops)]
    for group in (LOAD, STORE, "vdiv", ("udiv", "sdiv"), "vsqrt"):
        values.append(sum(op.startswith(group) for op in ops))
    return " ".join(f"{n:5}" for n in values)


def fast_path(body, code, following):
    # Rust 1.98.1. Check the disassembly again if instruction selection changes.
    (limit,) = [pc for pc in body if code[pc][1].endswith("#0xa41")]
    branches = [pc for pc in body if BRANCH.fullmatch(code[pc][0])]
    before = [pc for pc in branches if pc < limit]
    late, stop, jump, restart = [pc for pc in branches if pc > limit][:4]
    if [code[p][0] for p in (late, stop, jump, restart)] != ["bhs", "bne", "b", "bne"]:
        sys.exit("Review gap and idle restart branches")
    skip = {following[late], target(code[restart][1])}
    # A new sample bypasses the held-sample checks.
    dates = [pc for pc in before if code[pc][0] == "bne" and target(code[pc][1]) == limit]
    if dates:
        skip.add(following[dates[-1]])
    elif code[before[-1]][0] == "beq":
        skip.add(target(code[before[-1]][1]))
    elif code[before[-2]][0] == "beq":
        skip.add(target(code[before[-2]][1]))
    else:
        sys.exit("Review the sample date branches")
    print("Skipping late idle, restart and held sample at", *(hex(pc) for pc in sorted(skip)))
    return skip


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf")
    parser.add_argument("--trace", action="store_true")
    args = parser.parse_args()
    code, names, sizes = read(args.elf)
    owners = {pc: fn for fn, size in sizes.items() for pc in code if fn <= pc < fn + size}
    start = next(fn for fn, name in names.items() if name == "tick")
    print("All linked functions, including slow paths")
    header = " insn  load store  vdiv  idiv  sqrt"
    print("bytes", header, " name")
    calls = Counter()
    for fn, name in names.items():
        body = [pc for pc in code if owners.get(pc) == fn]
        print(f"{sizes[fn]:5}", counts(code, body), name)
        for pc in body:
            op, operands = code[pc]
            if BRANCH.fullmatch(op) and owners[target(operands)] != fn:
                calls[name, names[owners[target(operands)]]] += 1
    print("Direct call / tail branch sites")
    for (caller, callee), n in calls.items():
        print(f"{n:3} {caller} -> {callee}")
    for label, pattern in [
        ("bounds", "bounds|slice_index"),
        ("panic", "panic|unwind"),
        ("f64", "f64|df[234]|__aeabi_(d|.*2d)"),
    ]:
        print(label, [name for name in names.values() if re.search(pattern, name)])
    following = dict(zip(code, list(code)[1:]))
    skip = fast_path([pc for pc in code if owners.get(pc) == start], code, following)
    skip.update(fn for fn, name in names.items() if re.search(r"::filtrer|::at_rest|panic|unwind", name))
    small = set()
    limits = {}
    for fn, name in names.items():
        if name.endswith("::large_turn"):
            small.add(fn)
        if name.endswith("::fmodf"):
            # Rust 1.98.1 libm, finite input, normal TAU divisor.
            if sizes[fn] != 0xee or code[fn + 0x38][0] != "blo":
                sys.exit("Review fmodf layout")
            skip.update([fn + 0x20, fn + 0x64, fn + 0xec])
            small.add(fn + 0x3a)
        if "linear_mul_reduction" in name:
            # At most 125 + 6 bits, one group of 124 and up to three singles.
            if sizes[fn] != 0x19a or code[fn + 0x13e][0] != "bhi":
                sys.exit("Review modular reduction")
            skip.add(fn + 0x3e)  # trap
            limits[fn + 0x13e] = 0
        if name.endswith("::u64_div_rem"):
            # Nonzero u32 divisor, high dividend word below divisor.
            # Up to 32 quotient bits in groups of four.
            if sizes[fn] != 0x360 or code[fn + 0xe2][0] != "bmi":
                sys.exit("Review software division")
            skip.update([fn + 0xf8, fn + 0x232])
            limits.update({fn + 0xe2: 7, fn + 0xea: 7})
    sys.setrecursionlimit(10000)
    (missed,) = [fn for fn, name in names.items() if name.endswith("::missed_ticks")]
    (latch,) = [
        pc for pc, (op, args) in code.items()
        if owners.get(pc) == missed and BRANCH.fullmatch(op) and target(args) < pc
    ]
    cycles, path = longest(code, start, skip, latch, limits)
    print("Worst estimate including large angles and 20 missed ticks", cycles)
    on_time = skip | {missed} | {fn for fn, name in names.items() if name.endswith("::delayed_timing")}
    print("Worst on time including large angles", longest(code, start, on_time, limits=limits)[0])
    skip.update(small)
    cycles, path = longest(code, start, skip, latch, limits)
    print("Longest path estimate with 20 missed ticks", cycles, counts(code, [pc for pc, _ in path]))
    skip = on_time | small
    cycles, path = longest(code, start, skip)
    if cycles < 0:
        sys.exit("No returning path under those assumptions")
    print("Longest normal path estimate, exclusive cycles")
    print("cycle", header, " name")
    costs = Counter()
    for pc, cost in path:
        costs[owners[pc]] += cost
    for fn, cost in costs.most_common():
        print(f"{cost:5}", counts(code, [pc for pc, _ in path if owners[pc] == fn]), names[fn])
    print(f"{cycles:5}", counts(code, [pc for pc, _ in path]), "total")
    (observer,) = [fn for fn, name in names.items() if "Observer>::update" in name]
    # The crash checks run only in the same tick as the observer (`safety_window` in vol.rs).
    checks = {fn for fn, name in names.items() if name.endswith("Safety>::step")}
    light, light_path = longest(code, start, skip | {observer} | checks)
    if light < 0 or observer not in dict(path):
        sys.exit("Review observer cadence")
    print("Between updates", light, "mean over 20 ticks", (19 * light + cycles) / 20)
    if args.trace:
        for pc, cost in path:
            print(f"{pc:#x} {cost:2}", *code[pc])


if __name__ == "__main__":
    main()

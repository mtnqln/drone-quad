"""Name each instruction of an `integer-*` probe by the source it comes from, inlined code included.

Usage: python3 -B labels.py PROGRAM parts|operations > FILE, then m3 --labels FILE.
Needs llvm-objdump and llvm-symbolizer. An address without a name counts for its caller.
"""

import re
import subprocess
import sys

DIVISION = "64-bit division"


def part(frames):
    """`frames`: (function, file) from the innermost, only those of the kernel."""
    names = " ".join(name for name, _ in frames)
    files = {file for _, file in frames}
    if "Observer>::update" in names or re.search(r"\b(advance|fly|learn)\b", names):
        return "slow: observer"
    if "Filter>::step" in names or "Kernel>::integrate" in names:
        return "fast: filter"
    if "control.rs" in files or "unbias" in names:
        return "fast: rate PID and mixer"
    if "safety.rs" in files:
        return "slow: safety"
    if "power.rs" in files:
        return "slow: battery and descent"
    if "Kernel>::output" in names or "Kernel>::small" in names:
        return "slow: angles of the output"
    if "Kernel" in names or "Guard" in names or "lib.rs" in files:
        return "slow: checks, guard, copies"
    return None


def operation(frames, every):
    names = [name for name, _ in frames]
    if re.search("div", every[0]) and "builtins" in " ".join(every):
        return DIVISION
    if re.search("mem(cpy|clr|set|move)", " ".join(every)):
        return "copy and clear memory"
    if "trig" in names or "wrap" in names:
        return "sine, cosine, angle wrap"
    for name in names:
        if name in ("mul", "ratio", "micro", "add", "sub", "neg", "narrow", "q"):
            return {
                "mul": "Q24 product and rounding",
                "ratio": "Q24 division, without the division itself",
                "narrow": "saturation to 32 bits, products and divisions",
                "micro": "Q24 to micro",
                "q": "micro to Q24",
            }.get(name, "saturated sum")
    return part(frames)


def main(program, view):
    listing = subprocess.check_output(["llvm-objdump", "-d", program], text=True)
    code = re.findall(r"^ +([0-9a-f]+): ", listing, re.M)
    text = subprocess.run(
        ["llvm-symbolizer", "-i", "-f", "-C", f"--obj={program}"],
        input="".join(f"0x{at}\n" for at in code),
        text=True,
        capture_output=True,
        check=True,
    ).stdout
    blocks = text.strip().split("\n\n")
    assert len(blocks) == len(code), "one answer per address"
    for at, block in zip(code, blocks):
        lines = block.splitlines()
        pairs = list(zip(lines[::2], lines[1::2]))
        frames = [
            (name, place.split("/fixed/src/")[1].split(":")[0])
            for name, place in pairs
            if "/fixed/src/" in place
        ]
        if view == "parts":
            name = part(frames)
        else:
            name = operation(frames, [f"{n} {p}" for n, p in pairs])
        if name:
            print(f"0x{at} {name}")


if __name__ == "__main__":
    if len(sys.argv) != 3 or sys.argv[2] not in ("parts", "operations"):
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2])

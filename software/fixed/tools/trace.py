"""Count dynamic Thumb instructions between probe markers, including compiler helpers."""
import re
import subprocess as sp
import sys

elf = sys.argv[1]
symbols = sp.check_output(["llvm-nm", "-C", elf], text=True)
marker = int(re.search(r"([0-9a-f]+) t probe::mark", symbols)[1], 16)
split = elf.split("/")[-1] in ("two", "four")
end = 24 if split else 20
wide = {
    int(pc, 16)
    for pc in re.findall(
        r"([0-9a-f]+) [tT] (?:__aeabi_u?ldivmod|__u?divmoddi4|.*::u64_div_rem)", symbols
    )
}
listing = sp.check_output(["llvm-objdump", "-d", elf], text=True)
cost = {}
for line in listing.splitlines():
    if match := re.match(r" +([0-9a-f]+): .*?\t(\w+)", line):
        op = match[2]
        extra = 0
        if op.startswith(("push", "pop", "ldm", "stm")):
            extra = 4 + line.count(",")
        elif op.startswith(("ldr", "str")):
            extra = 3
        elif op.startswith(("sdiv", "udiv")):
            extra = 11
        elif op.startswith(("b", "cb", "tb", "smull", "umull", "smlal", "umlal")):
            extra = 4
        cost[int(match[1], 16)] = 3 + extra  # one cycle + two flash waits per instruction
args = ["qemu-arm-static", "-one-insn-per-tb", "-d", "exec,nochain", elf]
key = f"/{marker:016x}/".encode()
with sp.Popen(args, stderr=sp.PIPE) as proc:
    count = cycles = marks = 0
    try:
        for line in proc.stderr:
            if marks % 2 == 0 and key not in line:
                continue
            if not line.startswith(b"Trace"):
                raise RuntimeError(line)
            pc = int(line.split(b"/")[1], 16)
            if pc == marker:
                marks += 1
                if marks % 2 == 0:
                    print(marks // 2, count, cycles)
                count = cycles = 0
                if marks == end:
                    break
            if marks % 2:
                if split and marks % 4 == 1 and pc in wide:
                    raise RuntimeError("64-bit division on fast path")
                count += 1
                cycles += cost[pc]
    finally:
        proc.kill()
assert marks == end

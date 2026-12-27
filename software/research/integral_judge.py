"""Judge round three of issue 313. Usage: integral_judge.py OLD.tsv NEW.tsv OLD_FAULTS NEW_FAULTS. Exit 1 if refused."""
import collections, sys


def flights(path):
    rows = [line.rstrip("\n").split("\t") for line in open(path)]
    return [dict(zip(rows[0], row)) for row in rows[1:]]


def faults(path):
    """Lines: hz drone case ramp kernel seed stop_us (-1 = never stopped)."""
    out = {}
    for line in open(path):
        if line.startswith("hz "):
            continue
        if line.count(" ") != 6:
            raise SystemExit(f"not one line per flight: {line!r}")
        *key, seed, stop = line.split()
        out.setdefault(tuple(key), {})[seed] = int(stop)
    return out


bad = []


def check(ok, text):
    if not ok:
        bad.append(text)
        print("FAIL", text)


old, new = flights(sys.argv[1]), flights(sys.argv[2])
cells = collections.defaultdict(list)
for a, b in zip(old, new, strict=True):
    key = tuple(a[c] for c in ("set", "hz", "drone", "kernel", "group"))
    assert key + (a["idx"],) == tuple(b[c] for c in ("set", "hz", "drone", "kernel", "group", "idx"))
    cells[key].append((a, b))
print("set hz drone kernel group n angle_old angle_new angle% halfway% halfway_worst_ms old_delay% overshoot% wobble% activity%")
for key, pairs in cells.items():
    kind, group = key[0], key[4]
    if kind == "margin":
        check(all(b["crashed"] == "0" for _, b in pairs), f"{key} new margin")
        check(all(a["crashed"] == "0" for a, _ in pairs), f"{key} old margin: the measure itself is not valid")
        continue
    if kind == "prop_2k":
        check(sum(b["fell"] == "1" for _, b in pairs) >= sum(a["fell"] == "1" for a, _ in pairs), f"{key} fewer stops")
        continue
    for what in ("crashed", "fell", "stopped"):
        check(not any(b[what] == "1" and a[what] == "0" for a, b in pairs), f"{key} new {what}")

    def change(column):
        x, y = (sum(float(p[side][column]) for p in pairs) / len(pairs) for side in (0, 1))
        return x, y, 100 * (y - x) / x if x > 1e-9 else (0.0 if y <= 1e-9 else 999.0)

    angle, act = change("angle_err_deg"), change("motor_act_du_ms")
    names = ("halfway_ms", "delay_ms", "overshoot_pct", "wobble_rad_s")
    halfway, delay, over, wobble = (change(n)[2] for n in names)
    worst = max(float(b["halfway_ms"]) - float(a["halfway_ms"]) for a, b in pairs)
    print(*key, len(pairs), f"{angle[0]:.3f} {angle[1]:.3f} {angle[2]:.1f} {halfway:.1f} {worst:.1f} {delay:.1f} {over:.1f} {wobble:.1f} {act[2]:.2f}")
    check(angle[2] <= 5, f"{key} angle")
    check(act[2] <= 10, f"{key} activity")
    if group == "weak_motor":
        check(angle[2] <= -30, f"{key} weak motor gain")
    if group == "step":
        check(halfway <= 5 and over <= 5, f"{key} step")
        check(worst <= 15, f"{key} one step answer later by {worst:.1f} ms")
    if group == "descent_real":
        check(wobble <= 5, f"{key} wobble")

fa, fb = faults(sys.argv[3]), faults(sys.argv[4])
assert fa.keys() == fb.keys()
print("hz drone case ramp kernel n old_stops new_stops mean_later_ms")
for key in sorted(fa):
    a, b = ([t for t in f[key].values() if t >= 0] for f in (fa, fb))
    later = (sum(b) / len(b) - sum(a) / len(a)) / 1000 if a and b else 0.0
    print(*key, len(fa[key]), len(a), len(b), f"{later:.2f}")
    if key[2] == "healthy":
        check(not b, f"{key} healthy flight stopped")
    else:
        check(len(b) >= len(a) - 2, f"{key} fewer stops")
        check(later <= 20, f"{key} later stops")
print("REFUSED:" if bad else "ACCEPTED on these points", len(bad), "failures")
sys.exit(bool(bad))

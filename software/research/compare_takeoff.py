"""Compare two takeoff audit files. Add --details for CSV of extra or longer contacts."""

import csv
import sys
from collections import Counter
from types import SimpleNamespace


def read(path):
    with open(path, encoding="utf-8") as file:
        for row in csv.DictReader(file):
            yield SimpleNamespace(**{
                k: v if k == "reason" else float(v)
                for k, v in row.items()
            })


def reaches(r):
    """The first study stopped at this tick, before any later cut."""
    return 0 <= r.over < 16 and (r.stop < 0 or r.stop > r.over)


def air(r):
    return 0 <= r.stop < 16 and not r.ground and not reaches(r)


def describe(rows):
    return dict(legacy=sum(air(r) and bool(r.legacy) for r in rows),
                continuous=sum(air(r) and bool(r.wrong) for r in rows),
                air=sum(map(air, rows)), over=sum(map(reaches, rows)),
                end=sum(bool(r.end) for r in rows),
                powered_ms=sum(r.ms for r in rows),
                at_16_ms=sum(r.at_horizon_ms for r in rows),
                guard=sum(0 <= r.guard < 16 for r in rows))


def outcome(r):
    if r.reason != "-":
        return r.reason
    return "Guard" if r.guard >= 0 else "No cut"


def compare(before, after, details=None):
    pairs = list(zip(before, after, strict=True))
    assert all((a.seed, a.int) == (b.seed, b.int) for a, b in pairs)
    assert len({a.seed for a in before}) == len(pairs) > 0
    extra = [(a, b) for a, b in pairs if reaches(b) and not reaches(a)]
    shared = [(a, b) for a, b in pairs if reaches(b) and reaches(a)]
    longer = [(a, b) for a, b in shared if b.ms > a.ms]
    if details:
        for a, b in extra + longer:
            group = "longer" if reaches(a) else ("ground" if a.ground else "air")
            details.writerow(["integer" if a.int else "f32", int(a.seed), group,
                              outcome(a), a.stop, b.contact, b.over, outcome(b),
                              max(b.stop, b.guard), a.ms, b.ms, b.first,
                              b.peak, b.last, int(b.end)])
        return

    print(describe(before), describe(after))
    print("new, removed, shared", len(extra),
          sum(reaches(a) and not reaches(b) for a, b in pairs), len(shared))
    for group, rows in [("extra", extra), ("shared longer", longer),
                        ("shared shorter", [(a, b) for a, b in shared if b.ms < a.ms])]:
        print(group, len(rows), Counter((outcome(a), bool(a.ground), outcome(b))
                                       for a, b in rows))
    print("longer at powered end", [int(b.seed) for a, b in pairs if b.end and
                                    (not a.end or b.ms > a.ms or
                                     b.at_horizon_ms > a.at_horizon_ms)])
    print("longer before ground cut", [int(b.seed) for a, b in longer
                                       if a.ground and b.ground])


if __name__ == "__main__":
    old, new = [list(read(f)) for f in sys.argv[1:3]]
    writer = None
    if "--details" in sys.argv:
        writer = csv.writer(sys.stdout, lineterminator="\n")
        writer.writerow("kernel seed group old_cut old_s contact_s over_s next_cut "
                        "next_s old_ms new_ms first peak last on_at_16s".split())
    for kernel in [0, 1]:
        if not writer:
            print("integer" if kernel else "float")
        compare([r for r in old if r.int == kernel], [r for r in new if r.int == kernel], writer)

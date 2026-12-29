"""Audit paired outcomes and report per-flight measurements."""

from collections import Counter
import csv
import json
import math
import statistics

from replay import BUILD, HERE, HISTORICAL, FRESH, FAULTS, air, file_for, matches, rows, run, strict_pairs, wrong

KERNELS = ("f32", "integer")
GATE_NAMES = ("throttle", "filtered_z", "tilt", "yaw_opposition", "yaw_rate", "yaw_drive",
              "roll_timer", "pitch_timer", "yaw_timer", "spiral_timer", "corner_timer",
              "blocked_timer", "roll_gain", "pitch_gain")
ABLATIONS = {
    "gust": ["gust=0"], "shake": ["shake=0"], "sticks": ["sticks=0"],
    "push": ["push=0"], "turn": ["turn=0"], "half_knocks": ["knocks=0.5"],
    "motor_floor": ["weakest=0.9"],
    "combined": ["gust=0", "shake=0", "sticks=0", "knocks=0", "weakest=0.9"],
}


def pair_block(block):
    return strict_pairs(matches(block, "base"), matches(block, "rule"))


def audit(pairs):
    over = [float(b["ms"]) - float(a["ms"]) for a, b in pairs if not air(a)]
    return dict(
        wrong_base_legacy=sum(air(a) and a["legacy"] == "1" for a, _ in pairs),
        wrong_base_continuous=sum(wrong(a) for a, _ in pairs),
        wrong_new_legacy=sum(air(b) and b["legacy"] == "1" for _, b in pairs),
        wrong_new_continuous=sum(wrong(b) for _, b in pairs),
        labels_removed=sum(wrong(a) and not wrong(b) for a, b in pairs),
        labels_introduced=sum(not wrong(a) and wrong(b) for a, b in pairs),
        flights_over_20ms=sum(v > 20. for v in over),
        worst_extra_ms=max(0., max(over, default=0.)),
        tipped_base_ms=sum(float(a["ms"]) for a, _ in pairs),
        tipped_new_ms=sum(float(b["ms"]) for _, b in pairs),
        shortened=sum(float(b["ms"]) < float(a["ms"]) for a, b in pairs),
        shortened_at_16=sum(float(b["at_horizon_ms"]) < float(a["at_horizon_ms"]) for a, b in pairs),
        equal=sum(float(b["ms"]) == float(a["ms"]) for a, b in pairs),
        earlier=sum(first_end(b) < first_end(a) for a, b in pairs),
        at_16_ms=[sum(float(r["at_horizon_ms"]) for r in version) for version in zip(*pairs)],
        longer=sum(float(b["ms"]) > float(a["ms"]) for a, b in pairs),
    )


def first_end(row):
    return min((x for x in (float(row["stop"]), float(row["guard"])) if x >= 0),
               default=math.inf)


def historical():
    with (HERE.parent / "rule4-tuning.tsv").open(newline="") as file:
        archive = {(r["drone"], r["load"], r["kernel"]): r
                   for r in csv.DictReader(file, delimiter="\t") if r["candidate"] == "w20k1"}
    verified = {}
    for block in HISTORICAL:
        pairs = pair_block(block)
        for i, kernel in enumerate(KERNELS):
            key = (*block[:2], kernel)
            observed = audit([(a, b) for a, b in pairs if a["int"] == str(i)])
            for name in observed.keys() & archive[key].keys():
                if observed[name] != float(archive[key][name]):
                    raise ValueError(f"{key} {name}: {observed[name]} != {archive[key][name]}")
            verified["/".join(key)] = observed
    print(json.dumps({"historical": verified}, sort_keys=True), flush=True)
    return verified


def vec(r, name):
    return [float(v) for v in r[name].split("|")]



def worst_ground(pairs):
    cases = sorted(
        ((float(b["ms"]) - float(a["ms"]), a, b) for a, b in pairs if not air(a)),
        key=lambda case: case[0], reverse=True,
    )
    return [
        dict(seed=int(a["seed"]), extra_ms=extra, old=a["obs_site"], new=b["obs_site"],
             old_stop=float(a["stop"]), new_stop=float(b["stop"]),
             old_guard=float(a["guard"]), new_guard=float(b["guard"]))
        for extra, a, b in cases[:3] if extra > 0
    ]

def attribution(residual):
    timers = {}
    open_rows = [r for r in residual if int(r["obs_checked_us"]) and r["obs_confirmed"] == "0"]
    for i, name in enumerate(GATE_NAMES):
        durations = [vec(r, "obs_failed_us")[i] / 1000 for r in open_rows]
        streaks = [vec(r, "obs_longest_us")[i] / 1000 for r in open_rows]
        if durations:
            timers[name] = [sum(x > 0 for x in durations), statistics.median(durations), max(streaks)]
    inversion = [r for r in residual if r["obs_site"] == "inversion"]
    delayed = [r for r in residual if r["obs_site"] == "wait_rate"]
    states = {}
    for site in sorted({r["obs_site"] for r in residual}):
        group = [r for r in residual if r["obs_site"] == site]
        states[site] = dict(
            proof=sum(r["obs_proven"] == "1" for r in group),
            confirmed=sum(r["obs_confirmed"] == "1" for r in group),
            knock_150ms=sum(float(r["knock_s"]) <= 0.15 for r in group),
            median_abs_yaw_rad_s=statistics.median(abs(vec(r, "obs_values")[2]) for r in group),
            median_filtered_z_m_s2=statistics.median(float(r["obs_filtered_z"]) for r in group),
            median_abs_true_tilt_deg=statistics.median(float(r["actual_tilt"]) for r in group),
        )
    return dict(
        sites=Counter(r["obs_site"] for r in residual),
        site_states=states,
        alarms=Counter(r["obs_alarms"] for r in residual if r["obs_site"] == "no_proof"),
        wait_sources=Counter(r["obs_wait_source"] for r in delayed),
        rp_proven=sum(r["obs_proven"] == "1" for r in residual),
        wait_gt20=sum(int(r["obs_wait_us"]) > 20000 for r in delayed),
        max_wait_us=max((int(r["obs_wait_us"]) for r in delayed), default=0),
        below_k=sum(int(r["obs_below_k_us"]) > 0 for r in delayed),
        cancellations=sum(int(r["obs_wait_drops"]) > 0 for r in residual),
        repeated=sum(int(r["obs_repeated"]) > 0 for r in residual),
        inversion=Counter(r["obs_inversion_flags"] for r in inversion),
        phases=Counter(r["phase"] for r in residual),
        near_knock=sum(float(r["knock_s"]) <= 0.15 for r in residual),
        median_tilt=statistics.median(float(r["actual_tilt"]) for r in residual),
        median_height=statistics.median(float(r["height"]) for r in residual),
        median_max_proof_ms=statistics.median(int(r["obs_max_proof_us"]) for r in residual)/1000,
        median_max_healthy_ms=statistics.median(int(r["obs_max_healthy_us"]) for r in residual)/1000,
        checked_open=len(open_rows),
        median_yaw_only_ms=statistics.median(int(r["obs_yaw_only_us"]) for r in open_rows)/1000
        if open_rows else None,
        gates=timers,
    )


def percentiles(values):
    if not values:
        return None
    values = sorted(values)
    return [values[(len(values) - 1) * 99 // 100], values[-1]]


def faults(pairs, load):
    stats = {}
    for scenario in sorted({b["scenario"] for _, b in pairs}):
        group = [(a, b) for a, b in pairs if b["scenario"] == scenario]
        timed = [(float(b["relative_cut_ms"]) - float(a["relative_cut_ms"]), a, b)
                 for a, b in group if float(a["relative_cut_ms"]) >= 0
                 and float(b["relative_cut_ms"]) >= 0]
        deltas = [d for d, _, _ in timed]
        worst = max(timed, key=lambda x: x[0], default=None)
        backs = [round(float(b["on_back_ms"]) - float(a["on_back_ms"]), 3) for a, b in group]
        if load == "wiring":
            times = [[float(r["relative_cut_ms"]) if float(r["relative_cut_ms"]) >= 0 else 9999.
                      for r in version] for version in zip(*group)]
        else:
            times = [[float(r["on_back_ms"]) for r in version if float(r["on_back_ms"]) > 0]
                     for version in zip(*group)]
        stats[scenario] = dict(
            p99_worst_ms=[percentiles(x) for x in times],
            scored=[len(x) for x in times],
            confirmed=[sum(r["confirmed"] == "1" for r in version) for version in zip(*group)],
            n=len(group),
            missing_base=sum(first_end(a) == math.inf for a, _ in group),
            missing_rule=sum(first_end(b) == math.inf for _, b in group),
            dropped=sum(first_end(a) != math.inf and first_end(b) == math.inf for a, b in group),
            paired_over20=sum(d > 20 for d in deltas),
            max_paired_ms=max(deltas, default=None),
            worst_late_seed=int(worst[1]["seed"]) if worst and worst[0] > 0 else None,
            worst_late_sites=[r["obs_site"] for r in worst[1:]]
            if worst and worst[0] > 0 else None,
            back_over20=sum(d > 20 for d in backs),
            max_back_ms=max(backs, default=None),
            late_base=sum(float(a["relative_cut_ms"]) > 1800 for a, _ in group) if load == "wiring" else None,
            late_rule=sum(float(b["relative_cut_ms"]) > 1800 for _, b in group) if load == "wiring" else None,
        )
    return stats


def select(block):
    drone, load = block[:2]
    base = rows(file_for("rule", drone, load, block[2]))
    sample = [r for r in base if int(r["seed"]) % 100 == 0]
    selected = [r for r in base if wrong(r) or int(r["seed"]) % 100 == 0]
    requests = "".join(f'{r["int"]},{r["seed"]}\n' for r in selected)
    return sample, selected, requests


def ablate(block, *, rerun):
    drone, load = block[:2]
    sample, selected, requests = select(block)
    binary = BUILD / "rule/target/release/takeoff"
    result = {}
    for name, changes in ABLATIONS.items():
        path = BUILD / f"ablate-{drone}-{load}-{name}.csv"
        if rerun or not path.exists():
            temp = path.with_suffix(".partial")
            with temp.open("w") as file:
                run(["nice", binary, "why282", drone, load, "selected", *changes],
                    input=requests, text=True, stdout=file)
            temp.replace(path)
        key = {(r["seed"], r["int"]) for r in sample}
        result[name] = {}
        pairs = strict_pairs(selected, rows(path))
        if load == "gentle" and name == "sticks" and any(a != b for a, b in pairs):
            raise ValueError(f"{drone}: zero-stick sham changed a gentle replay")
        for i, kernel in enumerate(KERNELS):
            group = [(a, b) for a, b in pairs if a["int"] == str(i)]
            control = [(a, b) for a, b in group if (a["seed"], a["int"]) in key]
            result[name][kernel] = [
                sum(wrong(a) and not wrong(b) for a, b in group),
                sum(wrong(a) and wrong(b) for a, b in group),
                sum(not wrong(a) and wrong(b) for a, b in control),
                sum(not wrong(a) for a, _ in control),
            ]
    return result



def export_conflicts(discrimination, examples):
    indexed = {(key, r["seed"]): r for key, r in examples}
    binary = BUILD / "rule-trace/target/release/takeoff"
    with (BUILD / "conflicts.tsv").open("w", newline="") as file:
        writer = csv.writer(file, delimiter="\t", lineterminator="\n")
        writer.writerow(("pair", "drone", "kernel", "group", "seed", "cut_s", "cut_site",
                         "offset_ticks", "sample", "filtered_z", "drive", "opposition", "gain",
                         "timers_us", "proof_us", "healthy_us", "wait_us"))
        for kernel, result in discrimination.items():
            for kind, pair in result["nearest"].items():
                if pair is None:
                    continue
                for role in ("healthy", "fault"):
                    key, seed, cut, *_ = pair[role]
                    drone, load, _ = key.split("/")
                    int_flag = str(KERNELS.index(kernel))
                    args = ["nice", binary, "why282", drone, load, "profile", int_flag, seed]
                    if load == "wiring":
                        _, _, first, count = next(b for b in FAULTS if b[:2] == (drone, load))
                        args.append(str((int(seed) - first) // count))
                    proc = run(args, capture_output=True, text=True)
                    [replayed] = csv.DictReader(proc.stdout.splitlines())
                    if replayed != indexed[(key, seed)]:
                        raise ValueError(f"profile changed outcome for {key} {seed}")
                    profile = list(csv.reader(proc.stderr.splitlines()))
                    if not profile or profile[-1][0] != "0":
                        raise ValueError(f"profile missing its first cut for {key} {seed}")
                    for sample in profile:
                        writer.writerow([f"{kernel}/{kind}", drone, kernel, load, seed,
                                         cut, pair["site"], *sample])


def summarize(*, rerun_ablation=False):
    verification = historical()
    results = {}
    examples = []
    fault_examples = []
    for block in FRESH + FAULTS:
        drone, load = block[:2]
        pairs = pair_block(block)
        for i, kernel in enumerate(KERNELS):
            group = [(a, b) for a, b in pairs if a["int"] == str(i)]
            key = f"{drone}/{load}/{kernel}"
            if load in ("hard", "gentle"):
                residual = [b for _, b in group if wrong(b)]
                examples.extend((key, r) for r in residual)
                results[key] = dict(audit=audit(group), worst_ground=worst_ground(group),
                                    attribution=attribution(residual) if residual else {})
            elif load == "loss":
                detected = [b for _, b in group if b["scenario"] == "loss_after_injection"]
                fault_examples.extend((key, r) for r in detected)
                results[key] = dict(n=len(group), after=len(detected),
                                    before=sum(b["reason"] != "-" and b["scenario"] == "loss"
                                               for _, b in group),
                                    base_after=sum(a["scenario"] == "loss_after_injection" for a, _ in group))
            else:
                fault_examples.extend((key, b) for _, b in group if b["reason"] != "-" and
                                      (load != "back" or float(b["actual_tilt"]) > 120.))
                results[key] = faults(group, load)
    from discriminate import compare
    discrimination = compare(examples, fault_examples)
    export_conflicts(discrimination, examples + fault_examples)
    for block in FRESH:
        drone, load = block[:2]
        results[f"{drone}/{load}/ablations"] = ablate(block, rerun=rerun_ablation)
    (BUILD / "summary.json").write_text(json.dumps({
        "historical": verification, "flights": results, "discrimination": discrimination,
        "residual_pooled": attribution([row for _, row in examples]),
    }, sort_keys=True, indent=2) + "\n")

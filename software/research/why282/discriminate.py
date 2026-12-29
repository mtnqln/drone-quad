"""Diagnostic holdout. A release suppresses the alarm at the observed first cut."""

from collections import Counter
import math
import statistics

# The command/IMU window ends one tick before the return. Timer/IMU features
# from the return are also available on that tick. No ground or outcome labels.
FEATURES = (
    "rp_rate_mean", "yaw_rate_mean", "raw_z_mean", "estimate_tilt_mean", "braking_mean",
    "motor_max_mean", "rp_rate", "yaw_rate", "raw_z", "accel_norm",
    "estimate_tilt", "pilot_rp", "pilot_yaw", "throttle", "filtered_z",
    "opposition_rp", "opposition_yaw", "gain_rp", "gain_yaw", "drive_rp", "drive_yaw",
    "healthy_ms", "proof_ms", "proven", "confirmed",
    "roll_ms", "pitch_ms", "spiral_ms", "yaw_ms", "spin_ms", "inverted_ms",
    "corner_ms", "blocked_ms", "wait_ms",
)


def features(row):
    def numbers(key):
        return [float(v) for v in row[key].split("|")]

    gx, gy, gz, ax, ay, az, cx, cy, cz, roll, pitch, _, *_, throttle = numbers("obs_values")
    rx, ry, rz = numbers("obs_opposition")
    kx, ky, kz = numbers("obs_gain")
    dx, dy, dz = numbers("obs_drive")
    return (*numbers("obs_history"), math.hypot(gx, gy), abs(gz), az, math.hypot(ax, ay, az),
            max(abs(roll), abs(pitch)), math.hypot(cx, cy), abs(cz), throttle,
            float(row["obs_filtered_z"]), max(rx, ry), rz, max(kx, ky), kz,
            math.hypot(dx, dy), abs(dz), float(row["obs_healthy_us"])/1000,
            float(row["obs_proof_us"])/1000, float(row["obs_proven"]), float(row["obs_confirmed"]),
            *(v/1000 for v in numbers("obs_timers")), float(row["obs_wait_us"])/1000)


def split(samples):
    discovery, holdout = [], []
    for key, row in samples:
        item = (key, row, features(row))
        (holdout if int(row["seed"]) % 2 else discovery).append(item)
    return discovery, holdout


def fit(healthy, faults):
    # For each direction and feature the nearest discovery fault is a
    # conservative strict boundary. Count all healthy releases including ties.
    columns = list(zip(*(x for _, _, x in faults)))
    rules = [(i, sign, min(sign * v for v in column))
             for i, column in enumerate(columns) for sign in (1, -1)]

    def releases(rule):
        i, sign, threshold = rule
        return sum(sign * x[i] < threshold for _, _, x in healthy)

    rule = max(rules, key=releases)
    return rule, releases(rule)


def evaluate(healthy, faults, rule):
    i, sign, threshold = rule
    h = sum(sign * x[i] < threshold for _, _, x in healthy)
    released = [row for key, row, x in faults if sign * x[i] < threshold]
    return {
        "healthy_release": h, "healthy_keep_cut": len(healthy) - h,
        "fault_release": len(released), "fault_keep_cut": len(faults) - len(released),
        "fault_released_by_scenario": Counter(r["scenario"] for r in released),
    }


def closest(healthy, faults, scales):
    best = None
    by_site = {}
    for item in faults:
        group, row, _ = item
        by_site.setdefault((group.split("/")[0], group.split("/")[-1], row["obs_site"]), []).append(item)
    for group, row, x in healthy:
        key = group.split("/")[0], group.split("/")[-1], row["obs_site"]
        for fault_group, fault, y in by_site.get(key, ()):
            distance = sum(((a - b) / s) ** 2 for a, b, s in zip(x, y, scales, strict=True))
            if best is None or distance < best[0]:
                best = (distance, group, row, x, fault_group, fault, y)
    if best is None:
        return None
    distance, a, ra, x, b, rb, y = best
    return {
        "distance": math.sqrt(distance), "site": ra["obs_site"],
        "healthy": [a, ra["seed"], ra["stop"]], "fault": [b, rb["seed"], rb["stop"], rb["scenario"]],
        "observations": {name: [v, w] for name, v, w in zip(FEATURES, x, y, strict=True)},
    }


def compare(healthy, faults):
    discovery_h, holdout_h = split(healthy)
    discovery_f, holdout_f = split(faults)
    result = {}
    for kernel in ("f32", "integer"):
        h0 = [x for x in discovery_h if x[0].endswith("/" + kernel)]
        h1 = [x for x in holdout_h if x[0].endswith("/" + kernel)]
        f0 = [x for x in discovery_f if x[0].endswith("/" + kernel)]
        f1 = [x for x in holdout_f if x[0].endswith("/" + kernel)]
        fit_rule, _ = fit(h0, f0)
        i, sign, threshold = fit_rule
        scales = [max(statistics.pstdev(col), 1.) for col in zip(*(v for _, _, v in h0 + f0))]
        result[kernel] = {
            "rule": [FEATURES[i], "<" if sign == 1 else ">", sign * threshold],
            "discovery": evaluate(h0, f0, fit_rule),
            "holdout": evaluate(h1, f1, fit_rule),
            "nearest": {
                kind: closest(h1, [x for x in f1 if x[0].split("/")[1] == kind], scales)
                for kind in ("wiring", "back", "loss")
            },
        }
        confirmed = FEATURES.index("confirmed")
        result[kernel]["confirmed_only"] = {
            "discovery": evaluate(h0, f0, (confirmed, -1, -0.5)),
            "holdout": evaluate(h1, f1, (confirmed, -1, -0.5)),
        }
        # The proof/confirmation feature pair is observable but not a proof of
        # safety after an in-flight fault. Report it as a prespecified control.
        proof = FEATURES.index("proven")
        result[kernel]["proof_only"] = {
            "discovery": evaluate(h0, f0, (proof, -1, -0.5)),
            "holdout": evaluate(h1, f1, (proof, -1, -0.5)),
        }
    return result

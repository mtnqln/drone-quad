"""Install observation-only hooks in the disposable shadow safety sources."""

from replay import replace_once

PROBE = "super::super::why282"


def insert(text, anchor, statement):
    return replace_once(text, anchor, f"{anchor}\n        {PROBE}::{statement};")


def causes(text, cut, sites):
    parts = text.split(cut)
    if len(parts) != len(sites) + 1:
        raise ValueError(f"{cut}: expected {len(sites)} sites, found {len(parts) - 1}")
    for i, (context, site) in enumerate(sites):
        prior = parts[i].rstrip()
        if not prior.endswith(context):
            raise ValueError(f"unexpected {site} return context: {prior[-120:]}")
        parts[i] = prior + f' {PROBE}::mark({site});' + parts[i][len(prior):]
    return cut.join(parts)


def instrument(text, kernel, rule):
    fixed = kernel == "fixed"
    if fixed:
        start = "let [dt, throttle] = timing; // dt <= 7500 us"
        confirmed, healthy, proof = "self.confirmed", "self.healthy", "self.proof"
        dt, wait = "dt", "self.wait"
        z, raw, tilt = "vertical", "z < -700", "angles[0].abs().max(angles[1].abs()) >= 1_250_000"
        inverted, doubt = "self.inverted", "80_000 + INVERTED_DOUBT_US"
        inv_context = "|| self.inverted >= 80_000 + INVERTED_DOUBT_US)\n        {" if rule else (
            "if hold(&mut self.inverted, vertical < -3_500_000, dt, 80_000) {")
        takeoff = [('dt, 100000) {', '"yaw_spin"')]
        axes = [('if diverging && a.runaway >= 55000 {', '["roll", "pitch"][i]'),
                ('if diverging && self.spiral >= 55000 {', '"spiral"')]
        yaw = ('r[2], dt, 60000) {', '"yaw_runaway"')
        waiting = 'rate2 * 100 >= self.wait_rate2 * WAIT_PERCENT2'
        crash = [('&& z >= 31380\n            {', '"spin_impact"'),
                 (') {', '["roll_tumble", "pitch_tumble"][i]'),
                 ('tilt >= 1_250_000 && flipping, dt, 100000) {', '"flip"'),
                 ('r[2], dt, 80000) {', '"yaw_tumble"')]
        blocked = [('self.diagonal >= 200000 {', '"diagonal"'),
                   ('self.corner >= 70000 {', '"corner"')]
        stall = 'hold(&mut self.blocked, stuck, dt, 580000).then_some(Blocked)'
        tracking = '(r[i], gain[i]) = self.axes[i].track(d[i], gyro[i], if i == 2 { 60000 } else { 80000 });\n        }'
        scale = '|v| f64::from(v) / 1e6'
        timers = '[self.axes[0].runaway, self.axes[1].runaway, self.spiral, self.axes[2].runaway, self.spin, self.inverted, self.corner, self.blocked]'
        tracked = f'd.map({scale}), r.map({scale}), gain.map({scale})'
        gate_check = "let healthy = throttle > 150000"
        gates = """throttle <= 150000, vertical <= 4_000_000, tilt >= 750000,
            r[2] >= 350000, target[2].abs() <= 250000 && yaw >= 100000,
            target[2].abs() <= 250000 && mag[2] >= 100000,
            self.axes[0].runaway != 0, self.axes[1].runaway != 0, self.axes[2].runaway != 0,
            self.spiral != 0, self.corner != 0, self.blocked != 0,
            gain[0] >= 800000, gain[1] >= 800000, false"""
        progression = "            if throttle > 120000 {"
        drop = "rate2 < WAIT_DROP_RATE2"
        alarm_line = "alarm |= diverging && a.runaway >= 55000;"
        spiral_line = "alarm |= diverging && self.spiral >= 55000;"
        native_rate_scale = " as f64 / 1e6"
    else:
        start = "        if !self.armed {"
        confirmed, healthy, proof = "self.takeoff_confirmed", "self.healthy_us", "self.proof_us"
        dt, wait = "dt_us", "self.wait_us"
        z, raw, tilt = "self.accel_filt[2]", "accel[2] < INVERTED_ACCEL_Z", (
            "angles[0].abs().max(angles[1].abs()) >= FLIGHT_FLIP_RAD")
        inverted, doubt = "self.inverted_us", "INVERTED_HOLD_US + INVERTED_DOUBT_US"
        inv_context = "|| self.inverted_us >= INVERTED_HOLD_US + INVERTED_DOUBT_US)\n            {" if rule else (
            "if self.inverted_us >= INVERTED_HOLD_US {")
        takeoff = [('SPIN_HOLD_US,\n            ) {', '"yaw_spin"')]
        axes = [('if diverging && self.runaway_us[0] >= RP_OPP_HOLD_US {', '"roll"'),
                ('if diverging && self.runaway_us[1] >= RP_OPP_HOLD_US {', '"pitch"'),
                ('if diverging && self.spiral_us >= SPIRAL_HOLD_US {', '"spiral"')]
        yaw = ('YAW_OPP_HOLD_US,\n                    ) {', '"yaw_runaway"')
        waiting = "rate2 >= WAIT_PART * WAIT_PART * self.wait_rate2"
        crash = [('self.spin_us >= SPIN_HOLD_US && accel[2] >= crate::guard::ACCEL_RAIL {', '"spin_impact"'),
                 ('self.tumble_us[0] >= FLIGHT_OPP_HOLD_US {', '"roll_tumble"'),
                 ('self.tumble_us[1] >= FLIGHT_OPP_HOLD_US {', '"pitch_tumble"'),
                 ('FLIGHT_YAW_HOLD_US,\n                ) {', '"yaw_tumble"'),
                 ('self.flip_us >= FLIGHT_FLIP_HOLD_US {', '"flip"')]
        blocked = [('self.diagonal_us >= 200_000 {', '"diagonal"'),
                   ('self.corner_us >= 70_000 {', '"corner"'),
                   ('self.blocked_us >= BLOCKED_HOLD_US {', '"stalled"')]
        stall = None
        tracking = "let max_tilt = angles[0].abs().max(angles[1].abs());"
        timers = '[self.runaway_us[0], self.runaway_us[1], self.spiral_us, self.runaway_us[2], self.spin_us, self.inverted_us, self.corner_us, self.blocked_us]'
        tracked = '[dx, dy, dz].map(f64::from), [or0, or1, or2].map(f64::from), [og0, og1, og2].map(f64::from)'
        gate_check = "let healthy = throttle > 0.15"
        gates = """throttle <= 0.15, self.accel_filt[2] <= 4., max_tilt >= 0.75,
            or2 >= 0.35, target[2].abs() <= 0.25 && gyro[2].abs() >= 0.10,
            target[2].abs() <= 0.25 && dz.abs() >= 0.10,
            self.runaway_us[0] != 0, self.runaway_us[1] != 0, self.runaway_us[2] != 0,
            self.spiral_us != 0, self.corner_us != 0, self.blocked_us != 0,
            og0 >= 0.8, og1 >= 0.8, false"""
        progression = "            if throttle > TAKEOFF_THROTTLE {\n                // Roll"
        drop = "rate2 < WAIT_DROP_RATE * WAIT_DROP_RATE"
        spiral_line = "alarm |= diverging && self.spiral_us >= SPIRAL_HOLD_US;"
        native_rate_scale = " as f64"

    proven = "self.proven" if rule else "false"
    proof = proof if rule else "0"
    state = f"{confirmed}, {healthy}, {proven}, {proof}"
    def cut(reason):
        return f"return Some({reason});" if fixed else f"return self.trip(CutReason::{reason});"

    text = causes(text, cut("UpsideDown"), [(inv_context, '"inversion"')])
    text = causes(text, cut("Crash"), crash)
    text = causes(text, cut("Blocked"), blocked)
    wild = takeoff + axes + [yaw]
    if rule:
        wild = [('if self.wait' + (' ' if fixed else '_us ') + f'>= WAIT_US && {waiting} {{', '"wait_rate"')]
        if not fixed:
            wild = takeoff + wild
        else:
            wild += takeoff
        wild += [('if !self.proven {', '"no_proof"'), yaw]
    text = causes(text, cut("WildTakeoff"), wild)

    if fixed:
        text = insert(text, start, f"begin({state})")
        text = replace_once(text, stall,
                            "let blocked = hold(&mut self.blocked, stuck, dt, 580000);\n"
                            f"        if blocked {{ {PROBE}::mark(\"stalled\"); }}\n"
                            "        blocked.then_some(Blocked)")
        text = insert(text, "let vertical = self.z.unwrap_or(0);", f"z(f64::from({z}) / 1e6)")
    else:
        text = replace_once(text, start, f"        {PROBE}::begin({state});\n{start}")
        text = insert(text, "let dt2 = dt_us.saturating_mul(2);", f"z(f64::from({z}))")
    text = insert(text, tracking, f"tracked({tracked}, {timers})")
    text = replace_once(text, gate_check, f"{PROBE}::gates({dt}, [{gates}]);\n            {gate_check}")
    text = replace_once(text, progression, f"            {PROBE}::progress({state});\n{progression}")
    if rule:
        marker = f'{PROBE}::mark("inversion");'
        text = insert(text, marker, f"invert([!({proven} || {confirmed}), {raw}, {tilt}, {inverted} >= {doubt}])")
        waiting_hook = (f"wait_sample({dt}, {wait}.saturating_add({dt}), rate2{native_rate_scale}, "
                        f"self.wait_rate2{native_rate_scale}, {drop}, {waiting})")
        text = replace_once(text, f"if {drop} {{", f"{PROBE}::{waiting_hook};\n            if {drop} {{")
        if fixed:
            text = insert(text, alarm_line, "if_alarm_placeholder()")
            text = replace_once(text, f"{PROBE}::if_alarm_placeholder();",
                                f"if diverging && a.runaway >= 55000 {{ {PROBE}::alarm(i as u32, a.runaway); }}")
            reference = "speed"
        else:
            for i in range(2):
                alarm_line = f"alarm |= diverging && self.runaway_us[{i}] >= RP_OPP_HOLD_US;"
                text = replace_once(text, alarm_line, f"{alarm_line}\n"
                                    f"if diverging && self.runaway_us[{i}] >= RP_OPP_HOLD_US {{ "
                                    f"{PROBE}::alarm({i}, self.runaway_us[{i}]); }}")
            reference = "rp_rate2"
        timer = "self.spiral" if fixed else "self.spiral_us"
        threshold = "55000" if fixed else "SPIRAL_HOLD_US"
        text = replace_once(text, spiral_line, f"{spiral_line}\n"
                            f"if diverging && {timer} >= {threshold} {{ {PROBE}::alarm(2, {timer}); }}")
        zero = "0" if fixed else "0."
        start_wait = f"if self.wait_rate2 == {zero} {{\n                        self.wait_rate2 = {reference};"
        text = replace_once(text, start_wait,
                            f"if self.wait_rate2 != {zero} {{ {PROBE}::repeated(); }}\n"
                            f"{start_wait}\n                        {PROBE}::wait_start();")
    return text

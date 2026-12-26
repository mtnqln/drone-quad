//! A fair rival (issue 278): the classic controller under the same safety limits as our gains,
//! and what one change at a time brings to ours. Tuning and choice flights only, no verdict.
//!
//! `search`: tunes one structure. `point`: scores points, for example
//! `point 0 b ours free free/k_ff=0 new/stick_ff=0.03`. A `!` in front removes the first stage.
use contest::{
    classic::ClassicParams,
    fleets::{Attack, FlightSpec, Group},
    hard::{lost_propeller, radio_loss, random_knock, stability_margins},
    judge::{fleet, parallel, tune, Judge, TODAY, WRONG},
    lab::{LabParams, SIZE},
    sim::{run_fleet, ControllerKind},
    stats::{
        composite_bootstrap_real, composite_ratio_bootstrap_real, composite_score_point_real,
        DroneAttackResults, DroneGroupResults,
    },
};
use controle::Gains;
use simu::{alea::melanger, params::ParamsDrone, params_generes::TOUS};

/// Seeds of this study. No other code uses them.
const TUNE: u64 = 0xC200_0000;
/// Diagnosis, and choice between the best points of a search.
const CHOICE_A: u64 = 0xC210_0000;
/// Never used by a search or a choice: only for the table.
const CHOICE_B: u64 = 0xC220_0000;

const fn ours(v: [f32; 6]) -> LabParams {
    LabParams::ours(Gains {
        angle_kp: v[0],
        kp: v[1],
        ki: v[2],
        kd: v[3],
        yaw_kp: v[4],
        yaw_ki: v[5],
    })
}

const fn classic(v: [f32; 9]) -> LabParams {
    LabParams::classic(ClassicParams {
        angle_kp: v[0],
        kp: v[1],
        ki: v[2],
        kd: v[3],
        k_ff: v[4],
        d_lpf_hz: v[5],
        gyro_lpf_hz: v[6],
        yaw_kp: v[7],
        yaw_ki: v[8],
    })
}

/// The points of `staged.rs`, `grand-drone` then `petit-drone`: gains to judge, classic
/// controller of issue 259, classic controller without the safety limits.
const NEW: [LabParams; 2] = [
    ours([4.1, 0.136, 0.22, 0.002, 0.33, 0.33]),
    ours([4.2, 0.14, 0.2, 0.0012, 0.27, 0.2]),
];
const OLD_CLASSIC: [LabParams; 2] = [
    classic([
        5.0705, 0.1171, 0.0957, 0.00321, 0.01421, 34.63, 143.07, 0.4065, 0.0340,
    ]),
    classic([
        11.4007, 0.0727, 0.2852, 0.00300, 0.00527, 50.79, 118.83, 0.8206, 0.0844,
    ]),
];
const FREE: [LabParams; 2] = [
    classic([
        1.51988, 0.180638, 0.266273, 0.00258563, 0.00779673, 23.5253, 72.9037, 0.691856, 0.274104,
    ]),
    classic([
        1.5, 0.100445, 0.365987, 0.00129501, 0.00866147, 32.094, 79.9944, 0.499822, 0.301944,
    ]),
];

/// One free setting: index in [`LabParams::array`], both ends, and equal ratios instead of steps.
type Free = (usize, f64, f64, bool);

const GAINS: [Free; 6] = [
    (0, 1.5, 16.0, true),
    (1, 0.04, 0.55, true),
    (2, 0.005, 0.45, true),
    (3, 0.0001, 0.008, true),
    (4, 0.10, 1.00, true),
    (5, 0.005, 0.35, true),
];
const CLASSIC: [Free; 3] = [
    (7, 0.0, 0.020, false),
    (14, 20.0, 120.0, false),
    (15, 60.0, 180.0, false),
];
const STICK: [Free; 1] = [(8, 0.0, 0.03, false)];

/// What a search may change.
struct Shape {
    base: LabParams,
    staged: bool,
    free: Vec<Free>,
    known: Vec<LabParams>,
}

fn shape(name: &str, d: usize) -> Shape {
    let with = |more: &[Free]| [&GAINS[..], more].concat();
    // Our gains in the classic structure: a start that is close to safe.
    let mut like_ours = NEW[d];
    for (i, v) in [
        (6, 0.12),
        (10, 1.0),
        (11, 1.0),
        (13, 1.0),
        (14, 100.0),
        (15, 120.0),
    ] {
        like_ours = set(like_ours, i, v);
    }
    let half = {
        let (a, b) = (like_ours.array(), FREE[d].array());
        LabParams::from_array(std::array::from_fn(|i| 0.5 * (a[i] + b[i])))
    };
    // The best point of a first search with the wide notches of issue 254.
    let first = classic([
        4.6467, 0.1326, 0.23067, 0.0021163, 0.0, 95.8, 125.64, 0.32566, 0.25949,
    ]);
    let rivals = vec![first, OLD_CLASSIC[d], FREE[d], like_ours, half, FREE[1 - d]];
    let stick = |stick_ff| LabParams { stick_ff, ..NEW[d] };
    match name {
        "ours" => Shape {
            base: NEW[d],
            staged: true,
            free: with(&[]),
            known: vec![NEW[d], NEW[1 - d]],
        },
        "stick" => Shape {
            base: NEW[d],
            staged: true,
            free: with(&STICK),
            known: [0.0, 0.003, 0.006, 0.01].map(stick).to_vec(),
        },
        "classic" | "even-classic" | "staged-classic" => Shape {
            base: LabParams {
                even: f32::from(u8::from(name != "classic")),
                ..FREE[d]
            },
            staged: name == "staged-classic",
            free: with(&CLASSIC),
            known: rivals,
        },
        _ => panic!("ours, stick, classic, even-classic or staged-classic"),
    }
}

fn set(p: LabParams, i: usize, v: f32) -> LabParams {
    let mut a = p.array();
    a[i] = v;
    LabParams::from_array(a)
}

/// Room for the largest shape.
const DIM: usize = 9;

impl Shape {
    fn point(&self, u: [f64; DIM]) -> LabParams {
        let mut p = self.base;
        for (&(i, a, b, ratio), u) in self.free.iter().zip(u) {
            let u = u.clamp(0.0, 1.0);
            let v = if ratio {
                a * (b / a).powf(u)
            } else {
                a + (b - a) * u
            };
            p = set(p, i, v as f32);
        }
        p
    }
    fn unit(&self, p: &LabParams) -> [f64; DIM] {
        let v = p.array();
        let mut u = [0.0; DIM];
        for (&(i, a, b, ratio), u) in self.free.iter().zip(&mut u) {
            let v = f64::from(v[i]);
            *u = if ratio {
                (v / a).ln() / (b / a).ln()
            } else {
                (v - a) / (b - a)
            }
            .clamp(0.0, 1.0);
        }
        u
    }
}

/// Settings that count as gains: they can be 10 % off.
const SCALED: [usize; 8] = [0, 1, 2, 3, 4, 5, 7, 8];

fn scaled(p: LabParams, by: impl Fn(usize) -> f32) -> LabParams {
    let mut v = p.array();
    for (k, i) in SCALED.into_iter().enumerate() {
        v[i] *= by(k);
    }
    LabParams::from_array(v)
}

/// The same two bad mixes as in the search of our gains: weak, then nervous.
fn corners(p: LabParams) -> [LabParams; 2] {
    let weak = [0.9, 0.9, 1.1, 0.9, 1.1, 1.1, 0.9, 0.9];
    [scaled(p, |k| weak[k]), scaled(p, |_| 1.1)]
}

fn run(
    specs: &[FlightSpec],
    groups: &[Group],
    hz: u32,
    k: ControllerKind,
    jobs: usize,
) -> DroneGroupResults {
    let n = specs.len() / groups.len();
    DroneGroupResults::from_flat(groups, n, run_fleet(specs, k, hz, jobs))
}

type Set = (u32, Vec<FlightSpec>, DroneGroupResults);

/// Flights at 2 and 8 kHz with today's results.
fn sets(drone: &'static ParamsDrone, base: u64, groups: &[Group], n: [u64; 2]) -> [Set; 2] {
    [(2000, n[0], base), (8000, n[1], base ^ 0x8000)].map(|(hz, n, base)| {
        let specs = fleet(drone, base, groups, n, hz);
        let today = run(&specs, groups, hz, TODAY, 5);
        (hz, specs, today)
    })
}

/// Same loss, flights and number of tries for each structure. `free`: without the safety limits.
fn search(d: usize, name: &str, budget: usize, free: bool) {
    let drone = TOUS[d];
    let shape = shape(name, d);
    let judge = Judge::new(drone);
    let train = sets(drone, TUNE, &Group::TRAIN_REAL, [12, 6]);
    let lab = |p| ControllerKind::Lab(p, shape.staged);
    let known: Vec<_> = shape.known.iter().map(|p| shape.unit(p)).collect();
    let all = tune(
        &format!("{} {name}", drone.nom),
        budget,
        &known,
        |u: [f64; DIM]| {
            let p = shape.point(u);
            let (mut score, mut l) = (0.0, 0.0);
            for (hz, specs, today) in &train {
                let r = run(specs, &Group::TRAIN_REAL, *hz, lab(p), 1);
                let act = r.mean_motor_act() / today.mean_motor_act();
                let more = r.total_crashes().saturating_sub(today.total_crashes());
                score += 0.5 * composite_score_point_real(&r, today);
                l += 0.2 * more as f64 + 5.0 * (act - 0.95).max(0.0);
            }
            l += score;
            if free {
                return (l, score, u);
            }
            // The hard flights cost time: only for points that can win.
            if l >= 1.0 {
                return (l + 2.0, score, u);
            }
            let mut hard = (judge.hard(lab(p), 1, 1).0 - 0.985).max(0.0);
            for c in corners(p) {
                hard += (judge.hard(lab(c), 1, 1).0 - 0.998).max(0.0);
            }
            // The same at 8 kHz, only for points that are safe so far.
            if hard < 0.05 {
                hard += (judge.hard(lab(p), 0, 2).0 - 0.985).max(0.0);
            }
            l += 5.0 * hard;
            (l, score, u)
        },
    );
    let best: Vec<LabParams> = all.iter().take(12).map(|x| shape.point(x.2)).collect();
    let safe = all.iter().filter(|x| x.0 <= x.1 + 1e-9).count();
    println!(
        "{} {name}: {safe} of {} points pass on the tuning flights",
        drone.nom,
        all.len()
    );
    let choice = sets(drone, CHOICE_A, &Group::ALL, [24, 12]);
    let rows = parallel(&best, |p| {
        let s = choice.each_ref().map(|(hz, specs, today)| {
            let r = run(specs, &Group::ALL, *hz, lab(*p), 1);
            let more = r.total_crashes() as i64 - today.total_crashes() as i64;
            (composite_score_point_real(&r, today), more)
        });
        (s, judge.hard(lab(*p), 1, 2))
    });
    for ((p, (s, hard)), x) in best.iter().zip(rows).zip(&all) {
        println!(
            "loss {:.3} | tuning {:.3} | choice {:.3} {:?} | hard {:.3} {} | {}",
            x.0,
            x.1,
            0.5 * (s[0].0 + s[1].0),
            s,
            hard.0,
            short(&hard.1),
            text(p, &shape.base)
        );
    }
}

/// Mean time to 80 % of the pilot's angle.
fn rise(r: &DroneGroupResults) -> f64 {
    let all = r.group(Group::Step);
    all.iter().map(|x| x.rise_ms).sum::<f64>() / all.len().max(1) as f64
}

/// `delay_ms` becomes the time to reach the angle.
fn arrival(r: &DroneGroupResults) -> DroneGroupResults {
    let mut r = r.clone();
    let step = &mut r.by_group[Group::Step.index()];
    step.iter_mut().for_each(|x| x.delay_ms = x.rise_ms);
    r
}

fn short(why: &str) -> String {
    let all: Vec<&str> = why.split(", ").collect();
    let more = all.len().saturating_sub(4);
    format!("{} (+{more})", all[..all.len() - more].join(", "))
}

/// As the arguments of `point`: only what a search can change.
fn text(p: &LabParams, _base: &LabParams) -> String {
    let v = p.array();
    let all: Vec<String> = (0..SIZE).map(|i| format!("{}", v[i])).collect();
    all.join(",")
}

/// `name/setting=value/...` or all the values with commas. `!` in front: only one stage.
fn read(arg: &str, d: usize) -> ControllerKind {
    let (staged, arg) = arg.strip_prefix('!').map_or((true, arg), |a| (false, a));
    let mut parts = arg.split('/');
    let first = parts.next().unwrap_or("");
    let mut p = match first {
        "today" => LabParams::ours(Gains::DEFAULT),
        "new" => NEW[d],
        "old" => OLD_CLASSIC[d],
        "free" => FREE[d],
        list => {
            let v: Vec<f32> = list
                .split(',')
                .map(|x| x.parse().expect("a value"))
                .collect();
            LabParams::from_array(v.try_into().expect("all settings"))
        }
    };
    for part in parts {
        let (name, v) = part.split_once('=').expect("setting=value");
        let i = LabParams::NAMES.iter().position(|n| *n == name);
        p = set(p, i.expect("a setting"), v.parse().expect("a value"));
    }
    ControllerKind::Lab(p, staged)
}

/// One line per point: the four parts of the score against today, then the safety.
fn point(d: usize, base: u64, args: &[String], hard: bool) {
    let drone = TOUS[d];
    let judge = Judge::new(drone);
    let sets = sets(drone, base, &Group::ALL, [40, 16]);
    for a in args {
        let k = read(a, d);
        print!("{:<34}", if a.len() > 60 { &a[..34] } else { a });
        for (hz, specs, today) in &sets {
            let r = run(specs, &Group::ALL, *hz, k, 5);
            print!(
                " | {hz} S {:.3} gust {:.2} delay {:.2} (rise {:.0} ms) over {:.2} wobble {:.2} act {:.2} crash {:+}",
                composite_score_point_real(&r, today),
                r.mean_gust_err() / today.mean_gust_err(),
                r.mean_delay_ms() / today.mean_delay_ms(),
                rise(&r),
                (r.mean_overshoot_pct() + 2.0) / (today.mean_overshoot_pct() + 2.0),
                r.mean_wobble_real() / today.mean_wobble_real(),
                r.mean_motor_act() / today.mean_motor_act(),
                r.total_crashes() as i64 - today.total_crashes() as i64,
            );
        }
        if hard {
            let (h, why) = judge.hard(k, 1, 2);
            print!(
                " | margins {:?} {:?} | hard {h:.2} {}",
                stability_margins(drone, &k, 400),
                stability_margins(drone, &k, 8000),
                short(&why)
            );
        }
        println!();
    }
}

/// All mixes of the gains 10 % off. Both effects of the stick move together.
fn mixes(judge: &Judge, k: ControllerKind) -> String {
    let ControllerKind::Lab(p, staged) = k else {
        return String::new();
    };
    let mixes: Vec<u32> = (0..128)
        .filter(|m| p.k_ff + p.stick_ff > 0.0 || *m < 64)
        .collect();
    let off = parallel(&mixes, |m| {
        let by = |i: usize| if m >> i.min(6) & 1 == 1 { 1.1 } else { 0.9 };
        judge.hard(ControllerKind::Lab(scaled(p, by), staged), 1, 2)
    });
    let bad = off.iter().filter(|o| o.0 >= 1.0).count();
    let worst = off
        .iter()
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .expect("mixes");
    format!(
        "gains 10 % off: {bad} of {} fail, worst {:.3} {}",
        mixes.len(),
        worst.0,
        short(&worst.1)
    )
}

/// The fair table on flights that no search has seen: one block per point, against today and
/// against `new`, then every safety limit of the rule of `README.md`, with all gains 10 % off.
fn table(d: usize, args: &[String]) {
    const SOME: [Group; 4] = [Group::Gust, Group::Step, Group::Knock, Group::DescentReal];
    let drone = TOUS[d];
    let judge = Judge::new(drone);
    let sets = sets(drone, CHOICE_B, &Group::ALL, [80, 40]);
    let reference = sets
        .each_ref()
        .map(|(hz, specs, _)| run(specs, &Group::ALL, *hz, read("new", d), 5));
    for a in args {
        let k = read(a, d);
        println!("\n## {} {a}", drone.nom);
        for ((hz, specs, today), new) in sets.iter().zip(&reference) {
            let r = run(specs, &Group::ALL, *hz, k, 5);
            let t = composite_bootstrap_real(&r, today, 1);
            let n = composite_ratio_bootstrap_real(&r, new, today, 2);
            println!(
                "{hz} Hz: S {:.3} [{:.3}, {:.3}] | against new {:+.1} % [{:+.1}, {:+.1}] | gust {:.2} delay {:.2} over {:.2} wobble {:.2} | rise {:.0} ms (today {:.0}) | act {:.2} | crash {:?} today {:?}",
                1.0 + 0.01 * t.rel_pct, 1.0 + 0.01 * t.ci_lo, 1.0 + 0.01 * t.ci_hi,
                n.rel_pct, n.ci_lo, n.ci_hi,
                r.mean_gust_err() / today.mean_gust_err(),
                r.mean_delay_ms() / today.mean_delay_ms(),
                (r.mean_overshoot_pct() + 2.0) / (today.mean_overshoot_pct() + 2.0),
                r.mean_wobble_real() / today.mean_wobble_real(),
                rise(&r), rise(today),
                r.mean_motor_act() / today.mean_motor_act(),
                r.crashes_by_group(), today.crashes_by_group(),
            );
        }
        // The same score with the time to reach the angle instead of the first turn.
        for ((hz, specs, today), new) in sets.iter().zip(&reference) {
            let r = run(specs, &Group::ALL, *hz, k, 5);
            let [r, today, new] = [&r, today, new].map(arrival);
            let t = composite_bootstrap_real(&r, &today, 1);
            let n = composite_ratio_bootstrap_real(&r, &new, &today, 2);
            println!(
                "{hz} Hz with arrival time: S {:.3} [{:.3}, {:.3}] | against new {:+.1} % [{:+.1}, {:+.1}]",
                1.0 + 0.01 * t.rel_pct,
                1.0 + 0.01 * t.ci_lo,
                1.0 + 0.01 * t.ci_hi,
                n.rel_pct,
                n.ci_lo,
                n.ci_hi
            );
        }
        let (h, why) = judge.hard(k, 8, 2);
        println!("hard flights: {h:.3} of the limit, {}", short(&why));
        println!(
            "margins (late us, stronger x): 400 Hz {:?}, 2 kHz {:?}, 8 kHz {:?}",
            stability_margins(drone, &k, 400),
            stability_margins(drone, &k, 2000),
            stability_margins(drone, &k, 8000)
        );
        println!("{}", mixes(&judge, k));
        for (hz, n) in [(2000, 16), (8000, 8)] {
            print!("{hz} Hz wrong thrust, lag, delay:");
            for (name, change) in WRONG {
                let mut specs = fleet(drone, CHOICE_B ^ 0x5_0000, &SOME, n, hz);
                specs.iter_mut().for_each(|s| change(s, hz));
                let [t, x] = [TODAY, k].map(|k| run(&specs, &SOME, hz, k, 5));
                let more = x.total_crashes() as i64 - t.total_crashes() as i64;
                print!(" {name} {:.2}/{more:+}", composite_score_point_real(&x, &t));
            }
            println!();
            let mut specs = FlightSpec::attack_fleet(drone, CHOICE_B ^ 0x4_0000, n, hz);
            specs.iter_mut().for_each(|s| s.warm = true);
            let [t, x] = [TODAY, k]
                .map(|k| DroneAttackResults::from_flat(n as usize, run_fleet(&specs, k, hz, 5)));
            print!("{hz} Hz attacks:");
            for a in Attack::ALL {
                let more = 100.0 * (x.mean_angle_err(a) / t.mean_angle_err(a) - 1.0);
                print!(
                    " {} {more:+.0} %/{:+}",
                    a.name(),
                    x.crashes(a) as i64 - t.crashes(a) as i64
                );
            }
            println!();
        }
        for (hz, n) in [(400, 60), (8000, 20)] {
            let seeds: Vec<u64> = (0..n).map(|i| melanger(CHOICE_B ^ 0x6_0000 ^ i)).collect();
            let count = |k: ControllerKind| {
                let all = parallel(&seeds, |seed| {
                    let at = 1_600_000 + seed % 2_400_000;
                    let motor = (seed >> 32) as usize % 4;
                    let lost = lost_propeller(drone, &k, hz, motor, at, *seed);
                    let (speed, _, cut) = radio_loss(drone, &k, hz, *seed);
                    let stop = random_knock(drone, &k, hz, *seed);
                    [
                        f64::from(u8::from(lost.0.is_some())),
                        lost.1,
                        speed,
                        f64::from(u8::from(cut)),
                        f64::from(u8::from(stop)),
                    ]
                });
                [0, 1, 2, 3, 4].map(|i| all.iter().map(|v| v[i]).sum::<f64>())
            };
            let [t, x] = [TODAY, k].map(count);
            let mean = n as f64;
            println!(
                "{hz} Hz, {n} each: lost propeller stops {} -> {}, height {:.1} -> {:.1} m | radio loss {:.2} -> {:.2} m/s, cuts {} -> {} | knocks stop {} -> {}",
                t[0], x[0], t[1] / mean, x[1] / mean, t[2] / mean, x[2] / mean, t[3], x[3], t[4], x[4]
            );
        }
    }
}

fn main() {
    let arg = |i: usize| std::env::args().nth(i).unwrap_or_default();
    let d: usize = arg(2).parse().unwrap_or(0);
    let rest: Vec<String> = std::env::args().skip(4).collect();
    match arg(1).as_str() {
        "search" => search(d, &arg(3), arg(4).parse().unwrap_or(400), false),
        "free" => search(d, &arg(3), arg(4).parse().unwrap_or(400), true),
        "point" => point(
            d,
            if arg(3) == "b" { CHOICE_B } else { CHOICE_A },
            &rest,
            true,
        ),
        "score" => point(
            d,
            if arg(3) == "b" { CHOICE_B } else { CHOICE_A },
            &rest,
            false,
        ),
        "mixes" => {
            let judge = Judge::new(TOUS[d]);
            for a in std::env::args().skip(3) {
                println!("{} {a}: {}", TOUS[d].nom, mixes(&judge, read(&a, d)));
            }
        }
        "table" => table(d, &std::env::args().skip(3).collect::<Vec<_>>()),
        _ => println!(
            "rival search|free 0|1 shape [n] | point|score 0|1 a|b name... | table|mixes 0|1 name..."
        ),
    }
}

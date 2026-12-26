//! A fair rival (issue 278): the classic controller under the same safety limits as our gains,
//! and what one change at a time brings to ours. Tuning and choice flights only, no verdict.
//!
//! `search`: tunes one structure. `point`: scores points, for example
//! `point 0 b ours free free/k_ff=0 new/ref_hz=5/rate_ff=1`. A `!` in front removes the first stage.
use contest::{
    classic::ClassicParams,
    fleets::{Attack, FlightSpec, Group},
    hard::{lost_propeller, radio_loss, random_knock, stability_margins},
    judge::{fleet, parallel, tune, Judge, TODAY},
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
const STICK: [Free; 3] = [
    (9, 0.0, 0.012, false),
    (10, 0.0, 0.06, false),
    (16, 2.0, 12.0, true),
];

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
        (11, 1.0),
        (12, 1.0),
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
    let rivals = vec![OLD_CLASSIC[d], FREE[d], like_ours, half, FREE[1 - d]];
    let stick = LabParams {
        rate_ff: 1.0,
        accel_ff: 0.004,
        yaw_ff: 0.01,
        ref_hz: 5.0,
        ..NEW[d]
    };
    match name {
        "ours" => Shape {
            base: NEW[d],
            staged: true,
            free: with(&[]),
            known: vec![NEW[d], NEW[1 - d]],
        },
        "stick" => Shape {
            base: stick,
            staged: true,
            free: with(&STICK),
            known: vec![stick],
        },
        "classic" | "staged-classic" => Shape {
            base: FREE[d],
            staged: name == "staged-classic",
            free: with(&CLASSIC),
            known: rivals,
        },
        _ => panic!("ours, stick, classic or staged-classic"),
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
const SCALED: [usize; 9] = [0, 1, 2, 3, 4, 5, 7, 9, 10];

fn scaled(p: LabParams, by: impl Fn(usize) -> f32) -> LabParams {
    let mut v = p.array();
    for (k, i) in SCALED.into_iter().enumerate() {
        v[i] *= by(k);
    }
    LabParams::from_array(v)
}

/// The same two bad mixes as in the search of our gains: weak, then nervous.
fn corners(p: LabParams) -> [LabParams; 2] {
    let weak = [0.9, 0.9, 1.1, 0.9, 1.1, 1.1, 0.9, 0.9, 0.9];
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
            l += 5.0 * (judge.hard(lab(p), 1, 1).0 - 0.985).max(0.0);
            for c in corners(p) {
                l += 5.0 * (judge.hard(lab(c), 1, 1).0 - 0.998).max(0.0);
            }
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
            hard.1,
            text(p, &shape.base)
        );
    }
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
                " | {hz} S {:.3} gust {:.2} delay {:.2} over {:.2} wobble {:.2} act {:.2} crash {:+}",
                composite_score_point_real(&r, today),
                r.mean_gust_err() / today.mean_gust_err(),
                r.mean_delay_ms() / today.mean_delay_ms(),
                (r.mean_overshoot_pct() + 2.0) / (today.mean_overshoot_pct() + 2.0),
                r.mean_wobble_real() / today.mean_wobble_real(),
                r.mean_motor_act() / today.mean_motor_act(),
                r.total_crashes() as i64 - today.total_crashes() as i64,
            );
        }
        if hard {
            let (h, why) = judge.hard(k, 1, 2);
            print!(
                " | margins {:?} {:?} | hard {h:.2} {why}",
                stability_margins(drone, &k, 400),
                stability_margins(drone, &k, 8000)
            );
        }
        println!();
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
        _ => println!("rival search|free 0|1 shape [n] | point|score 0|1 a|b name..."),
    }
}

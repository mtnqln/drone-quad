//! Two stages of gains (issue 278).
use contest::{
    classic::ClassicParams,
    fleets::{Attack, FlightSpec, Group, CHOOSE_BASE, TRAIN_BASE},
    hard::{
        checks, clipped_impact, limit_checks, lost_propeller, radio_loss, random_knock,
        second_stage, stability_margins, stable_enough, Check, Setup,
    },
    sim::{run_fleet, ControllerKind},
    stats::{
        composite_bootstrap_real, composite_ratio_bootstrap_real, composite_score_point_real,
        DroneAttackResults, DroneGroupResults,
    },
};
use controle::Gains;
use simu::{
    alea::{melanger, Alea},
    params::ParamsDrone,
    params_generes::TOUS,
};
use std::sync::atomic::{AtomicUsize, Ordering};

const fn gains(v: [f32; 6]) -> Gains {
    Gains {
        angle_kp: v[0],
        kp: v[1],
        ki: v[2],
        kd: v[3],
        yaw_kp: v[4],
        yaw_ki: v[5],
    }
}
/// Issue 259, `grand-drone` then `petit-drone`.
const FOUND: [Gains; 2] = [
    gains([3.45, 0.16, 0.28, 0.0019, 0.72, 0.35]),
    gains([3.05, 0.16, 0.28, 0.0016, 0.85, 0.35]),
];

const TODAY: ControllerKind = ControllerKind::Kernel(Setup::TODAY);

fn staged(flight: Gains) -> ControllerKind {
    ControllerKind::Kernel(Setup::staged(flight))
}

/// One gain at a time, from today's gains to the found ones and back.
fn guilty() {
    let today = Gains::DEFAULT;
    for (drone, found) in TOUS.into_iter().zip(FOUND) {
        let mut sets = vec![("today", today), ("found", found)];
        type Set = fn(&mut Gains, Gains);
        let one: [(&str, &str, Set); 6] = [
            ("+angle_kp", "-angle_kp", |g, f| g.angle_kp = f.angle_kp),
            ("+kp", "-kp", |g, f| g.kp = f.kp),
            ("+ki", "-ki", |g, f| g.ki = f.ki),
            ("+kd", "-kd", |g, f| g.kd = f.kd),
            ("+yaw_kp", "-yaw_kp", |g, f| g.yaw_kp = f.yaw_kp),
            ("+yaw_ki", "-yaw_ki", |g, f| g.yaw_ki = f.yaw_ki),
        ];
        for (plus, minus, set) in one {
            let (mut a, mut b) = (today, found);
            set(&mut a, found);
            set(&mut b, today);
            sets.push((plus, a));
            sets.push((minus, b));
        }
        for hz in [400, 8000] {
            for warm in [false, true] {
                println!("\n{} {hz} Hz, after the takeoff check: {warm}", drone.nom);
                let all: Vec<_> = std::thread::scope(|s| {
                    let mut out = Vec::new();
                    for part in sets.chunks(5) {
                        let run: Vec<_> = part
                            .iter()
                            .map(|(_, g)| {
                                s.spawn(move || {
                                    let seeds = if warm { 0 } else { 8 };
                                    checks(
                                        drone,
                                        &ControllerKind::Kernel(Setup::from_start(*g)),
                                        hz,
                                        warm,
                                        seeds,
                                    )
                                })
                            })
                            .collect();
                        out.extend(run.into_iter().map(|t| t.join().unwrap()));
                    }
                    out
                });
                print!("{:<40}{:>8}", "", "limit");
                for (n, _) in &sets {
                    print!("{n:>10}");
                }
                println!();
                for i in 0..all[0].len() {
                    if all.iter().any(|c| c[i].value >= c[i].limit) {
                        print!("{:<40}{:>8.2}", all[0][i].name, all[0][i].limit);
                        for c in &all {
                            let bad = if c[i].value >= c[i].limit { "*" } else { " " };
                            print!("{:>9.2}{bad}", c[i].value);
                        }
                        println!();
                    }
                }
            }
        }
    }
}

/// Motor 0 to 3, three seeds: stops in the air, lowest height, largest tilt.
fn lost(sets: &[(&str, [ControllerKind; 2])]) {
    for (d, drone) in TOUS.into_iter().enumerate() {
        for hz in [400, 2000, 8000] {
            for (name, set) in sets {
                print!("{:<12}{hz:>5} Hz {name:<8}", drone.nom);
                for at in [1_000_000, 2_000_000, 3_000_000] {
                    let mut all = vec![];
                    for motor in 0..4 {
                        for seed in 604..607 {
                            all.push(lost_propeller(drone, &set[d], hz, motor, at, seed));
                        }
                    }
                    let stops = all.iter().filter(|r| r.0.is_some()).count();
                    let low = all.iter().map(|r| r.1).fold(99.0, f64::min);
                    let tilt = all.iter().map(|r| r.2).fold(0.0, f64::max);
                    print!(
                        " | loss at {} s: {stops}/12 stops, height {low:.1} m, tilt {tilt:.0}",
                        at / 1_000_000
                    );
                }
                println!();
            }
        }
    }
}

/// Both ends of the search box, wider than issue 259 for the roll and pitch gains.
const BOX: [[f64; 2]; 6] = [
    [3.0, 16.0],
    [0.04, 0.55],
    [0.005, 0.45],
    [0.0001, 0.008],
    [0.10, 1.00],
    [0.005, 0.35],
];

fn from_unit(u: [f64; 6]) -> Gains {
    gains(std::array::from_fn(|i| {
        let [a, b] = BOX[i];
        // Small gains need small steps.
        (a * (b / a).powf(u[i].clamp(0.0, 1.0))) as f32
    }))
}

fn to_unit(g: Gains) -> [f64; 6] {
    let v = array(g);
    std::array::from_fn(|i| (f64::from(v[i]) / BOX[i][0]).ln() / (BOX[i][1] / BOX[i][0]).ln())
}

/// Good points of the first tries.
const KNOWN: [Gains; 6] = [
    gains([4.0, 0.14, 0.2, 0.0025, 0.32, 0.3]),
    gains([4.2, 0.18, 0.17, 0.0012, 0.25, 0.06]),
    FOUND[0],
    FOUND[1],
    gains([4.76, 0.228, 0.32, 0.00124, 0.268, 0.317]),
    gains([4.1, 0.25, 0.30, 0.0015, 0.28, 0.30]),
];

fn array(g: Gains) -> [f32; 6] {
    [g.angle_kp, g.kp, g.ki, g.kd, g.yaw_kp, g.yaw_ki]
}

fn scaled(g: Gains, by: [f32; 6]) -> Gains {
    let v = array(g);
    gains(std::array::from_fn(|i| v[i] * by[i]))
}

/// Largest value / limit of the hard flights, in two ways:
/// - the motor limits with the flight gains from the first tick: exactly the present tests;
/// - all of them after the takeoff check. Today's gains do not give the same values there as in
///   the present test at 400 Hz. The limit moves by the same amount, never down.
struct Judge {
    drone: &'static ParamsDrone,
    more: [Vec<f64>; 2],
}

const HARD_HZ: [u32; 2] = [400, 8000];

impl Judge {
    fn new(drone: &'static ParamsDrone) -> Self {
        let test = checks(drone, &TODAY, 400, false, 0);
        Self {
            drone,
            more: HARD_HZ.map(|hz| {
                checks(drone, &TODAY, hz, true, 0)
                    .iter()
                    .map(|c| {
                        let same = test.iter().find(|t| t.name == c.name);
                        (c.value - same.expect("same flight").value).max(0.0)
                    })
                    .collect()
            }),
        }
    }
    fn hard(&self, kind: ControllerKind, gusts: u64, rates: usize) -> (f64, String) {
        let mut worst = (0.0, String::new());
        let mut bad = Vec::new();
        let mut add = |c: &Check, limit: f64, how: String| {
            let part = c.value / limit;
            if part >= 1.0 {
                bad.push(format!("{how} {} {part:.2}", c.name));
            }
            if part > worst.0 {
                worst = (part, format!("{how} {}", c.name));
            }
        };
        let first = match kind {
            ControllerKind::Kernel(Setup {
                flight: Some(g), ..
            }) => ControllerKind::Kernel(Setup::from_start(g)),
            other => other,
        };
        for (hz, more) in HARD_HZ.into_iter().zip(&self.more).take(rates) {
            for c in limit_checks(self.drone, &first, hz) {
                add(&c, c.limit, format!("test {hz}"));
            }
            let gusts = if hz == 400 { gusts } else { 0 };
            let now = checks(self.drone, &kind, hz, true, gusts);
            for (i, c) in now.iter().enumerate() {
                add(c, c.limit + more.get(i).unwrap_or(&0.0), format!("{hz}"));
            }
        }
        if (0..4).any(|m| {
            lost_propeller(self.drone, &kind, 400, m, 2_500_000, 604)
                .0
                .is_some()
        }) {
            worst.0 = worst.0.max(2.0);
            bad.push("lost propeller stops".into());
        }
        for hz in &HARD_HZ[..rates] {
            if !stable_enough(self.drone, &kind, *hz) {
                worst.0 = worst.0.max(1.5);
                bad.push(format!("{hz} stability margins"));
            }
            if self.drone.nom == "grand-drone" {
                // The present test wants a fall faster than 4 m/s and a stop.
                let r = clipped_impact(&kind, *hz);
                let part = r
                    .filter(|r| r.zero_output)
                    .map_or(2.0, |r| 4.0 / -r.hardest_landing_m_s);
                if part >= 1.0 {
                    bad.push(format!("{hz} clipped impact {part:.2}"));
                }
                worst.0 = worst.0.max(part);
            }
        }
        if !bad.is_empty() {
            worst.1 = bad.join(", ");
        }
        worst
    }
}

/// Weak against knocks and motor limits, then nervous.
const CORNERS: [[f32; 6]; 2] = [
    [0.9, 0.9, 1.1, 0.9, 1.1, 1.1],
    [1.1, 1.1, 1.1, 1.1, 1.1, 1.1],
];

fn fleet(
    drone: &'static ParamsDrone,
    base: u64,
    groups: &[Group],
    n: u64,
    hz: u32,
) -> Vec<FlightSpec> {
    let mut all = FlightSpec::fleet(drone, base, groups, n, hz);
    all.iter_mut().for_each(|s| s.warm = true);
    all
}

fn results(
    specs: &[FlightSpec],
    groups: &[Group],
    n: u64,
    hz: u32,
    kind: ControllerKind,
) -> DroneGroupResults {
    DroneGroupResults::from_flat(groups, n as usize, run_fleet(specs, kind, hz, 1))
}

/// Training flights at both rates, and today's results on them.
struct Train {
    /// Without the hard flights: a stronger rival, that may fail them.
    free: bool,
    judge: Judge,
    sets: [(u32, u64, Vec<FlightSpec>, DroneGroupResults); 2],
}

impl Train {
    fn new(drone: &'static ParamsDrone, free: bool) -> Self {
        let sets = [(2000, 12), (8000, 6)].map(|(hz, n)| {
            let specs = fleet(drone, TRAIN_BASE + u64::from(hz), &Group::TRAIN_REAL, n, hz);
            let today = results(&specs, &Group::TRAIN_REAL, n, hz, TODAY);
            (hz, n, specs, today)
        });
        Self {
            free,
            judge: Judge::new(drone),
            sets,
        }
    }
    /// Loss and score. The hard flights cost time: only for points that can win.
    fn loss(&self, kinds: &[ControllerKind]) -> (f64, f64) {
        let (mut score, mut l) = (0.0, 0.0);
        for (hz, n, specs, today) in &self.sets {
            let r = results(specs, &Group::TRAIN_REAL, *n, *hz, kinds[0]);
            let act = r.mean_motor_act() / today.mean_motor_act();
            let more = r.total_crashes().saturating_sub(today.total_crashes());
            score += 0.5 * composite_score_point_real(&r, today);
            l += 0.2 * more as f64 + 5.0 * (act - 0.95).max(0.0);
        }
        l += score;
        if self.free {
            return (l, score);
        }
        if l >= 1.0 {
            return (l + 2.0, score);
        }
        for (i, k) in kinds.iter().enumerate() {
            let limit = if i == 0 { 0.985 } else { 0.998 };
            l += 5.0 * (self.judge.hard(*k, 1, 1).0 - limit).max(0.0);
        }
        (l, score)
    }
}

/// Tunes the flight gains on `TRAIN_BASE`, hard flights and gains 10 % off included.
fn search(budget: usize) {
    for drone in TOUS {
        let train = Train::new(drone, false);
        let all = tune(drone.nom, budget, &KNOWN.map(to_unit), |u: [f64; 6]| {
            let g = from_unit(u);
            let kinds = [[1.0; 6], CORNERS[0], CORNERS[1]].map(|c| staged(scaled(g, c)));
            let (l, s) = train.loss(&kinds);
            (l, s, u)
        });
        for (l, s, u) in all.iter().take(25) {
            println!("{} {l:.4} {s:.4} {:?}", drone.nom, array(from_unit(*u)));
        }
    }
}

type Tried<const N: usize> = (f64, f64, [f64; N]);

/// Random points, then around the best ones, closer and closer. Gives them in order.
fn tune<const N: usize>(
    name: &str,
    budget: usize,
    known: &[[f64; N]],
    loss: impl Fn([f64; N]) -> Tried<N> + Sync,
) -> Vec<Tried<N>> {
    let mut rng = Alea::new(278);
    let mut all: Vec<Tried<N>> = Vec::new();
    while all.len() < budget {
        let share = all.len() as f64 / budget as f64;
        let us: Vec<[f64; N]> = (0..40)
            .map(|i| {
                if share == 0.0 && i < known.len() {
                    known[i]
                } else if share < 0.35 {
                    std::array::from_fn(|_| rng.unite())
                } else {
                    let width = 0.25 * (1.05 - share);
                    let from = all[i % 8].2;
                    std::array::from_fn(|k| {
                        (from[k] + width * rng.entre(-1.0, 1.0)).clamp(0.0, 1.0)
                    })
                }
            })
            .collect();
        all.extend(parallel(&us, |u| loss(*u)));
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        eprintln!("{name} {} points, best {:.4}", all.len(), all[0].0);
    }
    all
}

/// The classic controller on the same flights, with the same budget and the same hard flights,
/// but not with its gains off. Prints the best points on `CHOOSE_BASE`.
fn classic(budget: usize, free: bool) {
    for drone in TOUS {
        let train = Train::new(drone, free);
        let all = tune(drone.nom, budget, &[], |u: [f64; 9]| {
            let (l, s) = train.loss(&[ControllerKind::Classic(classic_from(u))]);
            (l, s, u)
        });
        let mut points: Vec<_> = all.iter().take(20).map(|x| classic_from(x.2)).collect();
        points.extend(CLASSIC_259);
        for (p, line) in points.iter().zip(choose(
            drone,
            &points
                .iter()
                .map(|p| ControllerKind::Classic(*p))
                .collect::<Vec<_>>(),
        )) {
            println!("{} {line} {p:?}", drone.nom);
        }
    }
}

/// Score at 2 and 8 kHz, motor activity and crashes on `CHOOSE_BASE`.
fn choose(drone: &'static ParamsDrone, kinds: &[ControllerKind]) -> Vec<String> {
    let mut out = vec![String::new(); kinds.len()];
    let mut sum = vec![0.0; kinds.len()];
    for (hz, n, base) in [(2000, 40, CHOOSE_BASE), (8000, 20, CHOOSE_BASE ^ 0x8000)] {
        let specs = fleet(drone, base, &Group::ALL, n, hz);
        let today = results5(&specs, n, hz, TODAY);
        for (i, k) in kinds.iter().enumerate() {
            let r = results5(&specs, n, hz, *k);
            let s = composite_score_point_real(&r, &today);
            sum[i] += 0.5 * s;
            out[i] += &format!(
                "| {hz} S {s:.4} act {:.2} crash {:?}/{:?} ",
                r.mean_motor_act() / today.mean_motor_act(),
                r.crashes_by_group(),
                today.crashes_by_group()
            );
        }
    }
    out.iter()
        .zip(sum)
        .map(|(l, s)| format!("{s:.4} {l}"))
        .collect()
}

/// Chosen on `CHOOSE_BASE`, `grand-drone` then `petit-drone`.
const NEW: [Gains; 2] = [
    gains([4.1, 0.136, 0.22, 0.002, 0.33, 0.33]),
    gains([4.2, 0.14, 0.2, 0.0012, 0.27, 0.2]),
];
/// Seeds of the final flights of issue 278. Used once.
const FINAL_BASE: u64 = 0xB200_0000;

/// The classic controller tuned again at 2 and 8 kHz without the hard flights. It fails them:
/// not usable, shown only to compare.
const CLASSIC_FREE: [ClassicParams; 2] = [
    classic_params([
        1.5198804,
        0.18063784,
        0.26627347,
        0.002585631,
        0.007796725,
        23.525316,
        72.90366,
        0.69185585,
        0.2741039,
    ]),
    classic_params([
        1.5,
        0.1004447,
        0.36598715,
        0.0012950097,
        0.008661474,
        32.093975,
        79.994385,
        0.49982232,
        0.30194432,
    ]),
];

/// Best classic points of issue 259, `grand-drone` then `petit-drone`.
const CLASSIC_259: [ClassicParams; 2] = [
    classic_params([
        5.0705, 0.1171, 0.0957, 0.00321, 0.01421, 34.63, 143.07, 0.4065, 0.0340,
    ]),
    classic_params([
        11.4007, 0.0727, 0.2852, 0.00300, 0.00527, 50.79, 118.83, 0.8206, 0.0844,
    ]),
];

const fn classic_params(v: [f32; 9]) -> ClassicParams {
    ClassicParams {
        angle_kp: v[0],
        kp: v[1],
        ki: v[2],
        kd: v[3],
        k_ff: v[4],
        d_lpf_hz: v[5],
        gyro_lpf_hz: v[6],
        yaw_kp: v[7],
        yaw_ki: v[8],
    }
}

/// Same box as `search_gains.rs`.
fn classic_from(u: [f64; 9]) -> ClassicParams {
    const BOX: [[f64; 2]; 9] = [
        [1.5, 16.0],
        [0.04, 0.55],
        [0.005, 0.45],
        [0.0001, 0.008],
        [0.0, 0.020],
        [20.0, 120.0],
        [60.0, 180.0],
        [0.10, 1.00],
        [0.005, 0.35],
    ];
    classic_params(std::array::from_fn(|i| {
        (BOX[i][0] + (BOX[i][1] - BOX[i][0]) * u[i]) as f32
    }))
}

fn parallel<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let next = AtomicUsize::new(0);
    let mut out: Vec<(usize, R)> = std::thread::scope(|s| {
        let run: Vec<_> = (0..5)
            .map(|_| {
                s.spawn(|| {
                    let mut mine = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(x) = items.get(i) else { return mine };
                        mine.push((i, f(x)));
                    }
                })
            })
            .collect();
        run.into_iter().flat_map(|t| t.join().unwrap()).collect()
    });
    out.sort_by_key(|(i, _)| *i);
    out.into_iter().map(|(_, r)| r).collect()
}

fn number(i: usize, default: u64) -> u64 {
    let arg = std::env::args().nth(i);
    arg.map_or(default, |x| x.parse().expect("a number"))
}

/// One line per point: score against today at 2 and 8 kHz, motor activity, crashes, hard flights.
fn point(d: usize, points: &[(String, Vec<ControllerKind>)], base: u64) {
    let drone = TOUS[d];
    let judge = Judge::new(drone);
    let sets = [(2000, 24), (8000, 12)].map(|(hz, n)| {
        let base = if hz == 2000 { base } else { base ^ 0x8000 };
        let specs = fleet(drone, base, &Group::ALL, n, hz);
        let today = results5(&specs, n, hz, TODAY);
        (hz, n, specs, today)
    });
    for (name, kinds) in points {
        print!("{} {name}", drone.nom);
        for (hz, n, specs, today) in &sets {
            let r = results5(specs, *n, *hz, kinds[0]);
            print!(
                " | {hz}: S {:.3} (gust {:.2}/{:.2} delay {:.1}/{:.1} over {:.1}/{:.1} wobble {:.3}/{:.3}) act {:.2} crash {:?}/{:?}",
                composite_score_point_real(&r, today),
                r.mean_gust_err(),
                today.mean_gust_err(),
                r.mean_delay_ms(),
                today.mean_delay_ms(),
                r.mean_overshoot_pct(),
                today.mean_overshoot_pct(),
                r.mean_wobble_real(),
                today.mean_wobble_real(),
                r.mean_motor_act() / today.mean_motor_act(),
                r.crashes_by_group(),
                today.crashes_by_group(),
            );
        }
        for k in kinds {
            print!(
                " | margins 400 Hz {:?} 8 kHz {:?}",
                stability_margins(drone, k, 400),
                stability_margins(drone, k, 8000)
            );
        }
        for (h, why) in parallel(kinds, |k| judge.hard(*k, 1, 2)) {
            print!(" | hard {h:.3} {why}");
        }
        println!();
    }
}

fn results5(specs: &[FlightSpec], n: u64, hz: u32, kind: ControllerKind) -> DroneGroupResults {
    DroneGroupResults::from_flat(&Group::ALL, n as usize, run_fleet(specs, kind, hz, 5))
}

/// How often the second stage starts late or never, in 10 s flights from the first tick.
fn late(flight: [Gains; 2], base: u64, n: u64) {
    for (d, drone) in TOUS.into_iter().enumerate() {
        for hz in [2000, 8000] {
            for g in [Group::Gust, Group::Step, Group::WeakMotor, Group::LowBat] {
                for hard in [1.0, 2.0, 4.0] {
                    let specs = FlightSpec::fleet(drone, base ^ 0x70_0000, &[g], n, hz);
                    let all = parallel(&specs, |s| {
                        let mut e = s.essai;
                        e.duree_us = 10_000_000;
                        e.capteurs.amplitude_gyro *= hard;
                        e.capteurs.amplitude_accel *= hard;
                        second_stage(&e, &s.pilote, hz, flight[d])
                    });
                    let count =
                        |f: &dyn Fn(Option<f64>) -> bool| all.iter().filter(|r| f(r.0)).count();
                    println!(
                        "{} {hz} Hz {} vibration x{hard}: after 2 s {}, after 4 s {}, never {} of {n}, {:.0} % of the time",
                        drone.nom,
                        g.name(),
                        count(&|t| t.is_some_and(|t| t > 2.0)),
                        count(&|t| t.is_some_and(|t| t > 4.0)),
                        count(&|t| t.is_none()),
                        100.0 * all.iter().map(|r| r.1).sum::<f64>() / n as f64
                    );
                }
            }
        }
    }
}

/// Wrong motor assumptions: name, change of the flight.
type Wrong = (&'static str, fn(&mut FlightSpec, u32));
const WRONG: [Wrong; 10] = [
    ("thrust 0.5", |s, _| {
        s.essai.physique.poussee_max_moteur *= 0.5
    }),
    ("thrust 0.7", |s, _| {
        s.essai.physique.poussee_max_moteur *= 0.7
    }),
    ("thrust 1.4", |s, _| strong(s, 1.4)),
    ("thrust 2", |s, _| strong(s, 2.0)),
    ("motor lag 0.5", |s, _| s.essai.physique.tau_moteur *= 0.5),
    ("motor lag 1.5", |s, _| s.essai.physique.tau_moteur *= 1.5),
    ("motor lag 2", |s, _| s.essai.physique.tau_moteur *= 2.0),
    ("loop delay +1 ms", |s, hz| {
        s.essai.retard += hz as usize / 1000
    }),
    ("loop delay +2 ms", |s, hz| {
        s.essai.retard += hz as usize / 500
    }),
    ("loop delay +4 ms", |s, hz| {
        s.essai.retard += hz as usize / 250
    }),
];

/// Also lifts the limit of the chassis, or the simulator hides the stronger motor.
fn strong(s: &mut FlightSpec, k: f64) {
    s.essai.physique.poussee_max_moteur *= k;
    s.essai.physique.poussee_max_chassis *= k;
}

/// The rule of `README.md`, one line per check. `base` is new and used once for the final.
fn verdict(flight: [Gains; 2], rivals: [ClassicParams; 2], base: u64, scale: u64) {
    let mut failed = 0;
    let mut check = |ok: bool, text: String| {
        failed += usize::from(!ok);
        println!("{} {text}", if ok { "pass" } else { "FAIL" });
    };
    for (d, drone) in TOUS.into_iter().enumerate() {
        let today = TODAY;
        let new = staged(flight[d]);
        println!("\n## {} {:?}", drone.nom, array(flight[d]));
        // 1 to 4: the contest, after the takeoff check and from the first tick.
        for (k, (hz, n, warm)) in [
            (2000, 8 * scale, true),
            (8000, 4 * scale, true),
            (2000, 4 * scale, false),
            (8000, 2 * scale, false),
        ]
        .into_iter()
        .enumerate()
        {
            let mut specs = fleet(drone, base + ((k as u64) << 20), &Group::ALL, n, hz);
            specs.iter_mut().for_each(|s| s.warm = warm);
            let [t, c, x] = [today, ControllerKind::Classic(rivals[d]), new]
                .map(|kind| results5(&specs, n, hz, kind));
            let gain = composite_bootstrap_real(&x, &t, 1);
            let rival = composite_ratio_bootstrap_real(&x, &c, &t, 2);
            let name = format!("{hz} Hz {}", if warm { "warm" } else { "cold" });
            let score = |r| composite_score_point_real(r, &t);
            check(
                gain.ci_hi <= if warm { -5.0 } else { 0.0 },
                format!(
                    "{name} today 1, classic {:.3}, new {:.3}: {:+.1} % [{:+.1}, {:+.1}]",
                    score(&c),
                    score(&x),
                    gain.rel_pct,
                    gain.ci_lo,
                    gain.ci_hi
                ),
            );
            if warm {
                let free = results5(&specs, n, hz, ControllerKind::Classic(CLASSIC_FREE[d]));
                let r = composite_ratio_bootstrap_real(&x, &free, &t, 3);
                println!(
                    "info {name} against the free classic {:.3}: {:+.1} % [{:+.1}, {:+.1}], its crashes {:?}",
                    score(&free), r.rel_pct, r.ci_lo, r.ci_hi, free.crashes_by_group()
                );
                check(
                    rival.ci_hi <= 0.0,
                    format!(
                        "{name} against classic {:+.1} % [{:+.1}, {:+.1}]",
                        rival.rel_pct, rival.ci_lo, rival.ci_hi
                    ),
                );
            }
            let [ct, cc, cx] = [&t, &c, &x].map(|r| r.crashes_by_group());
            check(
                cx.iter().zip(ct).all(|(a, b)| *a <= b),
                format!("{name} crashes today {ct:?} classic {cc:?} new {cx:?}"),
            );
            let act = x.mean_motor_act() / t.mean_motor_act();
            check(act <= 1.0, format!("{name} motor activity x {act:.2}"));
        }
        // 5: attacks.
        for (hz, n) in [(2000, 4 * scale), (8000, 2 * scale)] {
            let mut specs = FlightSpec::attack_fleet(drone, base ^ 0x40_0000, n, hz);
            specs.iter_mut().for_each(|s| s.warm = true);
            let [t, x] = [today, new]
                .map(|k| DroneAttackResults::from_flat(n as usize, run_fleet(&specs, k, hz, 5)));
            for a in Attack::ALL {
                let more = 100.0 * (x.mean_angle_err(a) / t.mean_angle_err(a) - 1.0);
                let (ct, cx) = (t.crashes(a), x.crashes(a));
                check(
                    more <= 15.0 && cx <= ct,
                    format!(
                        "{hz} Hz {}: error {more:+.1} %, crashes {ct} -> {cx}",
                        a.name()
                    ),
                );
            }
        }
        // 6: wrong motor assumptions.
        const SOME: [Group; 4] = [Group::Gust, Group::Step, Group::Knock, Group::DescentReal];
        for (hz, n) in [(2000, 2 * scale), (8000, scale)] {
            for (name, change) in WRONG {
                let mut specs = fleet(drone, base ^ 0x50_0000, &SOME, n, hz);
                specs.iter_mut().for_each(|s| change(s, hz));
                let [t, x] = [today, new].map(|k| {
                    DroneGroupResults::from_flat(&SOME, n as usize, run_fleet(&specs, k, hz, 5))
                });
                let s = composite_score_point_real(&x, &t);
                let (ct, cx) = (t.total_crashes(), x.total_crashes());
                check(
                    s <= 1.0 && cx <= ct,
                    format!("{hz} Hz {name}: S {s:.3}, crashes {ct} -> {cx}"),
                );
            }
        }
        // 7: hard flights, and all gains 10 % off.
        let judge = Judge::new(drone);
        let (value, why) = judge.hard(new, 8, 2);
        check(
            value < 1.0,
            format!("hard flights: {value:.3} of the limit, {why}"),
        );
        let corners: Vec<[f32; 6]> = (0..64)
            .map(|k| std::array::from_fn(|i| if k >> i & 1 == 1 { 1.1 } else { 0.9 }))
            .collect();
        let off = parallel(&corners, |c| {
            judge.hard(staged(scaled(flight[d], *c)), 1, 2)
        });
        let bad = off.iter().filter(|o| o.0 >= 1.0).count();
        let (value, why) = off.iter().max_by(|a, b| a.0.total_cmp(&b.0)).expect("64");
        check(
            bad == 0,
            format!("gains 10 % off: {bad}/64 fail, worst {value:.3} {why}"),
        );
        // 8 to 10: lost propeller, radio loss, knocks.
        for (hz, n) in [(400, 10 * scale), (2000, 10 * scale), (8000, 4 * scale)] {
            let seeds: Vec<u64> = (0..n).map(|i| melanger(base ^ 0x60_0000 ^ i)).collect();
            let both = |f: &(dyn Fn(&ControllerKind, u64) -> [f64; 3] + Sync)| {
                [today, new].map(|s| {
                    let all = parallel(&seeds, |seed| f(&s, *seed));
                    [0, 1, 2].map(|k| all.iter().map(|v| v[k]).sum::<f64>() / n as f64)
                })
            };
            let [t, x] = both(&|s, seed| {
                let at = 1_600_000 + seed % 2_400_000;
                let motor = (seed >> 32) as usize % 4;
                let (stop, z, tilt) = lost_propeller(drone, s, hz, motor, at, seed);
                [f64::from(u8::from(stop.is_some())), z, tilt]
            });
            check(
                x[0] <= t[0] && x[1] >= t[1] - 0.3,
                format!(
                    "{hz} Hz lost propeller: stops {:.0} -> {:.0} of {n}, height {:.1} -> {:.1} m, tilt {:.0} -> {:.0}",
                    t[0] * n as f64, x[0] * n as f64, t[1], x[1], t[2], x[2]
                ),
            );
            let [t, x] = both(&|s, seed| {
                let (speed, rise, cut) = radio_loss(drone, s, hz, seed);
                [speed, rise, f64::from(u8::from(cut))]
            });
            check(
                x[2] <= t[2] && x[0] <= 1.03 * t[0] && x[1] <= 1.03 * t[1] + 0.01,
                format!(
                    "{hz} Hz radio loss: impact {:.2} -> {:.2} m/s, rise {:.2} -> {:.2} m, cut in the air {:.0} -> {:.0} of {n}",
                    t[0], x[0], t[1], x[1], t[2] * n as f64, x[2] * n as f64
                ),
            );
            let [t, x] = both(&|s, seed| {
                [
                    f64::from(u8::from(random_knock(drone, s, hz, seed))),
                    0.0,
                    0.0,
                ]
            });
            check(
                x[0] <= t[0],
                format!(
                    "{hz} Hz knocks: stops {:.0} -> {:.0} of {n}",
                    t[0] * n as f64,
                    x[0] * n as f64
                ),
            );
        }
    }
    println!("\n{failed} checks failed");
}

fn main() {
    match std::env::args().nth(1).as_deref() {
        Some("guilty") => guilty(),
        Some("lost") => lost(&[
            ("today", [TODAY; 2]),
            (
                "found",
                FOUND.map(|g| ControllerKind::Kernel(Setup::from_start(g))),
            ),
            ("staged", FOUND.map(staged)),
        ]),
        Some("search") => search(number(2, 600) as usize),
        Some("classic") => classic(number(2, 1200) as usize, false),
        Some("rival") => classic(number(2, 1200) as usize, true),
        Some("impact") => {
            for a in std::env::args().skip(3) {
                let v: Vec<f32> = a.split(',').map(|x| x.parse().expect("a gain")).collect();
                let k = staged(gains(v.try_into().expect("6 gains")));
                for hz in [400, 8000] {
                    println!("{a} {hz} {:?}", clipped_impact(&k, hz));
                }
            }
        }
        Some("margins") => {
            for a in std::env::args().skip(3) {
                let v: Vec<f32> = a.split(',').map(|x| x.parse().expect("a gain")).collect();
                let g = gains(v.try_into().expect("6 gains"));
                let row = [400, 2000, 8000]
                    .map(|hz| stability_margins(TOUS[number(2, 0) as usize], &staged(g), hz));
                println!("{a}: {row:?}");
            }
        }
        Some("point") => {
            let args: Vec<String> = std::env::args().skip(3).collect();
            let read = |a: &String| {
                let v: Vec<f32> = a.split(',').map(|x| x.parse().expect("a gain")).collect();
                let kinds = match <[f32; 6]>::try_from(v.clone()) {
                    Ok(v) => [[1.0; 6], CORNERS[0], CORNERS[1]]
                        .map(|c| staged(scaled(gains(v), c)))
                        .to_vec(),
                    Err(v) => vec![ControllerKind::Classic(classic_params(
                        v.try_into()
                            .expect("6 gains, or 9 for the classic controller"),
                    ))],
                };
                (a.clone(), kinds)
            };
            let points: Vec<_> = args.iter().map(read).collect();
            point(number(2, 0) as usize, &points, CHOOSE_BASE);
        }
        Some("wrong") => {
            let drone = TOUS[number(2, 0) as usize];
            const SOME: [Group; 4] = [Group::Gust, Group::Step, Group::Knock, Group::DescentReal];
            for a in std::env::args().skip(3) {
                let v: Vec<f32> = a.split(',').map(|x| x.parse().expect("a gain")).collect();
                let new = staged(gains(v.try_into().expect("6 gains")));
                print!("{a}:");
                for (hz, n) in [(2000, 16), (8000, 8)] {
                    for (name, change) in WRONG {
                        let mut specs = fleet(drone, CHOOSE_BASE ^ 0x50_0000, &SOME, n, hz);
                        specs.iter_mut().for_each(|s| change(s, hz));
                        let [t, x] = [TODAY, new].map(|k| {
                            let all = run_fleet(&specs, k, hz, 5);
                            DroneGroupResults::from_flat(&SOME, n as usize, all)
                        });
                        let s = composite_score_point_real(&x, &t);
                        let more = x.total_crashes() as i64 - t.total_crashes() as i64;
                        if more != 0 {
                            print!(" {:?}->{:?}", t.crashes_by_group(), x.crashes_by_group());
                        }
                        if s > 0.98 || more != 0 {
                            print!(" [{hz} {name} S {s:.3} crashes {more:+}]");
                        }
                    }
                }
                println!();
            }
        }
        Some("late") => late(NEW, CHOOSE_BASE, number(2, 40)),
        Some("final") => verdict(NEW, CLASSIC_259, FINAL_BASE, number(2, 10)),
        Some("dry") => verdict(NEW, CLASSIC_259, CHOOSE_BASE ^ 0x100_0000, number(2, 4)),
        _ => println!("staged guilty | lost | search [n] | point 0|1 a,b,c,d,e,f ..."),
    }
}

//! Wrong and right stops in hard healthy flights (issue 282).
//! `takeoff stops FLIGHTS FIRST_SEED [show=1] [gust=0.5] [shake=0] [sticks=0] [knocks=0] [push=0] [turn=0]
//!     [charge=0.9] [weakest=0.9]`
//! `takeoff audit FLIGHTS FIRST_SEED grand|petit [gentle]` writes one CSV row per flight.
//! `takeoff loss FLIGHTS FIRST_SEED` uses the linked kernel, with a new block per drone and height.
//! Backs and faults use a fresh seed block for each drone and fault.
//! `takeoff backs FLIGHTS FIRST_SEED`: thrown on its back near the ground.
//! `takeoff contact grand|petit SEED float|int [gentle]` prints IMU and commands from contact.
//! `takeoff trace grand|petit SEED float|int`
//! `takeoff faults TAKEOFFS FIRST_SEED [NAME [show]]`: wiring faults with random motors, air and throttle.
use research::takeoff::{fly, Change, Flight, Pins, HZ, REST_US};
use simu::{
    alea::Alea,
    effects::Gusts,
    faults::{run_fault_with, FaultReport, FaultTrial, PlantFault, StickProgram},
    params::ParamsDrone,
    params_generes::TOUS,
};
use std::collections::BTreeMap;

fn batch<T: Send>(first: u64, n: u64, f: impl Fn(u64) -> T + Sync) -> Vec<T> {
    assert!(n > 0, "positive flight count required");
    let (f, n) = (&f, n as usize);
    let size = n.div_ceil(6);
    let mut all: Vec<Option<T>> = (0..n).map(|_| None).collect();
    std::thread::scope(|s| {
        for (part, chunk) in all.chunks_mut(size).enumerate() {
            s.spawn(move || {
                for (i, slot) in chunk.iter_mut().enumerate() {
                    *slot = Some(f(first + (part * size + i) as u64));
                }
            });
        }
    });
    all.into_iter().map(Option::unwrap).collect()
}

fn stops(args: &[String]) {
    let n: u64 = args[0].parse().unwrap();
    let first: u64 = args[1].parse().unwrap();
    let (mut change, mut show) = (Change::NONE, false);
    for a in &args[2..] {
        let (name, value) = a.split_once('=').expect("name=value");
        let value: f64 = value.parse().unwrap();
        if name == "show" {
            show = true;
        } else {
            change.set(name, value).expect("unknown load");
        }
    }
    println!("{n} flights from {first}, {change:?}");
    for drone in TOUS {
        for int in [false, true] {
            let all = batch(first, n, |s| fly(drone, s, int, &change, |_, _| {}));
            let count = |f: &dyn Fn(&Flight) -> bool| all.iter().filter(|x| f(x)).count();
            let initial = |f: &Flight| {
                f.stop
                    .filter(|s| s.t < 16. && f.wreck.is_none_or(|t| t >= s.t))
            };
            let air = |f: &Flight, yes| {
                initial(f).is_some_and(|s| !s.touching && s.recovers == Some(yes))
            };
            let mut late: Vec<f64> = all.iter().map(|f| f.confirmed.unwrap_or(99.)).collect();
            late.sort_by(f64::total_cmp);
            println!(
                "{:<11} {:<5} wrong in the air {:>4}, unproven recovery in the air {:>4}, touching the ground {:>3} | guard stop {}, past 60 degrees before a cut {} | check ends at {:.1} s (half), {:.1} (90 %), {:.1} (99 %)",
                drone.nom,
                if int { "int" } else { "float" },
                count(&|f| air(f, true)),
                count(&|f| air(f, false)),
                count(&|f| initial(f).is_some_and(|s| s.touching)),
                count(&|f| f.stop.is_none() && f.guard.is_some_and(|t|t<16.)),
                count(&|f| f.wreck.is_some_and(|t| t<16.) && initial(f).is_none()),
                late[late.len() / 2],
                late[late.len() * 9 / 10],
                late[late.len() * 99 / 100],
            );
            let mut why = BTreeMap::new();
            for (seed, s) in all
                .iter()
                .enumerate()
                .filter_map(|(i, f)| Some((i, initial(f)?)))
            {
                let place = if s.touching { "ground" } else { "air" };
                let end = if s.confirmed { "after" } else { "during" };
                let good = if s.recovers == Some(true) {
                    "wrong"
                } else {
                    "unproven"
                };
                *why.entry(format!("{} {end} the check, {place}, {good}", s.reason))
                    .or_insert(0) += 1;
                if show {
                    println!("  {} {s:.2?}", first + seed as u64);
                }
            }
            for (k, v) in why {
                println!("    {v:>4} {k}");
            }
        }
    }
}

/// One random takeoff with this fault: more or less even motors, slow or fast throttle, air.
fn trial(drone: &'static ParamsDrone, fault: PlantFault, seed: u64) -> (FaultTrial, f64) {
    let mut a = Alea::new(seed ^ 0x0074_616b_656f_6666);
    let mut t = FaultTrial::takeoff(drone, fault, seed);
    t.duration_us = 7_000_000;
    let spread = 10_f64.powf(a.entre(-4., -1.3));
    t.physique.facteurs = [(); 4].map(|_| 1. - a.entre(0., spread));
    if a.unite() < 0.3 {
        t.physique.facteurs[a.parmi(4)] *= a.entre(0.65, 1.);
    }
    let shake = a.entre(0., 2.);
    t.capteurs.amplitude_gyro *= shake;
    t.capteurs.amplitude_accel *= shake;
    let gust = a.entre(0., 1.);
    if a.unite() < 0.5 {
        t.gusts = Some(Gusts::STRONG.scaled(gust));
    }
    if a.unite() < 0.5 {
        t.program = StickProgram::SlowTakeoff {
            ramp_us: a.entre(20e3, 3e6) as u64,
            peak: drone.commande_equilibre() * a.entre(1.05, 1.6),
        };
    }
    (t, a.entre(-0.02, 0.02))
}

type Name = (&'static str, fn(usize) -> PlantFault);
const FAULTS: [Name; 9] = [
    ("yaw reversed", |_| PlantFault::AllYawReversed),
    ("yaw gyro inverted", |_| PlantFault::GyroInverted(2)),
    ("roll or pitch gyro inverted", |m| {
        PlantFault::GyroInverted(m % 2)
    }),
    ("two motors swapped", |m| {
        PlantFault::SwappedMotors(m, (m + 1) % 4)
    }),
    ("wrong propeller", PlantFault::WrongProp),
    ("reversed motor", PlantFault::ReversedMotor),
    ("missing propeller", PlantFault::MissingProp),
    ("snagged arm", |m| PlantFault::BlockedGround {
        arm: Some(m),
    }),
    ("board turned", |m| {
        PlantFault::BoardYawDeg([90, 180, 270, 90][m])
    }),
];

/// Time and spin before the stop, for each wiring fault.
fn faults(args: &[String]) {
    let n: u64 = args[0].parse().unwrap();
    let first: u64 = args[1].parse().unwrap();
    let only = args.get(2).map_or("", String::as_str);
    let show = args.len() > 3;

    println!("{n} takeoffs from {first} per line. Times from the first throttle, ms");
    for (d, drone) in TOUS.into_iter().enumerate() {
        for (i, (name, fault)) in FAULTS.into_iter().enumerate() {
            if !name.starts_with(only) {
                continue;
            }
            let first = first + n * (d * FAULTS.len() + i) as u64;
            for int in [false, true] {
                let all = batch(first, n, |seed| {
                    let (t, zero) = trial(drone, fault(seed as usize % 4), seed);
                    let mut pins = Pins::new(drone, int);
                    pins.zero = zero;
                    let mut r = run_fault_with(&t, HZ, &mut pins).unwrap();
                    r.time_to_cut_ms = r.cut_us.map(|us| {
                        us.saturating_sub(pins.raised_us.unwrap_or(REST_US)) as f64 * 1e-3
                    });
                    (r, pins.confirmed, pins.why())
                });
                if show {
                    for (i, (r, c, w)) in all.iter().enumerate() {
                        println!(
                            "  {name} {int} {} {:?} {c} {w:?} {:.1} {:.1}",
                            first + i as u64,
                            r.time_to_cut_ms,
                            r.max_omega_before_cut,
                            r.max_altitude_m
                        );
                    }
                }
                let sorted = |f: &dyn Fn(&FaultReport) -> f64| {
                    let mut v: Vec<f64> = all.iter().map(|x| f(&x.0)).collect();
                    v.sort_by(f64::total_cmp);
                    let at = |p: usize| v[(v.len() - 1) * p / 1000];
                    [at(500), at(990), at(1000)]
                };
                let [a, b, c] = sorted(&|r| r.time_to_cut_ms.unwrap_or(9999.));
                let [d, e, f] = sorted(&|r| r.max_omega_before_cut);
                let [_, g, h] = sorted(&|r| r.max_altitude_m);
                println!(
                    "{:<11} {:<5} {name:<27} never {:>3}, check ended before {:>3} | half {a:>5.0} 99 % {b:>6.1} worst {c:>6.1} | rad/s {d:>4.1} {e:>4.1} {f:>4.1} | height 99 % {g:.1} worst {h:.1} m",
                    drone.nom,
                    if int { "int" } else { "float" },
                    all.iter().filter(|x| x.0.cut_us.is_none()).count(),
                    all.iter().filter(|x| x.1).count(),
                );
            }
        }
    }
}

/// Thrown on its back near the ground: how long do the motors turn on the ground?
fn backs(args: &[String]) {
    let n: u64 = args[0].parse().unwrap();
    let first: u64 = args[1].parse().unwrap();
    for (d, drone) in TOUS.into_iter().enumerate() {
        let first = first + n * d as u64;
        for int in [false, true] {
            let all = batch(first, n, |seed| {
                let mut a = Alea::new(seed ^ 0x6261_636b);
                let turn = |a: &mut Alea| a.entre(12., 31.) * [-1., 1.][a.parmi(2)];
                let mut rate = [0.; 3];
                rate[a.parmi(2)] = turn(&mut a);
                let fault = PlantFault::Impact {
                    at_us: 2_500_000,
                    duration_us: a.entre(5e3, 40e3) as u64,
                    dv_world: [a.entre(-3., 3.), a.entre(-3., 3.), a.entre(-4., 1.)],
                    domega_body: rate,
                };
                let mut t = FaultTrial::in_flight(drone, fault, seed);
                t.start.position[2] = a.entre(0.3, 1.5);
                t.duration_us = 6_000_000;
                t.clip_accel = true;
                t.physique.effects.landing = a.parmi(2) == 0;
                let shake = a.entre(0., 3.);
                t.capteurs.amplitude_gyro *= shake;
                t.capteurs.amplitude_accel *= shake;
                let mut pins = Pins::new(drone, int);
                run_fault_with(&t, HZ, &mut pins).unwrap();
                (pins.on_back, pins.why())
            });
            let mut s: Vec<f64> = all.iter().map(|x| x.0).filter(|x| *x > 0.).collect();
            s.sort_by(f64::total_cmp);
            let at = |p: usize| s.get(s.len().saturating_sub(1) * p / 1000).unwrap_or(&0.) * 1e3;
            let mut why = BTreeMap::new();
            for (_, w) in all.iter().filter(|x| x.0 > 0.) {
                *why.entry(format!("{w:?}")).or_insert(0) += 1;
            }
            println!(
                "{:<11} int {int:<5} on its back {:>4} of {n}: motors on for {:.0} ms (half), {:.0} (90 %), {:.1} (99 %), {:.1} (worst) {why:?}",
                drone.nom, s.len(), at(500), at(900), at(990), at(1000)
            );
        }
    }
}

fn trace(args: &[String]) {
    let drone = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with(&args[0]))
        .unwrap();
    let int = args[2] == "int";
    let f = fly(
        drone,
        args[1].parse().unwrap(),
        int,
        &Change::NONE,
        |s, o| {
            if s.k.is_multiple_of(100) {
                println!(
                    "{:.2} {:<7} z {:>5.2} tilt {:>5.1} omega {:>5.2?} az {:>6.1} healthy {:>4} {}",
                    s.t,
                    s.doing,
                    s.body.position[2],
                    s.body.tilt_deg(),
                    s.body.omega,
                    s.body.force[2],
                    o.healthy_us / 1000,
                    o.confirmed
                );
            }
        },
    );
    println!("{f:.2?}");
}

fn audit_load(args: &[String]) -> Change {
    let mut load = Change::NONE;
    if args.get(3).is_some_and(|a| a == "gentle") {
        load.sticks = 0.;
        load.climb = 0.1;
    }
    load
}

/// Ground truth selects the observation window only. Show the IMU as
/// sampled in the rig, before integer rounding, and commands before cut.
fn contact(args: &[String]) {
    let drone = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with(&args[0]))
        .expect("expected drone name");
    let int = match args[2].as_str() {
        "int" => true,
        "float" => false,
        _ => panic!("expected int or float"),
    };
    let load = audit_load(args);
    let mut samples = Vec::new();
    let mut tipped = false;
    let f = fly(drone, args[1].parse().unwrap(), int, &load, |s, o| {
        if !tipped && !s.body.touching {
            samples.clear();
            return;
        }
        tipped |= s.body.tilt_deg() > 60.;
        samples.push((
            s.t,
            s.reading.gyro,
            s.reading.accel,
            s.throttle,
            o.angles,
            o.motors,
        ));
    });
    println!("ms,gx,gy,gz,ax,ay,az,throttle,roll,pitch,m0,m1,m2,m3");
    let Some(start) = f.contact else { return };
    let end = f.stop.map(|s| s.t).or(f.guard).unwrap_or(f64::INFINITY);
    for (t, [p, q, r], [x, y, z], h, angles, [a, b, c, d]) in samples {
        if t >= start && t < end {
            let [u, v, _] = angles.expect("armed attitude");
            println!("{:.1},{p:.4},{q:.4},{r:.4},{x:.4},{y:.4},{z:.4},{h:.4},{u:.4},{v:.4},{a:.5},{b:.5},{c:.5},{d:.5}", (t-start)*1000.);
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("loss") if args.len() == 3 => loss(&args[1..]),
        Some("audit") if args.len() == 4 || (args.len() == 5 && args[4] == "gentle") => {
            audit(&args[1..])
        }
        Some("stops") if args.len() > 2 => stops(&args[1..]),
        Some("faults") if args.len() > 2 => faults(&args[1..]),
        Some("backs") if args.len() > 2 => backs(&args[1..]),
        Some("contact") if args.len() == 4 || (args.len() == 5 && args[4] == "gentle") => {
            contact(&args[1..])
        }
        Some("trace") if args.len() > 3 => trace(&args[1..]),
        _ => eprintln!("usage: see the top of src/bin/takeoff.rs"),
    }
}

/// audit COUNT FIRST DRONE [gentle]. Times in seconds, peak motor commands in 0..1.
fn audit(args: &[String]) {
    let n = args[0].parse().unwrap();
    let first = args[1].parse().unwrap();
    let drone = TOUS
        .into_iter()
        .find(|p| p.nom.starts_with(&args[2]))
        .unwrap();
    let load = audit_load(args);
    println!("seed,int,reason,stop,ground,legacy,wrong,contact,over,first,peak,last,ms,tilt,recovered,end,guard,confirmed,contact_peak,at_horizon_ms");
    for int in [false, true] {
        let all = batch(first, n, |seed| fly(drone, seed, int, &load, |_, _| {}));
        for (i, f) in all.iter().enumerate() {
            let s = f.stop;
            println!("{},{},{},{:.4},{},{},{},{:.4},{:.4},{:.5},{:.5},{:.5},{:.1},{:.1},{},{},{:.4},{:.4},{:.5},{:.1}",
                first+i as u64,int as u8,s.map_or("-",|s|s.reason),s.map_or(-1.,|s|s.t),s.is_some_and(|s|s.touching) as u8,
                f.legacy.unwrap_or(false) as u8,s.is_some_and(|s|s.recovers==Some(true)) as u8,
                f.contact.unwrap_or(-1.),f.wreck.unwrap_or(-1.),f.first_command,f.peak,f.last_command,
                f64::from(f.powered_ticks)*1000./f64::from(HZ),f.max_tilt,f.recovered as u8,f.ended_over as u8,
                f.guard.unwrap_or(-1.),f.confirmed.unwrap_or(-1.),f.contact_peak,f.at_horizon_ms);
        }
    }
}

/// loss COUNT FIRST. This uses the linked f32 crate, never the shadow.
fn loss(args: &[String]) {
    use research::lostprop::{
        board::WatchSet,
        flight::{self, Case, Policy, Without, PHASES},
        plant::Fault,
    };
    let n: u64 = args[0].parse().unwrap();
    let mut first: u64 = args[1].parse().unwrap();
    for drone in TOUS {
        for height in [1., 2., 4., 8., 15.] {
            let values = batch(first, n, |seed| {
                let case = Case {
                    drone,
                    height,
                    phase: PHASES[(seed % 4) as usize],
                    fault: Fault::Propeller,
                    policy: Policy::Kernel,
                    watch: WatchSet::CHOSEN,
                    speeds: true,
                    without: Without::Nothing,
                };
                let out = flight::fly::<HZ>(&case, seed);
                (out.energy + out.turning_j, out.landed)
            });
            println!(
                "{} {height} m from {first} mean {:.6} J, {} did not land",
                drone.nom,
                values.iter().map(|x| x.0).sum::<f64>() / n as f64,
                values.iter().filter(|x| !x.1).count()
            );
            first += n;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worker_chunks_do_not_repeat_or_skip_draws() {
        for n in [1, 5, 6, 7, 37] {
            assert_eq!(batch(100, n, |s| s), (100..100 + n).collect::<Vec<_>>());
        }
    }
}
